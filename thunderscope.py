#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2022-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import os
import re
import glob

from migen import *

from litex.gen import *

from litex.soc.integration.soc_core import *
from litex.soc.interconnect import stream
from litex.soc.integration.builder import *

from litex.soc.cores.led import LedChaser
from litex.soc.cores.xadc import S7SystemMonitor
from litex.soc.cores.dna import S7DNA
from litex.soc.cores.icap import ICAP
from litex.soc.cores.bitbang import I2CMaster
from litex.soc.cores.pwm import PWM

from litepcie.phy.s7pciephy import S7PCIEPHY
from litepcie.software import generate_litepcie_software, generate_litepcie_software_headers

from litescope import LiteScopeAnalyzer

import thunderscope_platform

from gateware.crg import CRG
from gateware.frontend import Frontend
from gateware.adc import ADC

# BaseSoC ------------------------------------------------------------------------------------------

class BaseSoC(SoCMini):
    def __init__(self, variant="beta", sys_clk_freq=125e6,
        with_pcie     = True,
        with_frontend = True,
        with_adc      = True,
        with_jtagbone = False,
        with_analyzer = False,
        toolchain       = "vivado",
        pcie_ip_sources = None,
    ):
        platform = thunderscope_platform.Platform(variant=variant, toolchain=toolchain)
        if toolchain == "openxc7":
            # Static placer: on this design, ~25% faster ADC/system clocks than with the default one.
            platform.toolchain._pnr_opts += " --placer static "

        # CRG --------------------------------------------------------------------------------------
        self.crg = CRG(platform, sys_clk_freq, speedgrade=platform.config["speedgrade"])

        # SoCMini ----------------------------------------------------------------------------------
        SoCMini.__init__(self, platform, sys_clk_freq,
            ident         = f"Thunderscope LiteX SoC ({variant})",
            ident_version = True,
        )

        # JTAGBone ---------------------------------------------------------------------------------
        if with_jtagbone:
            self.add_jtagbone()
            if toolchain != "vivado":
                platform.add_period_constraint(self.jtagbone_phy.cd_jtag.clk, 1e9/20e6)

        # XADC -------------------------------------------------------------------------------------
        self.xadc = S7SystemMonitor()

        # DNA --------------------------------------------------------------------------------------
        self.dna = S7DNA()
        self.dna.add_timing_constraints(platform, sys_clk_freq, self.crg.cd_sys.clk)

        # Leds -------------------------------------------------------------------------------------
        self.leds = LedChaser(
            pads         = platform.request_all("user_led_n"),
            sys_clk_freq = sys_clk_freq,
            polarity     = 1,
        )
        self.leds.add_pwm(default_width=128, default_period=1024) # Default to 1/8 to reduce brightness.

        # PCIe -------------------------------------------------------------------------------------
        if with_pcie:
            self.pcie_phy = S7PCIEPHY(platform, platform.request("pcie_x4"),
                data_width = 128,
                bar0_size  = 0x20000,
            )
            if toolchain != "vivado":
                self.add_pcie_ip_sources(pcie_ip_sources)
            self.add_pcie(phy=self.pcie_phy, ndmas=1, dma_buffering_depth=8192, max_pending_requests=4)

            # ICAP (For FPGA reload over PCIe).
            self.icap = ICAP()
            self.icap.add_reload()
            self.icap.add_timing_constraints(platform, sys_clk_freq, self.crg.cd_sys.clk)

        # Frontend / ADC ---------------------------------------------------------------------------

        # I2C Bus:
        # - Trim DAC (MCP4728 @ 0x61).
        # - PLL      (LMK61E2 @ 0x58).
        self.i2c = I2CMaster(platform.request("i2c"))

        # Probe Compensation (1kHz square).
        self.probe_compensation = PWM(
            pwm            = platform.request("fe_probe_compensation"),
            default_enable = 1,
            default_width  = int(1e-3*sys_clk_freq/2),
            default_period = int(1e-3*sys_clk_freq),
        )

        # SPI: one bus for the PGAs and one for the ADC, or a bus shared by both (ADC on the last cs_n).
        main_spi_pads = platform.request("main_spi", loose=True)
        if main_spi_pads is not None:
            pga_spi_pads = Record([("clk", 1), ("cs_n", 4), ("mosi", 1)])
            adc_spi_pads = Record([("clk", 1), ("cs_n", 1), ("mosi", 1)])
            self.comb += [
                main_spi_pads.clk.eq(pga_spi_pads.clk | adc_spi_pads.clk),
                main_spi_pads.mosi.eq(Mux(~adc_spi_pads.cs_n, adc_spi_pads.mosi, pga_spi_pads.mosi)),
                main_spi_pads.cs_n.eq(Cat(pga_spi_pads.cs_n, adc_spi_pads.cs_n)),
            ]
        else:
            pga_spi_pads = platform.request("fe_pga_spi") if with_frontend else None
            adc_spi_pads = platform.request("adc_spi")    if with_adc      else None

        # Frontend.
        if with_frontend:
            self.frontend = Frontend(
                control_pads     = platform.request("fe_control"),
                status_pads      = platform.request("fe_status", loose=True),
                pga_spi_pads     = pga_spi_pads,
                sys_clk_freq     = sys_clk_freq,
                pga_spi_clk_freq = 1e6,
            )

        # ADC.
        if with_adc:
            self.adc = ADC(
                control_pads   = platform.request("adc_control"),
                status_pads    = platform.request("adc_status", loose=True),
                spi_pads       = adc_spi_pads,
                data_pads      = platform.request("adc_data"),
                sys_clk_freq   = sys_clk_freq,
                spi_clk_freq   = 1e6,
                lanes_polarity = platform.config["lanes_polarity"],
            )

            # ADC (adc_frame, from the ADC bitclock) <-> sys: asynchronous (AsyncFIFO, quasi-static status).
            platform.add_false_path_constraints(self.crg.cd_sys.clk, self.adc.phy.cd_adc_frame.clk)

            # ADC -> PCIe.
            if with_pcie:
                if toolchain == "vivado":
                    self.comb += self.adc.source.connect(self.pcie_dma0.sink)
                else:
                    # Registered stream (valid and ready) with the open toolchains: the ready of the DMA
                    # is else the read enable of the block RAMs of the capture, all over the FPGA.
                    self.adc_buffer = stream.Buffer([("data", 128)], pipe_valid=True, pipe_ready=True)
                    self.comb += [
                        self.adc.source.connect(self.adc_buffer.sink),
                        self.adc_buffer.source.connect(self.pcie_dma0.sink),
                    ]

        # Analyzer ---------------------------------------------------------------------------------
        if with_analyzer and with_adc:
            analyzer_signals = [
                self.adc.source,
                self.adc.capture.capture.sink,
                self.adc.capture.capture.state,
            ]
            self.analyzer = LiteScopeAnalyzer(analyzer_signals,
                depth        = 1024,
                clock_domain = "sys",
                samplerate   = sys_clk_freq,
                csr_csv      = "build/analyzer.csv",
            )

    # CSR bridge -----------------------------------------------------------------------------------

    def add_csr_bridge(self, name="csr", origin=None, with_register=False):
        # Registered CSR bus with the open toolchains: the CSRs are spread over the FPGA (ADC, PCIe,
        # frontend) and nextpnr does not close the Wishbone -> CSR paths in one cycle.
        with_register = with_register or (self.platform.toolchain_name != "vivado")
        SoCMini.add_csr_bridge(self, name=name, origin=origin, with_register=with_register)

    # PCIe IP sources (openXC7) ---------------------------------------------------------------------

    def add_pcie_ip_sources(self, pcie_ip_sources):
        # The PCIe core of Xilinx (pcie_7x) is generated by Vivado during the build: without Vivado,
        # the Verilog sources left by a Vivado build of the same PCIe configuration are reused.
        if pcie_ip_sources is None:
            raise ValueError("PCIe without Vivado needs the sources of the PCIe core: --pcie-ip-sources="
                "<Vivado build>/gateware/thunderscope.gen/sources_1/ip/pcie_s7 (or --no-pcie).")
        filenames  = [os.path.join(pcie_ip_sources, "synth", "pcie_s7.v")]
        filenames += sorted(glob.glob(os.path.join(pcie_ip_sources, "source", "*.v")))
        for filename in filenames:
            if not os.path.isfile(filename):
                raise ValueError(f"PCIe IP source {filename} not found.")
            self.platform.add_source(filename)
        # Local replacements of the Vivado XPM/UNIMACRO macros the core instantiates.
        self.platform.add_source_dir(os.path.join(os.path.dirname(os.path.abspath(__file__)), "gateware", "openxc7"))
        self.pcie_phy.external_hard_ip = True

        # Constraints of the core (its XDC and the Tcl of LitePCIe are for Vivado).
        # Clocks: without them, nextpnr checks these domains against the fastest clock of the design.
        phy = self.pcie_phy
        for clk, freq in [
            (phy.mmcm.clkin,       100e6),
            (phy.cd_clk125.clk,    125e6),
            (phy.cd_clk250.clk,    250e6),
            (phy.cd_userclk1.clk,  {1: 125e6, 2: 125e6, 4: 250e6}[phy.nlanes]),
            (phy.cd_userclk2.clk,  phy.userclk_freq),
        ]:
            self.platform.add_period_constraint(clk, 1e9/freq)
        xdc = self.platform.toolchain.additional_xdc_commands
        xdc.append("create_clock -period 20.0 [get_nets pcie_s7.inst.inst.gt_top_i.PIPE_OOBCLK_IN]")
        # Block RAMs of the core next to the PCIe block, as in its XDC: left to the placer, they end up
        # far from it and the 250MHz paths between them fail.
        for ip_xdc in sorted(glob.glob(os.path.join(pcie_ip_sources, "source", "*.xdc"))):
            for line in open(ip_xdc):
                m = re.match(r"set_property LOC (RAMB36_\S+) \[get_cells \{inst/(\S+\.ram)/", line)
                if m is not None:
                    # Name of the memory once inferred from gateware/openxc7/bram_tdp_macro.v.
                    cell = "pcie_s7.inst.inst." + m.group(2).replace("/", ".") + ".genblk1.use_tdp.ramb36.mem.0.0"
                    xdc.append(f"set_property LOC {m.group(1)} [get_cells {{{cell}}}]")

# Build --------------------------------------------------------------------------------------------

def main():
    from litex.build.parser import LiteXArgumentParser
    parser = LiteXArgumentParser(platform=thunderscope_platform.Platform, description="LiteX SoC on Thunderscope.")
    parser.add_target_argument("--variant",       default="beta", choices=list(thunderscope_platform.variants),
                                                                        help="Board variant.")
    parser.add_target_argument("--sys-clk-freq",  default=None,  type=float, help="System clock frequency (default: 125MHz with Vivado, 70MHz with openXC7).")
    parser.add_target_argument("--flash",         action="store_true",    help="Flash bitstream (Vivado).")
    parser.add_target_argument("--driver",        action="store_true",    help="Generate LitePCIe driver/software.")
    parser.add_target_argument("--headers",       action="store_true",    help="Only regenerate the software headers (software/kernel/csr.h...).")
    parser.add_target_argument("--no-pcie",       action="store_true",    help="Build without PCIe (JTAG only: use with --with-jtagbone).")
    parser.add_target_argument("--pcie-ip-sources", default=None,         help="Vivado-generated pcie_s7 IP directory (with synth/ and source/): needed for PCIe with --toolchain=openxc7.")
    parser.add_target_argument("--with-analyzer", action="store_true",    help="Add LiteScope analyzer on the ADC (debug).")
    parser.set_defaults(output_dir="build", csr_csv="build/csr.csv")
    args = parser.parse_args()

    # Build SoC.
    if args.sys_clk_freq is None:
        # openXC7: nextpnr closes the system clock up to ~75-80MHz on this design (1GS/s needs 62.5MHz).
        args.sys_clk_freq = 125e6 if args.toolchain == "vivado" else 70e6
    if args.toolchain != "vivado" and args.flash:
        parser.error("--flash needs a Vivado build (no .bin with the other toolchains).")
    soc = BaseSoC(
        variant       = args.variant,
        with_pcie       = not args.no_pcie,
        toolchain       = args.toolchain,
        pcie_ip_sources = args.pcie_ip_sources,
        sys_clk_freq  = args.sys_clk_freq,
        with_jtagbone = args.with_jtagbone,
        with_analyzer = args.with_analyzer,
    )

    builder = Builder(soc, **parser.builder_argdict)
    if args.build:
        builder.build(**parser.toolchain_argdict)
    else:
        builder.build(run=False)

    # Generate LitePCIe Driver.
    if args.driver:
        generate_litepcie_software(soc, "software")

    if args.headers:
        generate_litepcie_software_headers(soc, "software/kernel")

    # Load Bistream.
    if args.load:
        prog = soc.platform.create_programmer("openfpgaloader" if args.variant != "beta" else "openocd")
        prog.load_bitstream(builder.get_bitstream_filename(mode="sram"))

    # Flash Bitstream.
    if args.flash:
        prog = soc.platform.create_programmer("vivado")
        prog.flash(0, builder.get_bitstream_filename(mode="flash"))

if __name__ == "__main__":
    main()
