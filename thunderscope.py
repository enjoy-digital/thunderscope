#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2022-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import os

from migen import *

from litex.gen import *

from litex.soc.integration.soc_core import *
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
    ):
        platform = thunderscope_platform.Platform(variant=variant)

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
                self.comb += self.adc.source.connect(self.pcie_dma0.sink)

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

# Build --------------------------------------------------------------------------------------------

def main():
    from litex.build.parser import LiteXArgumentParser
    parser = LiteXArgumentParser(platform=thunderscope_platform.Platform, description="LiteX SoC on Thunderscope.")
    parser.add_target_argument("--variant",       default="beta", choices=list(thunderscope_platform.variants),
                                                                        help="Board variant.")
    parser.add_target_argument("--sys-clk-freq",  default=125e6, type=float, help="System clock frequency.")
    parser.add_target_argument("--flash",         action="store_true",    help="Flash bitstream (Vivado).")
    parser.add_target_argument("--driver",        action="store_true",    help="Generate LitePCIe driver/software.")
    parser.add_target_argument("--headers",       action="store_true",    help="Only regenerate the software headers (software/kernel/csr.h...).")
    parser.add_target_argument("--with-analyzer", action="store_true",    help="Add LiteScope analyzer on the ADC (debug).")
    parser.set_defaults(output_dir="build", csr_csv="build/csr.csv")
    args = parser.parse_args()

    # Build SoC.
    soc = BaseSoC(
        variant       = args.variant,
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
