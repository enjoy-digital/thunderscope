#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2022-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

from litex.build.generic_platform import *
from litex.build.xilinx import Xilinx7SeriesPlatform, VivadoProgrammer
from litex.build.openocd import OpenOCD
from litex.build.openfpgaloader import OpenFPGALoader

# IOs ----------------------------------------------------------------------------------------------

_io = [
    # Leds.
    # -----
    ("user_led_n", 0, Pins("U21"), IOStandard("LVCMOS33")), # Green.
    ("user_led_n", 1, Pins("R17"), IOStandard("LVCMOS33")), # Red.
    ("user_led_n", 2, Pins("Y22"), IOStandard("LVCMOS33")), # Green.
    ("user_led_n", 3, Pins("T21"), IOStandard("LVCMOS33")), # Red.

    # PCIe / Gen2 X4.
    # ---------------
    ("pcie_x4", 0,
        Subsignal("rst_n", Pins("V14"), IOStandard("LVCMOS33"), Misc("PULLUP=TRUE")),
        Subsignal("clk_p", Pins("F10")),
        Subsignal("clk_n", Pins("E10")),
        Subsignal("rx_p",  Pins("D9 B10 D11 B8")),
        Subsignal("rx_n",  Pins("C9 A10 C11 A8")),
        Subsignal("tx_p",  Pins("D7 B6 D5 B4")),
        Subsignal("tx_n",  Pins("C7 A6 C5 A4")),
    ),

    # Frontend.
    # ---------

    # Probe Compensation.
    ("fe_probe_compensation", 0, Pins("J22"), IOStandard("LVCMOS33")),

    # Control / Status.
    ("fe_control", 0,
        Subsignal("ldo_en",      Pins("K6"), IOStandard("LVCMOS33")), # TPS7A9101/LDO & LM27761 Enable.
        Subsignal("coupling",    Pins("H22 L19 H19 N20"), IOStandard("LVCMOS33")),
        Subsignal("attenuation", Pins("H20 K19 J19 M21"), IOStandard("LVCMOS33")),
        IOStandard("LVCMOS33"),
    ),
    ("fe_status", 0,
        Subsignal("ldo_pg", Pins("J5"), IOStandard("LVCMOS33")), # TPS7A9101/LDO Power-Good.
        IOStandard("LVCMOS33"),
    ),
    # Programmable Gain Amplifier SPI.
    ("fe_pga_spi", 0,
        Subsignal("clk",  Pins("K21")),
        Subsignal("cs_n", Pins("G20 K18 L20 L21")),
        Subsignal("mosi", Pins("K22")),
        IOStandard("LVCMOS33"),
    ),

    # I2C bus.
    # --------
    # - Trim DAC (MCP4728 @ 0x61).
    # - PLL      (LMK61E2 @ 0x58).
    ("i2c", 0,
        Subsignal("sda", Pins("J14")),
        Subsignal("scl", Pins("H14")),
        IOStandard("LVCMOS33"),
    ),

    # ADC / HMCAD1511.
    # ----------------

    # Control / Status / SPI.
    ("adc_control", 0,
        Subsignal("ldo_en", Pins("J20")), # TPS7A9101/LDO Enable.
        Subsignal("pll_en", Pins("K14")), # LMK61E2/PLL Output Enable.
        Subsignal("pd",     Pins("N19")), # ADC Power Down.
        Subsignal("rst_n",  Pins("N18")), # ADC Reset.
        IOStandard("LVCMOS33"),
    ),
    ("adc_status", 0,
        Subsignal("ldo_pg", Pins("L18")), # TPS7A9101/LDO Power-Good.
        IOStandard("LVCMOS33"),
    ),
    ("adc_spi", 0,
        Subsignal("cs_n", Pins("M18")),
        Subsignal("clk",  Pins("L16")),
        Subsignal("mosi", Pins("K16")),
        IOStandard("LVCMOS33"),
    ),
    # Datapath.
    ("adc_data", 0,
        Subsignal("lclk_p", Pins("C18")), # Bitclock.
        Subsignal("lclk_n", Pins("C19")),
        Subsignal("fclk_p", Pins("D17")), # Frameclock.
        Subsignal("fclk_n", Pins("C17")),
        # Lanes polarity:       X   X       X   X   X   X   X      # (X=Inverted).
        Subsignal("d_p", Pins("A15 B15 B17 A13 F16 D14 E13 F13")), # Data.
        Subsignal("d_n", Pins("A16 B16 B18 A14 E17 D15 E14 F14")),
        IOStandard("LVDS_25"),
        Misc("DIFF_TERM=TRUE"),
    ),
]

# Rev4 baseboard with the XC7A50T-CSG325 module (pinout from the EEVengers thunderscope_litex "a50t"
# variant). Differences with the "beta" board: 25MHz oscillator, one SPI bus shared by the 4 PGAs
# and the ADC, 50X attenuators, 50 Ohm terminations, no power-good/ADC reset pins, ZL30260 PLL.
_io_a50t = [
    # Clk.
    # ----
    ("clk25", 0, Pins("P4"), IOStandard("LVCMOS33")),

    # Leds.
    # -----
    ("user_led_n", 0, Pins("U17"), IOStandard("SSTL135")), # Green.

    # PCIe / Gen2 X4.
    # ---------------
    ("pcie_x4", 0,
        Subsignal("rst_n", Pins("L2"), IOStandard("LVCMOS33"), Misc("PULLUP=TRUE")),
        Subsignal("clk_p", Pins("B6")),
        Subsignal("clk_n", Pins("B5")),
        Subsignal("rx_p",  Pins("G4 C4 A4 E4")),
        Subsignal("rx_n",  Pins("G3 C3 A3 E3")),
        Subsignal("tx_p",  Pins("B2 D2 F2 H2")),
        Subsignal("tx_n",  Pins("B1 D1 F1 H1")),
    ),

    # Frontend.
    # ---------

    # Probe Compensation.
    ("fe_probe_compensation", 0, Pins("K3"), IOStandard("LVCMOS33")),

    # Control.
    ("fe_control", 0,
        Subsignal("ldo_en",      Pins("K6")),          # TPS7A9101/LDO & LM27761 Enable.
        Subsignal("coupling",    Pins("M6 T2 M2 N6")),
        Subsignal("attenuation", Pins("L4 P1 M5 M1")), # 1: 1X, 0: 50X.
        Subsignal("termination", Pins("J4 P5 N2 P3")), # 1: 50 Ohm.
        IOStandard("LVCMOS33"),
    ),

    # SPI bus: 4 x PGA (LMH6518, cs_n 0-3) + ADC (cs_n 4).
    ("main_spi", 0,
        Subsignal("clk",  Pins("K2")),
        Subsignal("cs_n", Pins("R6 K1 R3 N1 J5")),
        Subsignal("mosi", Pins("L3")),
        IOStandard("LVCMOS33"),
    ),

    # I2C bus.
    # --------
    # - Trim DAC (MCP4728 @ 0x60).
    # - Trim Pot (MCP4432 @ 0x2c).
    # - PLL      (ZL30260 @ 0x74).
    ("i2c", 0,
        Subsignal("sda", Pins("N4")),
        Subsignal("scl", Pins("K5")),
        IOStandard("LVCMOS33"),
    ),

    # ADC / HMCAD1520.
    # ----------------

    # Control.
    ("adc_control", 0,
        Subsignal("ldo_en", Pins("M4")), # TPS7A9101/LDO Enable.
        Subsignal("pll_en", Pins("N3")), # PLL Output Enable/Reset.
        IOStandard("LVCMOS33"),
    ),
    # Datapath.
    ("adc_data", 0,
        Subsignal("lclk_p", Pins("R2")), # Bitclock.
        Subsignal("lclk_n", Pins("R1")),
        Subsignal("fclk_p", Pins("U2")), # Frameclock.
        Subsignal("fclk_n", Pins("U1")),
        # Lanes polarity:               X   X       X   X   X      # (X=Inverted).
        Subsignal("d_p", Pins("U4  V3  U7  V8  R5  T4  U6  R7")),  # Data.
        Subsignal("d_n", Pins("V4  V2  V6  V7  T5  T3  U5  T7")),
        IOStandard("RSDS_25"),
        Misc("DIFF_TERM=FALSE"),
    ),
]

# Variants -----------------------------------------------------------------------------------------

# Board variants: the IOs above describe the "beta" board (thunderscope-e schematic, doc/). Later
# hardware revisions are added here with their device, IOs overrides and ADC lanes polarity.
variants = {
    "beta": {
        "device"         : "xc7a100tfgg484-2",
        "speedgrade"     : -2,
        "io"             : _io,
        # HMCAD1511 data lanes polarity (1: inverted on the PCB).
        "lanes_polarity" : [1, 1, 0, 1, 1, 1, 1, 1],
        "flash_part"     : "s25fl256sxxxxxx0-spi-x1_x2_x4", # FIXME: Some boards may have a s25fl128s.
        "flash_size"     : 16,
        "cfgbvs"         : "VCCO",
        "config_voltage" : "3.3",
        "jtag_idcode"    : 0x3631093,
        "fpga_part"      : "xc7a100tfgg484",
    },
    "a50t": {
        "device"         : "xc7a50tcsg325-2",
        "speedgrade"     : -2,
        "io"             : _io_a50t,
        "lanes_polarity" : [0, 0, 1, 1, 0, 1, 1, 1],
        "flash_part"     : "mx25u6435f-spi-x1_x2_x4",
        "flash_size"     : 8,
        "cfgbvs"         : "GND",
        "config_voltage" : "1.8",
        "jtag_idcode"    : 0x362c093,
        "fpga_part"      : "xc7a50tcsg325_1v35",
    },
}

# Open-source flow ---------------------------------------------------------------------------------

def _open_flow_io(io):
    """IOs for the open-source flow: nextpnr has no RSDS_25, the ADC inputs are declared LVDS_25 (same
    differential receiver for an input; the termination setting is kept)."""
    def convert(item):
        if isinstance(item, IOStandard) and item.name == "RSDS_25":
            return IOStandard("LVDS_25")
        if isinstance(item, Subsignal):
            return Subsignal(item.name, *[convert(c) for c in item.constraints])
        return item
    return [tuple(convert(item) for item in resource) for resource in io]

# Platform -----------------------------------------------------------------------------------------

class Platform(Xilinx7SeriesPlatform):
    default_clk_name   = None
    default_clk_period = None

    def __init__(self, variant="beta", toolchain="vivado"):
        assert variant in variants, f"Unknown variant {variant}, available: {', '.join(variants)}."
        self.variant = variant
        self.config  = variants[variant]
        io = self.config["io"]
        if toolchain != "vivado":
            io = _open_flow_io(io)
        Xilinx7SeriesPlatform.__init__(self, self.config["device"], io, name="thunderscope", toolchain=toolchain)

        self.toolchain_name = toolchain
        if toolchain != "vivado":
            # Open-source flow (openXC7: Yosys + nextpnr + Project X-Ray), experimental: only the .bit
            # is produced and the Vivado Tcl of the design/cores has no equivalent (the pre-placement
            # commands go to a list nothing reads, the platform commands are dropped).
            self.toolchain.pre_placement_commands = []
            return

        self.toolchain.bitstream_commands = [
            "set_property BITSTREAM.CONFIG.SPI_BUSWIDTH 4 [current_design]",
            "set_property BITSTREAM.CONFIG.CONFIGRATE 16 [current_design]",
            "set_property BITSTREAM.GENERAL.COMPRESS TRUE [current_design]",
            f"set_property CFGBVS {self.config['cfgbvs']} [current_design]",
            f"set_property CONFIG_VOLTAGE {self.config['config_voltage']} [current_design]",
        ]

        self.toolchain.additional_commands = [
            # Non-Multiboot SPI-Flash bitstream generation.
            f"write_cfgmem -force -format bin -interface spix4 -size {self.config['flash_size']} -loadbit \"up 0x0 {{build_name}}.bit\" -file {{build_name}}.bin",
        ]

    def add_platform_command(self, *args, **kwargs):
        if self.toolchain_name == "vivado": # Vivado Tcl/XDC only.
            Xilinx7SeriesPlatform.add_platform_command(self, *args, **kwargs)

    def create_programmer(self, name="openocd"):
        if name == "openocd":
            return OpenOCD("openocd_xc7_ft232.cfg", "bscan_spi_xc7a100t.bit")
        if name == "openfpgaloader":
            return OpenFPGALoader(cable="digilent_hs2", fpga_part=self.config["fpga_part"])
        if name == "vivado":
            return VivadoProgrammer(flash_part=self.config["flash_part"])
        raise ValueError(f"Unknown programmer {name}.")

    def do_finalize(self, fragment):
        Xilinx7SeriesPlatform.do_finalize(self, fragment)
        self.add_period_constraint(self.lookup_request("adc_data:lclk_p", loose=True), 1e9/500e6)
