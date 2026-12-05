#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2022-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

from migen import *

from litex.gen import *

from litex.soc.cores.clock import S7PLL, S7IDELAYCTRL

# CRG ----------------------------------------------------------------------------------------------

class CRG(LiteXModule):
    """sys + idelay (200MHz) clocks, from the board oscillator when there is one, else from the FPGA
    configuration clock (inaccurate)."""
    def __init__(self, platform, sys_clk_freq, speedgrade=-2):
        self.rst       = Signal()
        self.cd_sys    = ClockDomain()
        self.cd_idelay = ClockDomain()

        # # #

        clk25 = platform.request("clk25", loose=True)
        if clk25 is not None:
            # Board oscillator.
            clkin, clkin_freq = clk25, int(25e6)
            platform.add_period_constraint(clk25, 1e9/25e6)
        else:
            # CFGM Clk ~65MHz (STARTUPE2).
            cfgm_clk      = Signal()
            cfgm_clk_freq = int(65e6)
            self.specials += Instance("STARTUPE2",
                i_CLK       = 0,
                i_GSR       = 0,
                i_GTS       = 0,
                i_KEYCLEARB = 1,
                i_PACK      = 0,
                i_USRCCLKO  = cfgm_clk,
                i_USRCCLKTS = 0,
                i_USRDONEO  = 1,
                i_USRDONETS = 1,
                o_CFGMCLK   = cfgm_clk
            )
            platform.add_period_constraint(cfgm_clk, 1e9/cfgm_clk_freq)

            clkin, clkin_freq = cfgm_clk, cfgm_clk_freq

        # PLL.
        self.pll = pll = S7PLL(speedgrade=speedgrade)
        self.comb += pll.reset.eq(self.rst)
        pll.register_clkin(clkin, clkin_freq)
        pll.create_clkout(self.cd_sys,    sys_clk_freq)
        pll.create_clkout(self.cd_idelay, 200e6)
        platform.add_false_path_constraints(self.cd_sys.clk, pll.clkin) # Ignore sys_clk to pll.clkin path created by SoC's rst.

        # IDELAYCTRL.
        self.idelayctrl = S7IDELAYCTRL(self.cd_idelay)
