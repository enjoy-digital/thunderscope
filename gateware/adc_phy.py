#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2020-2021 Felix Domke <tmbinc@elitedvb.net>
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

from migen import *
from migen.genlib.resetsync import AsyncResetSynchronizer
from migen.genlib.cdc       import MultiReg, PulseSynchronizer

from litex.gen import *
from litex.gen.genlib.misc import WaitTimer

from litex.soc.interconnect.csr import *

# Description --------------------------------------------------------------------------------------
#
# HMCAD1511 LVDS reception (8 data lanes + frame clock, 1Gbps DDR per lane) with ISERDESE2/IDELAYE2.
#
# - Word alignment: the frame clock is deserialized as a data lane and a bitslip is applied (to all
#   lanes) every 1ms until its pattern is found.
# - Bit alignment : one IDELAYE2 per lane, controlled by software (`delay_mask` selects the lanes that
#   `delay_rst`/`delay_inc` apply to). With the ADC sending a constant pattern, `errors` reports the
#   lanes that differed from `pattern` since `stat_rst`: software scans the 32 taps of each lane and
#   centers it in its eye.
#
# Output: `data` (8 x 8-bit, one byte per lane, lanes polarity corrected), in the adc_frame domain.

# Layouts ------------------------------------------------------------------------------------------

had1511_phy_layout = ["fclk_p", "fclk_n", "lclk_p", "lclk_n", "d_p", "d_n"]

# HAD1511 PHY --------------------------------------------------------------------------------------

class HAD1511PHY(LiteXModule):
    def __init__(self, pads, sys_clk_freq, lanes_polarity=[0]*8):
        nlanes = len(pads.d_p)
        assert nlanes == 8
        for name in had1511_phy_layout:
            assert hasattr(pads, name)

        self.data = Signal(8*nlanes) # adc_frame domain.

        # Control/Status.
        self._control = CSRStorage(fields=[
            CSRField("frame_rst", offset=0, size=1, pulse=True, description="Frame clock domain reset."),
            CSRField("delay_rst", offset=1, size=1, pulse=True, description="Delay reset (lanes of delay_mask)."),
            CSRField("delay_inc", offset=2, size=1, pulse=True, description="Delay increment (lanes of delay_mask)."),
            CSRField("stat_rst",  offset=3, size=1, pulse=True, description="Errors reset."),
            CSRField("bitslip",   offset=4, size=1, pulse=True, description="Bitslip (data lanes of delay_mask): word alignment, by software with the ADC sync pattern."),
        ])
        self._delay_mask = CSRStorage(nlanes + 1, reset=2**(nlanes + 1) - 1,
            description="Lanes selected for delay_rst/delay_inc (bit 8: Frame clock).")
        self._pattern    = CSRStorage(8, description="Expected byte on the lanes (training).")
        self._status     = CSRStatus(fields=[
            CSRField("fclk",    offset= 0, size=8, description="Deserialized frame clock."),
            CSRField("aligned", offset= 8, size=1, description="Frame clock pattern found (frame clock lane only: informative)."),
            CSRField("errors",  offset=16, size=8, description="Lanes that differed from pattern since stat_rst."),
        ])
        self._sample        = CSRStatus(64, description="Last bytes of the lanes (training, with a constant pattern).")
        self._bitslip_count = CSRStatus(32, description="Bitslip count (with rollover).")

        # # #

        # Clocking.
        # ---------
        self.cd_adc       = ClockDomain() # ADC Bitclock.
        self.cd_adc_frame = ClockDomain() # ADC Frameclock (freq: ADC Bitclock/4).
        adc_clk = Signal()
        self.specials += Instance("IBUFDS",
            i_I  = pads.lclk_p,
            i_IB = pads.lclk_n,
            o_O  = adc_clk
        )
        self.specials += Instance("BUFIO",
            i_I = adc_clk,
            o_O = ClockSignal("adc")
        )
        self.specials += Instance("BUFR",
            p_BUFR_DIVIDE = "4",
            i_I = adc_clk,
            o_O = ClockSignal("adc_frame")
        )
        self.specials += AsyncResetSynchronizer(self.cd_adc_frame, self._control.fields.frame_rst)

        # LVDS Reception & Deserialization.
        # ---------------------------------
        self.bitslip = bitslip = Signal()
        self.fclk    = fclk    = Signal(8)

        # Data lanes bitslip: from the software (the frame clock is not a reliable word reference:
        # its deserializer is not guaranteed to start in phase with the ones of the data).
        self.bitslip_ps = bitslip_ps = PulseSynchronizer("sys", "adc_frame")
        self.comb += bitslip_ps.i.eq(self._control.fields.bitslip)
        lanes_bitslip = Signal(nlanes)
        self.sync.adc_frame += [lanes_bitslip[i].eq(bitslip_ps.o & self._delay_mask.storage[i]) for i in range(nlanes)]

        def lane(i, p, n, o, bitslip):
            no_delay = Signal()
            delayed  = Signal()
            self.specials += [
                Instance("IBUFDS",
                    i_I  = p,
                    i_IB = n,
                    o_O  = no_delay
                ),
                Instance("IDELAYE2",
                    p_DELAY_SRC             = "IDATAIN",
                    p_SIGNAL_PATTERN        = "DATA",
                    p_CINVCTRL_SEL          = "FALSE",
                    p_HIGH_PERFORMANCE_MODE = "TRUE",
                    p_REFCLK_FREQUENCY      = 200.0,
                    p_PIPE_SEL              = "FALSE",
                    p_IDELAY_TYPE           = "VARIABLE",
                    p_IDELAY_VALUE          = 0,

                    i_C        = ClockSignal("sys"),
                    i_LD       = self._control.fields.delay_rst & self._delay_mask.storage[i],
                    i_CE       = self._control.fields.delay_inc & self._delay_mask.storage[i],
                    i_LDPIPEEN = 0,
                    i_INC      = 1,

                    i_IDATAIN  = no_delay,
                    o_DATAOUT  = delayed
                ),
                Instance("ISERDESE2",
                    p_DATA_WIDTH     = 8,
                    p_DATA_RATE      = "DDR",
                    p_SERDES_MODE    = "MASTER",
                    p_INTERFACE_TYPE = "NETWORKING",
                    p_NUM_CE         = 1,
                    p_IOBDELAY       = "IFD",
                    i_DDLY    = delayed,
                    i_CE1     = 1,
                    i_RST     =  ResetSignal("adc_frame"),
                    i_CLK     =  ClockSignal("adc"),
                    i_CLKB    = ~ClockSignal("adc"),
                    i_CLKDIV  =  ClockSignal("adc_frame"),
                    i_BITSLIP = bitslip,
                     **{f"o_Q{n+1}": o[8-1-n] for n in range(8)},
                )
            ]

        # Frame clock (used as a delimiter for the data).
        lane(nlanes, pads.fclk_p, pads.fclk_n, fclk, bitslip)

        # Check Frame clock synchronization and increment bitslip every 1 ms when not synchronized.
        fclk_ok    = Signal()
        fclk_timer = WaitTimer(int(1e-3*sys_clk_freq))
        fclk_timer = ClockDomainsRenamer("adc_frame")(fclk_timer)
        self.submodules += fclk_timer
        self.comb += fclk_ok.eq((fclk == 0xf) | (fclk == 0x33) | (fclk == 0x55))
        self.sync.adc_frame += [
            bitslip.eq(0),
            fclk_timer.wait.eq(~fclk_timer.done),
            If(fclk_timer.done,
                If(~fclk_ok,
                    bitslip.eq(1)
                )
            )
        ]

        # Data lanes.
        for i in range(nlanes):
            d = Signal(8)
            lane(i, pads.d_p[i], pads.d_n[i], d, lanes_bitslip[i])
            self.sync.adc_frame += self.data[8*i:8*(i+1)].eq(d if lanes_polarity[i] == 0 else (d ^ 0xff))

        # Training/Statistics.
        # --------------------
        self.stat_rst_ps = stat_rst_ps = PulseSynchronizer("sys", "adc_frame")
        self.comb += stat_rst_ps.i.eq(self._control.fields.stat_rst)
        errors = Signal(nlanes)
        for i in range(nlanes):
            self.sync.adc_frame += [
                If(self.data[8*i:8*(i+1)] != self._pattern.storage,
                    errors[i].eq(1),
                ),
                If(stat_rst_ps.o,
                    errors[i].eq(0),
                ),
            ]
        bitslip_count = Signal(32)
        self.sync.adc_frame += bitslip_count.eq(bitslip_count + bitslip)
        self.specials += [
            MultiReg(fclk,          self._status.fields.fclk,    "sys"),
            MultiReg(fclk_ok,       self._status.fields.aligned, "sys"),
            MultiReg(errors,        self._status.fields.errors,  "sys"),
            MultiReg(self.data,     self._sample.status,         "sys"),
            MultiReg(bitslip_count, self._bitslip_count.status,  "sys"),
        ]
