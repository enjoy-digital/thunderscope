#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2022-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

from migen import *

from litex.gen import *

from litex.soc.interconnect.csr import *
from litex.soc.cores.spi import SPIMaster
from litex.soc.interconnect import stream

from gateware.adc_phy import HAD1511PHY
from gateware.capture import CaptureCore

# ADC ----------------------------------------------------------------------------------------------

class ADC(LiteXModule):
    def __init__(self, control_pads, status_pads, spi_pads, data_pads, sys_clk_freq,
        spi_clk_freq   = 1e6,
        lanes_polarity = [0]*8,
        capture_depth  = 8192,
    ):

        # Control/Status.
        self._control = CSRStorage(fields=[
            CSRField("ldo_en", offset=0, size=1, description="ADC LDO-Enable.", values=[
                ("``0b0``", "LDO disabled."),
                ("``0b1``", "LDO enabled."),
            ]),
            CSRField("pll_en", offset=1, size=1, description="ADC-PLL Output-Enable.", values=[
                ("``0b0``", "PLL output disabled."),
                ("``0b1``", "PLL output enabled."),
            ]),
            CSRField("rst", offset=2, size=1, description="ADC Reset.", values=[
                ("``0b0``", "ADC in operational mode."),
                ("``0b1``", "ADC in reset mode."),
            ]),
            CSRField("pwr_down", offset=3, size=1, description="ADC Power-Down.", values=[
                ("``0b0``", "ADC in operational mode."),
                ("``0b1``", "ADC in power-down mode."),
            ]),
        ])
        self._status = CSRStatus(fields=[
            CSRField("ldo_pwr_good", offset=0, size=1, description="ADC LDO-Power-Good Feedback.", values=[
                ("``0b0``", "LDO not powered."),
                ("``0b1``", "LDO power good."),
            ]),
        ])

        # Data Source.
        self.source = stream.Endpoint([("data", 128)])

        # # #

        # Control-Path -----------------------------------------------------------------

        # Control.
        self.comb += [
            control_pads.ldo_en.eq(self._control.fields.ldo_en),
            control_pads.pll_en.eq(self._control.fields.pll_en),
        ]
        if hasattr(control_pads, "rst_n"):
            self.comb += control_pads.rst_n.eq(~self._control.fields.rst)
        if hasattr(control_pads, "pd"):
            self.comb += control_pads.pd.eq(self._control.fields.pwr_down)

        # Status.
        self.comb += [
            self._status.fields.ldo_pwr_good.eq(status_pads.ldo_pg if status_pads is not None else 1)
        ]

        # SPI.
        spi_pads.miso = Signal()
        self.spi = SPIMaster(
            pads         = spi_pads,
            data_width   = 24,
            sys_clk_freq = sys_clk_freq,
            spi_clk_freq = spi_clk_freq
        )

        # Data-Path --------------------------------------------------------------------

        # PHY (LVDS reception, in the adc_frame clock domain).
        self.phy = HAD1511PHY(data_pads, sys_clk_freq, lanes_polarity=lanes_polarity)

        # Capture (Datapath/Trigger/Decimation in adc_frame, Capture FIFO in sys).
        self.capture = CaptureCore(adc_domain="adc_frame", depth=capture_depth)
        self.comb += [
            self.capture.raw.eq(self.phy.data),
            self.capture.source.connect(self.source),
        ]
