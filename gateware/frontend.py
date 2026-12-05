#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2022-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

from migen import *

from litex.gen import *

from litex.soc.interconnect.csr import *
from litex.soc.cores.spi import SPIMaster

# Frontend -----------------------------------------------------------------------------------------

class Frontend(LiteXModule):
    def __init__(self, control_pads, status_pads, pga_spi_pads, sys_clk_freq, pga_spi_clk_freq=1e6):
        # Control/Status.
        self._control = CSRStorage(fields=[
            CSRField("ldo_en", offset=0, size=1, description="Frontend LDO-Enable.", values=[
                ("``0b0``", "LDO disabled."),
                ("``0b1``", "LDO enabled."),
            ]),
            CSRField("coupling",  offset=8, size=4, description="Frontend AC/DC Coupling.", values=[
                ("``0b0``", "AC-Coupling (one bit per channel)."),
                ("``0b1``", "DC-Coupling (one bit per channel)."),
            ]),
            CSRField("attenuation",  offset=16, size=4, description="Frontend Attenuation.", values=[
                ("``0b0``", "Attenuation relay off (one bit per channel, meaning: see the board)."),
                ("``0b1``", "Attenuation relay on."),
            ]),
            CSRField("termination",  offset=24, size=4, description="Frontend Termination (when available).", values=[
                ("``0b0``", "1MOhm (one bit per channel)."),
                ("``0b1``", "50Ohm."),
            ]),
        ])
        self._status = CSRStatus(fields=[
            CSRField("ldo_pwr_good", offset=0, size=1, description="Frontend LDO-Power-Good Feedback.", values=[
                ("``0b0``", "LDO not powered."),
                ("``0b1``", "LDO power good."),
            ]),
        ])

        # # #

        # Power.
        self.comb += control_pads.ldo_en.eq(self._control.fields.ldo_en)
        self.comb += self._status.fields.ldo_pwr_good.eq(status_pads.ldo_pg if status_pads is not None else 1)

        # Coupling.
        self.comb += control_pads.coupling.eq(self._control.fields.coupling)

        # Attenuation.
        self.comb += control_pads.attenuation.eq(self._control.fields.attenuation)

        # Termination.
        if hasattr(control_pads, "termination"):
            self.comb += control_pads.termination.eq(self._control.fields.termination)

        # Programmable Gain Amplifier (LMH6518/SPI).
        pga_spi_pads.miso = Signal()
        self.spi = SPIMaster(
            pads         = pga_spi_pads,
            data_width   = 24,
            sys_clk_freq = sys_clk_freq,
            spi_clk_freq = pga_spi_clk_freq
        )
