#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

from migen import *

from litex.gen import *

# Description --------------------------------------------------------------------------------------
#
# Sample-exact trigger detector, on the full-rate samples of one channel (before decimation).
#
# Each cycle carries up to 8 samples (8 in 1-channel mode, 4 in 2-channel mode, 2 in 4-channel mode);
# the detector is a small state machine evaluated on each sample of the word in order (combinatorial
# chain on 3 state bits), so that a trigger is located to the sample.
#
# Two thresholds lo <= hi (signed 8-bit) define three zones: below (s < lo), above (s >= hi), inside.
#
# - RISING : armed when below, fires on the first sample above  (hysteresis = hi - lo).
# - FALLING: armed when above, fires on the first sample below.
# - BOTH   : RISING or FALLING.
# - ENTER  : fires when the signal enters the [lo, hi[ window.
# - EXIT   : fires when the signal leaves the [lo, hi[ window.

TRIGGER_RISING  = 0
TRIGGER_FALLING = 1
TRIGGER_BOTH    = 2
TRIGGER_ENTER   = 3
TRIGGER_EXIT    = 4

# Trigger Detector ---------------------------------------------------------------------------------

class TriggerDetector(LiteXModule):
    """Inputs: `samples` (8 x signed 8-bit), `nsamples` valid samples (first ones), `valid`.
    Outputs (2 cycles later): `hit`, `slot` (index of the first firing sample of the word)."""
    def __init__(self):
        self.valid    = Signal()
        self.samples  = [Signal((8, True), name=f"sample{i}") for i in range(8)]
        self.nsamples = Signal(4)
        self.type     = Signal(3)
        self.lo       = Signal((8, True))
        self.hi       = Signal((8, True))

        self.hit      = Signal()
        self.slot     = Signal(3)

        # # #

        # Stage 1: Compare.
        valid1 = Signal()
        below  = Signal(8)
        above  = Signal(8)
        en     = Signal(8)
        self.sync += valid1.eq(self.valid)
        for i in range(8):
            self.sync += [
                below[i].eq(self.samples[i] <  self.lo),
                above[i].eq(self.samples[i] >= self.hi),
                en[i].eq(i < self.nsamples),
            ]

        # Stage 2: State chain.
        armed_r = Signal()
        armed_f = Signal()
        seen    = Signal()
        prev_in = Signal()
        hits    = Signal(8)
        st      = (armed_r, armed_f, seen, prev_in)
        for i in range(8):
            _armed_r, _armed_f, _seen, _prev_in = st
            inside   = ~below[i] & ~above[i]
            rise     = _armed_r & above[i]
            fall     = _armed_f & below[i]
            enter    = _seen &  inside & ~_prev_in
            exit     = _seen & ~inside &  _prev_in
            hit      = Signal(name=f"hit{i}")
            n_armed_r, n_armed_f, n_seen, n_prev_in = (Signal(name=f"st{i}_{n}") for n in range(4))
            self.comb += [
                Case(self.type, {
                    TRIGGER_RISING  : hit.eq(rise),
                    TRIGGER_FALLING : hit.eq(fall),
                    TRIGGER_BOTH    : hit.eq(rise | fall),
                    TRIGGER_ENTER   : hit.eq(enter),
                    TRIGGER_EXIT    : hit.eq(exit),
                    "default"       : hit.eq(0),
                }),
                hits[i].eq(hit & en[i]),
                n_armed_r.eq(_armed_r),
                n_armed_f.eq(_armed_f),
                n_seen.eq(_seen),
                n_prev_in.eq(_prev_in),
                If(en[i],
                    If(below[i],
                        n_armed_r.eq(1),
                        n_armed_f.eq(0),
                    ).Elif(above[i],
                        n_armed_r.eq(0),
                        n_armed_f.eq(1),
                    ),
                    n_seen.eq(1),
                    n_prev_in.eq(inside),
                ),
            ]
            st = (n_armed_r, n_armed_f, n_seen, n_prev_in)
        slot = Signal(3)
        for i in reversed(range(8)):
            self.comb += If(hits[i], slot.eq(i))
        self.sync += [
            self.hit.eq(0),
            If(valid1,
                armed_r.eq(st[0]),
                armed_f.eq(st[1]),
                seen.eq(st[2]),
                prev_in.eq(st[3]),
                self.hit.eq(hits != 0),
                self.slot.eq(slot),
            ).Else(
                armed_r.eq(0),
                armed_f.eq(0),
                seen.eq(0),
                prev_in.eq(0),
            ),
        ]
