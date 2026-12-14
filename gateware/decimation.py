#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

from migen import *

from litex.gen import *

# Description --------------------------------------------------------------------------------------
#
# Decimation of the full-rate stream. A word carries F = 8/nch frames of nch bytes (frame-major,
# channel-interleaved); `sh` = log2(nch).
#
# - SAMPLE: keeps 1 frame out of N (any N >= 1): frames 0, N, 2N... since the start of the capture.
#           Output: 0 to 8 bytes per cycle.
# - PEAK  : min/max of each channel over N frames. N has to be a multiple of F (word aligned groups).
#           Output: per group, nch x (min, max) bytes.
# - HIRES : average of each channel over N = 2^k frames (multiple of F), as signed 16-bit (LSB first),
#           value = (sum << 8) >> k (8 fractional bits). Output: per group, nch x 2 bytes.
#
# Trigger marks: a hit (from the trigger detector, on a full-rate frame) marks the first output frame
# that starts at or after it and reports `phase`, the number of full-rate frames between the hit and
# the start of the marked frame (0 <= phase < N in SAMPLE mode, 0 < phase <= N in PEAK/HIRES modes).

DECIMATION_SAMPLE = 0
DECIMATION_PEAK   = 1
DECIMATION_HIRES  = 2

def small_decimation_table():
    """(sh, N, next) -> (count of kept frames in the word, next for the following word), for N < 8."""
    table = {}
    for sh in range(3):
        F = 8 >> sh
        for n in range(1, 8):
            for nxt in range(n):
                cnt = len(range(nxt, F, n))
                table[(sh, n, nxt)] = (cnt, nxt + cnt*n - F)
    return table

# Decimator ----------------------------------------------------------------------------------------

class Decimator(LiteXModule):
    def __init__(self):
        # Configuration (quasi-static).
        self.sh          = Signal(2)
        self.decimation  = Signal(24)
        self.mode        = Signal(2)
        self.hires_shift = Signal(5)

        # Input (one word per cycle when valid; all aligned).
        self.valid = Signal()
        self.wire  = [Signal(8,           name=f"wire{i}") for i in range(8)] # Frame-major bytes.
        self.wmin  = [Signal((8,  True),  name=f"wmin{i}") for i in range(4)] # Per channel min of the word.
        self.wmax  = [Signal((8,  True),  name=f"wmax{i}") for i in range(4)] # Per channel max of the word.
        self.wsum  = [Signal((11, True),  name=f"wsum{i}") for i in range(4)] # Per channel sum of the word.
        self.hit   = Signal()
        self.slot  = Signal(3)

        # Output.
        self.out_valid    = Signal()
        self.out_data     = Signal(64)
        self.out_nbytes   = Signal(4)
        self.out_mark     = Signal()
        self.out_mark_off = Signal(3)
        self.out_phase    = Signal(24)

        # # #

        sh    = self.sh
        decim = self.decimation
        F     = Signal(4)
        self.comb += F.eq(8 >> sh)

        # SAMPLE Path ------------------------------------------------------------------------------

        # Stage A: Kept frames of the word / next update.
        small  = Signal()
        nxt    = Signal(24)   # Frames from the start of the word to the next kept frame.
        cnt_s  = Signal(4)
        nxt_s  = Signal(3)
        has    = Signal()
        self.sync += small.eq(decim < 8)
        cases = {}
        for (_sh, _n, _nxt), (_cnt, _new) in small_decimation_table().items():
            cases[_nxt | (_n << 3) | (_sh << 6)] = [cnt_s.eq(_cnt), nxt_s.eq(_new)]
        self.comb += Case(Cat(nxt[:3], decim[:3], sh), cases)
        # N >= 8: nxt - F and nxt + N - F are computed in parallel (N - F registered), the borrow of
        # the first one (nxt < F) selects the next value: one carry chain and a mux.
        nxt_sub = Signal((25, True))
        dmf     = Signal(24)
        self.sync += dmf.eq(decim - F)
        self.comb += nxt_sub.eq(nxt - F)
        self.comb += has.eq(nxt_sub[24])

        a_valid  = Signal()
        a_wire   = Array([Signal(8, name=f"a_wire{i}") for i in range(8)])
        a_base   = Signal(3)
        a_stride = Signal(3)
        a_cnt    = Signal(4)
        a_hit    = Signal()
        a_slot   = Signal(3)
        self.sync += [
            a_valid.eq(self.valid & (self.mode == DECIMATION_SAMPLE)),
            a_hit.eq(self.hit),
            a_slot.eq(self.slot),
            a_base.eq(nxt[:3]),
            If(~self.valid,
                nxt.eq(0),
            ).Elif(small,
                a_stride.eq(decim[:3]),
                a_cnt.eq(cnt_s),
                nxt.eq(nxt_s),
            ).Else(
                a_stride.eq(0),
                a_cnt.eq(has),
                If(has,
                    nxt.eq(nxt + dmf),
                ).Else(
                    nxt.eq(nxt_sub[:24]),
                ),
            ),
        ]
        self.sync += [a_wire[i].eq(self.wire[i]) for i in range(8)]

        # Stage B: Compaction / Mark.
        idx     = [Signal(6, name=f"idx{k}") for k in range(8)]
        idx_ok  = Signal(8)
        idx_ge  = Signal(8)
        self.comb += [idx[k].eq(a_base + k*a_stride) for k in range(8)]
        self.comb += [idx_ok[k].eq(k < a_cnt)        for k in range(8)]
        self.comb += [idx_ge[k].eq(idx_ok[k] & (idx[k] >= a_slot)) for k in range(8)]

        s_data = Signal(64)
        for b in range(8):
            cases = {}
            for _sh in range(3):
                k = b >> _sh
                c = b & ((1 << _sh) - 1)
                src = Signal(3)
                if _sh == 0:
                    self.comb += src.eq(idx[k][:3])
                else:
                    self.comb += src.eq(Cat(Constant(c, _sh), idx[k][:3 - _sh]))
                cases[_sh] = s_data[8*b:8*(b+1)].eq(a_wire[src])
            cases["default"] = cases[0]
            self.comb += Case(sh, cases)

        first_ge       = Signal(3)
        first_ge_phase = Signal(6)
        for k in reversed(range(8)):
            self.comb += If(idx_ge[k],
                first_ge.eq(k),
                first_ge_phase.eq(idx[k] - a_slot),
            )
        pending    = Signal()
        pend_phase = Signal(24)
        s_mark     = Signal()
        s_mark_k   = Signal(3)
        s_phase    = Signal(24)
        self.comb += [
            If(pending,
                s_mark.eq(a_cnt != 0),
                s_mark_k.eq(0),
                s_phase.eq(pend_phase),
            ).Elif(a_hit,
                s_mark.eq(idx_ge != 0),
                s_mark_k.eq(first_ge),
                s_phase.eq(first_ge_phase),
            )
        ]
        self.sync += [
            If(~a_valid,
                pending.eq(0),
            ).Elif(pending,
                If(a_cnt != 0, pending.eq(0)),
            ).Elif(a_hit & (idx_ge == 0),
                pending.eq(1),
                pend_phase.eq(F - a_slot + nxt), # nxt: already updated for the following word.
            )
        ]

        # PEAK/HIRES Path --------------------------------------------------------------------------

        # Stage A: Accumulation over the W = N/F words of a group.
        W          = Signal(24)
        wcnt       = Signal(24)
        last       = Signal()
        W_m1       = Signal((25, True)) # W - 1, registered: keeps the subtraction out of the compare.
        self.sync += W.eq(decim >> (3 - sh))
        self.sync += W_m1.eq((decim >> (3 - sh)) - 1)
        self.comb += last.eq(wcnt == W_m1)

        g_valid    = Signal()
        g_min      = [Signal((8,  True), name=f"g_min{c}") for c in range(4)]
        g_max      = [Signal((8,  True), name=f"g_max{c}") for c in range(4)]
        g_sum      = [Signal((32, True), name=f"g_sum{c}") for c in range(4)]
        g_mark     = Signal()
        g_phase    = Signal(24)

        pend_cur   = Signal()
        pend_prev  = Signal()
        phase_cur  = Signal(24)
        phase_prev = Signal(24)
        phase_now  = Signal(24)
        self.comb += phase_now.eq(((W - wcnt) << (3 - sh)) - self.slot)

        g_run = Signal()
        self.comb += g_run.eq(self.valid & (self.mode != DECIMATION_SAMPLE))
        for c in range(4):
            acc_min = Signal((8,  True), name=f"acc_min{c}")
            acc_max = Signal((8,  True), name=f"acc_max{c}")
            acc_sum = Signal((32, True), name=f"acc_sum{c}")
            new_min = Signal((8,  True), name=f"new_min{c}")
            new_max = Signal((8,  True), name=f"new_max{c}")
            new_sum = Signal((32, True), name=f"new_sum{c}")
            self.comb += [
                new_min.eq(Mux((wcnt != 0) & (acc_min < self.wmin[c]), acc_min, self.wmin[c])),
                new_max.eq(Mux((wcnt != 0) & (acc_max > self.wmax[c]), acc_max, self.wmax[c])),
                new_sum.eq(Mux(wcnt != 0, acc_sum, Constant(0, (32, True))) + self.wsum[c]),
            ]
            self.sync += If(g_run,
                acc_min.eq(new_min),
                acc_max.eq(new_max),
                acc_sum.eq(new_sum),
                If(last,
                    g_min[c].eq(new_min),
                    g_max[c].eq(new_max),
                    g_sum[c].eq(new_sum),
                )
            )
        self.sync += [
            g_valid.eq(0),
            If(~g_run,
                wcnt.eq(0),
                pend_cur.eq(0),
                pend_prev.eq(0),
            ).Elif(last,
                wcnt.eq(0),
                g_valid.eq(1),
                g_mark.eq(pend_prev),
                g_phase.eq(phase_prev),
                pend_cur.eq(0),
                pend_prev.eq(pend_cur | self.hit),
                phase_prev.eq(Mux(pend_cur, phase_cur, phase_now)),
            ).Else(
                wcnt.eq(wcnt + 1),
                If(self.hit & ~pend_cur,
                    pend_cur.eq(1),
                    phase_cur.eq(phase_now),
                )
            )
        ]

        # Stage B: Formatting.
        g_data = Signal(64)
        for c in range(4):
            hires = Signal((16, True), name=f"hires{c}")
            wide  = Signal((40, True), name=f"wide{c}") # Explicit width: no overflow of sum << 8 in Verilog.
            self.comb += wide.eq(Cat(Constant(0, 8), g_sum[c]))
            self.comb += hires.eq(wide >> self.hires_shift)
            self.comb += If(self.mode == DECIMATION_PEAK,
                g_data[16*c:16*c + 16].eq(Cat(g_min[c], g_max[c])),
            ).Else(
                g_data[16*c:16*c + 16].eq(hires),
            )

        # Output -----------------------------------------------------------------------------------

        self.sync += [
            If(self.mode == DECIMATION_SAMPLE,
                self.out_valid.eq(a_valid),
                self.out_data.eq(s_data),
                self.out_nbytes.eq(a_cnt << sh),
                self.out_mark.eq(s_mark),
                self.out_mark_off.eq(s_mark_k << sh),
                self.out_phase.eq(s_phase),
            ).Else(
                self.out_valid.eq(g_valid),
                self.out_data.eq(g_data),
                self.out_nbytes.eq(2 << sh),
                self.out_mark.eq(g_mark),
                self.out_mark_off.eq(0),
                self.out_phase.eq(g_phase),
            )
        ]
