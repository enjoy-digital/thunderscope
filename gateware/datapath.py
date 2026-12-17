#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

from migen import *

from litex.gen import *

from litex.soc.interconnect import stream

from gateware.trigger    import TriggerDetector
from gateware.decimation import Decimator

# Description --------------------------------------------------------------------------------------
#
# ADC datapath, in the ADC frame clock domain (one 64-bit word = 8 samples per cycle):
#
#   raw lanes -> Source mux (ADC/Ramp/Counter) -> Reorder (lanes -> frames) -> Decimator -> Packer
#                           |                      `-> Trigger detector -^        -> 128-bit words
#                           `-> per channel min/max/sum of the word (range statistics, PEAK/HIRES).
#
# Lane order (HMCAD1511): 1 channel : 8 consecutive samples.
#                         2 channels: lanes 0-3 = 4 samples of the first channel, lanes 4-7 = second.
#                         4 channels: lanes 2c, 2c+1 = 2 samples of channel c.
# Wire order (stream)   : frame-major, channel-interleaved: [f0c0, f0c1, .., f1c0, f1c1, ..].
# Samples are signed 8-bit (ADC offset binary ^ 0x80).
#
# Test sources replace the ADC data and are defined in wire order: Ramp: bytes 0, 1, 2...; Counter:
# 64-bit little-endian word counter. Both start at 0 with the capture.

SOURCE_ADC     = 0
SOURCE_RAMP    = 1
SOURCE_COUNTER = 2

def word_layout():
    return [("data", 128), ("trig", 1), ("trig_off", 4), ("trig_phase", 24)]

def lane_to_wire(lane, sh):
    """Position in the wire-ordered word of the byte received on `lane`."""
    nch, F = 1 << sh, 8 >> sh
    c, f = lane // F, lane % F
    return f*nch + c

def wire_to_lane(byte, sh):
    nch, F = 1 << sh, 8 >> sh
    f, c = byte // nch, byte % nch
    return c*F + f

# Packer -------------------------------------------------------------------------------------------

class Packer(LiteXModule):
    """Packs beats of 0 to 8 bytes to 128-bit words; the mark of a byte is reported with its word."""
    def __init__(self):
        self.valid    = Signal()
        self.data     = Signal(64)
        self.nbytes   = Signal(4)
        self.mark     = Signal()
        self.mark_off = Signal(3)
        self.phase    = Signal(24)

        self.source = source = stream.Endpoint(word_layout())

        # # #

        buf        = Signal(192)
        level      = Signal(5)
        trig       = Signal()
        trig_off   = Signal(4)
        trig_phase = Signal(24)

        masked     = Signal(64)
        new_buf    = Signal(192)
        new_level  = Signal(6)
        mark_pos   = Signal(5)
        mark_cur   = Signal()
        mark_next  = Signal()
        emit       = Signal()
        # Input stage: beat registered with its bytes masked (timings).
        i_valid    = Signal()
        i_nbytes   = Signal(4)
        i_mark     = Signal()
        i_mark_off = Signal(3)
        i_phase    = Signal(24)
        self.sync += [
            i_valid.eq(self.valid),
            i_nbytes.eq(self.nbytes),
            i_mark.eq(self.mark),
            i_mark_off.eq(self.mark_off),
            i_phase.eq(self.phase),
            [masked[8*b:8*(b+1)].eq(Mux(b < self.nbytes, self.data[8*b:8*(b+1)], 0)) for b in range(8)],
        ]
        self.comb += [
            # Shift amount as a concatenation: in Verilog, 8*level would be truncated to 4 bits.
            new_buf.eq(buf | (masked << Cat(Constant(0, 3), level[:4]))),
            new_level.eq(level + i_nbytes),
            emit.eq(new_level >= 16),
            mark_pos.eq(level + i_mark_off),
            mark_cur.eq(i_mark  & (mark_pos < 16)),
            mark_next.eq(i_mark & (mark_pos >= 16)),
        ]
        self.sync += [
            source.valid.eq(0),
            If(~i_valid,
                buf.eq(0),
                level.eq(0),
                trig.eq(0),
            ).Else(
                If(mark_cur & ~trig,
                    trig.eq(1),
                    trig_off.eq(mark_pos[:4]),
                    trig_phase.eq(i_phase),
                ),
                If(emit,
                    source.valid.eq(1),
                    source.data.eq(new_buf[:128]),
                    source.trig.eq(trig | mark_cur),
                    source.trig_off.eq(Mux(trig, trig_off, mark_pos[:4])),
                    source.trig_phase.eq(Mux(trig, trig_phase, i_phase)),
                    buf.eq(new_buf[128:]),
                    level.eq(new_level - 16),
                    trig.eq(mark_next),
                    trig_off.eq(mark_pos[:4]),
                    trig_phase.eq(i_phase),
                ).Else(
                    buf.eq(new_buf),
                    level.eq(new_level),
                )
            )
        ]

# Datapath -----------------------------------------------------------------------------------------

class Datapath(LiteXModule):
    def __init__(self):
        # Control/Configuration (configuration is quasi-static: only changed when disabled).
        self.enable       = Signal()
        self.source_sel   = Signal(2)
        self.sh           = Signal(2)  # log2(channels).
        self.decimation   = Signal(24)
        self.mode         = Signal(2)
        self.hires_shift  = Signal(5)
        self.trig_type    = Signal(3)
        self.trig_channel = Signal(2)
        self.trig_lo      = Signal((8, True))
        self.trig_hi      = Signal((8, True))
        self.stat_rst     = Signal()

        # ADC lanes.
        self.raw = Signal(64)

        # Words.
        self.source = stream.Endpoint(word_layout())

        # Statistics.
        self.range_min = [Signal((8, True), reset= 127, name=f"range_min{c}") for c in range(4)]
        self.range_max = [Signal((8, True), reset=-128, name=f"range_max{c}") for c in range(4)]
        self.words     = Signal(32) # ADC words (running also when disabled, for clock measurement).
        self.overflow  = Signal()   # Word lost (source not ready).

        # # #

        sh = self.sh
        self.sync += self.words.eq(self.words + 1)

        # T0: Sources ------------------------------------------------------------------------------
        v0       = Signal()
        ramp     = Signal(8)
        counter  = Signal(64)
        test     = Signal(64) # Wire order.
        lanes0   = Array([Signal((8, True), name=f"lanes0_{i}") for i in range(8)])
        self.comb += If(self.source_sel == SOURCE_COUNTER,
            test.eq(counter),
        ).Else(
            [test[8*i:8*(i+1)].eq(ramp + i) for i in range(8)],
        )
        self.sync += [
            v0.eq(self.enable),
            If(self.enable,
                ramp.eq(ramp + 8),
                counter.eq(counter + 1),
            ).Else(
                ramp.eq(0),
                counter.eq(0),
            )
        ]
        for i in range(8):
            test_lane = Signal(8)
            cases = {_sh: test_lane.eq(test[8*lane_to_wire(i, _sh):8*(lane_to_wire(i, _sh) + 1)]) for _sh in range(3)}
            cases["default"] = cases[0]
            self.comb += Case(sh, cases)
            self.sync += If(self.source_sel == SOURCE_ADC,
                lanes0[i].eq(self.raw[8*i:8*(i+1)] ^ 0x80),
            ).Else(
                lanes0[i].eq(test_lane),
            )

        # T1: Reorder / Trigger samples / Tree level 1 ---------------------------------------------
        v1    = Signal()
        wire1 = [Signal(8, name=f"wire1_{i}") for i in range(8)]
        self.sync += v1.eq(v0)
        for b in range(8):
            cases = {_sh: wire1[b].eq(lanes0[wire_to_lane(b, _sh)]) for _sh in range(3)}
            cases["default"] = cases[0]
            self.sync += Case(sh, cases)

        self.trigger = trigger = TriggerDetector()
        self.comb += [
            trigger.type.eq(self.trig_type),
            trigger.lo.eq(self.trig_lo),
            trigger.hi.eq(self.trig_hi),
        ]
        self.sync += [
            trigger.valid.eq(v0),
            trigger.nsamples.eq(8 >> sh),
        ]
        for j in range(8):
            idx = Signal(3)
            self.comb += Case(sh, {
                0         : idx.eq(j),
                1         : idx.eq(Cat(Constant(j & 0x3, 2), self.trig_channel[0])),
                "default" : idx.eq(Cat(Constant(j & 0x1, 1), self.trig_channel)),
            })
            self.sync += trigger.samples[j].eq(lanes0[idx])

        def tree(a, bits):
            """One level of the min/max/sum tree: a = [(min, max, sum), ...]"""
            r = []
            for i in range(len(a)//2):
                (min0, max0, sum0), (min1, max1, sum1) = a[2*i], a[2*i + 1]
                _min = Signal((8,    True))
                _max = Signal((8,    True))
                _sum = Signal((bits, True))
                self.sync += [
                    _min.eq(Mux(min0 < min1, min0, min1)),
                    _max.eq(Mux(max0 > max1, max0, max1)),
                    _sum.eq(sum0 + sum1),
                ]
                r.append((_min, _max, _sum))
            return r
        def delay(a, bits):
            r = []
            for (min0, max0, sum0) in a:
                _min = Signal((8,    True))
                _max = Signal((8,    True))
                _sum = Signal((bits, True))
                self.sync += [_min.eq(min0), _max.eq(max0), _sum.eq(sum0)]
                r.append((_min, _max, _sum))
            return r
        l1 = tree([(lanes0[i], lanes0[i], lanes0[i]) for i in range(8)], 9) # 4 x 2 samples.

        # T2: Tree level 2 -------------------------------------------------------------------------
        v2    = Signal()
        wire2 = [Signal(8, name=f"wire2_{i}") for i in range(8)]
        self.sync += v2.eq(v1)
        self.sync += [wire2[i].eq(wire1[i]) for i in range(8)]
        l2    = tree(l1, 10) # 2 x 4 samples.
        l1_d  = delay(l1, 9)

        # T3: Tree level 3 / Per channel selection -------------------------------------------------
        v3    = Signal()
        wire3 = [Signal(8, name=f"wire3_{i}") for i in range(8)]
        self.sync += v3.eq(v2)
        self.sync += [wire3[i].eq(wire2[i]) for i in range(8)]
        wmin  = [Signal((8,  True), name=f"wmin{c}") for c in range(4)]
        wmax  = [Signal((8,  True), name=f"wmax{c}") for c in range(4)]
        wsum  = [Signal((11, True), name=f"wsum{c}") for c in range(4)]
        (min0, max0, sum0), (min1, max1, sum1) = l2
        for c in range(4):
            cases = {"default" : [wmin[c].eq(l1_d[c][0]), wmax[c].eq(l1_d[c][1]), wsum[c].eq(l1_d[c][2])]}
            cases[1] = [wmin[c].eq(l2[c % 2][0]), wmax[c].eq(l2[c % 2][1]), wsum[c].eq(l2[c % 2][2])]
            cases[0] = [
                wmin[c].eq(Mux(min0 < min1, min0, min1)),
                wmax[c].eq(Mux(max0 > max1, max0, max1)),
                wsum[c].eq(sum0 + sum1),
            ]
            self.sync += Case(sh, cases)

        # Range statistics.
        for c in range(4):
            self.sync += [
                If(v3,
                    If(wmin[c] < self.range_min[c], self.range_min[c].eq(wmin[c])),
                    If(wmax[c] > self.range_max[c], self.range_max[c].eq(wmax[c])),
                ),
                If(self.stat_rst,
                    self.range_min[c].eq( 127),
                    self.range_max[c].eq(-128),
                )
            ]

        # T4-T6: Decimator -------------------------------------------------------------------------
        self.decimator = decimator = Decimator()
        self.comb += [
            decimator.sh.eq(sh),
            decimator.decimation.eq(self.decimation),
            decimator.mode.eq(self.mode),
            decimator.hires_shift.eq(self.hires_shift),
            decimator.valid.eq(v3),
            decimator.hit.eq(trigger.hit),
            decimator.slot.eq(trigger.slot),
        ]
        self.comb += [decimator.wire[i].eq(wire3[i]) for i in range(8)]
        self.comb += [decimator.wmin[c].eq(wmin[c])  for c in range(4)]
        self.comb += [decimator.wmax[c].eq(wmax[c])  for c in range(4)]
        self.comb += [decimator.wsum[c].eq(wsum[c])  for c in range(4)]

        # Packer -----------------------------------------------------------------------------------
        self.packer = packer = Packer()
        self.sync += [
            packer.valid.eq(self.enable), # Packer reset when disabled (pipeline is then empty).
            packer.data.eq(decimator.out_data),
            packer.nbytes.eq(Mux(decimator.out_valid, decimator.out_nbytes, 0)),
            packer.mark.eq(decimator.out_valid & decimator.out_mark),
            packer.mark_off.eq(decimator.out_mark_off),
            packer.phase.eq(decimator.out_phase),
        ]
        self.comb += packer.source.connect(self.source, omit={"ready"})
        self.sync += [
            If(self.source.valid & ~self.source.ready, self.overflow.eq(1)),
            If(~self.enable, self.overflow.eq(0)),
        ]
