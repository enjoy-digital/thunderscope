#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

# Datapath (sources, reorder, trigger detector, decimator, packer) against the reference models.

import math
import pytest

from migen import *

from gateware.datapath   import *
from gateware.decimation import *
from gateware.trigger    import *

from common import *

def run_datapath(raw_words, sh=0, n=1, mode=DECIMATION_SAMPLE, hires_shift=0, source=SOURCE_ADC,
    trig_type=TRIGGER_RISING, trig_channel=0, lo=-10, hi=10):
    dut   = Datapath()
    words = []
    def gen():
        yield dut.source.ready.eq(1)
        yield dut.source_sel.eq(source)
        yield dut.sh.eq(sh)
        yield dut.decimation.eq(n)
        yield dut.mode.eq(mode)
        yield dut.hires_shift.eq(hires_shift)
        yield dut.trig_type.eq(trig_type)
        yield dut.trig_channel.eq(trig_channel)
        yield dut.trig_lo.eq(lo)
        yield dut.trig_hi.eq(hi)
        for i in range(4):
            yield
        yield dut.enable.eq(1)
        for raw in raw_words:
            yield dut.raw.eq(raw)
            yield
        for i in range(16):
            yield
    @passive
    def mon():
        while True:
            if (yield dut.source.valid):
                words.append((
                    (yield dut.source.data),
                    (yield dut.source.trig),
                    (yield dut.source.trig_off),
                    (yield dut.source.trig_phase),
                ))
            yield
    run_simulation(dut, [gen(), mon()])
    data  = []
    marks = []
    for i, (d, trig, off, phase) in enumerate(words):
        data += list(d.to_bytes(16, "little"))
        if trig:
            marks.append((16*i + off, phase))
    return data, marks

def trim(data, marks, ref):
    # The simulation runs a few cycles after the last frame: only keep what the reference covers.
    size = min(len(data), len(ref)//16*16)
    return data[:size], [(pos, phase) for pos, phase in marks if pos < size]

SIGNALS = ["random", "sine", "noisy"]

@pytest.mark.parametrize("sh", [0, 1, 2])
@pytest.mark.parametrize("n",  [1, 2, 3, 5, 7, 8, 9, 16, 37, 100])
def test_sample(sh, n):
    nch    = 1 << sh
    frames = gen_frames(SIGNALS[n % 3], (8 >> sh)*max(300, 40*n), sh, seed=n)
    data, marks = run_datapath(frames_to_raw(frames, sh), sh=sh, n=n, trig_channel=nch - 1)
    ref = decimate(frames, sh, n, DECIMATION_SAMPLE)
    assert len(data) >= len(ref) - 16
    data, marks = trim(data, marks, ref)
    assert data == ref[:len(data)]
    # Marks: each one designates a real hit, at or before the marked frame.
    hits = trigger_hits([f[nch - 1] for f in frames], TRIGGER_RISING, -10, 10)
    assert len(hits) > 0
    assert len(marks) > 0
    for pos, phase in marks:
        assert pos % nch == 0
        assert 0 <= phase < n
        assert (pos//nch)*n - phase in hits
    # First hit is never missed.
    assert (marks[0][0]//nch)*n - marks[0][1] == hits[0]

@pytest.mark.parametrize("sh",        [0, 1, 2])
@pytest.mark.parametrize("trig_type", [TRIGGER_RISING, TRIGGER_FALLING, TRIGGER_BOTH, TRIGGER_ENTER, TRIGGER_EXIT])
def test_trigger_types(sh, trig_type):
    # Slow signal, N=1: all the hits have to be marked, at their exact position.
    nch    = 1 << sh
    frames = gen_frames("noisy", 3200, sh, seed=trig_type)
    lo, hi = -20, 30
    for channel in range(nch):
        data, marks = run_datapath(frames_to_raw(frames, sh), sh=sh, n=1,
            trig_type=trig_type, trig_channel=channel, lo=lo, hi=hi)
        data, marks = trim(data, marks, [0]*(len(frames)*nch))
        hits = trigger_hits([f[channel] for f in frames], trig_type, lo, hi)
        assert len(hits) >= 2
        got  = [pos//nch for pos, phase in marks]
        assert all(phase == 0 for pos, phase in marks)
        # Only the first hit of a 128-bit word is reported.
        exp = []
        for h in hits:
            if h*nch//16 not in [e*nch//16 for e in exp]:
                exp.append(h)
        exp = [h for h in exp if h*nch < len(data)]
        assert got == exp

@pytest.mark.parametrize("sh",   [0, 1, 2])
@pytest.mark.parametrize("mult", [1, 2, 3, 16, 50])
@pytest.mark.parametrize("mode", [DECIMATION_PEAK, DECIMATION_HIRES])
def test_groups(sh, mult, mode):
    nch = 1 << sh
    if mode == DECIMATION_HIRES:
        mult = 1 << (mult % 7)
    n      = (8 >> sh)*mult
    shift  = int(math.log2(n))
    frames = gen_frames(SIGNALS[mult % 3], n*max(40, 600//n), sh, seed=mult)
    data, marks = run_datapath(frames_to_raw(frames, sh), sh=sh, n=n, mode=mode, hires_shift=shift)
    ref = decimate(frames, sh, n, mode, shift)
    assert len(data) >= len(ref) - 16
    data, marks = trim(data, marks, ref)
    assert data == ref[:len(data)]
    hits = trigger_hits([f[0] for f in frames], TRIGGER_RISING, -10, 10)
    assert len(hits) > 0
    assert len(marks) > 0
    for pos, phase in marks:
        assert pos % (2*nch) == 0
        assert 0 < phase <= n
        assert (pos//(2*nch))*n - phase in hits
    assert (marks[0][0]//(2*nch))*n - marks[0][1] == hits[0]

@pytest.mark.parametrize("sh", [0, 1, 2])
@pytest.mark.parametrize("n",  [1, 3, 8, 20])
def test_ramp(sh, n):
    nch = 1 << sh
    data, marks = run_datapath([0]*400, sh=sh, n=n, source=SOURCE_RAMP)
    assert len(data) >= 64
    ref = []
    for k in range(len(data)//nch):
        ref += [(k*n*nch + c) & 0xff for c in range(nch)]
    assert data == ref

def test_counter():
    data, marks = run_datapath([0]*100, source=SOURCE_COUNTER)
    assert len(data) >= 64
    for i in range(len(data)//8):
        assert int.from_bytes(bytes(data[8*i:8*i + 8]), "little") == i
