#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

# Capture core (datapath + capture controller + CSRs), in a single clock domain.

import random
import pytest

from migen import *

from litex.soc.interconnect.csr import *

from gateware.capture    import *
from gateware.datapath   import *
from gateware.decimation import *
from gateware.trigger    import *

from common import *

class Host:
    """Runs a capture on the CaptureCore through its CSRs, as the software does."""
    def __init__(self, depth=64, raw_words=[0, 0]):
        self.dut   = CaptureCore(adc_domain="sys", depth=depth, flush_cycles=16)
        # ADC model: raw words played from the cycle the datapath gets enabled.
        mem   = Memory(64, len(raw_words), init=raw_words)
        port  = mem.get_port(async_read=True)
        index = Signal(max=max(2, len(raw_words)))
        self.dut.specials += mem, port
        self.dut.comb += [port.adr.eq(index), self.dut.raw.eq(port.dat_r)]
        self.dut.sync += If(self.dut.datapath.enable,
            If(index != (len(raw_words) - 1), index.eq(index + 1))
        ).Else(
            index.eq(0)
        )
        self.words = []
        # CSRs are normally finalized by the SoC CSR bank: do it here to get the fields driven.
        for csr in self.dut.get_csrs():
            if isinstance(csr, CSRStorage):
                csr.finalize(32, "big")
                self.dut.submodules += csr

    def configure(self, source=SOURCE_ADC, sh=0, mode=0, n=1, hires_shift=0, trigger_enable=0,
        trig_type=TRIGGER_RISING, channel=0, lo=-10, hi=10, pretrigger=0, limit=0):
        dut = self.dut
        yield dut._config.storage.eq(source | (sh << 2) | (mode << 4) | (trigger_enable << 8) | (hires_shift << 16))
        yield dut._decimation.storage.eq(n)
        yield dut._trigger.storage.eq(trig_type | (channel << 4) | ((lo & 0xff) << 8) | ((hi & 0xff) << 16))
        yield dut._pretrigger.storage.eq(pretrigger)
        yield dut._limit.storage.eq(limit)
        yield

    def pulse(self, name):
        control = self.dut._control
        field   = [f for f in control.fields.fields if f.name == name][0]
        yield control.storage.eq(1 << field.offset)
        yield control.wr_stb.eq(1)
        yield
        yield control.storage.eq(0)
        yield control.wr_stb.eq(0)
        yield

    def status(self):
        dut = self.dut
        return {
            "state"          : (yield dut.capture.state),
            "triggered"      : (yield dut.capture.triggered),
            "forced"         : (yield dut.capture.forced),
            "overflow"       : (yield dut.capture.overflow),
            "trigger_offset" : (yield dut.capture.trigger_offset),
            "trigger_phase"  : (yield dut.capture.trigger_phase),
            "pre_words"      : (yield dut.capture.pre_words),
            "delivered"      : (yield dut.capture.delivered),
        }

    @passive
    def dma(self, ready=lambda cycle: True):
        dut   = self.dut
        cycle = 0
        while True:
            r = int(ready(cycle))
            yield dut.source.ready.eq(r)
            yield
            if r and (yield dut.source.valid):
                self.words.append((yield dut.source.data))
            cycle += 1

    @property
    def data(self):
        data = []
        for w in self.words:
            data += list(w.to_bytes(16, "little"))
        return data

def wait_state(host, state, timeout=20000):
    for i in range(timeout):
        if (yield host.dut.capture.state) == state:
            return
        yield
    raise TimeoutError

def test_continuous_ramp():
    host = Host()
    def gen():
        yield from host.configure(source=SOURCE_RAMP)
        yield from host.pulse("start")
        for i in range(600):
            yield
        assert (yield host.dut.capture.state) == CAPTURE_RUN
        yield from host.pulse("stop")
        for i in range(8):
            yield
        assert (yield host.dut.capture.state) == CAPTURE_IDLE
    run_simulation(host.dut, [gen(), host.dma(lambda c: c % 5 != 0)])
    data = host.data
    assert len(data) > 2000
    assert data == [i & 0xff for i in range(len(data))]

@pytest.mark.parametrize("limit", [1, 7, 100])
def test_limit_restart(limit):
    host = Host()
    runs = []
    def gen():
        yield from host.configure(source=SOURCE_COUNTER, limit=limit)
        for run in range(3):
            yield from host.pulse("start")
            yield from wait_state(host, CAPTURE_DONE)
            for i in range(20):
                yield
            status = yield from host.status()
            assert status["delivered"] == limit
            assert status["overflow"]  == 0
            runs.append(list(host.words))
            host.words.clear()
    run_simulation(host.dut, [gen(), host.dma()])
    for words in runs:
        # Each capture restarts from 0 (nothing left from the previous one).
        assert words == [(2*i) | ((2*i + 1) << 64) for i in range(limit)]

def test_overflow():
    host = Host(depth=32)
    def gen():
        yield from host.configure(source=SOURCE_RAMP)
        yield from host.pulse("start")
        yield from wait_state(host, CAPTURE_DONE)
        status = yield from host.status()
        assert status["overflow"] == 1
    run_simulation(host.dut, [gen(), host.dma(lambda c: c < 100 or c % 8 == 0)]) # Too slow.
    data = host.data
    assert len(data) > 64
    assert data == [i & 0xff for i in range(len(data))] # Contiguous up to the overflow.

@pytest.mark.parametrize("sh,n,mode", [(0, 1, 0), (0, 3, 0), (1, 1, 0), (2, 5, 0), (0, 24, 0), (0, 16, 1), (1, 8, 2), (2, 4, 1)])
@pytest.mark.parametrize("pretrigger", [0, 5, 20])
def test_triggered(sh, n, mode, pretrigger):
    nch    = 1 << sh
    fbytes = nch if mode == 0 else 2*nch # Bytes per output frame.
    limit  = pretrigger + 12
    prng   = random.Random(sh + 10*n + 100*pretrigger)
    # Quiet (negative) signal with a single step: one trigger, far enough for the pre-trigger.
    step   = (8 >> sh)*(n*(16*(pretrigger + 3))//fbytes//(8 >> sh) + 10) + prng.randrange(n*8)
    total  = step + n*16*(limit + 4)//fbytes
    total += -total % (8 >> sh)
    frames = [[prng.randrange(-100, -40) if i < step else prng.randrange(40, 100) for c in range(nch)]
        for i in range(total)]
    host   = Host(raw_words=frames_to_raw(frames, sh))
    result = {}
    def gen():
        yield from host.configure(sh=sh, mode=mode, n=n, hires_shift=log2_int(n) if mode == 2 else 0,
            trigger_enable=1, trig_type=TRIGGER_RISING, channel=nch - 1, lo=-10, hi=10,
            pretrigger=pretrigger, limit=limit)
        yield from host.pulse("start")
        yield from wait_state(host, CAPTURE_DONE)
        result.update((yield from host.status()))
    run_simulation(host.dut, [gen(), host.dma(lambda c: c % 3 != 0)])
    assert result["triggered"] == 1
    assert result["forced"]    == 0
    assert result["overflow"]  == 0
    assert result["pre_words"] == pretrigger
    assert result["delivered"] == limit
    data = host.data
    assert len(data) == 16*limit
    # Stream = contiguous part of the reference stream...
    ref   = decimate(frames, sh, n, mode, log2_int(n) if mode == 2 else 0)
    trig  = 16*pretrigger + result["trigger_offset"] # Byte of the trigger frame in the stream.
    assert trig % fbytes == 0
    # ...positioned by the trigger: the marked frame is the first one starting at/after the step.
    frame = -(-step//n) if mode == 0 else step//n + 1
    assert frame*n - result["trigger_phase"] == step
    start = frame*fbytes - trig
    assert start >= 0
    assert data == ref[start:start + len(data)]

def test_force():
    host   = Host()
    result = {}
    def gen():
        yield from host.configure(source=SOURCE_RAMP, trigger_enable=1, trig_type=TRIGGER_ENTER, lo=0, hi=0,
            pretrigger=8, limit=40)
        yield from host.pulse("start")
        for i in range(300):
            yield
        assert (yield host.dut.capture.state) == CAPTURE_ARMED # Empty window: never triggers.
        assert len(host.words) == 0
        yield from host.pulse("force")
        yield from wait_state(host, CAPTURE_DONE)
        result.update((yield from host.status()))
    run_simulation(host.dut, [gen(), host.dma()])
    assert result["forced"]    == 1
    assert result["pre_words"] == 8
    data = host.data
    assert len(data) == 16*40
    assert data == [(data[0] + i) & 0xff for i in range(len(data))]

def test_statistics():
    frames = gen_frames("sine", 2*800, 2)
    host   = Host(raw_words=frames_to_raw(frames, 2))
    def gen():
        dut = host.dut
        yield from host.configure(sh=2)
        yield from host.pulse("stat_rst")
        yield from host.pulse("start")
        for i in range(500):
            yield
        yield from host.pulse("latch")
        for i in range(8):
            yield
        mins  = (yield dut._range_min.status).to_bytes(4, "little")
        maxs  = (yield dut._range_max.status).to_bytes(4, "little")
        words = (yield dut._adc_words.status)
        assert 500 < words < 600
        for c in range(4):
            assert s8(mins[c]) == min(f[c] for f in frames)
            assert s8(maxs[c]) == max(f[c] for f in frames)
    run_simulation(host.dut, [gen(), host.dma()])
