#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

# Test of thunderscope_scopehal_bridge on the simulated device.
#
# The client below acts like the upstream scopehal ThunderScopeOscilloscope driver (twinlan transport):
# same SCPI command sequences, same parsing of the data socket (see README.md).
#
# ./test_bridge.py [-v] [--bridge path]

import os
import sys
import time
import math
import signal
import select
import socket
import struct
import argparse
import subprocess

import numpy as np

ROOT   = os.path.dirname(os.path.abspath(__file__))
BRIDGE = os.path.join(ROOT, "..", "user", "thunderscope_scopehal_bridge")

DATATYPE_I8  = 2
DATATYPE_I16 = 4

# Driver ---------------------------------------------------------------------------------------------

class Waveform:
    pass

class Driver:
    """Python transcription of ThunderScopeOscilloscope (+ RemoteBridgeOscilloscope/SCPITwinLanTransport)."""
    def __init__(self, host, port, data_port, verbose=False):
        self.verbose = verbose
        # SCPITwinLanTransport: SCPI socket, then data socket.
        self.scpi = socket.create_connection((host, port), timeout=5)
        self.scpi.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.data = socket.create_connection((host, data_port), timeout=5)
        self.data.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.queue           = []
        self.attenuation     = [1.0]*4
        self.last_seq        = 0
        self.drop_until_seq  = 0
        self.trigger_armed   = False
        self.trigger_oneshot = False
        self.trigger_offset  = 0
        self.trigger_level   = 0.0
        self.trigger_source  = 0
        self.trigger_dir     = "RISING"

        # SCPIDevice: identification.
        self._send("*IDN?")
        self.idn = self._read_reply()
        fields = self.idn.split(",")
        assert len(fields) == 4 and all(fields) and " " not in fields[3], f"bad *IDN? reply: {self.idn!r}"
        self.vendor, self.model, self.serial, self.version = fields

        # ThunderScopeOscilloscope(): initial configuration of the channels.
        for i in range(4):
            self.set_coupling(i, "DC", "1M")
            self.set_offset(i, 0)
            self.set_range(i, 5)
        # Credit-based flow control, with tags.
        self.data.sendall(b"T")
        self.bandwidth = [None]*4
        self.enabled   = [None]*4
        for i in range(4):
            reply = self.query(f":CHAN{i+1}:BAND?")
            if reply == "FULL":
                self.bandwidth[i] = 0
            else:
                assert reply.endswith("M"), f"bad BAND? reply: {reply!r}"
                self.bandwidth[i] = int(reply[:-1])
            reply = self.query(f":CHAN{i+1}:STATE?")
            assert reply in ("ON", "OFF"), f"bad STATE? reply: {reply!r}"
            self.enabled[i] = (reply == "ON")
        self.refresh_rate()
        self.depth = int(self.query("ACQ:DEPTH?"))
        self.trigger_offset = 1000000000 # 1us.
        self.push_trigger()

    def close(self):
        self.scpi.close()
        self.data.close()

    # SCPITransport.

    def _send(self, cmd):
        if self.verbose:
            print(f"    > {cmd}")
        self.scpi.sendall((cmd + "\n").encode())

    def _read_reply(self):
        reply = b""
        while True:
            c = self.scpi.recv(1)
            assert c, "SCPI socket closed"
            if c == b"\n":
                break
            reply += c
        if self.verbose:
            print(f"    < {reply.decode()}")
        return reply.decode()

    def cmd(self, cmd):       # SendCommandQueued.
        self.queue.append(cmd)

    def flush(self):          # FlushCommandQueue.
        for cmd in self.queue:
            self._send(cmd)
        self.queue = []

    def query(self, cmd):     # SendCommandQueuedWithReply.
        self.flush()
        self._send(cmd)
        return self._read_reply()

    def _read_raw(self, n):   # ReadRawData.
        buf = bytearray()
        while len(buf) < n:
            chunk = self.data.recv(min(n - len(buf), 1 << 20))
            assert chunk, "data socket closed"
            buf += chunk
        return bytes(buf)

    # Channels.

    def set_coupling(self, i, coupling, termination):
        self.cmd(f":CHAN{i+1}:COUP {coupling}")
        self.cmd(f":CHAN{i+1}:TERM {termination}")

    def set_offset(self, i, offset):
        self.cmd(":CHAN%d:OFFS %f" % (i + 1, -offset/self.attenuation[i]))

    def set_range(self, i, vrange):
        self.cmd(":CHAN%d:RANGE %f" % (i + 1, vrange/self.attenuation[i]))

    def set_bandwidth(self, i, mhz):
        self.cmd(f":CHAN{i+1}:BAND " + ("FULL" if mhz == 0 else f"{mhz}M"))

    def enable(self, i):
        self.enabled[i] = True
        self.cmd(f":CHAN{i+1}:ON")
        self.refresh_rate()

    def disable(self, i):
        self.enabled[i] = False
        self.cmd(f":CHAN{i+1}:OFF")

    # Timebase.

    def refresh_rate(self):
        self.rate = int(self.query("ACQ:RATE?"))

    def rates(self):
        return [int(s) for s in self.query("ACQ:RATES?").split(",")]

    def depths(self):
        return [int(s) for s in self.query("ACQ:DEPTHS?").split(",")]

    def set_rate(self, rate):
        self.rate = rate
        self.cmd(f"ACQ:RATE {rate}")

    def set_depth(self, depth):
        self.depth = depth
        self.cmd(f"ACQ:DEPTH {depth}")

    def set_adc_mode(self, bits):
        self.cmd(f"ACQ:RES {bits}")
        if bits == 12:
            self.refresh_rate()

    # Trigger.

    def push_trigger(self):   # PushEdgeTrigger.
        self.cmd("TRIG:TYPE EDGE")
        self.cmd(f"TRIG:DELAY {self.trigger_offset}")
        self.cmd(f"TRIG:SOU CHAN{self.trigger_source+1}")
        self.cmd("TRIG:EDGE:LEV %f" % (self.trigger_level/self.attenuation[self.trigger_source]))
        self.cmd(f"TRIG:EDGE:DIR {self.trigger_dir}")

    def set_trigger(self, source=0, level=0.0, direction="RISING", offset=None):
        self.trigger_source = source
        self.trigger_level  = level
        self.trigger_dir    = direction
        if offset is not None:
            self.trigger_offset = offset
        self.push_trigger()

    def seqnum(self):
        return int(self.query("SEQNUM?").strip())

    def start(self):
        self.cmd("NORMAL")
        self.cmd("RUN")
        self.trigger_armed   = True
        self.trigger_oneshot = False

    def start_auto(self):
        self.cmd("AUTO")
        self.cmd("RUN")
        self.trigger_armed   = True
        self.trigger_oneshot = False

    def stop(self):
        self.cmd("STOP")
        self.trigger_armed = False
        self.drop_until_seq = self.seqnum()

    def start_single(self):
        self.drop_until_seq = self.seqnum()
        if self.trigger_armed:
            self.stop()
        self.cmd("SINGLE")
        self.trigger_armed   = True
        self.trigger_oneshot = True

    def force(self):
        if not self.trigger_armed:
            self.drop_until_seq = self.seqnum()
            if self.drop_until_seq > self.last_seq and self.last_seq != 0:
                while self.drop_until_seq > self.last_seq:
                    self.acquire(keep=False)
        if self.trigger_armed:
            self.cmd("FORCE")
        else:
            self.cmd("SINGLE")
            self.cmd("FORCE")
            self.trigger_armed   = True
            self.trigger_oneshot = True

    def data_available(self, timeout=0):
        return bool(select.select([self.data], [], [], timeout)[0])

    def acquire(self, keep=True, ack=True):   # DoAcquireData.
        tag, length = struct.unpack("<4sI", self._read_raw(8))
        assert tag == b"DATA", f"bad tag {tag!r}"
        header = self._read_raw(31)
        w = Waveform()
        w.version, w.seq, w.num_channels, w.fs_per_sample, w.trigger_fs, w.wfms_s = struct.unpack("<BIHQqd", header)
        self.last_seq = w.seq
        if ack:
            self.data.sendall(struct.pack("<I", w.seq))
        self.trigger_offset = w.trigger_fs
        w.channels = {}
        w.raw      = {}
        w.scale    = {}
        w.offset   = {}
        w.clipping = {}
        w.datatype = {}
        consumed = 31
        for _ in range(w.num_channels):
            chnum, depth = struct.unpack("<BQ", self._read_raw(9))
            assert chnum < 4, f"bad channel {chnum}"
            scale, offset, trigphase, clipping, datatype = struct.unpack("<fffBB", self._read_raw(14))
            assert datatype in (DATATYPE_I8, DATATYPE_I16), f"bad data type {datatype}"
            scale  *= self.attenuation[chnum]
            offset *= self.attenuation[chnum]
            nbytes = depth*(2 if datatype == DATATYPE_I16 else 1)
            raw = np.frombuffer(self._read_raw(nbytes), dtype="<i2" if datatype == DATATYPE_I16 else np.int8)
            consumed += 9 + 14 + nbytes
            # Convert8BitSamplesQuad/Convert16BitSamplesDual: gain*code - (-offset).
            w.channels[chnum] = scale*raw.astype(np.float64) + offset
            w.raw[chnum]      = raw
            w.scale[chnum]    = scale
            w.offset[chnum]   = offset
            w.clipping[chnum] = clipping
            w.datatype[chnum] = datatype
            w.depth           = depth
            w.trigphase       = trigphase
        assert consumed == length, f"payload length {length}, parsed {consumed}"
        if keep and self.trigger_oneshot:
            self.trigger_armed  = False
            self.drop_until_seq = self.seqnum()
        return w

    def wait_waveform(self, timeout=5):
        """ScopeThread: PollTrigger()/AcquireData() until a fresh waveform."""
        self.flush()
        deadline = time.time() + timeout
        while time.time() < deadline:
            assert self.trigger_armed
            if not self.data_available(0.01):
                continue
            if self.drop_until_seq > self.last_seq and self.last_seq != 0:
                self.acquire(keep=False)
                continue
            return self.acquire()
        raise AssertionError("no waveform")

    def no_waveform(self, timeout=0.3):
        """True when no fresh waveform arrives (stale ones are dropped, like PollTrigger() does)."""
        self.flush()
        while self.data_available(timeout):
            if not (self.drop_until_seq > self.last_seq and self.last_seq != 0):
                return False
            self.acquire(keep=False)
        return True

# Checks -------------------------------------------------------------------------------------------

def frequency(w, ch):
    v = w.channels[ch] - np.mean(w.channels[ch])
    spectrum = np.abs(np.fft.rfft(v*np.hanning(len(v))))
    return np.argmax(spectrum)*(1e15/w.fs_per_sample)/len(v)

def check_signal(w, ch, freq, amp=0.3):
    v = w.channels[ch]
    assert len(v) == w.depth
    assert abs(v.max() - amp) < 0.1*amp and abs(v.min() + amp) < 0.1*amp, \
        f"CH{ch+1}: {v.min():.3f}V to {v.max():.3f}V, expected +/-{amp}V"
    f = frequency(w, ch)
    assert abs(f - freq) < 0.02*freq, f"CH{ch+1}: {f:.0f}Hz, expected {freq:.0f}Hz"

def check_trigger(w, ch, level, direction, signal_freq, delay=None):
    """The signal crosses the level, in the direction of the trigger, at the reported position."""
    v = w.channels[ch]
    if delay is not None:
        assert w.trigger_fs == delay, f"trigger at {w.trigger_fs}fs, expected {delay}fs"
    assert 0 <= w.trigphase <= 2*w.fs_per_sample, f"trigphase {w.trigphase}"
    # Sample i is at i*fs_per_sample + trigphase; the trigger is at trigger_fs.
    p = (w.trigger_fs - w.trigphase)/w.fs_per_sample
    k = math.ceil(p - 1e-6)
    assert 1 <= k < len(v), f"trigger at sample {p}"
    tol  = 2.5*w.scale[ch]*(256 if w.datatype[ch] == DATATYPE_I16 else 1) + 0.004 # LSBs + noise.
    sign = 1 if direction == "RISING" else -1
    lo, hi = sign*(v[k - 1] - level), sign*(v[k] - level)
    assert lo < tol and hi > -tol, f"no crossing at sample {p:.2f}: {v[k-1]:.4f}V, {v[k]:.4f}V (level {level}V)"
    # Direction: clearly on each side of the level a bit further.
    n = max(2, int(0.1*1e15/w.fs_per_sample/signal_freq))
    before = sign*(v[max(k - 1 - n, 0)] - level)
    after  = sign*(v[k + n] - level) if k + n < len(v) else None # None: trigger at the end.
    assert before < -tol and (after is None or after > tol), f"not a {direction} edge at sample {p:.2f}"
    return p

# Tests --------------------------------------------------------------------------------------------

class Tests:
    def __init__(self, host, port, data_port, verbose):
        self.args = (host, port, data_port, verbose)
        self.drv  = None

    def connect(self):
        self.drv = Driver(*self.args)
        return self.drv

    def setup(self, channels=(0,), vrange=1.0, rate=None, depth=10000):
        """Stopped, with the given channels."""
        d = self.drv
        if d.trigger_armed:
            d.stop()
        for i in range(4):
            if i in channels and not d.enabled[i]:
                d.enable(i)
            if i not in channels and d.enabled[i]:
                d.disable(i)
            d.set_offset(i, 0)
            d.set_range(i, vrange)
        d.set_adc_mode(8)
        d.set_rate(rate if rate else d.rates()[0])
        d.set_depth(depth)
        d.refresh_rate()
        return d

    def test_identification(self):
        d = self.connect()
        assert "Thunderscope" in d.model, d.idn
        assert d.enabled == [True, False, False, False], d.enabled
        assert d.bandwidth == [0, 0, 0, 0]
        assert d.rate == 1000000000 and d.depth >= 1000
        assert d.query("STATE?") == "STOP"
        float(d.query("TEMP?"))
        return d.idn

    def test_rates_depths(self):
        d = self.setup()
        rates, depths = d.rates(), d.depths()
        assert rates[0] == 1000000000 and len(rates) > 10 and rates == sorted(rates, reverse=True)
        assert depths[0] == 1000 and depths == sorted(depths) and depths[-1] >= 1000000
        d.enable(1)
        assert d.rate == 500000000 and d.rates()[0] == 500000000
        d.enable(2)
        assert d.rate == 250000000 and d.rates()[0] == 250000000
        d.disable(1)
        d.disable(2)
        d.set_rate(1000000000)
        d.refresh_rate()
        assert d.rate == 1000000000
        return f"{len(rates)} rates, {len(depths)} depths (up to {depths[-1]})"

    def test_1_channel(self):
        d = self.setup()
        d.set_trigger(0, 0.0, "RISING", 1000000000)
        d.start()
        seqs = []
        for _ in range(3):
            w = d.wait_waveform()
            assert w.version == 1 and w.num_channels == 1 and list(w.channels) == [0]
            assert w.depth == 10000 and w.fs_per_sample == 1000000 and w.datatype[0] == DATATYPE_I8
            assert not w.clipping[0]
            check_signal(w, 0, 1e6)
            check_trigger(w, 0, 0.0, "RISING", 1e6, delay=1000000000)
            seqs.append(w.seq)
        assert seqs[1] == seqs[0] + 1 and seqs[2] == seqs[1] + 1, seqs
        d.stop()
        return f"scale {w.scale[0]*1e3:.3f}mV/LSB, trigphase {w.trigphase:.0f}fs"

    def test_2_channels(self):
        d = self.setup(channels=(0, 1), depth=20000)
        assert d.rate == 500000000
        d.set_trigger(1, 0.0, "FALLING", 2000000000)
        d.start()
        w = d.wait_waveform()
        assert w.num_channels == 2 and sorted(w.channels) == [0, 1]
        assert w.depth == 20000 and w.fs_per_sample == 2000000
        check_signal(w, 0, 1e6)
        check_signal(w, 1, 2e6)
        assert np.mean(np.abs(w.channels[1])) > 0.27 # Square.
        check_trigger(w, 1, 0.0, "FALLING", 2e6, delay=2000000000)
        d.stop()

    def test_4_channels(self):
        d = self.setup(channels=(0, 1, 2, 3), depth=50000)
        assert d.rate == 250000000
        d.set_trigger(2, 0.1, "RISING", 4000000000)
        d.start()
        w = d.wait_waveform()
        assert w.num_channels == 4 and sorted(w.channels) == [0, 1, 2, 3]
        assert w.depth == 50000 and w.fs_per_sample == 4000000
        for ch in range(4):
            check_signal(w, ch, (ch + 1)*1e6)
        check_trigger(w, 2, 0.1, "RISING", 3e6, delay=4000000000)
        d.stop()
        # 3 channels: 4-channel stream, the disabled channel is not sent.
        d = self.setup(channels=(0, 2, 3), depth=5000)
        d.set_trigger(3, -0.1, "RISING")
        d.start()
        w = d.wait_waveform()
        assert w.num_channels == 3 and sorted(w.channels) == [0, 2, 3] and w.fs_per_sample == 4000000
        for ch in (0, 2, 3):
            check_signal(w, ch, (ch + 1)*1e6)
        check_trigger(w, 3, -0.1, "RISING", 4e6)
        d.stop()

    def test_trigger_position(self):
        results = []
        # Delay not on a sample, falling edge, level != 0.
        d = self.setup()
        d.set_trigger(0, 0.15, "FALLING", 1234567890)
        d.start()
        w = d.wait_waveform()
        p = check_trigger(w, 0, 0.15, "FALLING", 1e6, delay=1234567890)
        assert 1233 <= p <= 1234, p # Trigger between the samples 1233 and 1234.
        results.append(f"{p:.2f}")
        d.stop()
        # Decimated.
        d = self.setup(rate=100000000)
        assert d.rate == 100000000
        d.set_trigger(0, -0.1, "RISING", 20000000000)
        d.start()
        w = d.wait_waveform()
        assert w.fs_per_sample == 10000000
        p = check_trigger(w, 0, -0.1, "RISING", 1e6, delay=20000000000)
        results.append(f"{p:.2f}")
        d.stop()
        # Any edge.
        d.set_trigger(0, 0.0, "ANY", 20000000000)
        d.start()
        w = d.wait_waveform()
        k = math.ceil((w.trigger_fs - w.trigphase)/w.fs_per_sample - 1e-6)
        assert (w.channels[0][k - 1] - 0.0)*(w.channels[0][k] - 0.0) <= 1e-4, "no crossing (ANY)"
        d.stop()
        # Delay beyond the depth: limited to the last sample, and reported.
        d = self.setup()
        d.set_trigger(0, 0.0, "RISING", 1000000000000)
        d.start()
        w = d.wait_waveform()
        assert w.trigger_fs == 9999*1000000, w.trigger_fs
        assert d.trigger_offset == w.trigger_fs
        check_trigger(w, 0, 0.0, "RISING", 1e6)
        d.stop()
        # Delay beyond the capture FIFO of the gateware: limited, and reported.
        d = self.setup(depth=1000000)
        d.set_trigger(0, 0.0, "RISING", 500000000000)
        d.start()
        w = d.wait_waveform()
        assert w.depth == 1000000 and 0 < w.trigger_fs < 500000000000, w.trigger_fs
        p = check_trigger(w, 0, 0.0, "RISING", 1e6)
        results.append(f"FIFO limit {w.trigger_fs/1e9:.1f}us")
        d.stop()
        return ", ".join(results)

    def test_frontend(self):
        d = self.setup()
        d.set_trigger(0, 0.0, "RISING", 1000000000)
        # Offset: scopehal offset +0.2V <-> -0.2V at the center of the screen.
        d.set_offset(0, 0.2)
        assert abs(float(d.query(":CHAN1:OFFS?")) + 0.2) < 1e-6
        d.start()
        w = d.wait_waveform()
        assert abs(w.offset[0] + 0.2) < 0.01, w.offset[0]
        check_signal(w, 0, 1e6)
        d.stop()
        # Range: actual range >= requested, scale = range/256; too small: clipping.
        d.set_offset(0, 0)
        d.set_range(0, 0.3)
        actual = float(d.query(":CHAN1:RANG:ACT?"))
        assert 0.3 <= actual < 0.4, actual
        d.start()
        w = d.wait_waveform()
        assert abs(w.scale[0]*256 - actual) < 1e-3 and w.clipping[0]
        d.stop()
        # Probe attenuation (driver side): 10X.
        d.attenuation[0] = 10.0
        d.set_range(0, 10.0)
        d.set_trigger(0, 0.0, "RISING")
        d.start()
        w = d.wait_waveform()
        check_signal(w, 0, 1e6, amp=3.0)
        d.stop()
        d.attenuation[0] = 1.0
        # Bandwidth/coupling.
        for mhz in (20, 100, 200, 350, 650, 750, 0):
            d.set_bandwidth(0, mhz)
            assert d.query(":CHAN1:BAND?") == ("FULL" if mhz == 0 else f"{mhz}M")
        d.set_coupling(0, "AC", "1M")
        assert d.query(":CHAN1:COUP?") == "AC"
        d.set_coupling(0, "DC", "50")
        assert d.query(":CHAN1:COUP?") == "DC" and d.query(":CHAN1:TERM?") == "50"
        d.set_coupling(0, "DC", "1M")
        assert d.query(":CHAN1:TERM?") == "1M"

    def test_12bit(self):
        d = self.setup()
        d.set_trigger(0, 0.0, "RISING", 16000000000)
        d.set_adc_mode(12)
        assert d.rate == 125000000, d.rate
        assert d.rates()[0] == 125000000 and d.query("ACQ:RES?") == "12"
        d.start()
        w = d.wait_waveform()
        assert w.datatype[0] == DATATYPE_I16 and w.depth == 10000 and w.fs_per_sample == 8000000
        assert len(np.unique(w.raw[0] & 0xff)) > 2 # More than 8 bits (the simulation averages 8 samples).
        check_signal(w, 0, 1e6)
        check_trigger(w, 0, 0.0, "RISING", 1e6, delay=16000000000)
        d.stop()
        d.set_adc_mode(8)
        assert d.query("ACQ:RES?") == "8"

    def test_stop_start(self):
        d = self.setup()
        d.set_trigger(0, 0.0, "RISING", 1000000000)
        d.start()
        first = d.wait_waveform().seq
        d.wait_waveform()
        d.stop()
        assert d.query("STATE?") == "STOP"
        # Stale waveforms (in flight when stopped) are all <= SEQNUM?, then the socket is quiet.
        stale = 0
        while d.data_available(0.3):
            w = d.acquire(keep=False)
            assert w.seq <= d.drop_until_seq, (w.seq, d.drop_until_seq)
            stale += 1
        assert d.seqnum() == d.drop_until_seq == d.last_seq
        d.start()
        w = d.wait_waveform()
        assert w.seq == d.drop_until_seq + 1 and w.seq > first
        check_signal(w, 0, 1e6)
        # Stopped without draining: the stale waveforms are dropped on the next start.
        d.stop()
        time.sleep(0.2)
        d.start()
        w = d.wait_waveform()
        assert w.seq > d.drop_until_seq
        d.stop()
        return f"{stale} stale waveform(s) drained"

    def test_large(self):
        # Waveforms larger than the socket buffers, not read by the client: the SCPI socket still answers
        # (the driver waits for the reply of SEQNUM? in Stop()).
        d = self.setup(depth=5000000)
        d.set_trigger(0, 0.0, "RISING", 1000000000)
        d.start()
        d.flush()
        time.sleep(1.0)
        t = time.time()
        d.stop()
        assert time.time() - t < 1.0, "SCPI blocked by the data socket"
        d.start()
        w = d.wait_waveform(timeout=30)
        assert w.depth == 5000000 and w.seq > d.drop_until_seq
        check_signal(w, 0, 1e6)
        check_trigger(w, 0, 0.0, "RISING", 1e6, delay=1000000000)
        d.stop()

    def test_flow_control(self):
        d = self.setup()
        d.start()
        d.flush()
        # Without acknowledgment: 5 waveforms in flight at most.
        time.sleep(0.5)
        count = 0
        while d.data_available(0.3):
            d.acquire(ack=False)
            count += 1
        assert count == 5, count
        assert d.query("STATE?") == "RUN"
        # Each acknowledgment gives a credit.
        d.data.sendall(struct.pack("<I", d.last_seq))
        assert d.data_available(1)
        d.acquire(ack=False)
        assert not d.data_available(0.3)
        d.data.sendall(struct.pack("<I", d.last_seq)*5)
        d.stop()
        while d.data_available(0.3):
            d.acquire(keep=False)

    def test_single(self):
        d = self.setup()
        d.set_trigger(0, 0.0, "RISING", 1000000000)
        d.start_single()
        w = d.wait_waveform()
        check_trigger(w, 0, 0.0, "RISING", 1e6, delay=1000000000)
        assert not d.trigger_armed and d.drop_until_seq == w.seq
        assert not d.data_available(0.3), "more than one waveform"
        assert d.query("STATE?") == "STOP" and d.query("MODE?") == "SINGLE"
        # Single while running.
        d.start()
        d.wait_waveform()
        d.start_single()
        w = d.wait_waveform()
        assert w.seq > d.drop_until_seq - 1 and not d.trigger_armed
        time.sleep(0.3)
        assert d.seqnum() == w.seq

    def test_force_auto(self):
        d = self.setup()
        d.set_trigger(0, 0.8, "RISING", 1000000000) # Never reached.
        d.start()
        assert d.no_waveform(0.5), "waveform without trigger (NORMAL)"
        d.force()
        w = d.wait_waveform()
        assert w.depth == 10000
        check_signal(w, 0, 1e6)
        assert not d.data_available(0.3), "more than one forced waveform"
        d.stop()
        # Forced single-shot.
        d.force()
        w2 = d.wait_waveform()
        assert w2.seq == w.seq + 1 and not d.trigger_armed
        assert not d.data_available(0.3) and d.query("STATE?") == "STOP"
        # Auto: waveforms without trigger.
        d.start_auto()
        for _ in range(3):
            w = d.wait_waveform()
            check_signal(w, 0, 1e6)
        assert d.query("MODE?") == "AUTO"
        # ... and triggered ones when the trigger is back.
        d.set_trigger(0, 0.0, "RISING", 1000000000)
        d.flush()
        for _ in range(8):
            w = d.wait_waveform()
        check_trigger(w, 0, 0.0, "RISING", 1e6, delay=1000000000)
        d.stop()
        # Trigger on a disabled channel: NORMAL waits, AUTO runs.
        d.set_trigger(1, 0.0, "RISING", 1000000000)
        d.start()
        assert d.no_waveform(), "waveform with the trigger on a disabled channel (NORMAL)"
        d.stop()
        d.start_auto()
        check_signal(d.wait_waveform(), 0, 1e6)
        d.stop()
        d.set_trigger(0, 0.0, "RISING", 1000000000)

    def test_robustness(self):
        d = self.drv
        # Unknown commands: no reply, the next query is answered.
        d.cmd("FOO:BAR 1")
        d.cmd(":CHAN9:ON")
        d.cmd("ACQ:DEPTH 12")
        assert d.query("*OPC?") == "1"
        assert int(d.query("ACQ:DEPTH?")) == d.depth
        # Long forms, CR/LF.
        d.cmd("TRIGGER:EDGE:LEVEL 0.25\r")
        assert abs(float(d.query("TRIGger:EDGE:LEVel?")) - 0.25) < 1e-6
        d.cmd("TRIG:EDGE:LEV 0")

    def test_reconnect(self):
        d = self.setup()
        d.start()
        d.wait_waveform()
        d.close() # While running.
        time.sleep(0.2)
        for _ in range(2):
            d = self.connect()
            assert d.query("STATE?") == "STOP"
            assert d.enabled == [True, False, False, False]
            d.set_range(0, 1.0)
            d.set_depth(2000)
            d.start()
            w = d.wait_waveform()
            assert w.depth == 2000
            check_signal(w, 0, 1e6)
            check_trigger(w, 0, 0.0, "RISING", 1e6, delay=1000000000)
            # A new client replaces the current one (without closing).
        d.stop()

# Main ---------------------------------------------------------------------------------------------

def free_ports():
    socks = [socket.socket() for _ in range(2)]
    for s in socks:
        s.bind(("127.0.0.1", 0))
    ports = [s.getsockname()[1] for s in socks]
    for s in socks:
        s.close()
    return ports

def main():
    parser = argparse.ArgumentParser(description="thunderscope_scopehal_bridge test (simulated device).")
    parser.add_argument("--bridge", default=BRIDGE, help="Bridge executable.")
    parser.add_argument("--device", default="sim",  help="Device (default: sim).")
    parser.add_argument("-v", "--verbose", action="store_true", help="Show the SCPI commands.")
    args = parser.parse_args()

    if not os.path.exists(args.bridge):
        print(f"{args.bridge} not found: make -C software/user thunderscope_scopehal_bridge")
        return 1
    port, data_port = free_ports()
    bridge = subprocess.Popen([args.bridge, "-d", args.device, "-p", str(port), "-D", str(data_port), "-w", "0"],
        stderr=None if args.verbose else subprocess.DEVNULL)
    failures = 0
    try:
        for _ in range(50):
            try:
                socket.create_connection(("127.0.0.1", port), timeout=1).close()
                break
            except OSError:
                assert bridge.poll() is None, "the bridge exited"
                time.sleep(0.1)
        time.sleep(0.1)
        tests = Tests("127.0.0.1", port, data_port, args.verbose)
        for name in [n for n in Tests.__dict__ if n.startswith("test_")]:
            try:
                info = getattr(tests, name)()
                print(f"{name:<24} ok{'   (' + info + ')' if info else ''}")
            except Exception as e:
                failures += 1
                print(f"{name:<24} FAILED: {type(e).__name__}: {e}")
                if args.verbose:
                    import traceback
                    traceback.print_exc()
                if name == "test_identification":
                    break
                # Clean state for the next tests.
                try:
                    tests.drv.close()
                    tests.connect()
                except Exception:
                    break
        assert bridge.poll() is None, "the bridge exited"
    except AssertionError as e:
        failures += 1
        print(f"FAILED: {e}")
    finally:
        # Ctrl-C: clean exit.
        if bridge.poll() is None:
            bridge.send_signal(signal.SIGINT)
            try:
                code = bridge.wait(timeout=3)
                ok = (code == 0)
            except subprocess.TimeoutExpired:
                bridge.kill()
                ok = False
            print(f"{'ctrl_c':<24} {'ok' if ok else 'FAILED'}")
            failures += not ok
    print("FAILED" if failures else "PASSED")
    return 1 if failures else 0

if __name__ == "__main__":
    sys.exit(main())
