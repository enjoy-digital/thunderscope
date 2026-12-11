#!/usr/bin/env python3

# Tests of the scope devices: the same checks on the emulator, on the simulated device of
# libthunderscope and on this one through the bridge (skipped when the library/bridge is not built).

import os
import socket
import subprocess
import threading
import time

import numpy as np
import pytest

from scopetools.core.device import open_device, TriggerConfig, software_trigger
from scopetools.core.waveform import Waveform


BRIDGE = os.path.join(os.path.dirname(__file__), "..", "..", "user", "thunderscope_scopehal_bridge")


def _free_ports():
    socks = [socket.socket() for _ in range(2)]
    for sock in socks:
        sock.bind(("127.0.0.1", 0))
    ports = [sock.getsockname()[1] for sock in socks]
    for sock in socks:
        sock.close()
    return ports


@pytest.fixture(scope="module")
def bridge():
    """thunderscope_scopehal_bridge on the simulated device, for the "remote" device."""
    if not os.path.exists(BRIDGE):
        pytest.skip("thunderscope_scopehal_bridge not built")
    port, data_port = _free_ports()
    process = subprocess.Popen([BRIDGE, "-d", "sim", "-p", str(port), "-D", str(data_port), "-w", "0"],
        stderr=subprocess.DEVNULL)
    for _ in range(50):
        try:
            socket.create_connection(("127.0.0.1", port), timeout=1).close()
            break
        except OSError:
            time.sleep(0.1)
    time.sleep(0.1)
    yield f"remote:127.0.0.1:{port}:{data_port}"
    process.terminate()
    process.wait(5)


def _open(name):
    if name == "sim":
        try:
            return open_device("sim")
        except (ImportError, OSError) as e:
            pytest.skip(f"libthunderscope not available: {e}")
    return open_device(name, signal_configs={
        0: {"type": "sine", "freq": 1e6, "amp": 0.15, "offset": 0.0, "noise": 0.0},
        1: {"type": "square", "freq": 2e6, "amp": 0.15, "offset": 0.0, "noise": 0.0},
    })


@pytest.fixture(params=["demo", "sim", "remote"])
def scope(request):
    if request.param == "remote":
        s = open_device(request.getfixturevalue("bridge"))
    else:
        s = _open(request.param)
    yield s
    s.close()


def _freq(w, ch):
    v = w.voltage(ch)
    s = np.abs(np.fft.rfft((v - v.mean())*np.hanning(len(v))))
    return np.argmax(s)*w.sample_rate/len(v)


class TestCapabilities:
    def test_ranges(self, scope):
        r = scope.ranges()
        assert len(r) > 5 and r == sorted(r) and r[0] > 0

    def test_samplerates(self, scope):
        r = scope.samplerates(1)
        assert max(r) == 1e9 and r == sorted(r, reverse=True)
        assert scope.pick_samplerate(3e6) in r and scope.pick_samplerate(3e6) >= 3e6
        assert scope.pick_samplerate(1e12) == 1e9

    def test_info(self, scope):
        assert "ident" in scope.info()


class TestChannels:
    def test_actual_range_covers_request(self, scope):
        for want in (0.1, 1.0, 4.0):
            info = scope.configure_channel(0, range_v=want)
            assert want*(1 - 1e-6) <= info.range_v < 2.6*want
            assert info.resolution == pytest.approx(info.range_v/256)

    def test_volts_independent_of_range(self, scope):
        amp = []
        for r in (1.0, 2.0, 8.0):
            scope.configure_channel(0, range_v=r)
            v = scope.capture([0], 5000).voltage(0)
            amp.append((v.max() - v.min())/2)
        assert amp[0] == pytest.approx(0.3, rel=0.05)
        assert amp[1] == pytest.approx(amp[0], rel=0.05) and amp[2] == pytest.approx(amp[0], rel=0.15)

    def test_clipping(self, scope):
        scope.configure_channel(0, range_v=0.2)
        assert scope.capture([0], 5000).clipped(0)
        scope.configure_channel(0, range_v=2.0)
        assert not scope.capture([0], 5000).clipped(0)

    def test_offset(self, scope):
        info = scope.configure_channel(0, range_v=2.0, offset_v=0.2)
        assert info.offset_v == pytest.approx(0.2, abs=0.02)
        v = scope.capture([0], 5000).voltage(0)
        assert (v.max() + v.min())/2 == pytest.approx(0.0, abs=0.03) # True volts whatever the offset.

    def test_probe(self, scope):
        scope.configure_channel(0, range_v=20.0, probe=10.0)
        v = scope.capture([0], 5000).voltage(0)
        assert (v.max() - v.min())/2 == pytest.approx(3.0, rel=0.1)


class TestCapture:
    def test_samples_and_rate(self, scope):
        scope.configure_channel(0, range_v=2.0)
        w = scope.capture([0], 4000, samplerate=100e6)
        assert w.n_samples == 4000 and w.sample_rate == 100e6
        assert w.raw_data[0].dtype == np.int8
        assert _freq(w, 0) == pytest.approx(1e6, rel=0.03)

    def test_channels(self, scope):
        for ch in (0, 1):
            scope.configure_channel(ch, range_v=2.0)
        w = scope.capture([0, 1], 4000, samplerate=250e6)
        assert w.channel_list == [0, 1]
        assert _freq(w, 0) == pytest.approx(1e6, rel=0.03)
        assert _freq(w, 1) == pytest.approx(2e6, rel=0.03)

    def test_hires(self, scope):
        scope.configure_channel(0, range_v=2.0)
        w = scope.capture([0], 2000, samplerate=10e6, mode="hires")
        assert w.raw_data[0].dtype == np.int16 and w.mode == "hires"
        v = w.voltage(0)
        assert abs(v).max() < 0.35 # Volts kept (averaged).

    @pytest.mark.parametrize("ttype,level,position", [("rising", 0.1, 0.5), ("falling", -0.1, 0.2), ("rising", 0.0, 0.0)])
    def test_trigger(self, scope, ttype, level, position):
        scope.configure_channel(0, range_v=2.0)
        n = 4000
        w = scope.capture([0], n, trigger=TriggerConfig(source=0, type=ttype, level=level, mode="normal",
            position=position))
        assert w is not None and w.n_samples == n
        k = w.trigger_index
        assert k == int(position*n)
        v = w.voltage(0)
        tol = 2*w.channels[0].resolution
        if k > 0:
            if ttype == "rising":
                assert v[k - 1] < level + tol and v[k] > level - tol
            else:
                assert v[k - 1] > level - tol and v[k] < level + tol
        assert w.trigger_time == pytest.approx(k/w.sample_rate, abs=1/w.sample_rate)

    def test_trigger_short_capture(self, scope):
        scope.configure_channel(0, range_v=1.0)
        w = scope.capture([0], 400, samplerate=1e9, trigger=TriggerConfig(source=0, level=0.0, mode="normal"))
        assert w.n_samples == 400 and abs(w.trigger_index - 200) <= 1

    def test_untriggered(self, scope):
        w = scope.capture([0], 2000)
        assert w.trigger_index is None and w.trigger_time is None

    def test_normal_without_trigger(self, scope):
        scope.configure_channel(0, range_v=2.0)
        trig = TriggerConfig(source=0, type="rising", level=0.9, mode="normal")
        assert scope.capture([0], 2000, trigger=trig, timeout=0.2) is None

    def test_auto_without_trigger(self, scope):
        scope.configure_channel(0, range_v=2.0)
        trig = TriggerConfig(source=0, type="rising", level=0.9, mode="auto", auto_ms=20)
        w = scope.capture([0], 2000, trigger=trig)
        assert w is not None and w.trigger_index is None

    def test_autosetup(self, scope):
        r = scope.autosetup(channels=[0])
        assert r.dominant_freq_hz == pytest.approx(1e6, rel=0.02)
        assert 0.075 <= r.vdiv_v[0] <= 0.2
        assert abs(r.trigger_level_v) < 0.05


class TestSoftwareTrigger:
    def test_hysteresis_rejects_noise(self):
        t = np.arange(20000)/1e6
        rng = np.random.RandomState(1)
        v = np.sin(2*np.pi*1e3*t) + 0.02*rng.randn(len(t))
        w = Waveform.from_volts({0: v}, sample_rate=1e6, range_v=4.0)
        events = software_trigger(w, TriggerConfig(type="rising", level=0.0, hysteresis=0.2))
        assert len(events) == 20 # One per period, in spite of the noise around the level.
        events = software_trigger(w, TriggerConfig(type="both", level=0.0, hysteresis=0.2))
        assert len(events) in (39, 40)


class TestSlowAndAbort:
    """Captures longer than the timeouts (real-time simulated device)."""
    @pytest.fixture
    def slow(self):
        try:
            s = open_device("sim:signal=square,freq=50,realtime=1")
        except (ImportError, OSError) as e:
            pytest.skip(f"libthunderscope not available: {e}")
        yield s
        s.close()

    def test_trigger_after_pretrigger(self, slow):
        # 0.2s window, trigger at the center: the 0.1s before the trigger must be recorded first, the
        # timeouts (trigger and auto) count from there.
        slow.configure_channel(0, range_v=1.0)
        rate = slow.pick_samplerate(10000 / 0.2)
        for mode in ("normal", "auto"):
            w = slow.capture([0], int(0.2 * rate), samplerate=rate, timeout=0.25,
                trigger=TriggerConfig(source=0, level=0.0, mode=mode, position=0.5))
            assert w is not None and w.trigger_index is not None, mode
            assert abs(w.trigger_index - w.n_samples // 2) <= 1

    def test_abort(self, slow):
        slow.configure_channel(0, range_v=1.0)
        timer = threading.Timer(0.2, slow.abort)
        timer.start()
        t0 = time.time()
        w = slow.capture([0], 10000, samplerate=slow.pick_samplerate(1000), timeout=20.0,
            trigger=TriggerConfig(source=0, level=100.0, mode="normal"))
        assert w is None and time.time() - t0 < 2.0
        assert slow.capture([0], 1000) is None         # Until cleared.
        slow.clear_abort()
        assert slow.capture([0], 1000) is not None


class TestRemoteRecovery:
    def test_reconnect(self, bridge):
        scope = open_device(bridge)
        try:
            scope.configure_channel(0, range_v=1.0, offset_v=0.1)
            before = scope.capture([0], 2000).voltage(0).mean()
            scope.scpi.shutdown(socket.SHUT_RDWR)       # Connection lost.
            with pytest.raises(IOError):
                scope.capture([0], 2000)
            w = scope.capture([0], 2000)                # Reconnected, settings sent again.
            assert w is not None and abs(w.channels[0].offset_v - 0.1) < 0.02
            assert abs(w.voltage(0).mean() - before) < 0.02
            assert scope.info()["temperature"] > 0
        finally:
            scope.close()

    def test_abort(self, bridge):
        scope = open_device(bridge)
        try:
            scope.configure_channel(0, range_v=1.0)
            timer = threading.Timer(0.2, scope.abort)
            timer.start()
            t0 = time.time()
            w = scope.capture([0], 2000, timeout=20.0, trigger=TriggerConfig(source=0, level=100.0, mode="normal"))
            assert w is None and time.time() - t0 < 2.0
            scope.clear_abort()
            assert scope.capture([0], 2000) is not None
        finally:
            scope.close()
