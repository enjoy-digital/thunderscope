#!/usr/bin/env python3

# Tests for scopetools.core.waveform

import numpy as np
import pytest
from scopetools.core.waveform import Waveform, ChannelInfo


def _make_waveform(freq=1e3, amp=0.8, n=10000, sr=1e6, channels=None):
    """Helper: create a Waveform with a sine signal."""
    if channels is None:
        channels = [0]
    raw_data = {}
    ch_infos = {}
    for ch in channels:
        t = np.arange(n) / sr
        sig = amp * np.sin(2 * np.pi * freq * t)
        raw = np.clip(np.round(sig * 127), -128, 127).astype(np.int8)
        raw_data[ch] = raw
        ch_infos[ch] = ChannelInfo(index=ch, resolution=1.0/127)
    return Waveform(channels=ch_infos, raw_data=raw_data, sample_rate=sr)


class TestChannelInfo:
    def test_defaults(self):
        ci = ChannelInfo(index=0)
        assert ci.coupling == "dc"
        assert ci.bwl == "full"
        assert ci.offset_v == 0.0

    def test_custom(self):
        ci = ChannelInfo(index=2, coupling="ac", range_v=5.0, resolution=0.02)
        assert ci.index == 2
        assert ci.coupling == "ac"
        assert ci.range_v == 5.0


class TestWaveform:
    def test_n_samples(self):
        wf = _make_waveform(n=5000)
        assert wf.n_samples == 5000

    def test_duration(self):
        wf = _make_waveform(n=10000, sr=1e6)
        assert pytest.approx(wf.duration, rel=1e-6) == 0.01

    def test_time_axis(self):
        wf = _make_waveform(n=100, sr=1e6)
        t = wf.time_axis
        assert len(t) == 100
        assert t[0] == 0
        assert pytest.approx(t[-1], rel=1e-6) == 99e-6

    def test_voltage(self):
        wf = _make_waveform(amp=0.8, n=1000, sr=100e3, freq=1e3)
        v = wf.voltage(0)
        assert len(v) == 1000
        assert v.max() > 0
        assert v.min() < 0

    def test_channel_list(self):
        wf = _make_waveform(channels=[2, 0, 3])
        assert wf.channel_list == [0, 2, 3]

    def test_repr(self):
        wf = _make_waveform(n=1000, sr=1e6)
        s = repr(wf)
        assert "CH0" in s
        assert "1000 samples" in s

    def test_empty(self):
        wf = Waveform(channels={}, raw_data={}, sample_rate=1e6)
        assert wf.n_samples == 0
        assert wf.duration == 0


class TestWaveformFFT:
    def test_fft_returns_arrays(self):
        wf = _make_waveform(freq=1e3, n=10000, sr=1e6)
        freqs, mag_db = wf.fft(0)
        assert len(freqs) > 0
        assert len(freqs) == len(mag_db)

    def test_fft_peak_at_signal_freq(self):
        wf = _make_waveform(freq=1e3, n=10000, sr=100e3)
        freqs, mag_db = wf.fft(0)
        peak_idx = 1 + np.argmax(mag_db[1:])
        peak_freq = freqs[peak_idx]
        assert abs(peak_freq - 1e3) < 100  # Within 100Hz.

    def test_fft_windows(self):
        wf = _make_waveform(freq=1e3, n=4096, sr=100e3)
        for window in ["hanning", "blackman", "rectangular"]:
            freqs, mag_db = wf.fft(0, window=window)
            assert len(freqs) > 0


class TestWaveformMath:
    def test_add(self):
        wf = _make_waveform(channels=[0, 1], n=1000, sr=100e3)
        result = wf.math("a+b", 0, 1)
        assert len(result) == 1000

    def test_subtract(self):
        wf = _make_waveform(channels=[0, 1], n=1000, sr=100e3)
        result = wf.math("a-b", 0, 1)
        assert len(result) == 1000

    def test_multiply(self):
        wf = _make_waveform(channels=[0, 1], n=1000, sr=100e3)
        result = wf.math("a*b", 0, 1)
        assert len(result) == 1000

    def test_invert(self):
        wf = _make_waveform(n=1000, sr=100e3)
        v = wf.voltage(0)
        inv = wf.math("invert", 0)
        np.testing.assert_array_almost_equal(inv, -v)

    def test_abs(self):
        wf = _make_waveform(n=1000, sr=100e3)
        result = wf.math("abs", 0)
        assert np.all(result >= 0)

    def test_unknown_op(self):
        wf = _make_waveform(n=100)
        with pytest.raises(ValueError):
            wf.math("invalid", 0)


class TestWaveformMeasure:
    def test_measure_returns_dict(self):
        wf = _make_waveform(freq=1e3, n=10000, sr=100e3)
        m = wf.measure(0)
        assert isinstance(m, dict)
        assert "Vpp" in m
        assert "Vrms" in m
        assert "Freq" in m

    def test_vpp_positive(self):
        wf = _make_waveform(amp=0.8, n=10000, sr=100e3, freq=1e3)
        m = wf.measure(0)
        assert m["Vpp"] > 0

    def test_frequency_detection(self):
        wf = _make_waveform(freq=1e3, n=10000, sr=100e3)
        m = wf.measure(0)
        # Frequency should be roughly 1kHz.
        if m["Freq"] > 0:
            assert abs(m["Freq"] - 1e3) / 1e3 < 0.2  # Within 20%.

    def test_duty_cycle(self):
        wf = _make_waveform(freq=1e3, n=10000, sr=100e3)
        m = wf.measure(0)
        if m["Duty"] > 0:
            assert 30 < m["Duty"] < 70  # Sine ~50% duty.

    def test_all_keys_present(self):
        wf = _make_waveform(freq=1e3, n=10000, sr=100e3)
        m = wf.measure(0)
        expected = ["Vmax", "Vmin", "Vpp", "Vtop", "Vbase", "Vamp",
                    "Vmean", "Vrms", "Overshoot", "Preshoot",
                    "Freq", "Period", "Rise", "Fall", "+Width", "-Width", "Duty"]
        for key in expected:
            assert key in m, f"Missing measurement: {key}"
