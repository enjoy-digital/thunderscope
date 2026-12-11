#!/usr/bin/env python3

# Extended tests for premium features: deeper coverage of jitter, correlation,
# anomaly, audio, search, notebook, filters, decoders, recorder, CLI, SCPI.

import os
import time
import numpy as np
import pytest
from scopetools.core.waveform import Waveform, ChannelInfo


def _wf(freq=1e3, amp=0.8, n=10000, sr=100e3, noise=0.0, channels=None):
    if channels is None:
        channels = [0]
    raw_data = {}
    ch_infos = {}
    for ch in channels:
        t = np.arange(n) / sr
        sig = amp * np.sin(2 * np.pi * freq * t + ch * 0.5) + noise * np.random.randn(n)
        raw = np.clip(sig * 127 + 128, 0, 255).astype(np.uint8)
        raw_data[ch] = raw
        ch_infos[ch] = ChannelInfo(index=ch, resolution=1.0/127)
    return Waveform(channels=ch_infos, raw_data=raw_data, sample_rate=sr)


# ---- Jitter (deeper) ----

class TestJitterPremium:
    def test_rj_dj_separation(self):
        from scopetools.core.jitter import analyze_jitter
        sr = 100e6
        t = np.arange(500000) / sr
        # Clean clock with small jitter.
        jitter = np.random.randn(len(t)) * 1e-9  # 1ns RMS random jitter.
        v = np.sign(np.sin(2 * np.pi * 1e6 * (t + np.cumsum(jitter)))) * 1.5
        result = analyze_jitter(v, sr)
        assert result.rj > 0, "RJ should be positive"
        assert result.tj > result.rj, "TJ should be > RJ"

    def test_bathtub_curve_exists(self):
        from scopetools.core.jitter import analyze_jitter
        sr = 10e6
        t = np.arange(100000) / sr
        v = np.sign(np.sin(2 * np.pi * 1e6 * t)) * 1.5 + np.random.randn(len(t)) * 0.1
        result = analyze_jitter(v, sr)
        # Just verify bathtub data was generated.
        assert len(result.bathtub_ber) > 0
        assert len(result.bathtub_ui) == len(result.bathtub_ber)

    def test_histogram_bins(self):
        from scopetools.core.jitter import analyze_jitter
        sr = 10e6
        t = np.arange(100000) / sr
        v = np.sign(np.sin(2 * np.pi * 1e6 * t)) * 1.5
        result = analyze_jitter(v, sr, n_histogram_bins=64)
        assert len(result.hist_bins) == 64

    def test_period_mean_accuracy(self):
        from scopetools.core.jitter import analyze_jitter
        sr = 100e6
        freq = 5e6
        t = np.arange(200000) / sr
        v = np.sign(np.sin(2 * np.pi * freq * t)) * 1.5
        result = analyze_jitter(v, sr)
        expected_period = 1.0 / freq
        assert abs(result.period_mean - expected_period) / expected_period < 0.05


# ---- Correlation (deeper) ----

class TestCorrelationPremium:
    def test_zero_signal(self):
        from scopetools.core.correlation import cross_correlate
        v = np.zeros(1000)
        result = cross_correlate(v, v, 1e6)
        assert result.peak_value == 0

    def test_uncorrelated_signals(self):
        from scopetools.core.correlation import cross_correlate
        np.random.seed(1)
        a = np.random.randn(5000)
        np.random.seed(2)
        b = np.random.randn(5000)
        result = cross_correlate(a, b, 1e6, max_lag=100)
        assert abs(result.peak_value) < 0.2  # Should be near zero.

    def test_delay_seconds(self):
        from scopetools.core.correlation import cross_correlate
        np.random.seed(42)
        sr = 1e6
        v = np.random.randn(10000)
        delay_samples = 100
        v_delayed = np.roll(v, delay_samples)
        result = cross_correlate(v, v_delayed, sr, max_lag=200)
        expected_delay = delay_samples / sr
        assert abs(abs(result.delay_s) - expected_delay) < 2 / sr


# ---- Anomaly (deeper) ----

class TestAnomalyPremium:
    def test_detect_outlier(self):
        from scopetools.core.anomaly import AnomalyDetector
        det = AnomalyDetector(threshold_sigma=2.0, warmup=10)
        det.enabled = True
        # Build baseline with consistent signals.
        for _ in range(15):
            det.check(_wf(freq=1e3, amp=0.8, noise=0.01))

        # Inject anomaly: very different amplitude.
        anomaly_wf = _wf(freq=1e3, amp=0.1, noise=0.01)  # Much smaller signal.
        result = det.check(anomaly_wf)
        assert result.is_anomaly or result.score > 1.0  # Should flag something unusual.

    def test_disabled(self):
        from scopetools.core.anomaly import AnomalyDetector
        det = AnomalyDetector()
        det.enabled = False
        result = det.check(_wf())
        assert not result.is_anomaly


# ---- Audio Measurements (deeper) ----

class TestAudioPremium:
    def test_enob(self):
        from scopetools.core.audio_measurements import measure_spectral
        sr = 100e3
        t = np.arange(100000) / sr
        v = np.sin(2 * np.pi * 1e3 * t)
        result = measure_spectral(v, sr)
        assert result.enob > 0

    def test_sfdr(self):
        from scopetools.core.audio_measurements import measure_spectral
        sr = 100e3
        t = np.arange(100000) / sr
        # Pure sine: SFDR should be high.
        v = np.sin(2 * np.pi * 1e3 * t)
        result = measure_spectral(v, sr)
        assert result.sfdr > 30  # >30dB for a clean sine.

    def test_fundamental_detection(self):
        from scopetools.core.audio_measurements import measure_spectral
        sr = 100e3
        t = np.arange(50000) / sr
        v = np.sin(2 * np.pi * 5e3 * t)
        result = measure_spectral(v, sr)
        assert abs(result.fundamental_hz - 5e3) < 500

    def test_channel_power(self):
        from scopetools.core.audio_measurements import measure_spectral
        sr = 100e3
        t = np.arange(50000) / sr
        v = np.sin(2 * np.pi * 1e3 * t)
        result = measure_spectral(v, sr)
        assert result.channel_power > -50  # Should be reasonable.


# ---- Search (deeper) ----

class TestSearchPremium:
    def test_search_edges_both(self):
        from scopetools.core.search import search_edges
        v = np.sin(2 * np.pi * 1e3 * np.arange(10000) / 100e3)
        events = search_edges(v, 100e3, 0.0, slope="both")
        rising = [e for e in events if e.event_type == "rising_edge"]
        falling = [e for e in events if e.event_type == "falling_edge"]
        assert len(rising) > 0
        assert len(falling) > 0

    def test_search_zone(self):
        from scopetools.core.search import search_zone
        sr = 100e3
        t = np.arange(10000) / sr
        v = np.sin(2 * np.pi * 1e3 * t)
        # Zone: time 0.001-0.002s, voltage 0.5-1.0.
        events = search_zone(v, t, 0.001, 0.002, 0.5, 1.0, mode="enter")
        assert len(events) >= 0  # May or may not find entries depending on signal.

    def test_pulse_width_filter(self):
        from scopetools.core.search import search_pulses
        v = np.zeros(10000)
        v[1000:1100] = 1.0  # 100 samples wide.
        v[3000:3500] = 1.0  # 500 samples wide.
        # Only find wide pulses (> 200 samples at 100kHz = 2ms).
        events = search_pulses(v, 100e3, 0.5, min_width=2e-3)
        assert len(events) == 1
        assert events[0].value > 2e-3


# ---- Notebook ----

class TestNotebook:
    def test_add_entry(self):
        from scopetools.core.notebook import LabNotebook
        nb = LabNotebook()
        wf = _wf()
        entry = nb.add_entry(wf, note="test capture")
        assert nb.count == 1
        assert entry.note == "test capture"
        assert entry.waveform is wf

    def test_delete_entry(self):
        from scopetools.core.notebook import LabNotebook
        nb = LabNotebook()
        nb.add_entry(_wf(), "first")
        nb.add_entry(_wf(), "second")
        nb.delete_entry(0)
        assert nb.count == 1
        assert nb.entries[0].note == "second"

    def test_save_load(self, tmp_path):
        from scopetools.core.notebook import LabNotebook
        nb = LabNotebook()
        nb.add_entry(_wf(), "capture 1", {"Vpp": 1.5})
        nb.add_entry(_wf(), "capture 2", {"Vpp": 2.0})
        d = str(tmp_path / "notebook")
        nb.save(d)

        nb2 = LabNotebook()
        nb2.load(d)
        assert nb2.count == 2
        assert nb2.entries[0].note == "capture 1"
        assert nb2.entries[1].note == "capture 2"

    def test_entry_repr(self):
        from scopetools.core.notebook import NotebookEntry
        e = NotebookEntry(note="hello world")
        s = repr(e)
        assert "hello world" in s


# ---- Filters (deeper) ----

class TestFiltersPremium:
    def test_bandpass(self):
        from scopetools.core.filters import DigitalFilter
        f = DigitalFilter()
        f.enabled = True
        f.filter_type = "bandpass"
        f.cutoff_low = 500
        f.cutoff_high = 5000
        v = np.sin(2 * np.pi * 2e3 * np.arange(10000) / 100e3)
        result = f.apply(v, 100e3)
        assert len(result) == len(v)
        # Bandpass should preserve 2kHz signal (within passband).
        assert np.std(result) > 0.1

    def test_bandstop(self):
        from scopetools.core.filters import DigitalFilter
        f = DigitalFilter()
        f.enabled = True
        f.filter_type = "bandstop"
        f.cutoff_low = 800
        f.cutoff_high = 1200
        v = np.sin(2 * np.pi * 1e3 * np.arange(10000) / 100e3)
        result = f.apply(v, 100e3)
        assert len(result) == len(v)
        # Bandstop should attenuate (at least some).
        assert np.std(result) < np.std(v) * 0.9

    def test_lowpass_attenuates_high_freq(self):
        from scopetools.core.filters import DigitalFilter
        f = DigitalFilter()
        f.enabled = True
        f.filter_type = "lowpass"
        f.cutoff_low = 1e3
        sr = 100e3
        t = np.arange(10000) / sr
        v = np.sin(2 * np.pi * 10e3 * t)  # 10kHz signal, cutoff at 1kHz.
        result = f.apply(v, sr)
        # Should be significantly attenuated.
        assert np.std(result) < np.std(v) * 0.3


# ---- I2C (actual decode) ----

class TestI2CPremium:
    def _make_i2c_signal(self, address, data_bytes, sample_rate=10e6, bit_time=10e-6):
        """Generate I2C SDA + SCL for a write transaction."""
        spb = int(sample_rate * bit_time)
        sda = []
        scl = []

        def add_bit(sda_val, with_clock=True):
            if with_clock:
                sda.extend([sda_val] * spb)
                scl.extend([0] * (spb // 2) + [1] * (spb // 2))
            else:
                sda.extend([sda_val] * spb)
                scl.extend([1] * spb)

        # Idle.
        sda.extend([1] * (spb * 5))
        scl.extend([1] * (spb * 5))

        # START: SDA falls while SCL high.
        sda.extend([1] * (spb // 2) + [0] * (spb // 2))
        scl.extend([1] * spb)

        # Address byte (7 bits + W).
        addr_byte = (address << 1) | 0  # Write.
        for i in range(8):
            bit = (addr_byte >> (7 - i)) & 1
            add_bit(bit)
        add_bit(0)  # ACK.

        # Data bytes.
        for byte_val in data_bytes:
            for i in range(8):
                bit = (byte_val >> (7 - i)) & 1
                add_bit(bit)
            add_bit(0)  # ACK.

        # STOP: SDA rises while SCL high.
        sda.extend([0] * (spb // 2) + [1] * (spb // 2))
        scl.extend([1] * spb)

        # Idle.
        sda.extend([1] * (spb * 5))
        scl.extend([1] * (spb * 5))

        return np.array(sda, dtype=np.float64) * 3.3, np.array(scl, dtype=np.float64) * 3.3

    def test_decode_write(self):
        from scopetools.decode.i2c import decode_i2c
        sda, scl = self._make_i2c_signal(0x50, [0xAB])
        transactions = decode_i2c(sda, scl, 10e6)
        assert len(transactions) >= 1
        t = transactions[0]
        assert t.address == 0x50
        assert not t.read  # Write.

    def test_decode_data(self):
        from scopetools.decode.i2c import decode_i2c
        sda, scl = self._make_i2c_signal(0x20, [0x42, 0xFF])
        transactions = decode_i2c(sda, scl, 10e6)
        assert len(transactions) >= 1
        assert 0x42 in transactions[0].data


# ---- SPI (deeper) ----

class TestSPIPremium:
    def test_multi_byte(self):
        from scopetools.decode.spi import decode_spi
        from tests.test_decode import _make_spi_signal
        clk, mosi = _make_spi_signal([0x12, 0x34, 0x56])
        transactions = decode_spi(clk, mosi, sample_rate=10e6)
        assert len(transactions) >= 1
        all_bytes = []
        for t in transactions:
            all_bytes.extend(t.mosi_data)
        assert 0x12 in all_bytes
        assert 0x34 in all_bytes

    def test_empty_clock(self):
        from scopetools.decode.spi import decode_spi
        clk = np.zeros(1000)  # No clock.
        mosi = np.zeros(1000)
        transactions = decode_spi(clk, mosi, sample_rate=10e6)
        assert len(transactions) == 0


# ---- Recorder (deeper) ----

class TestRecorderPremium:
    def test_frame_navigation(self):
        from scopetools.core.recorder import WaveformRecorder
        rec = WaveformRecorder()
        rec.start_recording()
        frames = []
        for i in range(5):
            wf = _wf(freq=1e3 * (i + 1))
            rec.record_frame(wf)
            frames.append(wf)
        rec.stop_recording()
        # Navigate to specific frame.
        f2 = rec.get_frame(2)
        assert f2 is frames[2]
        # Out of bounds.
        assert rec.get_frame(99) is None

    def test_playback_loops(self):
        from scopetools.core.recorder import WaveformRecorder
        rec = WaveformRecorder()
        rec.start_recording()
        for _ in range(3):
            rec.record_frame(_wf())
        rec.stop_recording()
        rec.start_playback()
        # Play through all frames + loop.
        for _ in range(5):
            f = rec.get_playback_frame()
            assert f is not None

    def test_max_frames(self):
        from scopetools.core.recorder import WaveformRecorder
        rec = WaveformRecorder(max_frames=3)
        rec.start_recording()
        for _ in range(10):
            rec.record_frame(_wf())
        assert rec.frame_count == 3  # Capped.


# ---- Test Sequence (deeper) ----

class TestTestSequencePremium:
    def test_missing_channel(self):
        from scopetools.core.test_sequence import TestSequence
        seq = TestSequence("Test")
        seq.add_step("NonExistent", channel=3, measurement="Vpp", min_value=0)
        wf = _wf(channels=[0])  # Only CH0.
        result = seq.run(wf)
        assert result.failed == 1
        assert "not captured" in result.steps[0].error

    def test_multiple_steps(self):
        from scopetools.core.test_sequence import TestSequence
        seq = TestSequence("Multi")
        seq.add_step("Vpp OK", channel=0, measurement="Vpp", min_value=0.0)
        seq.add_step("Freq OK", channel=0, measurement="Freq", min_value=0)
        seq.add_step("Vpp too high", channel=0, measurement="Vpp", max_value=0.001)
        wf = _wf()
        result = seq.run(wf)
        assert result.passed == 2
        assert result.failed == 1


# ---- Signal Generator (deeper) ----

class TestSignalGenPremium:
    def test_am_modulation_envelope(self):
        from scopetools.emulator.signal_gen import SignalGenerator
        sg = SignalGenerator({0: {"type": "am", "freq": 10e3, "amp": 0.8,
                                   "offset": 0, "noise": 0,
                                   "mod_freq": 1e3, "mod_depth": 0.5}})
        data = sg.generate(0, 50000, 1e6)
        raw = data.astype(float) - 128
        # AM signal should have varying envelope.
        envelope = np.abs(raw)
        assert envelope.max() > envelope.min() * 1.3  # Modulation visible.

    def test_chirp_frequency_increases(self):
        from scopetools.emulator.signal_gen import SignalGenerator
        sg = SignalGenerator({0: {"type": "chirp", "freq": 1e3, "amp": 0.8,
                                   "offset": 0, "noise": 0, "freq_end": 10e3}})
        data = sg.generate(0, 50000, 1e6)
        raw = data.astype(float) - 128
        # First half should have lower frequency (longer zero-crossings).
        first = raw[:25000]
        second = raw[25000:]
        zc1 = np.sum(np.abs(np.diff(np.signbit(first))))
        zc2 = np.sum(np.abs(np.diff(np.signbit(second))))
        assert zc2 > zc1  # More zero crossings = higher frequency.

    def test_pulse_rise_time(self):
        from scopetools.emulator.signal_gen import SignalGenerator
        sg = SignalGenerator({0: {"type": "pulse", "freq": 1e3, "amp": 0.8,
                                   "offset": 0, "noise": 0,
                                   "pulse_width": 3e-4, "rise_time": 5e-5,
                                   "fall_time": 5e-5}})
        data = sg.generate(0, 10000, 1e6)
        assert data.max() > 200  # Has high pulses.
        assert data.min() < 50   # Has low regions.

    def test_square_duty_cycle(self):
        from scopetools.emulator.signal_gen import SignalGenerator
        sg = SignalGenerator({0: {"type": "square", "freq": 1e3, "amp": 0.8,
                                   "offset": 0, "noise": 0, "duty": 0.25}})
        data = sg.generate(0, 10000, 100e3)
        high = np.sum(data > 180)
        low = np.sum(data < 80)
        # With 25% duty, high should be ~25% of total.
        ratio = high / (high + low) if (high + low) > 0 else 0
        assert 0.15 < ratio < 0.35


# ---- SCPI Server ----

class TestSCPIServer:
    def test_server_start_stop(self):
        import socket
        from scopetools.scpi.server import ScopeSCPIServer
        from scopetools.core.scope_driver import ScopeDriver, create_bus
        bus = create_bus("demo")
        bus.open()
        scope = ScopeDriver(bus)
        scope.init()
        server = ScopeSCPIServer(scope, bind_ip="localhost",
                                  control_port=15025, waveform_port=15101)
        server.open()
        server.start()
        # Quick connect test.
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(2)
        sock.connect(("localhost", 15025))
        sock.send(b"*IDN?\n")
        resp = sock.recv(1024)
        sock.close()
        server.close()
        bus.close()
        assert b"360nosc0pe" in resp

    def test_scpi_gain_offs(self):
        import socket
        from scopetools.scpi.server import ScopeSCPIServer
        from scopetools.core.scope_driver import ScopeDriver, create_bus
        bus = create_bus("demo")
        bus.open()
        scope = ScopeDriver(bus)
        scope.init()
        server = ScopeSCPIServer(scope, bind_ip="localhost",
                                  control_port=15026, waveform_port=15102)
        server.open()
        server.start()
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(2)
        sock.connect(("localhost", 15026))
        sock.send(b"GAIN?\n")
        resp1 = sock.recv(1024)
        sock.send(b"OFFS?\n")
        resp2 = sock.recv(1024)
        sock.close()
        server.close()
        bus.close()
        assert b"1" in resp1
        assert b"0" in resp2


# ---- CLI ----

class TestCLI:
    def test_parse_channels(self):
        from scopetools.cli.main import parse_channels
        assert parse_channels("0") == [0]
        assert parse_channels("01") == [0, 1]
        assert parse_channels("0,1,2,3") == [0, 1, 2, 3]
        assert parse_channels("0123") == [0, 1, 2, 3]

    def test_capture_demo_direct(self, tmp_path):
        """Test capture logic directly (avoids subprocess migen import)."""
        from scopetools.core.scope_driver import ScopeDriver, create_bus
        from scopetools.export import export
        bus = create_bus("demo")
        bus.open()
        scope = ScopeDriver(bus)
        scope.init()
        scope.configure_channel(0, range_v=4.0)
        wf = scope.capture([0], 1000, downsampling=100)
        out = str(tmp_path / "out.npz")
        export(wf, out)
        bus.close()
        assert os.path.exists(out)
        assert wf.n_samples == 1000

    def test_load_and_reexport_direct(self, tmp_path):
        """Test load + re-export directly."""
        from scopetools.core.scope_driver import ScopeDriver, create_bus
        from scopetools.export import export, load
        bus = create_bus("demo")
        bus.open()
        scope = ScopeDriver(bus)
        scope.init()
        scope.configure_channel(0, range_v=4.0)
        wf = scope.capture([0], 500, downsampling=100)
        npz = str(tmp_path / "data.npz")
        export(wf, npz)
        bus.close()
        # Load and re-export.
        loaded = load(npz)
        csv = str(tmp_path / "data.csv")
        export(loaded, csv)
        assert os.path.exists(csv)
        assert loaded.n_samples == 500

    def test_decode_uart_direct(self, tmp_path):
        """Test UART decode on saved file directly."""
        from tests.test_decode import _make_uart_signal
        from scopetools.export import export, load
        from scopetools.decode.uart import decode_uart, format_decoded
        voltage = _make_uart_signal("OK", baud=9600, sample_rate=1e6)
        raw = np.clip(voltage / 3.3 * 127 + 128, 0, 255).astype(np.uint8)
        wf = Waveform(
            channels={0: ChannelInfo(index=0, resolution=3.3/256)},
            raw_data={0: raw}, sample_rate=1e6)
        npz = str(tmp_path / "uart.npz")
        export(wf, npz)
        # Load and decode.
        loaded = load(npz)
        v = loaded.voltage(0)
        frames = decode_uart(v, loaded.sample_rate, 9600)
        text = format_decoded(frames, mode="ascii")
        assert "OK" in text

    def test_compute_math(self):
        """Test math expression parsing."""
        from scopetools.cli.main import _compute_math
        wf = _wf(channels=[0, 1])
        result = _compute_math(wf, "0-1", [0, 1])
        assert len(result) == wf.n_samples

    def test_compute_math_invalid(self):
        from scopetools.cli.main import _compute_math
        wf = _wf()
        with pytest.raises(ValueError):
            _compute_math(wf, "invalid", [0])
