#!/usr/bin/env python3

# Corner case tests: edge conditions, boundary values, empty inputs,
# extreme parameters, and degenerate scenarios for all features.

import os
import numpy as np
import pytest
from scopetools.core.waveform import Waveform, ChannelInfo


def _wf(freq=1e3, amp=0.8, n=10000, sr=100e3, noise=0.0, channels=None, offset=0.0):
    if channels is None:
        channels = [0]
    raw_data = {}
    ch_infos = {}
    for ch in channels:
        t = np.arange(n) / sr
        sig = amp * np.sin(2 * np.pi * freq * t) + offset + noise * np.random.randn(n)
        raw = np.clip(sig * 127 + 128, 0, 255).astype(np.uint8)
        raw_data[ch] = raw
        ch_infos[ch] = ChannelInfo(index=ch, resolution=1.0 / 127)
    return Waveform(channels=ch_infos, raw_data=raw_data, sample_rate=sr)


# ==== Waveform corner cases ====

class TestWaveformCorner:
    def test_single_sample(self):
        raw = np.array([128], dtype=np.uint8)
        wf = Waveform(channels={0: ChannelInfo(index=0)}, raw_data={0: raw}, sample_rate=1e6)
        assert wf.n_samples == 1
        assert wf.duration == pytest.approx(1e-6)
        v = wf.voltage(0)
        assert len(v) == 1

    def test_all_zeros(self):
        raw = np.zeros(1000, dtype=np.uint8)
        wf = Waveform(channels={0: ChannelInfo(index=0, resolution=1.0/127)},
                       raw_data={0: raw}, sample_rate=1e6)
        v = wf.voltage(0)
        assert v.max() == pytest.approx(-128 / 127, abs=0.01)

    def test_all_255(self):
        raw = np.full(1000, 255, dtype=np.uint8)
        wf = Waveform(channels={0: ChannelInfo(index=0, resolution=1.0/127)},
                       raw_data={0: raw}, sample_rate=1e6)
        v = wf.voltage(0)
        assert v.min() == pytest.approx(127 / 127, abs=0.01)

    def test_dc_signal(self):
        raw = np.full(1000, 128, dtype=np.uint8)
        wf = Waveform(channels={0: ChannelInfo(index=0, resolution=1.0/127)},
                       raw_data={0: raw}, sample_rate=1e6)
        v = wf.voltage(0)
        assert np.std(v) == 0.0

    def test_very_high_sample_rate(self):
        wf = _wf(sr=100e9, n=100)
        assert wf.duration == pytest.approx(1e-9, rel=0.01)

    def test_very_low_sample_rate(self):
        wf = _wf(sr=1.0, n=100)
        assert wf.duration == pytest.approx(100.0)

    def test_voltage_with_offset(self):
        ci = ChannelInfo(index=0, resolution=0.01, offset_v=2.5)
        raw = np.full(10, 128, dtype=np.uint8)
        wf = Waveform(channels={0: ci}, raw_data={0: raw}, sample_rate=1e6)
        assert wf.voltage(0)[0] == pytest.approx(2.5)

    def test_fft_dc_signal(self):
        raw = np.full(1024, 200, dtype=np.uint8)
        wf = Waveform(channels={0: ChannelInfo(index=0, resolution=1.0/127)},
                       raw_data={0: raw}, sample_rate=1e6)
        freqs, mag = wf.fft(0, window="rectangular")  # No windowing for DC.
        # DC should be the strongest component.
        assert mag[0] > mag[len(mag) // 2]

    def test_fft_nyquist(self):
        """Signal at Nyquist frequency."""
        sr = 1e6
        n = 1000
        t = np.arange(n) / sr
        sig = np.sin(2 * np.pi * (sr / 2 - 100) * t)  # Just below Nyquist.
        raw = np.clip(sig * 60 + 128, 0, 255).astype(np.uint8)
        wf = Waveform(channels={0: ChannelInfo(index=0, resolution=1.0/127)},
                       raw_data={0: raw}, sample_rate=sr)
        freqs, mag = wf.fft(0)
        assert freqs[-1] == pytest.approx(sr / 2)

    def test_math_same_channel(self):
        wf = _wf(channels=[0])
        result = wf.math("a-b", 0, 0)
        assert np.allclose(result, 0, atol=1e-10)

    def test_measure_dc_signal(self):
        raw = np.full(1000, 200, dtype=np.uint8)
        wf = Waveform(channels={0: ChannelInfo(index=0, resolution=1.0/127)},
                       raw_data={0: raw}, sample_rate=1e6)
        m = wf.measure(0)
        assert m["Vpp"] == 0
        assert m["Freq"] == 0
        assert m["Duty"] == 0

    def test_measure_very_short(self):
        raw = np.array([100, 200], dtype=np.uint8)
        wf = Waveform(channels={0: ChannelInfo(index=0, resolution=1.0/127)},
                       raw_data={0: raw}, sample_rate=1e6)
        m = wf.measure(0)
        assert isinstance(m, dict)


# ==== Signal Generator corner cases ====

class TestSignalGenCorner:
    def test_zero_frequency(self):
        from scopetools.emulator.signal_gen import SignalGenerator
        sg = SignalGenerator({0: {"type": "sine", "freq": 0, "amp": 0.8, "offset": 0, "noise": 0}})
        data = sg.generate(0, 1000, 1e6)
        # freq=0 sine → constant 0 → raw all 128.
        assert np.std(data.astype(float)) < 2

    def test_very_high_frequency(self):
        from scopetools.emulator.signal_gen import SignalGenerator
        sg = SignalGenerator({0: {"type": "sine", "freq": 1e9, "amp": 0.5, "offset": 0, "noise": 0}})
        data = sg.generate(0, 1000, 2e9)
        assert len(data) == 1000

    def test_zero_amplitude(self):
        from scopetools.emulator.signal_gen import SignalGenerator
        sg = SignalGenerator({0: {"type": "sine", "freq": 1e3, "amp": 0, "offset": 0, "noise": 0}})
        data = sg.generate(0, 1000, 1e6)
        assert np.all(data == 128)

    def test_full_amplitude(self):
        from scopetools.emulator.signal_gen import SignalGenerator
        sg = SignalGenerator({0: {"type": "sine", "freq": 1e3, "amp": 1.0, "offset": 0, "noise": 0}})
        data = sg.generate(0, 10000, 100e3)
        assert data.max() == 255
        assert data.min() == 1  # clip(1*127+128-127=1)

    def test_clipping_with_offset(self):
        from scopetools.emulator.signal_gen import SignalGenerator
        sg = SignalGenerator({0: {"type": "sine", "freq": 1e3, "amp": 0.8, "offset": 0.5, "noise": 0}})
        data = sg.generate(0, 10000, 100e3)
        assert data.max() == 255  # Should clip.

    def test_noise_only(self):
        from scopetools.emulator.signal_gen import SignalGenerator
        sg = SignalGenerator({0: {"type": "noise", "freq": 0, "amp": 0.5, "offset": 0, "noise": 0}})
        data = sg.generate(0, 10000, 1e6)
        assert np.std(data.astype(float)) > 10

    def test_consecutive_captures_continuous(self):
        """Phase should be continuous across multiple captures."""
        from scopetools.emulator.signal_gen import SignalGenerator
        sg = SignalGenerator({0: {"type": "sine", "freq": 1e3, "amp": 0.8, "offset": 0, "noise": 0}})
        d1 = sg.generate(0, 1000, 100e3)
        d2 = sg.generate(0, 1000, 100e3)
        # Last sample of d1 should be close to first sample of d2 (continuous).
        assert abs(int(d1[-1]) - int(d2[0])) < 10

    def test_multitone_default_frequencies(self):
        from scopetools.emulator.signal_gen import SignalGenerator
        sg = SignalGenerator({0: {"type": "multitone", "freq": 1e3, "amp": 0.5, "offset": 0, "noise": 0}})
        data = sg.generate(0, 10000, 100e3)
        pp = int(data.max()) - int(data.min())
        assert pp > 50


# ==== Trigger corner cases ====

class TestTriggerCorner:
    def test_no_crossing(self):
        from scopetools.core.trigger import SoftwareTrigger
        trig = SoftwareTrigger()
        trig.mode = "edge"
        trig.slope = "rising"
        trig.level = 100.0  # Way above any signal.
        trig.source = 0
        wf = _wf(amp=0.5)
        idx = trig.find_trigger(wf)
        assert idx == -1

    def test_missing_channel(self):
        from scopetools.core.trigger import SoftwareTrigger
        trig = SoftwareTrigger()
        trig.source = 3  # Not in waveform.
        wf = _wf(channels=[0])
        idx = trig.find_trigger(wf)
        assert idx == 0

    def test_pulse_no_match(self):
        from scopetools.core.trigger import SoftwareTrigger
        trig = SoftwareTrigger()
        trig.mode = "pulse"
        trig.level = 0.0
        trig.pulse_condition = ">"
        trig.pulse_width = 1.0  # 1 second - no pulse that long.
        wf = _wf(freq=1e3, n=10000, sr=100e3)
        idx = trig.find_trigger(wf)
        assert idx == -1

    def test_holdoff(self):
        from scopetools.core.trigger import SoftwareTrigger
        trig = SoftwareTrigger()
        trig.mode = "edge"
        trig.slope = "rising"
        trig.level = 0.0
        trig.holdoff = 5000  # Skip first 5000 samples.
        wf = _wf(freq=1e3, n=10000, sr=100e3)
        idx = trig.find_trigger(wf)
        assert idx >= 5000

    def test_both_slope(self):
        from scopetools.core.trigger import SoftwareTrigger
        trig = SoftwareTrigger()
        trig.mode = "edge"
        trig.slope = "both"
        trig.level = 0.0
        wf = _wf()
        idx = trig.find_trigger(wf)
        assert idx > 0


# ==== Acquisition corner cases ====

class TestAcquisitionCorner:
    def test_average_single_capture(self):
        from scopetools.core.acquisition import AcquisitionProcessor
        proc = AcquisitionProcessor()
        proc.mode = "average"
        proc.average_count = 16
        result = proc.process(_wf())
        assert result.n_samples > 0

    def test_peak_detect_identical_signals(self):
        from scopetools.core.acquisition import AcquisitionProcessor
        proc = AcquisitionProcessor()
        proc.mode = "peak"
        wf = _wf(noise=0)
        proc.process(wf)
        result = proc.process(wf)
        np.testing.assert_array_equal(result.raw_data[0], wf.raw_data[0])

    def test_different_length_resets(self):
        from scopetools.core.acquisition import AcquisitionProcessor
        proc = AcquisitionProcessor()
        proc.mode = "average"
        proc.process(_wf(n=1000))
        result = proc.process(_wf(n=2000))
        assert result.n_samples == 2000


# ==== Filter corner cases ====

class TestFilterCorner:
    def test_cutoff_above_nyquist(self):
        from scopetools.core.filters import DigitalFilter
        f = DigitalFilter()
        f.enabled = True
        f.filter_type = "lowpass"
        f.cutoff_low = 200e3  # Above Nyquist for 100kHz sample rate.
        v = np.sin(2 * np.pi * 1e3 * np.arange(1000) / 100e3)
        result = f.apply(v, 100e3)
        # Should not crash; signal should pass through mostly.
        assert len(result) == len(v)

    def test_very_short_signal(self):
        from scopetools.core.filters import DigitalFilter
        f = DigitalFilter()
        f.enabled = True
        f.filter_type = "lowpass"
        f.cutoff_low = 1e3
        f.num_taps = 5  # Small filter for short signal.
        v = np.array([1.0, 0.0, -1.0, 0.0, 1.0])
        result = f.apply(v, 100e3)
        assert len(result) == len(v)


# ==== Mask test corner cases ====

class TestMaskCorner:
    def test_no_mask_set(self):
        from scopetools.core.mask_test import MaskTester
        tester = MaskTester()
        result = tester.test(_wf())
        assert result.passed  # No mask = always pass.

    def test_zero_tolerance(self):
        from scopetools.core.mask_test import Mask
        wf = _wf(noise=0)
        mask = Mask.from_waveform(wf, 0, tolerance_pct=0)
        # Zero tolerance: upper == lower == signal. Any noise fails.
        np.testing.assert_array_almost_equal(mask.upper, mask.lower)

    def test_different_length_waveform(self):
        from scopetools.core.mask_test import MaskTester
        tester = MaskTester()
        ref = _wf(n=5000)
        tester.create_mask_from_waveform(ref, 0, tolerance_pct=20)
        # Test with shorter waveform.
        short = _wf(n=2000)
        result = tester.test(short)
        assert isinstance(result.passed, bool)


# ==== Jitter corner cases ====

class TestJitterCorner:
    def test_very_few_edges(self):
        from scopetools.core.jitter import analyze_jitter
        # Signal with only 1 edge.
        v = np.concatenate([np.full(500, -1.0), np.full(500, 1.0)])
        result = analyze_jitter(v, 1e6)
        assert len(result.periods) == 0

    def test_constant_signal(self):
        from scopetools.core.jitter import analyze_jitter
        v = np.full(10000, 0.5)
        result = analyze_jitter(v, 1e6)
        assert result.period_mean == 0

    def test_noisy_clock(self):
        from scopetools.core.jitter import analyze_jitter
        sr = 100e6
        t = np.arange(200000) / sr
        v = np.sign(np.sin(2 * np.pi * 1e6 * t)) * 1.5 + np.random.randn(len(t)) * 0.3
        result = analyze_jitter(v, sr)
        assert result.period_mean > 0
        assert result.rj > 0  # Noisy clock should show RJ.


# ==== Correlation corner cases ====

class TestCorrelationCorner:
    def test_single_sample(self):
        from scopetools.core.correlation import cross_correlate
        v = np.array([1.0])
        result = cross_correlate(v, v, 1e6, max_lag=0)
        assert len(result.lags) > 0

    def test_different_lengths(self):
        from scopetools.core.correlation import cross_correlate
        a = np.random.randn(1000)
        b = np.random.randn(500)
        result = cross_correlate(a, b, 1e6)
        assert len(result.correlation) > 0

    def test_identical_signals_peak_one(self):
        from scopetools.core.correlation import cross_correlate
        v = np.random.randn(5000)
        result = cross_correlate(v, v, 1e6)
        assert result.peak_value > 0.99


# ==== Search corner cases ====

class TestSearchCorner:
    def test_empty_signal(self):
        from scopetools.core.search import search_edges
        v = np.array([])
        events = search_edges(v, 1e6, 0.0)
        assert len(events) == 0

    def test_constant_signal(self):
        from scopetools.core.search import search_edges
        v = np.full(1000, 0.5)
        events = search_edges(v, 1e6, 0.0)
        assert len(events) == 0

    def test_single_transition(self):
        from scopetools.core.search import search_edges
        v = np.concatenate([np.full(500, -1.0), np.full(500, 1.0)])
        events = search_edges(v, 1e6, 0.0, slope="rising")
        assert len(events) == 1
        assert events[0].event_type == "rising_edge"

    def test_no_runts_in_clean_signal(self):
        from scopetools.core.search import search_runts
        # Use thresholds well within the sine to avoid edge artifacts.
        v = np.sin(2 * np.pi * 1e3 * np.arange(10000) / 100e3) * 2
        events = search_runts(v, 100e3, -0.5, 1.8)
        # Sine reaches 2.0 peak, always exceeds 1.8 → no runts in complete cycles.
        # Edge artifacts at start/end are acceptable.
        complete_runts = [e for e in events if e.sample_idx > 200 and e.sample_idx < 9800]
        assert len(complete_runts) == 0


# ==== Anomaly corner cases ====

class TestAnomalyCorner:
    def test_all_identical_no_anomaly(self):
        from scopetools.core.anomaly import AnomalyDetector
        det = AnomalyDetector(warmup=5, threshold_sigma=3.0)
        det.enabled = True
        wf = _wf(noise=0)
        for _ in range(10):
            result = det.check(wf)
        assert not result.is_anomaly  # All identical = no anomaly.

    def test_missing_channel(self):
        from scopetools.core.anomaly import AnomalyDetector
        det = AnomalyDetector()
        det.enabled = True
        result = det.check(_wf(channels=[0]), channel=3)
        assert not result.is_anomaly


# ==== Audio measurements corner cases ====

class TestAudioCorner:
    def test_dc_signal(self):
        from scopetools.core.audio_measurements import measure_spectral
        v = np.full(10000, 1.0)
        result = measure_spectral(v, 100e3)
        # DC signal: no meaningful fundamental.
        assert isinstance(result.thd, float)

    def test_very_short_signal(self):
        from scopetools.core.audio_measurements import measure_spectral
        v = np.array([0.0, 1.0])
        result = measure_spectral(v, 1e6)
        # Should return defaults without crashing.
        assert result.fundamental_hz == 0

    def test_pure_sine_low_thd(self):
        from scopetools.core.audio_measurements import measure_spectral
        sr = 100e3
        t = np.arange(100000) / sr
        v = np.sin(2 * np.pi * 1e3 * t)
        result = measure_spectral(v, sr)
        assert result.thd < 1.0  # Pure sine: THD should be < 1%.


# ==== Test sequence corner cases ====

class TestSequenceCorner:
    def test_empty_sequence(self):
        from scopetools.core.test_sequence import TestSequence
        seq = TestSequence("Empty")
        result = seq.run(_wf())
        assert result.total == 0
        assert result.all_passed is False  # No tests = not passed.

    def test_no_min_no_max(self):
        from scopetools.core.test_sequence import TestSequence
        seq = TestSequence("NoLimits")
        seq.add_step("Any", channel=0, measurement="Vpp")
        result = seq.run(_wf())
        assert result.all_passed  # No limits = always pass.

    def test_step_check_boundary(self):
        from scopetools.core.test_sequence import TestStep
        step = TestStep(name="test", min_value=1.0, max_value=2.0)
        assert step.check(1.0)   # Exact min.
        assert step.check(2.0)   # Exact max.
        assert step.check(1.5)   # In range.
        assert not step.check(0.9)  # Below.
        assert not step.check(2.1)  # Above.


# ==== Recorder corner cases ====

class TestRecorderCorner:
    def test_record_when_not_recording(self):
        from scopetools.core.recorder import WaveformRecorder
        rec = WaveformRecorder()
        rec.record_frame(_wf())  # Not recording - should be ignored.
        assert rec.frame_count == 0

    def test_playback_empty(self):
        from scopetools.core.recorder import WaveformRecorder
        rec = WaveformRecorder()
        rec.start_playback()
        frame = rec.get_playback_frame()
        assert frame is None

    def test_get_frame_out_of_bounds(self):
        from scopetools.core.recorder import WaveformRecorder
        rec = WaveformRecorder()
        assert rec.get_frame(-1) is None
        assert rec.get_frame(0) is None
        assert rec.get_frame(999) is None


# ==== Notebook corner cases ====

class TestNotebookCorner:
    def test_delete_out_of_bounds(self):
        from scopetools.core.notebook import LabNotebook
        nb = LabNotebook()
        nb.add_entry(_wf(), "test")
        nb.delete_entry(99)  # Out of bounds - should not crash.
        assert nb.count == 1

    def test_empty_notebook_save(self, tmp_path):
        from scopetools.core.notebook import LabNotebook
        nb = LabNotebook()
        d = str(tmp_path / "empty_nb")
        nb.save(d)
        # Should create directory with empty index.
        assert os.path.exists(os.path.join(d, "notebook_index.json"))

    def test_entry_with_no_waveform(self):
        from scopetools.core.notebook import LabNotebook
        nb = LabNotebook()
        entry = nb.add_entry(None, "just a note")
        assert entry.waveform is None
        assert entry.note == "just a note"


# ==== Export corner cases ====

class TestExportCorner:
    def test_single_sample_csv(self, tmp_path):
        from scopetools.export.csv_export import export_csv
        raw = np.array([128], dtype=np.uint8)
        wf = Waveform(channels={0: ChannelInfo(index=0)}, raw_data={0: raw}, sample_rate=1e6)
        path = str(tmp_path / "single.csv")
        export_csv(wf, path)
        assert os.path.exists(path)

    def test_single_channel_wav(self, tmp_path):
        import wave
        from scopetools.export.wav_export import export_wav
        raw = np.array([0, 64, 128, 192, 255], dtype=np.uint8)
        wf = Waveform(channels={0: ChannelInfo(index=0)}, raw_data={0: raw}, sample_rate=44100)
        path = str(tmp_path / "mono.wav")
        export_wav(wf, path)
        with wave.open(path) as w:
            assert w.getnchannels() == 1
            assert w.getnframes() == 5

    def test_npz_roundtrip_single_channel(self, tmp_path):
        from scopetools.export import export, load
        raw = np.arange(100, dtype=np.uint8)
        wf = Waveform(channels={0: ChannelInfo(index=0, resolution=0.05)},
                       raw_data={0: raw}, sample_rate=44100)
        path = str(tmp_path / "rt.npz")
        export(wf, path)
        loaded = load(path)
        np.testing.assert_array_equal(loaded.raw_data[0], raw)

    def test_vcd_no_changes(self, tmp_path):
        """VCD with constant signal should have minimal output."""
        from scopetools.export.vcd_export import export_vcd
        raw = np.full(100, 128, dtype=np.uint8)
        wf = Waveform(channels={0: ChannelInfo(index=0)}, raw_data={0: raw}, sample_rate=1e6)
        path = str(tmp_path / "const.vcd")
        export_vcd(wf, path)
        with open(path) as f:
            content = f.read()
        # Constant signal: only initial value, no changes.
        assert content.count("#") <= 2  # Only #0 and maybe one more.


# ==== Decode corner cases ====

class TestDecodeCorner:
    def test_uart_single_byte(self):
        from scopetools.decode.uart import decode_uart
        from tests.test_decode import _make_uart_signal
        v = _make_uart_signal("X")
        frames = decode_uart(v, 10e6, 115200)
        assert len(frames) == 1
        assert frames[0].byte_value == ord('X')

    def test_uart_all_zeros(self):
        from scopetools.decode.uart import decode_uart
        from tests.test_decode import _make_uart_signal
        v = _make_uart_signal("\x00")
        frames = decode_uart(v, 10e6, 115200)
        assert len(frames) == 1
        assert frames[0].byte_value == 0

    def test_uart_all_ones(self):
        from scopetools.decode.uart import decode_uart
        from tests.test_decode import _make_uart_signal
        v = _make_uart_signal("\xFF")
        frames = decode_uart(v, 10e6, 115200)
        assert len(frames) == 1
        assert frames[0].byte_value == 0xFF

    def test_uart_format_both(self):
        from scopetools.decode.uart import decode_uart, format_decoded
        from tests.test_decode import _make_uart_signal
        v = _make_uart_signal("AB")
        frames = decode_uart(v, 10e6, 115200)
        result = format_decoded(frames, mode="both")
        assert "41" in result  # Hex for 'A'.
        assert "|AB|" in result

    def test_spi_no_data(self):
        from scopetools.decode.spi import decode_spi
        # CLK active but no MOSI transitions.
        n = 1000
        clk = np.zeros(n)
        mosi = np.zeros(n)
        transactions = decode_spi(clk, mosi, sample_rate=10e6)
        assert len(transactions) == 0

    def test_auto_baud_no_edges(self):
        from scopetools.decode.uart import auto_detect_baud
        v = np.full(10000, 3.3)  # Constant high.
        baud = auto_detect_baud(v, 10e6)
        assert baud == 0


# ==== Presets corner cases ====

class TestPresetsCorner:
    def test_load_nonexistent(self):
        from scopetools.core.presets import load_session, DEFAULT_SESSION
        result = load_session("/nonexistent/path.json")
        assert result == DEFAULT_SESSION

    def test_list_presets_empty_dir(self, tmp_path):
        from scopetools.core.presets import list_presets
        import scopetools.core.presets as p
        old_dir = p.PRESETS_DIR
        p.PRESETS_DIR = str(tmp_path / "empty_presets")
        os.makedirs(p.PRESETS_DIR, exist_ok=True)
        result = list_presets()
        p.PRESETS_DIR = old_dir
        assert result == []
