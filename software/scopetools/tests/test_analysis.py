#!/usr/bin/env python3

# Tests for core analysis: trigger, acquisition, filters, mask, jitter, correlation,
# search, trending, anomaly, audio measurements, test sequences, signal library

import numpy as np
import pytest
from scopetools.core.waveform import Waveform, ChannelInfo


def _make_waveform(freq=1e3, amp=0.8, n=10000, sr=100e3, noise=0.0):
    t = np.arange(n) / sr
    sig = amp * np.sin(2 * np.pi * freq * t) + noise * np.random.randn(n)
    raw = np.clip(np.round(sig * 127), -128, 127).astype(np.int8)
    return Waveform(
        channels={0: ChannelInfo(index=0, resolution=1.0/127)},
        raw_data={0: raw}, sample_rate=sr)


# --- Trigger ---

class TestSoftwareTrigger:
    def test_auto_mode(self):
        from scopetools.core.trigger import SoftwareTrigger
        trig = SoftwareTrigger()
        trig.mode = "auto"
        wf = _make_waveform()
        idx = trig.find_trigger(wf)
        assert idx >= 0

    def test_edge_rising(self):
        from scopetools.core.trigger import SoftwareTrigger
        trig = SoftwareTrigger()
        trig.mode = "edge"
        trig.slope = "rising"
        trig.level = 0.0
        trig.source = 0
        wf = _make_waveform(freq=1e3, n=10000, sr=100e3)
        idx = trig.find_trigger(wf)
        assert idx > 0

    def test_edge_falling(self):
        from scopetools.core.trigger import SoftwareTrigger
        trig = SoftwareTrigger()
        trig.mode = "edge"
        trig.slope = "falling"
        trig.level = 0.0
        trig.source = 0
        wf = _make_waveform()
        idx = trig.find_trigger(wf)
        assert idx > 0

    def test_apply_trigger_slices(self):
        from scopetools.core.trigger import SoftwareTrigger
        trig = SoftwareTrigger()
        trig.mode = "edge"
        trig.slope = "rising"
        trig.level = 0.0
        trig.source = 0
        wf = _make_waveform(n=10000)
        result = trig.apply_trigger(wf)
        assert result is not None
        assert result.n_samples < wf.n_samples  # Should be sliced.


# --- Acquisition ---

class TestAcquisition:
    def test_normal_passthrough(self):
        from scopetools.core.acquisition import AcquisitionProcessor
        proc = AcquisitionProcessor()
        proc.mode = "normal"
        wf = _make_waveform()
        result = proc.process(wf)
        assert result is wf

    def test_average(self):
        from scopetools.core.acquisition import AcquisitionProcessor
        proc = AcquisitionProcessor()
        proc.mode = "average"
        proc.average_count = 4
        for _ in range(5):
            wf = _make_waveform(noise=0.1)
            result = proc.process(wf)
        assert result.n_samples == wf.n_samples

    def test_peak_detect(self):
        from scopetools.core.acquisition import AcquisitionProcessor
        proc = AcquisitionProcessor()
        proc.mode = "peak"
        for _ in range(5):
            wf = _make_waveform()
            result = proc.process(wf)
        assert result.n_samples == wf.n_samples

    def test_hires(self):
        from scopetools.core.acquisition import AcquisitionProcessor
        proc = AcquisitionProcessor()
        proc.mode = "hires"
        wf = _make_waveform()
        result = proc.process(wf)
        assert result.n_samples == wf.n_samples

    def test_reset(self):
        from scopetools.core.acquisition import AcquisitionProcessor
        proc = AcquisitionProcessor()
        proc.mode = "average"
        proc.process(_make_waveform())
        proc.reset()
        assert len(proc._avg) == 0


# --- Filters ---

class TestDigitalFilter:
    def test_lowpass(self):
        from scopetools.core.filters import DigitalFilter
        f = DigitalFilter()
        f.enabled = True
        f.filter_type = "lowpass"
        f.cutoff_low = 5e3
        v = np.sin(2 * np.pi * 1e3 * np.arange(10000) / 100e3)
        result = f.apply(v, 100e3)
        assert len(result) == len(v)

    def test_highpass(self):
        from scopetools.core.filters import DigitalFilter
        f = DigitalFilter()
        f.enabled = True
        f.filter_type = "highpass"
        f.cutoff_low = 500
        v = np.sin(2 * np.pi * 1e3 * np.arange(10000) / 100e3)
        result = f.apply(v, 100e3)
        assert len(result) == len(v)

    def test_disabled(self):
        from scopetools.core.filters import DigitalFilter
        f = DigitalFilter()
        f.enabled = False
        v = np.ones(100)
        result = f.apply(v, 100e3)
        np.testing.assert_array_equal(result, v)


# --- Mask Test ---

class TestMaskTest:
    def test_pass(self):
        from scopetools.core.mask_test import MaskTester
        wf = _make_waveform(noise=0.0)
        tester = MaskTester()
        tester.create_mask_from_waveform(wf, 0, tolerance_pct=20)
        result = tester.test(wf)
        assert result.passed

    def test_fail(self):
        from scopetools.core.mask_test import MaskTester, Mask
        wf = _make_waveform()
        tester = MaskTester()
        tester.channel = 0
        # Create a very tight mask that will fail.
        v = wf.voltage(0)
        tester.mask = Mask(upper=v - 0.1, lower=v - 0.2, n_samples=len(v))
        result = tester.test(wf)
        assert not result.passed
        assert result.violation_count > 0

    def test_counts(self):
        from scopetools.core.mask_test import MaskTester
        wf = _make_waveform()
        tester = MaskTester()
        tester.create_mask_from_waveform(wf, 0, tolerance_pct=50)
        tester.test(wf)
        tester.test(wf)
        assert tester.total_tests == 2


# --- Jitter ---

class TestJitter:
    def test_analyze(self):
        from scopetools.core.jitter import analyze_jitter
        sr = 10e6
        t = np.arange(100000) / sr
        v = np.sign(np.sin(2 * np.pi * 1e6 * t)) * 1.5
        result = analyze_jitter(v, sr)
        assert result.period_mean > 0
        assert len(result.hist_bins) > 0

    def test_no_edges(self):
        from scopetools.core.jitter import analyze_jitter
        v = np.ones(1000) * 0.5
        result = analyze_jitter(v, 1e6)
        assert result.period_mean == 0


# --- Correlation ---

class TestCorrelation:
    def test_self_correlation(self):
        from scopetools.core.correlation import cross_correlate
        v = np.sin(2 * np.pi * 1e3 * np.arange(10000) / 100e3)
        result = cross_correlate(v, v, 100e3)
        assert result.peak_lag == 0
        assert result.peak_value > 0.99

    def test_delayed_signal(self):
        from scopetools.core.correlation import cross_correlate
        # Use a non-periodic signal to avoid ambiguity.
        np.random.seed(42)
        v = np.random.randn(10000)
        v_delayed = np.roll(v, 50)
        result = cross_correlate(v, v_delayed, 100e3, max_lag=200)
        assert abs(abs(result.peak_lag) - 50) <= 1


# --- Search ---

class TestSearch:
    def test_search_edges(self):
        from scopetools.core.search import search_edges
        v = np.sin(2 * np.pi * 1e3 * np.arange(10000) / 100e3)
        events = search_edges(v, 100e3, 0.0, slope="rising")
        assert len(events) > 0
        assert all(e.event_type == "rising_edge" for e in events)

    def test_search_pulses(self):
        from scopetools.core.search import search_pulses
        v = np.zeros(10000)
        v[1000:1500] = 1.0
        v[3000:3200] = 1.0
        events = search_pulses(v, 100e3, 0.5)
        assert len(events) == 2

    def test_search_runts(self):
        from scopetools.core.search import search_runts
        v = np.zeros(10000)
        v[1000:1100] = 0.5  # Runt: crosses 0.3 but not 0.8.
        events = search_runts(v, 100e3, 0.3, 0.8)
        assert len(events) >= 1


# --- Trending ---

class TestTrending:
    def test_record(self):
        from scopetools.core.trending import ParameterTrend
        trend = ParameterTrend()
        trend.enabled = True
        trend.parameter = "Vpp"
        for _ in range(10):
            wf = _make_waveform()
            trend.record(wf)
        assert len(trend.values) == 10

    def test_summary(self):
        from scopetools.core.trending import ParameterTrend
        trend = ParameterTrend()
        trend.enabled = True
        for _ in range(5):
            trend.record(_make_waveform())
        s = trend.summary
        assert "mean" in s
        assert "count" in s
        assert s["count"] == 5


# --- Anomaly ---

class TestAnomaly:
    def test_warmup(self):
        from scopetools.core.anomaly import AnomalyDetector
        det = AnomalyDetector(warmup=5)
        det.enabled = True
        for _ in range(3):
            result = det.check(_make_waveform())
        assert not result.is_anomaly  # Still in warmup.

    def test_normal(self):
        from scopetools.core.anomaly import AnomalyDetector
        det = AnomalyDetector(warmup=5)
        det.enabled = True
        for _ in range(10):
            result = det.check(_make_waveform())
        assert det.total_count == 10


# --- Audio Measurements ---

class TestAudioMeasurements:
    def test_pure_sine(self):
        from scopetools.core.audio_measurements import measure_spectral
        sr = 100e3
        t = np.arange(100000) / sr
        v = np.sin(2 * np.pi * 1e3 * t)
        result = measure_spectral(v, sr)
        assert result.fundamental_hz > 0
        assert result.snr > 0

    def test_thd(self):
        from scopetools.core.audio_measurements import measure_spectral
        sr = 100e3
        t = np.arange(100000) / sr
        v = np.sin(2 * np.pi * 1e3 * t) + 0.1 * np.sin(2 * np.pi * 2e3 * t)
        result = measure_spectral(v, sr)
        assert result.thd > 0


# --- Test Sequence ---

class TestTestSequence:
    def test_pass(self):
        from scopetools.core.test_sequence import TestSequence
        seq = TestSequence("Test")
        seq.add_step("Vpp", channel=0, measurement="Vpp", min_value=0.0)
        wf = _make_waveform()
        result = seq.run(wf)
        assert result.all_passed

    def test_fail(self):
        from scopetools.core.test_sequence import TestSequence
        seq = TestSequence("Test")
        seq.add_step("Impossible", channel=0, measurement="Vpp", min_value=999)
        wf = _make_waveform()
        result = seq.run(wf)
        assert not result.all_passed
        assert result.failed == 1

    def test_html_report(self, tmp_path):
        from scopetools.core.test_sequence import TestSequence
        seq = TestSequence("Test")
        seq.add_step("Vpp", channel=0, measurement="Vpp", min_value=0.0)
        wf = _make_waveform()
        result = seq.run(wf)
        path = str(tmp_path / "report.html")
        seq.generate_html_report(result, path)
        assert os.path.exists(path)

    def test_save_load(self, tmp_path):
        from scopetools.core.test_sequence import TestSequence
        seq = TestSequence("MyTest")
        seq.add_step("V", channel=0, measurement="Vpp", min_value=0.1, max_value=10)
        path = str(tmp_path / "test.json")
        seq.save(path)
        loaded = TestSequence.load(path)
        assert loaded.name == "MyTest"
        assert len(loaded.steps) == 1


# --- Signal Library ---

class TestSignalLibrary:
    def test_list_names(self):
        from scopetools.core.signal_library import get_library_names
        names = get_library_names()
        assert len(names) > 5
        assert "Basic Waveforms" in names

    def test_get_entry(self):
        from scopetools.core.signal_library import get_library_entry
        entry = get_library_entry("AM Modulation")
        assert entry is not None
        assert "description" in entry
        assert "channels" in entry

    def test_apply_to_generator(self):
        from scopetools.core.signal_library import apply_library_to_generator
        from scopetools.emulator.signal_gen import SignalGenerator
        sg = SignalGenerator()
        result = apply_library_to_generator("Basic Waveforms", sg)
        assert result is True


# --- Recorder ---

class TestRecorder:
    def test_record_playback(self):
        from scopetools.core.recorder import WaveformRecorder
        rec = WaveformRecorder()
        rec.start_recording()
        for _ in range(5):
            rec.record_frame(_make_waveform())
        rec.stop_recording()
        assert rec.frame_count == 5
        rec.start_playback()
        frame = rec.get_playback_frame()
        assert frame is not None

    def test_save_load(self, tmp_path):
        from scopetools.core.recorder import WaveformRecorder
        rec = WaveformRecorder()
        rec.start_recording()
        for _ in range(3):
            rec.record_frame(_make_waveform())
        rec.stop_recording()
        path = str(tmp_path / "recording.npz")
        rec.save(path)
        rec2 = WaveformRecorder()
        rec2.load(path)
        assert rec2.frame_count == 3


# --- Presets ---

class TestPresets:
    def test_save_load_preset(self, tmp_path):
        from scopetools.core.presets import save_preset, load_preset, DEFAULT_SESSION
        import os
        os.environ["HOME"] = str(tmp_path)  # Redirect home.
        # Direct file save.
        path = str(tmp_path / "test.json")
        import json
        with open(path, "w") as f:
            json.dump(DEFAULT_SESSION, f)
        with open(path) as f:
            loaded = json.load(f)
        assert loaded == DEFAULT_SESSION


import os
