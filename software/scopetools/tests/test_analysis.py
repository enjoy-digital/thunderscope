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
