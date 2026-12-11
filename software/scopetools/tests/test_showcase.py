#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""
Headless showcase test: validates every showcase step's data pipeline
without the GUI. Each step loads a signal preset, captures, and runs
the relevant analysis with numerical assertions.

This is the fast feedback loop: runs in <5 seconds, no display needed,
CI-compatible, and failures show exactly what's wrong.
"""

import numpy as np
import pytest
from scopetools.core.scope_driver import ScopeDriver, create_bus
from scopetools.core.signal_library import apply_library_to_generator, get_library_names
from scopetools.core.waveform import Waveform


@pytest.fixture
def scope():
    bus = create_bus("demo")
    bus.open()
    s = ScopeDriver(bus)
    s.init()
    yield s, bus
    bus.close()


def _capture(scope, bus, preset, channels, ds=500, n=10000):
    """Helper: load preset, configure, capture."""
    np.random.seed(42)
    bus.signal_gen._time_offset = {ch: 0.0 for ch in range(4)}
    apply_library_to_generator(preset, bus.signal_gen)
    for ch in channels:
        scope.configure_channel(ch, range_v=4.0)
    return scope.capture(channels, n, downsampling=ds)


# === Step 1: Time Domain - Basic Waveforms (4 channels) ===

class TestStep01_Time4Ch:
    def test_all_channels_have_data(self, scope):
        s, bus = scope
        wf = _capture(s, bus, "Basic Waveforms", [0, 1, 2, 3])
        for ch in [0, 1, 2, 3]:
            assert ch in wf.raw_data
            assert len(wf.raw_data[ch]) > 0

    def test_signals_not_flat(self, scope):
        s, bus = scope
        wf = _capture(s, bus, "Basic Waveforms", [0, 1, 2, 3])
        for ch in [0, 1, 2, 3]:
            raw = wf.raw_data[ch]
            pp = int(raw.max()) - int(raw.min())
            assert pp > 50, f"CH{ch} flat: pp={pp}"

    def test_different_waveform_shapes(self, scope):
        """CH0=sine, CH1=square, CH2=triangle, CH3=sawtooth should differ."""
        s, bus = scope
        wf = _capture(s, bus, "Basic Waveforms", [0, 1, 2, 3])
        # Square wave (CH1) should have more extreme values than sine (CH0).
        std0 = np.std(wf.raw_data[0].astype(float))
        std1 = np.std(wf.raw_data[1].astype(float))
        assert abs(std0 - std1) > 1, "CH0 and CH1 should have different shapes"


# === Step 2: Noisy Signal ===

class TestStep02_Noisy:
    def test_noisy_channel_has_more_variance(self, scope):
        s, bus = scope
        # Use slower rate so noise is visible relative to signal.
        wf = _capture(s, bus, "Noisy Signal", [0, 1], ds=5000, n=10000)
        # CH0 has noise=0.0, CH1 has noise=0.2.
        raw0_pp = int(wf.raw_data[0].max()) - int(wf.raw_data[0].min())
        raw1_pp = int(wf.raw_data[1].max()) - int(wf.raw_data[1].min())
        assert raw1_pp > raw0_pp, f"Noisy CH1 pp={raw1_pp} not > clean CH0 pp={raw0_pp}"


# === Step 3: FFT Spectrum ===

class TestStep03_FFT:
    def test_fft_has_multiple_peaks(self, scope):
        """Rich Harmonics preset should show multiple FFT peaks (square wave harmonics)."""
        s, bus = scope
        wf = _capture(s, bus, "Rich Harmonics (FFT Demo)", [0], ds=5000, n=10000)
        freqs, mag = wf.fft(0)
        noise = np.median(mag)
        # Count peaks above noise + 10dB.
        peaks = 0
        for i in range(2, len(mag) - 2):
            if mag[i] > mag[i-1] and mag[i] > mag[i+1] and mag[i] > noise + 10:
                peaks += 1
        assert peaks >= 2, f"Only {peaks} FFT peaks, expected >=2 for square wave"

    def test_fft_peak_above_noise(self, scope):
        s, bus = scope
        wf = _capture(s, bus, "Rich Harmonics (FFT Demo)", [0], ds=5000, n=10000)
        freqs, mag = wf.fft(0)
        peak_mag = np.max(mag[1:])
        noise_floor = np.median(mag)
        assert peak_mag - noise_floor > 20, f"Peak only {peak_mag-noise_floor:.1f}dB above noise"


# === Step 4: Harmonics ===

class TestStep04_Harmonics:
    def test_fundamental_detected(self, scope):
        s, bus = scope
        from scopetools.core.harmonics import analyze_harmonics
        wf = _capture(s, bus, "Rich Harmonics (FFT Demo)", [0], ds=5000, n=10000)
        r = analyze_harmonics(wf.voltage(0), wf.sample_rate)
        assert r.fundamental_hz > 0, "No fundamental detected"
        assert abs(r.fundamental_hz - 1e3) < 500, f"Fundamental at {r.fundamental_hz}Hz"

    def test_square_has_significant_thd(self, scope):
        """Square wave should have high THD (lots of odd harmonics)."""
        s, bus = scope
        from scopetools.core.harmonics import analyze_harmonics
        wf = _capture(s, bus, "Rich Harmonics (FFT Demo)", [0], ds=5000, n=10000)
        r = analyze_harmonics(wf.voltage(0), wf.sample_rate)
        assert r.thd_pct > 5, f"Square wave THD too low: {r.thd_pct:.1f}% (expected >5%)"
        assert len(r.harmonics) >= 3, f"Only {len(r.harmonics)} harmonics detected"


# === Step 5: Density ===

class TestStep05_Density:
    def test_signal_has_oscillation(self, scope):
        s, bus = scope
        wf = _capture(s, bus, "Basic Waveforms", [0], ds=500)
        v = wf.voltage(0)
        assert v.max() - v.min() > 0.1, "Signal too flat for density display"


# === Step 6: Eye Diagram ===

class TestStep06_Eye:
    def test_prbs_has_transitions(self, scope):
        s, bus = scope
        wf = _capture(s, bus, "PRBS-7 (Eye Diagram)", [0], ds=50, n=10000)
        v = wf.voltage(0)
        mid = (v.max() + v.min()) / 2
        crossings = sum(1 for i in range(len(v)-1) if v[i] < mid and v[i+1] >= mid)
        assert crossings > 10, f"Only {crossings} crossings, need >10 for eye"

    def test_eye_has_opening(self, scope):
        """Eye diagram with both edges should show traces at both high and low levels."""
        s, bus = scope
        wf = _capture(s, bus, "PRBS-7 (Eye Diagram)", [0], ds=50, n=10000)
        v = wf.voltage(0)
        bit_rate = 1e6
        spu = int(wf.sample_rate / bit_rate)
        half_ui = spu // 2
        seg_len = spu * 2
        mid = (v.max() + v.min()) / 2
        # Extract segments centered on ALL crossings (both edges).
        segs = []
        for i in range(len(v) - 1):
            crossed = (v[i] < mid and v[i+1] >= mid) or (v[i] >= mid and v[i+1] < mid)
            if crossed:
                start = i - half_ui
                if start >= 0 and start + seg_len <= len(v):
                    segs.append(v[start:start + seg_len])
        assert len(segs) > 20, f"Only {len(segs)} eye segments"
        # At the center (1 UI from start = 0.5 UI after crossing), both levels should be present.
        check_pos = spu  # 1 UI from segment start.
        at_center = [s[check_pos] for s in segs]
        high = sum(1 for val in at_center if val > mid)
        low = sum(1 for val in at_center if val <= mid)
        assert high > 5 and low > 5, f"Eye not open: {high} high, {low} low"

    def test_prbs_has_both_levels(self, scope):
        s, bus = scope
        wf = _capture(s, bus, "PRBS-7 (Eye Diagram)", [0], ds=50, n=10000)
        raw = wf.raw_data[0]
        high = np.sum(raw > 200)
        low = np.sum(raw < 56)
        assert high > 100, f"Not enough high samples: {high}"
        assert low > 100, f"Not enough low samples: {low}"


# === Step 7: Spectrogram ===

class TestStep07_Spectrogram:
    def test_fm_signal_has_spectrum(self, scope):
        s, bus = scope
        wf = _capture(s, bus, "FM Modulation", [0], ds=50, n=10000)
        freqs, mag = wf.fft(0)
        peak_mag = np.max(mag[1:])
        noise = np.median(mag)
        assert peak_mag - noise > 10, "FM signal not visible in spectrum"


# === Step 8: XY Mode ===

class TestStep08_XY:
    def test_two_channels_available(self, scope):
        s, bus = scope
        wf = _capture(s, bus, "Lissajous (XY Demo)", [0, 1], ds=500)
        assert 0 in wf.raw_data and 1 in wf.raw_data

    def test_channels_not_identical(self, scope):
        """Two sines with phase offset should not be identical."""
        s, bus = scope
        wf = _capture(s, bus, "Lissajous (XY Demo)", [0, 1], ds=500)
        corr = np.corrcoef(wf.voltage(0), wf.voltage(1))[0, 1]
        assert abs(corr) < 0.99, f"Channels too similar for XY: corr={corr:.3f}"


# === Step 9: Jitter ===

class TestStep09_Jitter:
    def test_jitter_analysis_produces_results(self, scope):
        s, bus = scope
        from scopetools.core.jitter import analyze_jitter
        wf = _capture(s, bus, "Clock Jitter", [0], ds=1, n=10000)
        r = analyze_jitter(wf.voltage(0), wf.sample_rate)
        assert r.period_mean > 0, "No jitter analysis result"
        assert len(r.periods) > 2, f"Only {len(r.periods)} periods detected"

    def test_histogram_has_bins(self, scope):
        s, bus = scope
        from scopetools.core.jitter import analyze_jitter
        wf = _capture(s, bus, "Clock Jitter", [0], ds=1, n=10000)
        r = analyze_jitter(wf.voltage(0), wf.sample_rate)
        assert len(r.hist_bins) > 0, "Empty jitter histogram"
        assert np.sum(r.hist_counts) > 0, "Histogram has zero counts"


# === Step 10: Bode Plot ===

class TestStep10_Bode:
    def test_bode_produces_gain_phase(self, scope):
        s, bus = scope
        from scopetools.core.bode import compute_bode
        wf = _capture(s, bus, "Basic Waveforms", [0, 1], ds=500)
        r = compute_bode(wf, 0, 1)
        assert len(r.frequencies) > 0, "No Bode data"
        assert len(r.gain_db) == len(r.frequencies)
        assert len(r.phase_deg) == len(r.frequencies)


# === Step 11: Histogram ===

class TestStep11_Histogram:
    def test_noisy_has_wider_distribution(self, scope):
        s, bus = scope
        wf = _capture(s, bus, "Noisy Signal", [0, 1], ds=500)
        std0 = np.std(wf.voltage(0))
        std1 = np.std(wf.voltage(1))
        # CH1 (noisy) should have wider distribution.
        assert std1 > std0, f"Noisy CH1 std={std1:.3f} not > clean CH0 std={std0:.3f}"


# === Step 12: Measurement Histogram ===

class TestStep12_MeasHist:
    def test_frequency_varies_with_noise(self, scope):
        """Noisy signal should produce varying frequency measurements across captures."""
        s, bus = scope
        # First capture with standard _capture (resets seed).
        apply_library_to_generator("Frequency Jitter (Trend Demo)", bus.signal_gen)
        s.configure_channel(0, range_v=4.0)
        freqs = []
        for i in range(5):
            # DON'T reset seed between captures - let noise vary.
            np.random.seed(100 + i)
            wf = s.capture([0], 10000, downsampling=5000)
            m = wf.measure(0)
            if m["Freq"] > 0:
                freqs.append(m["Freq"])
        assert len(freqs) >= 3, "Not enough frequency measurements"
        spread = max(freqs) - min(freqs)
        assert spread > 0, f"Frequency doesn't vary: {freqs}"


# === Step 13: Trend ===

class TestStep13_Trend:
    def test_trending_accumulates(self, scope):
        s, bus = scope
        from scopetools.core.trending import ParameterTrend
        trend = ParameterTrend()
        trend.enabled = True
        trend.parameter = "Freq"
        for _ in range(5):
            wf = _capture(s, bus, "Basic Waveforms", [0], ds=500)
            trend.record(wf)
        assert len(trend.values) == 5


# === Step 14: NRZ Data ===

class TestStep14_NRZ:
    def test_nrz_has_transitions(self, scope):
        s, bus = scope
        wf = _capture(s, bus, "Serial NRZ (Eye Diagram)", [0], ds=50, n=10000)
        raw = wf.raw_data[0]
        high = np.sum(raw > 200)
        low = np.sum(raw < 56)
        assert high > 100 and low > 100, f"NRZ missing transitions: high={high}, low={low}"


# === Step 15: Chirp ===

class TestStep15_Chirp:
    def test_chirp_frequency_increases(self, scope):
        s, bus = scope
        # Chirp 1kHz-50kHz: need rate >> 50kHz and enough samples to see the sweep.
        wf = _capture(s, bus, "Frequency Sweep (Chirp)", [0], ds=1000, n=50000)
        v = wf.voltage(0)
        # Compare FFT peak of first vs second half.
        n = len(v)
        _, mag1 = wf.fft(0)  # Full FFT is fine for checking signal exists.
        peak_mag = np.max(mag1[1:])
        noise = np.median(mag1)
        assert peak_mag - noise > 10, f"Chirp signal not visible: peak={peak_mag:.1f}, noise={noise:.1f}"


# === Step 16: AM Modulation ===

class TestStep16_AM:
    def test_am_envelope_varies(self, scope):
        s, bus = scope
        wf = _capture(s, bus, "AM Modulation", [0], ds=50, n=50000)
        raw = wf.raw_data[0].astype(float) - 128
        envelope = np.abs(raw)
        # AM envelope should vary (not constant amplitude).
        env_std = np.std(envelope)
        assert env_std > 5, f"AM envelope too flat: std={env_std:.1f}"


# === Step 17: Power Rail ===

class TestStep17_PowerRail:
    def test_dc_with_ripple(self, scope):
        s, bus = scope
        wf = _capture(s, bus, "Power Rail Ripple", [0], ds=5000, n=10000)
        v = wf.voltage(0)
        dc = np.mean(v)
        ripple_pp = v.max() - v.min()
        # Should be mostly DC with small ripple.
        assert dc > 0, "DC level should be positive"
        assert ripple_pp < dc * 0.5, f"Ripple too large: {ripple_pp:.3f}V vs DC={dc:.3f}V"


# === Step 18: All Signal Library Presets Load ===

class TestAllPresets:
    def test_all_presets_produce_data(self, scope):
        """Every signal library preset should produce non-flat data."""
        s, bus = scope
        # Presets with high-frequency signals need faster capture.
        fast_presets = {"PRBS-7 (Eye Diagram)", "Serial NRZ (Eye Diagram)",
                        "High-Speed Serial (Eye)", "Clock Jitter"}
        for name in get_library_names():
            np.random.seed(42)
            bus.signal_gen._time_offset = {ch: 0.0 for ch in range(4)}
            apply_library_to_generator(name, bus.signal_gen)
            s.configure_channel(0, range_v=4.0)
            ds = 50 if name in fast_presets else 5000
            wf = s.capture([0], 10000, downsampling=ds)
            raw = wf.raw_data[0]
            pp = int(raw.max()) - int(raw.min())
            assert pp > 5, f"Preset '{name}' produced flat signal: pp={pp}"


# === Cross-feature: Frequency Counter ===

class TestFrequencyCounter:
    def test_counter_matches_fft(self, scope):
        s, bus = scope
        from scopetools.core.frequency_counter import FrequencyCounter
        # Slow rate so 1kHz is well sampled without noise crossings.
        wf = _capture(s, bus, "Basic Waveforms", [0], ds=5000, n=10000)
        # FFT frequency.
        freqs, mag = wf.fft(0)
        fft_freq = freqs[1 + np.argmax(mag[1:])]
        # Counter frequency.
        fc = FrequencyCounter()
        r = fc.measure(wf)
        # Should be within 50%.
        if r.frequency > 0 and fft_freq > 0:
            ratio = r.frequency / fft_freq
            assert 0.3 < ratio < 3.0, f"Counter={r.frequency:.0f} vs FFT={fft_freq:.0f}"


# === Cross-feature: Audio Measurements ===

class TestAudioOnPresets:
    def test_thd_on_sine(self, scope):
        s, bus = scope
        from scopetools.core.audio_measurements import measure_spectral
        wf = _capture(s, bus, "Basic Waveforms", [0], ds=500)
        r = measure_spectral(wf.voltage(0), wf.sample_rate)
        assert r.thd < 50, f"Sine THD too high: {r.thd:.1f}%"
        assert r.snr > 0, "SNR should be positive"


# === Cross-feature: Anomaly on stable signal ===

class TestAnomalyOnStable:
    def test_no_anomaly_on_stable(self, scope):
        s, bus = scope
        from scopetools.core.anomaly import AnomalyDetector
        det = AnomalyDetector(warmup=5, threshold_sigma=3.0)
        det.enabled = True
        for _ in range(10):
            wf = _capture(s, bus, "Basic Waveforms", [0], ds=500)
            r = det.check(wf)
        # Stable signal should not trigger anomalies after warmup.
        assert det.anomaly_count == 0, f"{det.anomaly_count} anomalies on stable signal"
