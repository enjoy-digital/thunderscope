#!/usr/bin/env python3

# Tests of the digital filters, of the harmonics analysis, of the spectrogram and of the correlation
# (scopetools.core.filters/harmonics/spectrogram/correlation), and of their panels/plots in a bare
# Dear PyGui context (skipped without display). The accuracy checked is stated in each test.

import json
import os
import time

import numpy as np
import pytest

from scopetools.core.device import open_device, TriggerConfig
from scopetools.core.waveform import Waveform, ChannelInfo
from scopetools.core import filters
from scopetools.core.filters import (design_fir, fir_filter, filter_waveform, frequency_response,
    fast_fft_length, DigitalFilter)
from scopetools.core.harmonics import analyze_harmonics, analyze_waveform, fold_frequency
from scopetools.core.audio_measurements import measure_spectral
from scopetools.core.spectrogram import spectrogram, spectrogram_waveform, auto_fft_size
from scopetools.core.correlation import measure_delay, cross_correlation, correlate_waveform

FS = 1e9  # Sample rate of most of the synthesized signals.


def _time(n, fs=FS):
    return np.arange(n)/fs


def _waveform(volts, fs=FS, range_v=4.0, **kwargs):
    """8-bit waveform from {ch: volts}, on a range that is not reached (not clipped)."""
    return Waveform.from_volts(volts, sample_rate=fs, range_v=range_v, **kwargs)


def _hires(volts, fs=FS, range_v=4.0, offset_v=0.0, **kwargs):
    """Waveform with int16 codes (256 per ADC code), as the high-resolution mode of the device."""
    res = range_v/65536
    raw = {ch: np.clip(np.round((np.asarray(v) - offset_v)/res), -32768, 32767).astype(np.int16)
        for ch, v in volts.items()}
    channels = {ch: ChannelInfo(index=ch, range_v=range_v, resolution=res, offset_v=offset_v) for ch in volts}
    return Waveform(channels=channels, raw_data=raw, sample_rate=fs, mode="hires", **kwargs)


def _device(name, **kwargs):
    try:
        return open_device(name, **kwargs)
    except (ImportError, OSError) as e:
        pytest.skip(f"device not available: {e}")


def _sim_capture(n=20000, rate=250e6, mode="sample", channels=(0, 1)):
    """Simulated board: 1MHz sine on CH1, 2MHz square on CH2 (0.6Vpp), range 1V."""
    scope = _device("sim")
    try:
        for ch in channels:
            scope.configure_channel(ch, range_v=1.0, coupling="dc", offset_v=0.0)
        return scope.capture(list(channels), n, samplerate=rate, mode=mode,
            trigger=TriggerConfig(source=0, level=0.0, position=0.5))
    finally:
        scope.close()


# Filters ------------------------------------------------------------------------------------------

def _bands(design):
    """(pass-band mask, stop-band mask, frequencies, gain) of a design, from its specification."""
    f, h = frequency_response(design.taps, design.sample_rate, 1 << 15)
    lo, hi, tw = design.cutoff_hz, design.cutoff_high_hz, design.transition_hz/2
    if design.kind == "lowpass":
        pb, sb = f <= lo - tw, f >= lo + tw
    elif design.kind == "highpass":
        pb, sb = f >= lo + tw, f <= lo - tw
    elif design.kind == "bandpass":
        pb, sb = (f >= lo + tw) & (f <= hi - tw), (f <= lo - tw) | (f >= hi + tw)
    else:
        pb, sb = (f <= lo - tw) | (f >= hi + tw), (f >= lo + tw) & (f <= hi - tw)
    return pb, sb, f, h


@pytest.mark.parametrize("kind", filters.KINDS)
@pytest.mark.parametrize("attenuation", [40.0, 60.0, 80.0])
def test_filter_design_meets_specification(kind, attenuation):
    # Stop-band within 2dB of the attenuation asked (Kaiser's formulas are empirical), pass-band
    # ripple of the same level, -6dB (gain 0.5 +/- 0.01) at the cutoffs.
    d = design_fir(kind, FS, 50e6, 120e6, attenuation_db=attenuation)
    assert d.n_taps % 2 == 1 and np.allclose(d.taps, d.taps[::-1], atol=1e-15)
    assert d.transition_hz == pytest.approx(10e6) and not d.widened
    pb, sb, f, h = _bands(d)
    assert pb.any() and sb.any()
    assert 20*np.log10(np.max(np.abs(h[sb]))) <= -(attenuation - 2.0)
    assert np.max(np.abs(h[pb] - 1.0)) <= 10**(-(attenuation - 2.0)/20)
    assert np.interp(50e6, f, h) == pytest.approx(0.5, abs=0.01)
    if kind in ("bandpass", "bandstop"):
        assert np.interp(120e6, f, h) == pytest.approx(0.5, abs=0.01)
    # Gain at DC: exact.
    assert np.sum(d.taps) == pytest.approx(1.0 if kind in ("lowpass", "bandstop") else 0.0, abs=1e-12)


def test_filter_design_validation():
    with pytest.raises(ValueError, match="Nyquist"):
        design_fir("lowpass", 1e6, 500e3)
    with pytest.raises(ValueError, match="Nyquist"):
        design_fir("bandpass", 1e6, 100e3, 600e3)
    for cutoff in (0.0, -1.0, float("nan"), None):
        with pytest.raises(ValueError):
            design_fir("highpass", 1e6, cutoff)
    with pytest.raises(ValueError, match="above"):
        design_fir("bandstop", 1e6, 200e3, 100e3)
    with pytest.raises(ValueError):
        design_fir("bandpass", 1e6, 100e3)          # No high cutoff.
    with pytest.raises(ValueError, match="unknown"):
        design_fir("notch", 1e6, 100e3)
    with pytest.raises(ValueError, match="too wide"):
        design_fir("lowpass", 1e6, 10e3, transition_hz=30e3)
    with pytest.raises(ValueError):
        design_fir("lowpass", 1e6, 10e3, attenuation_db=300)
    with pytest.raises(ValueError):
        design_fir("lowpass", 0.0, 10e3)


def test_filter_design_limited_by_the_record():
    # 1kHz at 1MSa/s needs 18101 taps; with 2001 taps allowed the transition is widened and reported.
    full = design_fir("lowpass", 1e6, 1e3)
    assert full.n_taps > 2001 and full.transition_hz == pytest.approx(200.0)
    d = design_fir("lowpass", 1e6, 1e3, max_taps=2001)
    assert d.widened and d.n_taps == 2001 and 1500 < d.transition_hz < 2000
    pb, sb, f, h = _bands(d)
    assert 20*np.log10(np.max(np.abs(h[sb]))) <= -58.0
    # With 201 taps the transition (18kHz) does not fit around a cutoff of 1kHz: error, not a filter
    # that does something else than what is displayed.
    with pytest.raises(ValueError, match="longer record"):
        design_fir("lowpass", 1e6, 1e3, max_taps=201)


def test_fast_fft_length():
    for n in (1, 17, 1000, 1023, 1025, 100003, 1000003, 1 << 20):
        m = fast_fft_length(n)
        assert n <= m <= 1.125*n + 1
        for factor in (2, 3, 5):
            while m % factor == 0:
                m //= factor
        assert m == 1 or n <= 64


def test_fir_filter_is_the_convolution_without_delay():
    rng = np.random.default_rng(0)
    x   = rng.standard_normal(3000)
    d   = design_fir("bandpass", FS, 50e6, 120e6)
    half = d.edge_samples
    extended = np.concatenate((2*x[0] - x[half:0:-1], x, 2*x[-1] - x[-2:-half - 2:-1]))
    assert np.allclose(fir_filter(x, d.taps), np.convolve(extended, d.taps, "valid"), atol=1e-12)
    # More taps than samples, one sample, no sample.
    long = design_fir("lowpass", FS, 1e6)
    assert long.n_taps > 2*100 and fir_filter(x[:100], long.taps).shape == (100,)
    assert fir_filter(x[:1], d.taps).shape == (1,) and fir_filter(x[:0], d.taps).shape == (0,)


def test_filter_zero_phase_and_gain():
    # Sine in the pass-band: amplitude within 0.2%, phase within 0.001 rad (no delay).
    # Sine in the stop-band: under -58dB.
    n, t = 20000, _time(20000)
    d    = design_fir("lowpass", FS, 50e6)
    mid  = slice(d.edge_samples, n - d.edge_samples)
    x    = np.cos(2*np.pi*20.123e6*t + 0.4)
    y    = fir_filter(x, d.taps)
    ref  = np.exp(-1j*(2*np.pi*20.123e6*t + 0.4))
    gain = 2*np.mean(y[mid]*ref[mid])
    assert abs(gain) == pytest.approx(1.0, abs=2e-3) and abs(np.angle(gain)) < 1e-3
    y = fir_filter(np.cos(2*np.pi*80.3e6*t), d.taps)
    assert np.max(np.abs(y[mid])) < 10**(-58/20)
    # An edge stays where it is: 50% crossing of a filtered step within 0.01 sample.
    step = (np.arange(n) >= 10000).astype(float)
    y    = fir_filter(step, d.taps)
    i    = int(np.argmax(y >= 0.5))
    crossing = i - 1 + (0.5 - y[i - 1])/(y[i] - y[i - 1])
    assert crossing == pytest.approx(9999.5, abs=0.01)


def test_filter_edges():
    # Low-pass: a constant and a ramp come out unchanged up to the ends of the record (1e-9).
    d    = design_fir("lowpass", FS, 20e6)
    ramp = 0.3 + 1e-4*np.arange(5000)
    assert np.allclose(fir_filter(np.full(5000, 1.5), d.taps), 1.5, atol=1e-9)
    assert np.allclose(fir_filter(ramp, d.taps), ramp, atol=1e-9)
    # High-pass: a constant is removed up to the ends (no step response at the ends).
    d = design_fir("highpass", FS, 20e6)
    assert np.max(np.abs(fir_filter(np.full(5000, 1.5), d.taps))) < 1e-9
    # Pass-band sine not starting at zero: the error at the ends stays under 15% of the amplitude
    # (extrapolated samples) and is under 0.2% past edge_samples.
    d = design_fir("lowpass", FS, 50e6)
    x = np.cos(2*np.pi*5.3e6*_time(5000) + 1.0)
    e = np.abs(fir_filter(x, d.taps) - x)
    assert np.max(e) < 0.15 and np.max(e[d.edge_samples:-d.edge_samples]) < 2e-3


def test_filter_waveform_keeps_resolution_and_metadata():
    # 8-bit record of a 1MHz sine with wide-band noise: after a 5MHz low-pass the result is closer
    # to the sine than the ADC resolution allows (error < 0.2 LSB RMS): nothing was re-quantized.
    rng = np.random.default_rng(1)
    n, t = 20000, _time(20000)
    sine = 0.5*np.sin(2*np.pi*1e6*t)
    w    = _waveform({0: sine + 0.02*rng.standard_normal(n)}, trigger_index=10000, trigger_fraction=0.25)
    lsb  = w.channels[0].resolution
    f, d = filter_waveform(w, "lowpass", 5e6)
    mid  = slice(d.edge_samples, n - d.edge_samples)
    assert f is not w and f.raw_data[0].dtype == np.float64
    assert np.std((w.voltage(0) - sine)[mid]) > 1.2*lsb
    assert np.std((f.voltage(0) - sine)[mid]) < 0.2*lsb
    assert not np.allclose(f.raw_data[0], np.round(f.raw_data[0]))
    # Same timing, same trigger, same scaling; the input is not modified.
    assert (f.sample_rate, f.n_samples, f.trigger_index, f.trigger_fraction, f.mode) == \
        (w.sample_rate, w.n_samples, 10000, 0.25, "sample")
    assert f.trigger_time == w.trigger_time and f.channels == w.channels and f.timestamp == w.timestamp
    assert w.raw_data[0].dtype == np.int8
    assert f.measure(0)["Freq"] == pytest.approx(1e6, rel=1e-3) and not f.clipped(0)


def test_filter_waveform_offset_channels_modes():
    n, t = 8000, _time(8000)
    v = {ch: 1.0 + 0.2*np.sin(2*np.pi*(ch + 1)*2e6*t) for ch in range(4)}
    w = _hires(v, offset_v=1.0, trigger_index=None)          # int16 codes around an offset of 1V.
    assert w.raw_data[0].dtype == np.int16
    # Low-pass: the level (1V) is kept, 4 channels.
    f, d = filter_waveform(w, "lowpass", 30e6)
    assert f.channel_list == [0, 1, 2, 3] and f.mode == "hires" and f.trigger_index is None
    for ch in range(4):
        assert np.allclose(f.voltage(ch), w.voltage(ch), atol=2e-3)
    # High-pass: the offset is removed (mean of the volts 0 within 1mV), the sine is kept.
    f, d = filter_waveform(w, "highpass", 1e6)
    mid  = slice(d.edge_samples, n - d.edge_samples)
    assert abs(np.mean(f.voltage(3)[mid])) < 1e-3
    assert np.std(f.voltage(3)[mid]) == pytest.approx(0.2/np.sqrt(2), rel=0.01)
    # Band-pass around the signal of channel 1 (4MHz) only: the other channels are passed as they are.
    f, d = filter_waveform(w, "bandpass", 3e6, 5e6, channels=[1])
    assert f.raw_data[0] is w.raw_data[0] and f.raw_data[1] is not w.raw_data[1]
    assert np.std(f.voltage(1)[d.edge_samples:-d.edge_samples]) == pytest.approx(0.2/np.sqrt(2), rel=0.01)
    # Band-stop on the signal of channel 0 (2MHz): more than 50dB under, the level is kept.
    f, d = filter_waveform(w, "bandstop", 1e6, 4e6, channels=[0])
    mid  = slice(d.edge_samples, n - d.edge_samples)
    assert np.std(f.voltage(0)[mid]) < 0.2/np.sqrt(2)*10**(-50/20)
    assert np.mean(f.voltage(0)[mid]) == pytest.approx(1.0, abs=1e-3)
    # One channel.
    f, d = filter_waveform(_waveform({2: v[2]}), "lowpass", 30e6)
    assert f.channel_list == [2]


def test_filter_waveform_rejects():
    t = _time(4000)
    w = _waveform({0: np.sin(2*np.pi*1e6*t)})
    with pytest.raises(ValueError, match="peak"):
        filter_waveform(w.replace(w.raw_data, mode="peak"), "lowpass", 10e6)
    with pytest.raises(ValueError, match="short"):
        filter_waveform(_waveform({0: np.zeros(8)}), "lowpass", 10e6)
    with pytest.raises(ValueError, match="Nyquist"):
        filter_waveform(w, "lowpass", 600e6)
    with pytest.raises(ValueError, match="longer record"):
        filter_waveform(w, "highpass", 10e3)           # 10kHz with 4us of signal.
    with pytest.raises(ValueError, match="sample rate"):
        filter_waveform(w, "lowpass", 10e6, design=design_fir("lowpass", 2e9, 10e6))
    # DC and clipped records are filtered like the others.
    f, d = filter_waveform(_waveform({0: np.full(4000, 0.7)}), "lowpass", 10e6)
    assert np.allclose(f.voltage(0), f.voltage(0)[0])
    clipped = Waveform.from_volts({0: 3*np.sin(2*np.pi*1e6*t)}, FS, range_v=4.0)
    assert clipped.clipped(0)
    f, d = filter_waveform(clipped, "lowpass", 2e6)
    assert np.max(np.abs(f.voltage(0))) > 2.0            # Overshoot above the ADC range: not limited.


def test_digital_filter_object():
    t = _time(4000)
    w = _waveform({0: np.sin(2*np.pi*1e6*t)})
    f = DigitalFilter()
    assert f.apply(w) is w                               # Disabled: same object.
    f.enabled, f.cutoff_hz = True, 20e6
    out    = f.apply(w)
    design = f.design
    assert out is not w and f.apply(w) is not w and f.design is design   # Design kept.
    f.cutoff_hz = 30e6
    f.apply(w)
    assert f.design is not design and f.design.cutoff_hz == 30e6
    f.cutoff_hz = 2e9
    with pytest.raises(ValueError):
        f.apply(w)
    f.cutoff_hz = 30e6
    with pytest.raises(ValueError):
        f.apply(w.replace(w.raw_data, mode="peak"))


def test_filter_cost_1m_samples():
    # 4 channels of 1M samples: under 3s in all (about 0.15s per channel measured).
    rng = np.random.default_rng(2)
    raw = {ch: rng.integers(-100, 100, 1000003).astype(np.int8) for ch in range(4)}
    w   = Waveform(channels={ch: ChannelInfo(index=ch) for ch in range(4)}, raw_data=raw, sample_rate=FS)
    start = time.perf_counter()
    f, d  = filter_waveform(w, "lowpass", 1e6)
    assert time.perf_counter() - start < 3.0
    assert d.n_taps > 10000 and f.n_samples == 1000003


@pytest.mark.parametrize("mode,rate", [("sample", 250e6), ("hires", 62.5e6)])
def test_filter_sim_device(mode, rate):
    w = _sim_capture(mode=mode, rate=rate)
    # Band-stop on the 1MHz sine of CH1: more than 40dB under.
    f, d = filter_waveform(w, "bandstop", 0.5e6, 2e6)
    mid  = slice(d.edge_samples, w.n_samples - d.edge_samples)
    assert np.std(f.voltage(0)[mid]) < 0.01*np.std(w.voltage(0))
    # Low-pass at 3MHz on the 2MHz square of CH2: a sine is left (THD from -7dBc to under -60dBc).
    assert analyze_waveform(w, 1).thd_db > -10.0
    f, d = filter_waveform(w, "lowpass", 3e6)
    r = analyze_waveform(f, 1)
    assert r.valid and r.thd_db < -60.0 and r.fundamental_hz == pytest.approx(2e6, rel=1e-4)
    assert f.trigger_index == w.trigger_index


def test_filter_demo_device():
    scope = _device("demo", signal_configs={0: {"type": "sine", "freq": 1e5, "amp": 0.5, "offset": 0.0, "noise": 0.05}})
    scope.configure_channel(0, range_v=2.0)
    w = scope.capture([0], 20000, samplerate=25e6)
    scope.close()
    f, d = filter_waveform(w, "lowpass", 5e5)
    assert analyze_waveform(f, 0).snr_db > analyze_waveform(w, 0).snr_db + 10.0   # 12.5MHz -> 0.5MHz of noise.


# Harmonics ----------------------------------------------------------------------------------------

def _tones(n, f0, levels_dbc=None, phases_deg=None, noise=0.0, fs=FS, amplitude=1.0, phase=0.3, seed=0):
    """Cosine of frequency f0 with harmonics {number: dBc} ({number: phase against the fundamental})."""
    arg = 2*np.pi*f0*_time(n, fs) + phase
    v   = np.cos(arg)
    for h, level in (levels_dbc or {}).items():
        v = v + 10**(level/20)*np.cos(h*arg + np.radians((phases_deg or {}).get(h, 0.0)))
    return amplitude*(v + noise*np.random.default_rng(seed).standard_normal(n))


@pytest.mark.parametrize("window", ["blackmanharris", "blackman", "hann"])
@pytest.mark.parametrize("f0", [10e6, 10.0371e6, 33.33e6, 123.456e6])
@pytest.mark.parametrize("bits", [8, 16])
def test_harmonics_known_levels(window, f0, bits):
    # H2 at -40dBc, H3 at -50dBc and H5 at -60dBc on a sine of 1.9V, coherent (10MHz: 400 periods)
    # or not, on a 4V range:
    # - 8-bit samples with a noise of half an LSB (as an ADC has: without it, the quantization makes
    #   harmonics of its own around -60dBc): H2, H3 within 0.5dB, H5 (0.1 LSB) within 1.5dB.
    # - 16-bit samples (high-resolution mode): all within 0.3dB, phases within 3 degrees.
    # Frequency within 0.002 bin, amplitude within 0.5%, THD within 0.3dB.
    n = 40000
    v = _tones(n, f0, {2: -40, 3: -50, 5: -60}, {2: 30, 3: -100, 5: 170}, amplitude=1.9,
        noise=4e-3 if bits == 8 else 1e-4)
    w = _waveform({0: v}) if bits == 8 else _hires({0: v})
    r = analyze_waveform(w, 0, n_harmonics=6, window=window)
    assert r.valid and r.reason == "" and r.window == window
    assert abs(r.fundamental_hz - f0) < 0.002*FS/n
    assert r.periods == pytest.approx(f0*n/FS, abs=0.002)
    assert r.fundamental_vrms == pytest.approx(1.9/np.sqrt(2), rel=5e-3)
    h = {x.number: x for x in r.harmonics}
    assert sorted(h) == [1, 2, 3, 4, 5, 6] and h[1].level_dbc == 0.0
    tolerance_db  = {8: {2: 0.5, 3: 0.5, 5: 1.5}, 16: {2: 0.3, 3: 0.3, 5: 0.3}}[bits]
    tolerance_deg = {8: {2: 3.0, 3: 5.0, 5: 12.0}, 16: {2: 3.0, 3: 3.0, 5: 3.0}}[bits]
    for number, level, phase in ((2, -40, 30), (3, -50, -100), (5, -60, 170)):
        assert h[number].detected and not h[number].hidden and h[number].aliased == (number*f0 > FS/2)
        assert h[number].level_dbc == pytest.approx(level, abs=tolerance_db[number])
        assert abs((h[number].phase_deg - phase + 180) % 360 - 180) < tolerance_deg[number]
        assert h[number].frequency_hz == pytest.approx(number*f0, rel=1e-5)
        assert h[number].alias_hz == pytest.approx(fold_frequency(number*f0, FS)[0], rel=1e-5)
        assert h[number].vrms == pytest.approx(r.fundamental_vrms*10**(h[number].level_dbc/20), rel=1e-6)
    assert h[4].level_dbc < -65 and h[6].level_dbc < -65
    assert r.thd_db == pytest.approx(10*np.log10(1e-4 + 1e-5 + 1e-6), abs=0.3)
    assert r.thd_pct == pytest.approx(100*10**(r.thd_db/20), rel=1e-9)
    assert r.sfdr_db == pytest.approx(40.0, abs=0.3)               # Largest spur: H2.
    assert r.spur_hz == pytest.approx(2*f0, abs=FS/n)


def test_harmonics_noise_ratios():
    # Sine of 1V with a white noise of 5mV RMS (float samples): SNR = 43.0dB, and H3 at -40dBc.
    # SNR, SINAD, THD+N within 0.3dB of the theory (64 periods to 12345.6 periods, with a DC offset).
    for n, f0 in ((16384, 3.9e6), (100000, 123.456e6)):
        v = _tones(n, f0, {3: -40}, noise=5e-3) + 0.8
        r = analyze_harmonics(v, FS, 5)
        snr = 10*np.log10(0.5/25e-6)
        sinad = -10*np.log10(25e-6/0.5 + 1e-4)
        assert r.snr_db == pytest.approx(snr, abs=0.3)
        assert r.noise_vrms == pytest.approx(5e-3, rel=0.03)
        assert r.sinad_db == pytest.approx(sinad, abs=0.3) and r.thdn_db == pytest.approx(-sinad, abs=0.3)
        assert r.enob_bits == pytest.approx((sinad - 1.76)/6.02, abs=0.05)
        assert r.thd_db == pytest.approx(-40.0, abs=0.3)
    # A spur that is not a harmonic is noise for the SNR, and the largest tone for the SFDR (within 0.2dB).
    n = 20000
    v = _tones(n, 20.01e6, {2: -60}, noise=1e-4) + 10**(-45/20)*np.cos(2*np.pi*71.7e6*_time(n))
    r = analyze_harmonics(v, FS, 5)
    assert r.sfdr_db == pytest.approx(45.0, abs=0.2) and r.spur_hz == pytest.approx(71.7e6, abs=FS/n)
    assert r.snr_db == pytest.approx(45.0, abs=0.3) and r.thd_db == pytest.approx(-60.0, abs=0.3)
    # 8-bit quantization of a full-scale sine, alone: SINAD = 6.02*8 + 1.76 = 49.9dB within 1dB,
    # ENOB = 8 bits within 0.2 bit.
    w = Waveform.from_volts({0: 1.99*np.cos(2*np.pi*10.0371e6*_time(50000) + 1)}, FS, range_v=4.0)
    r = analyze_waveform(w, 0)
    assert r.sinad_db == pytest.approx(49.9, abs=1.0) and r.enob_bits == pytest.approx(8.0, abs=0.2)


def test_harmonics_folded_above_nyquist():
    # Fundamental at 0.2113 fs: H3 (0.634 fs) is measured at 0.366 fs, H4 at 0.155 fs, H5 at 0.0565 fs.
    n, f0 = 20000, 211.3e6
    v = _tones(n, f0, {2: -30, 3: -40, 4: -45, 5: -50}, {3: 60, 4: -45, 5: 120}, noise=1e-3)
    r = analyze_harmonics(v, FS, 5)
    h = {x.number: x for x in r.harmonics}
    assert [h[i].aliased for i in (1, 2, 3, 4, 5)] == [False, False, True, True, True]
    assert h[3].alias_hz == pytest.approx(FS - 3*f0, abs=1e4) and h[3].frequency_hz == pytest.approx(3*f0, rel=1e-6)
    assert h[4].alias_hz == pytest.approx(FS - 4*f0, abs=1e4)
    assert h[5].alias_hz == pytest.approx(5*f0 - FS, abs=1e4)
    for number, level in ((2, -30), (3, -40), (4, -45), (5, -50)):
        assert h[number].level_dbc == pytest.approx(level, abs=0.5) and h[number].detected
    # Phases through the folding (H3, H4: mirrored spectrum; H5: not mirrored), within 5 degrees.
    for number, phase in ((3, 60), (4, -45), (5, 120)):
        assert abs((h[number].phase_deg - phase + 180) % 360 - 180) < 5.0
    assert r.thd_db == pytest.approx(10*np.log10(1e-3 + 1e-4 + 10**-4.5 + 1e-5), abs=0.3)
    # Fundamental at fs/4: H2 is at Nyquist, H3 on the fundamental, H4 on DC: hidden, not in the THD.
    v = _tones(n, 250e6, {2: -30, 3: -30, 4: -30, 5: -30}, noise=1e-3)
    r = analyze_harmonics(v, FS, 5)
    assert r.valid and [x.hidden for x in r.harmonics] == [False, True, True, True, True]
    assert all(x.vrms == 0.0 and not x.detected for x in r.harmonics[1:]) and r.thd_db == float("-inf")
    assert fold_frequency(np.array([0.1, 0.6, 1.1, 1.6]), 1.0)[0] == pytest.approx([0.1, 0.4, 0.1, 0.4])
    assert list(fold_frequency(np.array([0.1, 0.6, 1.1, 1.6]), 1.0)[1]) == [False, True, False, True]


def test_harmonics_square_and_clipped():
    # Square: odd harmonics at 1/k (H3 -9.54dBc, H5 -13.98dBc, H7 -16.90dBc) within 0.3dB,
    # THD of the first 9 harmonics. Band-limited synthesis (the sampled ideal square has aliases).
    n, f0 = 50000, 1.00037e6
    arg = 2*np.pi*f0*_time(n, 250e6)
    v   = sum(np.sin(k*arg)/k for k in range(1, 100, 2))
    r   = analyze_waveform(_waveform({0: v}, fs=250e6), 0, n_harmonics=9)
    h   = {x.number: x for x in r.harmonics}
    for k in (3, 5, 7, 9):
        assert h[k].level_dbc == pytest.approx(-20*np.log10(k), abs=0.3)
    for k in (2, 4, 6, 8):
        assert h[k].level_dbc < -50
    assert r.thd_db == pytest.approx(10*np.log10(sum(1/k**2 for k in (3, 5, 7, 9))), abs=0.2)
    # Clipped sine (3V on a +/-2V range): flagged, the figures are those of the clipped signal
    # (hard clipping at 2/3 of the amplitude: H3 about -15dBc).
    w = Waveform.from_volts({0: 3*np.cos(2*np.pi*10.0371e6*_time(10000))}, FS, range_v=4.0)
    r = analyze_waveform(w, 0)
    assert r.valid and r.reason == "clipped" and -20 < r.harmonics[2].level_dbc < -10 and r.thd_db > -20


def test_harmonics_edge_cases():
    rng = np.random.default_rng(3)
    t   = _time(10000)
    assert analyze_harmonics(np.zeros(10000), FS).reason == "no signal"
    assert analyze_harmonics(np.full(10000, 1.2), FS).reason == "no signal"                  # DC.
    assert analyze_harmonics(rng.standard_normal(10000), FS).reason == "no periodic signal"   # Noise.
    assert analyze_harmonics(np.ones(20), FS).reason == "not enough samples"
    assert analyze_harmonics(np.full(1000, np.nan), FS).reason == "invalid samples"
    for result in (analyze_harmonics(np.zeros(10000), FS), analyze_harmonics(np.ones(20), FS)):
        assert not result.valid and result.harmonics == [] and result.fundamental_hz == 0.0
    # Too few periods for the window: 4 periods of a square (whose H3 must not be taken for the
    # fundamental), 6 periods of a sine with Blackman-Harris (9 needed) but not with Hann (5 needed).
    square = np.sign(np.sin(2*np.pi*4.2*np.arange(10000)/10000 + 0.1))
    assert analyze_harmonics(square, FS).reason == "needs 9 periods in the record"
    sine = np.cos(2*np.pi*6.3*np.arange(10000)/10000)
    assert analyze_harmonics(sine, FS).reason == "needs 9 periods in the record"
    r = analyze_harmonics(sine, FS, window="hann")
    assert r.valid and r.fundamental_hz == pytest.approx(6.3*FS/10000, rel=2e-3)
    with pytest.raises(ValueError):
        analyze_harmonics(sine, FS, window="kaiser")
    # A given fundamental (a harmonic larger than it would else be taken), and one out of range.
    v = 0.5*np.cos(2*np.pi*10e6*t) + np.cos(2*np.pi*30e6*t)
    assert analyze_harmonics(v, FS).fundamental_hz == pytest.approx(30e6, rel=1e-4)
    r = analyze_harmonics(v, FS, fundamental_hz=10.1e6)
    assert r.fundamental_hz == pytest.approx(10e6, rel=1e-4) and r.harmonics[2].level_dbc == pytest.approx(6.02, abs=0.1)
    assert analyze_harmonics(v, FS, fundamental_hz=900e6).reason == "fundamental out of range"
    # Noiseless float sine: the floor is the one of the Blackman-Harris window (side lobes at
    # -92dB): THD under -100dBc, SNR above 80dB, SFDR above 85dBc. Coherent: nothing but the sine.
    r = analyze_harmonics(np.cos(2*np.pi*10.0371e6*t), FS)
    assert r.valid and r.thd_db < -100 and r.snr_db > 80 and r.sfdr_db > 85
    r = analyze_harmonics(np.cos(2*np.pi*10e6*t), FS)
    assert r.valid and r.thd_db < -150 and r.snr_db > 120 and r.fundamental_hz == pytest.approx(10e6, rel=1e-9)


def test_harmonics_waveform_channels_and_modes():
    n = 20000
    v = {ch: _tones(n, (ch + 1)*5.003e6, {2: -30 - 5*ch}, noise=4e-3, amplitude=1.9) for ch in range(4)}
    for channels in ([0], [1, 3], [0, 1, 2, 3]):
        w = _waveform({ch: v[ch] for ch in channels})
        for ch in range(4):
            r = analyze_waveform(w, ch)
            if ch not in channels:
                assert not r.valid and r.reason == "channel off"
                continue
            assert r.fundamental_hz == pytest.approx((ch + 1)*5.003e6, rel=1e-5)
            assert r.harmonics[1].level_dbc == pytest.approx(-30 - 5*ch, abs=0.5)
    # High-resolution (int16) waveform with an offset, not triggered: H2 at -70dBc within 0.5dB
    # (under the quantization of 8 bits).
    w = _hires({0: 1.0 + _tones(n, 5.003e6, {2: -70}, noise=1e-5)}, offset_v=1.0)
    r = analyze_waveform(w, 0)
    assert w.trigger_index is None and r.harmonics[1].level_dbc == pytest.approx(-70, abs=0.5)
    assert analyze_waveform(w.replace(w.raw_data, mode="peak"), 0).reason == "not on peak-detect data"
    # After a filter (float codes).
    f, d = filter_waveform(w, "lowpass", 7.5e6, transition_hz=2e6)
    assert analyze_waveform(f, 0).harmonics[1].level_dbc < -120


def test_harmonics_against_audio_measurements():
    # Same definitions as measure_spectral() of core/audio_measurements.py (harmonics 2..7, noise
    # over DC..Nyquist, SFDR with the harmonics): same figures within 1dB on a signal that both
    # handle (not coherent, with an offset, harmonics above the noise), and the right ones.
    n, f0 = 20000, 10.0371e6
    v = _tones(n, f0, {2: -40, 3: -50}, noise=2e-3) + 0.5
    r, m = analyze_harmonics(v, FS, 7), measure_spectral(v, FS)
    assert r.thd_db == pytest.approx(10*np.log10(1e-4 + 1e-5), abs=0.2)
    assert r.snr_db == pytest.approx(10*np.log10(0.5/4e-6), abs=0.3)
    assert r.fundamental_hz == pytest.approx(m.fundamental_hz, abs=0.1*FS/n)
    assert r.thd_db == pytest.approx(m.thd_db, abs=1.0) and r.thd_pct == pytest.approx(m.thd, rel=0.12)
    assert r.snr_db == pytest.approx(m.snr, abs=1.0) and r.sinad_db == pytest.approx(m.sinad, abs=1.0)
    assert r.enob_bits == pytest.approx(m.enob, abs=0.2) and r.sfdr_db == pytest.approx(m.sfdr, abs=1.0)


def test_harmonics_cost_1m_samples():
    # 1M samples (a length that is not a power of 2), 20 harmonics: under 2s (about 0.1s measured).
    v = _tones(1000000, 1.234567e6, {2: -40}, noise=0.01)
    start = time.perf_counter()
    r = analyze_harmonics(v, FS, 20)
    assert time.perf_counter() - start < 2.0
    assert r.fundamental_hz == pytest.approx(1.234567e6, rel=1e-7) and r.thd_db == pytest.approx(-40, abs=0.2)


@pytest.mark.parametrize("mode,rate", [("sample", 250e6), ("hires", 62.5e6)])
def test_harmonics_sim_device(mode, rate):
    w = _sim_capture(mode=mode, rate=rate)
    # CH1: 1MHz sine: frequency within 1e-5, no harmonic above -60dBc, SNR of an 8-bit capture at 60%
    # of the range (> 35dB).
    r = analyze_waveform(w, 0)
    assert r.valid and r.reason == "" and r.fundamental_hz == pytest.approx(1e6, rel=1e-5)
    assert r.fundamental_vrms == pytest.approx(0.3/np.sqrt(2), rel=0.02)
    assert r.thd_db < -60.0 and r.snr_db > 35.0 and r.sfdr_db > 50.0
    # CH2: 2MHz square: H3 at -9.5dBc and H5 at -14.0dBc within 0.5dB.
    r = analyze_waveform(w, 1, n_harmonics=5)
    assert r.fundamental_hz == pytest.approx(2e6, rel=1e-5)
    assert r.harmonics[2].level_dbc == pytest.approx(-9.54, abs=0.5)
    assert r.harmonics[4].level_dbc == pytest.approx(-13.98, abs=0.5)


def test_harmonics_demo_device():
    scope = _device("demo", signal_configs={
        0: {"type": "sine",   "freq": 1e6, "amp": 0.5, "offset": 0.0, "noise": 0.0},
        1: {"type": "square", "freq": 1e6, "amp": 0.5, "offset": 0.0, "noise": 0.0}})
    scope.configure_channels([0, 1], range_v=2.0)
    w = scope.capture([0, 1], 20000, samplerate=250e6)
    scope.close()
    r = analyze_waveform(w, 0)
    assert r.valid and r.fundamental_hz == pytest.approx(1e6, rel=1e-5)
    if not w.clipped(0):
        assert r.thd_db < -45.0
    r = analyze_waveform(w, 1, n_harmonics=5)
    assert r.harmonics[2].level_dbc == pytest.approx(-9.54, abs=0.5)


# Spectrogram --------------------------------------------------------------------------------------

def test_spectrogram_tone_level_and_axes():
    # Sine of 1V RMS at 100MHz: 0dBV within 0.1dB in every column, at the row of 100MHz; the other
    # rows 60dB under (float samples). Axes: all the record, DC to Nyquist.
    n = 20000
    v = np.sqrt(2)*np.cos(2*np.pi*100e6*_time(n)) + 0.5              # The offset is removed.
    s = spectrogram(v, FS, fft_size=256)
    rows, columns = s.shape
    assert (rows, columns) == (129, n//128 - 1) and s.fft_size == 256
    f = s.frequencies()
    assert f[0] == 0.0 and f[-1] == pytest.approx(FS/2) and f[1] - f[0] == pytest.approx(FS/256)
    assert s.f_start == pytest.approx(-FS/512) and s.f_end == pytest.approx(FS/2 + FS/512)
    assert s.t_start == 0.0 and s.t_end == pytest.approx(columns*128/FS + 128/FS) and s.t_end <= n/FS
    assert len(s.times()) == columns and s.times()[0] == pytest.approx(s.t_end/columns/2)
    assert s.resolution_s == pytest.approx(256/FS) and s.resolution_hz == pytest.approx(1.44*FS/256)
    row = int(np.argmin(np.abs(f - 100e6)))
    assert np.all(np.argmax(s.power_db, axis=0) == row)
    # (100MHz is 0.4 bin away from the center of its row: scalloping of the Hann window,
    # sinc(0.4)/(1 - 0.4^2) = -0.90dB; 0dB on a bin, see the burst below.)
    assert np.allclose(s.power_db[row], -0.90, atol=0.05)
    far = np.abs(f - 100e6) > 10*FS/256
    assert np.max(s.power_db[far]) < -60.0
    assert np.max(s.power_db[0]) < -60.0                              # No DC.


def test_spectrogram_chirp_and_burst():
    # Chirp from 50 to 150MHz over the record: the ridge follows the frequency within 1 row (4MHz).
    n = 50000
    t = _time(n)
    f_inst = 50e6 + 100e6*t/t[-1]
    w = _waveform({0: np.cos(2*np.pi*np.cumsum(f_inst)/FS)}, trigger_index=25000)
    s = spectrogram_waveform(w, 0, fft_size=256)
    ridge = s.frequencies()[np.argmax(s.power_db, axis=0)]
    assert np.max(np.abs(ridge - (50e6 + 100e6*s.times()/t[-1]))) < FS/256
    # Burst of 200MHz from 20us to 30us: located within the time resolution (0.256us + a column).
    v = np.cos(2*np.pi*200e6*t)*((t >= 20e-6) & (t < 30e-6))
    s = spectrogram(v, FS, fft_size=256)
    row = int(np.argmin(np.abs(s.frequencies() - 200e6)))
    on  = s.times()[s.power_db[row] > np.max(s.power_db[row]) - 6.0]
    step = s.times()[1] - s.times()[0]
    assert on[0] == pytest.approx(20e-6, abs=s.resolution_s + step)
    assert on[-1] == pytest.approx(30e-6, abs=s.resolution_s + step)
    assert np.max(s.power_db[row]) == pytest.approx(-3.0, abs=0.3)    # 1V peak: -3dBV.


def test_spectrogram_bounded_size_and_cost():
    # 1M samples: at most 512 x 256 cells whatever the FFT size, under 1s (about 30ms measured); a
    # 1us burst (1000 samples in 1M) is still there once the columns are averaged.
    n = 1000003
    t = _time(n)
    v = 0.01*np.random.default_rng(4).standard_normal(n)
    v[500000:501000] += np.cos(2*np.pi*200e6*t[500000:501000])
    for size in (None, 64, 4096):
        start = time.perf_counter()
        s = spectrogram(v, FS, fft_size=size)
        assert time.perf_counter() - start < 1.0
        rows, columns = s.shape
        assert rows <= 256 and 256 <= columns <= 512
        assert s.t_end == pytest.approx(n/FS, rel=5e-3) and s.f_end >= FS/2
        row, column = np.unravel_index(np.argmax(s.power_db), s.shape)
        assert s.frequencies()[row] == pytest.approx(200e6, abs=(s.f_end - s.f_start)/rows)
        assert s.times()[column] == pytest.approx(500.5e-6, abs=2*(s.t_end/columns) + s.resolution_s)
    assert auto_fft_size(10000) == 256 and auto_fft_size(1000000) == 2048 and auto_fft_size(100) == 64


def test_spectrogram_edge_cases():
    assert spectrogram(np.zeros(10), FS) is None                       # Too short.
    assert spectrogram(np.full(100, np.nan), FS) is None
    s = spectrogram(np.zeros(1000), FS)                                # No signal: floor, no error.
    assert s is not None and np.all(s.power_db == -200.0)
    s = spectrogram(np.full(1000, 0.7), FS)                            # DC.
    assert np.max(s.power_db) < -150
    s = spectrogram(np.cos(2*np.pi*0.2*np.arange(100)), FS, fft_size=4096)   # FFT longer than the record.
    assert s.fft_size == 100 and s.shape == (51, 1)
    s = spectrogram(np.cos(2*np.pi*0.2*np.arange(33)), FS)             # Odd, minimal.
    assert s.shape[1] >= 1 and np.all(np.isfinite(s.power_db))
    # Waveforms: 1 to 4 channels, missing channel, hires, peak-detect, not triggered.
    t = _time(5000)
    v = {ch: np.cos(2*np.pi*(ch + 1)*50e6*t) for ch in range(4)}
    w = _waveform(v)
    for ch in range(4):
        s = spectrogram_waveform(w, ch)
        row = np.argmax(np.max(s.power_db, axis=1))
        assert s.frequencies()[row] == pytest.approx((ch + 1)*50e6, abs=FS/s.fft_size)
    assert spectrogram_waveform(_waveform({1: v[1]}), 0) is None
    assert spectrogram_waveform(w.replace(w.raw_data, mode="peak"), 0) is None
    s = spectrogram_waveform(_hires({0: 1.0 + 0.1*v[0]}, offset_v=1.0), 0)
    assert np.max(s.power_db) == pytest.approx(20*np.log10(0.1/np.sqrt(2)), abs=1.5)


def test_spectrogram_devices():
    w = _sim_capture()
    s = spectrogram_waveform(w, 0)                                     # 1MHz sine at 250MSa/s.
    row = np.argmax(np.max(s.power_db, axis=1))
    assert s.frequencies()[row] == pytest.approx(1e6, abs=250e6/s.fft_size)
    assert np.max(s.power_db) == pytest.approx(20*np.log10(0.3/np.sqrt(2)), abs=1.5)
    scope = _device("demo", signal_configs={
        0: {"type": "chirp", "freq": 1e6, "freq_end": 20e6, "amp": 0.5, "offset": 0.0, "noise": 0.0}})
    scope.configure_channel(0, range_v=2.0)
    w = scope.capture([0], 50000, samplerate=1e9)
    scope.close()
    s = spectrogram_waveform(w, 0, fft_size=1024)
    ridge = s.frequencies()[np.argmax(s.power_db, axis=0)]
    assert ridge[-1] > ridge[0] + 10e6 and np.all(np.diff(ridge) >= -1e6)   # Rising frequency.


# Correlation --------------------------------------------------------------------------------------

def _multitone(t, f_max, count=40, seed=5):
    """Wide-band signal defined at any time (sum of sines of random frequencies and phases)."""
    rng = np.random.default_rng(seed)
    f, p = rng.uniform(0.02*f_max, f_max, count), rng.uniform(0, 2*np.pi, count)
    return np.sum(np.cos(2*np.pi*f[:, None]*t[None, :] + p[:, None]), axis=0)/np.sqrt(count)


SIGNALS = {
    "sine":     lambda t: np.sin(2*np.pi*7.3e6*t),              # 137 samples per period.
    "fast":     lambda t: np.sin(2*np.pi*310.1e6*t),            # 3.2 samples per period.
    "wide":     lambda t: _multitone(t, 100e6),
    "wider":    lambda t: _multitone(t, 450e6),                 # Up to 0.45 fs.
    "square":   lambda t: np.tanh(20*np.sin(2*np.pi*5.13e6*t)),
}


@pytest.mark.parametrize("name", list(SIGNALS))
@pytest.mark.parametrize("delay", [0.0, 0.3, -0.45, 3.37, -12.62])
def test_correlation_fractional_delay(name, delay):
    # Signal and the same delayed by a fraction of a sample (computed at t - delay, not interpolated),
    # at half the amplitude, both quantized on 8 bits, 4000 samples: delay within 0.01 sample (10ps
    # at 1GSa/s) for the signals with fast edges, 0.02 sample for the 7.3MHz sine (whose slope is
    # 1 LSB for 0.4 sample at half scale: the quantization is the limit, not the method).
    # Periodic signals: modulo the period, the value closest to zero.
    t = _time(4000)
    w = _waveform({0: SIGNALS[name](t), 1: 0.5*SIGNALS[name](t - delay/FS)}, range_v=2.5)
    r = correlate_waveform(w, 0, 1)
    period = {"sine": FS/7.3e6, "fast": FS/310.1e6, "square": FS/5.13e6}.get(name)
    expected = delay if period is None else delay - np.round(delay/period)*period
    tolerance = 0.02 if name == "sine" else 0.01
    assert r.valid and r.delay_samples == pytest.approx(expected, abs=tolerance)
    assert r.delay_s == pytest.approx(expected/FS, abs=tolerance/FS)
    assert r.peak > 0.98
    # The other way round: opposite delay.
    assert correlate_waveform(w, 1, 0).delay_samples == pytest.approx(-expected, abs=tolerance)
    if period is not None:
        # Phase at the frequency of the signal: 360 * delay / period within 0.5 degree, b late: positive.
        assert r.frequency_hz == pytest.approx(FS/period, rel=1e-3)
        phase = 360*delay/period
        assert abs((r.phase_deg - phase + 180) % 360 - 180) < 0.5


def test_correlation_coefficient_and_phase():
    n, t = 10000, _time(10000)
    a = np.sin(2*np.pi*10e6*t)
    r = measure_delay(a, 3*a + 1.0, FS)                              # Gain and offset: no effect.
    assert r.coefficient == pytest.approx(1.0, abs=1e-9) and r.peak == pytest.approx(1.0, abs=1e-6)
    assert r.delay_samples == pytest.approx(0.0, abs=1e-6) and r.phase_deg == pytest.approx(0.0, abs=1e-6)
    # Quadrature: coefficient 0, 1 once the delay (a quarter of a period, 25 samples) is removed.
    r = measure_delay(a, -np.cos(2*np.pi*10e6*t), FS)
    assert r.coefficient == pytest.approx(0.0, abs=1e-3) and r.peak > 0.99
    assert r.delay_samples == pytest.approx(25.0, abs=0.01) and r.phase_deg == pytest.approx(90.0, abs=0.1)
    assert r.frequency_hz == pytest.approx(10e6, rel=1e-4)
    # Inverted sine: coefficient -1, half a period either way.
    r = measure_delay(a, -a, FS)
    assert r.coefficient == pytest.approx(-1.0, abs=1e-9) and abs(r.delay_samples) == pytest.approx(50.0, abs=0.01)
    assert abs(r.phase_deg) == pytest.approx(180.0, abs=0.1)
    # Inverted wide-band signal: coefficient -1, and no delay that makes them alike.
    x = np.random.default_rng(6).standard_normal(n)
    r = measure_delay(x, -x, FS)
    assert not r.valid and r.reason == "not correlated" and r.coefficient == pytest.approx(-1.0)


def test_correlation_noise_and_long_delay():
    # Wide-band signal with noise on both channels (SNR 20dB), delay of 100.25 samples: within 0.05.
    rng = np.random.default_rng(7)
    n, t = 20000, _time(20000)
    a = _multitone(t, 100e6) + 0.1*rng.standard_normal(n)
    b = _multitone(t - 100.25/FS, 100e6) + 0.1*rng.standard_normal(n)
    r = measure_delay(a, b, FS)
    assert r.delay_samples == pytest.approx(100.25, abs=0.05) and 0.95 < r.peak < 1.0
    assert abs(r.coefficient) < 0.3
    # The delay is looked for up to max_lag (default: half of the record).
    assert measure_delay(a, b, FS, max_lag=200).delay_samples == pytest.approx(100.25, abs=0.05)
    short = measure_delay(a, b, FS, max_lag=50)                      # Out of reach: no good match.
    assert abs(short.delay_samples) <= 50.5 and short.peak < 0.5
    # Correlation returned for display: bounded, around the peak.
    assert len(r.lags_s) == len(r.correlation) <= 2000
    assert r.lags_s[0] <= r.delay_s <= r.lags_s[-1] and np.max(r.correlation) == pytest.approx(r.peak, abs=0.01)


def test_cross_correlation_function():
    rng = np.random.default_rng(8)
    a, b = rng.standard_normal(300), rng.standard_normal(300)
    lags, r = cross_correlation(a, b)
    a0, b0 = a - a.mean(), b - b.mean()
    ref = np.correlate(b0, a0, "full")/np.sqrt(np.sum(a0**2)*np.sum(b0**2))
    assert list(lags[[0, -1]]) == [-299, 299] and np.allclose(r, ref, atol=1e-12)
    lags, r = cross_correlation(a, b, max_lag=10)
    assert len(lags) == 21 and np.allclose(r, ref[299 - 10:299 + 11], atol=1e-12)
    assert cross_correlation(np.ones(100), b[:100]) is None


def test_correlation_edge_cases():
    rng = np.random.default_rng(9)
    x   = rng.standard_normal(5000)
    assert measure_delay(np.full(5000, 0.3), x, FS).reason == "no signal"              # DC.
    assert measure_delay(np.zeros(5000), np.zeros(5000), FS).reason == "no signal"
    assert measure_delay(x, rng.standard_normal(5000), FS).reason == "not correlated"
    assert measure_delay(x[:20], x[:20], FS).reason == "not enough samples"
    assert measure_delay(x, np.full(5000, np.nan), FS).reason == "invalid samples"
    r = measure_delay(x, x[:3000], FS)                                                 # Common part.
    assert r.valid and r.delay_samples == pytest.approx(0.0, abs=1e-6)
    # Waveforms: missing channel, peak-detect, hires, 4 channels, not triggered.
    t = _time(4000)
    v = {ch: _multitone(t - ch*1.5/FS, 100e6) for ch in range(4)}
    w = _waveform(v, range_v=2.5)
    for ch in range(4):
        assert correlate_waveform(w, 0, ch).delay_samples == pytest.approx(1.5*ch, abs=0.01)
    assert correlate_waveform(w, 3, 1).delay_s == pytest.approx(-3e-9, abs=1e-11)
    assert correlate_waveform(_waveform({0: v[0]}), 0, 1).reason == "channel off"
    assert correlate_waveform(w.replace(w.raw_data, mode="peak"), 0, 1).reason == "not on peak-detect data"
    h = _hires({0: 1.0 + v[0], 1: v[1]}, offset_v=0.5)
    assert h.trigger_index is None and correlate_waveform(h, 0, 1).delay_samples == pytest.approx(1.5, abs=0.005)
    assert correlate_waveform(w, 0, 1, max_lag_s=10e-9).delay_samples == pytest.approx(1.5, abs=0.01)
    # Clipped channel (3x too large for the range): the delay is still found (within 0.05 sample).
    c = Waveform.from_volts({0: v[0], 1: 3*v[1]}, FS, range_v=2.5)
    assert c.clipped(1) and correlate_waveform(c, 0, 1).delay_samples == pytest.approx(1.5, abs=0.05)


def test_correlation_cost_1m_samples():
    # 1M samples: under 4s (about 0.35s measured), delay of 2.25 samples within 0.01 with noise.
    n, t = 1000000, _time(1000000)
    a = _multitone(t, 50e6, 10)
    b = _multitone(t - 2.25/FS, 50e6, 10) + 0.2*np.random.default_rng(10).standard_normal(n)
    start = time.perf_counter()
    r = measure_delay(a, b, FS)
    assert time.perf_counter() - start < 4.0
    assert r.delay_samples == pytest.approx(2.25, abs=0.01)


def test_correlation_devices():
    w = _sim_capture()
    r = correlate_waveform(w, 0, 0)                     # A channel with itself.
    assert r.valid and r.delay_samples == pytest.approx(0.0, abs=1e-6) and r.coefficient == pytest.approx(1.0)
    assert r.frequency_hz == pytest.approx(1e6, rel=1e-4)
    # The 1MHz sine and the 2MHz square of the simulated board are orthogonal.
    assert correlate_waveform(w, 0, 1).reason == "not correlated"
    # Emulator: the same sine on two channels, generated at the same instants: no delay.
    config = {"type": "sine", "freq": 1e6, "amp": 0.5, "offset": 0.0, "noise": 0.001}
    scope = _device("demo", signal_configs={0: dict(config), 1: dict(config, amp=0.25)})
    scope.configure_channels([0, 1], range_v=2.0)
    w = scope.capture([0, 1], 10000, samplerate=250e6)
    scope.close()
    r = correlate_waveform(w, 0, 1)
    assert r.valid and r.delay_samples == pytest.approx(0.0, abs=0.05) and r.phase_deg == pytest.approx(0.0, abs=0.5)
    assert r.coefficient > 0.98


# GUI ----------------------------------------------------------------------------------------------

COLORS = {0: (255, 220, 50, 255), 1: (60, 200, 255, 255), 2: (255, 90, 200, 255), 3: (90, 255, 120, 255)}


@pytest.fixture
def gui():
    """Bare Dear PyGui context with the 2 plots and the 2 panels of this file."""
    dpg = pytest.importorskip("dearpygui.dearpygui")
    if not os.environ.get("DISPLAY"):
        pytest.skip("no display")
    from scopetools.gui.filter_panel import FilterPanel
    from scopetools.gui.harmonics_plot import HarmonicsPlot
    from scopetools.gui.spectrogram_plot import SpectrogramPlot
    from scopetools.gui.correlation_panel import CorrelationPanel

    class Gui:
        pass
    g = Gui()
    g.dpg, g.changed = dpg, []
    dpg.create_context()
    try:
        dpg.create_viewport(title="test_dsp", width=1600, height=900)
        with dpg.window(tag="test_dsp_window"):
            with dpg.tab_bar(tag="test_dsp_tabs"):
                with dpg.tab(label="Harmonics", tag="test_dsp_tab_harmonics"):
                    g.harmonics = HarmonicsPlot(COLORS)
                    g.harmonics.create(height=560)
                with dpg.tab(label="Spectrogram", tag="test_dsp_tab_spectrogram"):
                    g.spectrogram = SpectrogramPlot(COLORS)
                    g.spectrogram.create(height=560)
            with dpg.group(horizontal=True):
                g.filter = FilterPanel(COLORS, on_changed_callback=lambda: g.changed.append(1))
                g.filter.create(width=300, height=130)
                g.correlation = CorrelationPanel(COLORS)
                g.correlation.create(width=300, height=130)
        dpg.set_primary_window("test_dsp_window", True)
        dpg.setup_dearpygui()
        dpg.show_viewport()

        def frames(count=3):
            for _ in range(count):
                dpg.render_dearpygui_frame()
        g.frames = frames
        frames()
        yield g
    finally:
        dpg.destroy_context()


def _gui_waveforms():
    """Waveforms that the views must take without error: (name, waveform)."""
    n, t = 10000, _time(10000, 250e6)
    v = {ch: _tones(n, (ch + 1)*3.03e6, {2: -40, 3: -50}, noise=4e-3, fs=250e6, amplitude=1.9) for ch in range(4)}
    full = _waveform(v, fs=250e6, trigger_index=5000, trigger_fraction=0.3)
    rng  = np.random.default_rng(11)
    return [
        ("4 channels, triggered", full),
        ("1 channel",             _waveform({0: v[0]}, fs=250e6, trigger_index=5000)),
        ("channels 2 and 4",      _waveform({1: v[1], 3: v[3]}, fs=250e6)),
        ("not triggered",         _waveform({0: v[0], 1: v[1]}, fs=250e6)),
        ("hires",                 _hires({0: 0.5 + v[0]/2, 1: 0.5 + v[0]/4}, fs=62.5e6, offset_v=1.0)),
        ("peak",                  full.replace(full.raw_data, mode="peak")),
        ("dc",                    _waveform({0: np.full(n, 0.5), 1: np.zeros(n)}, fs=250e6)),
        ("noise",                 _waveform({0: rng.standard_normal(n), 1: rng.standard_normal(n)}, fs=250e6)),
        ("clipped",               Waveform.from_volts({0: 5*v[0], 1: 5*v[0]}, 250e6, range_v=4.0)),
        ("short",                 _waveform({0: v[0][:10], 1: v[1][:10]}, fs=250e6)),
        ("empty",                 _waveform({0: v[0][:0], 1: v[1][:0]}, fs=250e6)),
        ("averaged (float)",      full.replace({ch: full.raw_data[ch].astype(np.float64) for ch in full.raw_data})),
        ("few periods",           _waveform({0: np.sin(2*np.pi*3e4*t), 1: np.sin(2*np.pi*3e4*t + 1)}, fs=250e6)),
        ("long",                  _waveform({0: _tones(300007, 1.01e6, {2: -40}, fs=250e6),
                                             1: _tones(300007, 1.01e6, {2: -40}, fs=250e6, phase=1.0)}, fs=250e6)),
    ]


def test_gui_harmonics_plot(gui):
    dpg, plot = gui.dpg, gui.harmonics
    name, w = _gui_waveforms()[0]
    plot.update(w, force=True)
    gui.frames()
    assert plot.result.valid
    assert plot.result.thd_db == pytest.approx(-39.6, abs=0.3)
    assert "3.03 MHz" in dpg.get_value("harmonics_info")
    assert f"THD: {plot.result.thd_db:.1f} dBc" in dpg.get_value("harmonics_ratios")
    # Bars: 10 harmonics in all between the 3 series; H2 at -40dBc is drawn 60 above the floor of -100.
    x, y = dpg.get_value("harmonics_bars_direct")[:2]
    total = sum(len(dpg.get_value(f"harmonics_bars_{s}")[0]) for s in ("direct", "aliased", "weak"))
    assert total == 10 and list(x[:3]) == [1.0, 2.0, 3.0]
    assert y[0] == pytest.approx(100.0) and y[1] == pytest.approx(60.0, abs=0.5) and y[2] == pytest.approx(50.0, abs=0.5)
    # Table: one row per harmonic.
    assert dpg.get_value("harmonics_cell_1_0") == "2" and dpg.get_value("harmonics_cell_1_1") == "6.06 MHz"
    assert float(dpg.get_value("harmonics_cell_1_2")) == pytest.approx(-40.0, abs=0.5)
    assert dpg.is_item_shown("harmonics_row_9") and not dpg.get_item_configuration("harmonics_row_10")["show"]
    # Settings (as from the widgets): channel, count (folded harmonics of CH4: 12.12MHz * 20 > 125MHz), window.
    plot._on_channel(None, "CH4")
    plot._on_count(None, "20")
    plot._on_window(None, "Hann")
    gui.frames()
    assert plot.result.window == "hann" and len(plot.result.harmonics) == 20
    assert plot.result.fundamental_hz == pytest.approx(12.12e6, rel=1e-4)
    assert len(dpg.get_value("harmonics_bars_aliased")[0]) + len(dpg.get_value("harmonics_bars_weak")[0]) >= 9
    assert dpg.get_item_configuration("harmonics_row_19")["show"]
    assert "at " in dpg.get_value("harmonics_cell_15_5")           # Folded: where it is measured.
    # State: JSON round trip.
    state = json.loads(json.dumps(plot.get_state()))
    assert state == {"channel": 3, "n_harmonics": 20, "window": "hann"}
    plot.set_state({"channel": 0, "n_harmonics": 10, "window": "blackmanharris"})
    assert plot.get_state() == {"channel": 0, "n_harmonics": 10, "window": "blackmanharris"}
    plot.set_state({"channel": 9, "n_harmonics": "x", "window": "?"})     # Invalid: defaults.
    assert plot.get_state() == {"channel": 0, "n_harmonics": 10, "window": "blackmanharris"}
    plot.set_state(state)
    assert plot.get_state() == state and dpg.get_value("harmonics_channel") == "CH4"
    plot.set_state({"channel": 0, "n_harmonics": 10, "window": "blackmanharris"})
    # Every kind of waveform, without error, with the reason displayed when there is no result.
    reasons = {}
    for name, w in _gui_waveforms():
        plot.update(w, force=True)
        gui.frames(2)
        reasons[name] = plot.result.reason if not plot.result.valid else "valid"
        if not plot.result.valid:
            assert plot.result.reason in dpg.get_value("harmonics_info")
            assert dpg.get_value("harmonics_bars_direct")[0] == []
    assert reasons["4 channels, triggered"] == "valid" and reasons["hires"] == "valid" and reasons["long"] == "valid"
    assert reasons["averaged (float)"] == "valid" and reasons["clipped"] == "valid"
    assert reasons["channels 2 and 4"] == "channel off" and reasons["peak"] == "not on peak-detect data"
    assert reasons["dc"] == "no signal" and reasons["noise"] == "no periodic signal"
    assert reasons["short"] == "not enough samples" and reasons["empty"] == "not enough samples"
    assert reasons["few periods"] == "needs 9 periods in the record"
    plot.update(None)
    # Rate limit: a second waveform right after a computation is not analyzed.
    w = _gui_waveforms()[0][1]
    plot.update(w, force=True)
    result = plot.result
    plot.update(w)
    assert plot.result is result
    plot.throttle.reset()
    plot.update(w)
    assert plot.result is not result


def test_gui_spectrogram_plot(gui):
    dpg, plot = gui.dpg, gui.spectrogram
    dpg.set_value("test_dsp_tabs", "test_dsp_tab_spectrogram")
    t = _time(10000, 250e6)
    f_inst = 5e6 + 60e6*t/t[-1]
    chirp = np.sin(2*np.pi*np.cumsum(f_inst)/250e6)*(t > 10e-6)
    w = _waveform({0: np.sin(2*np.pi*1e6*t), 1: chirp}, fs=250e6, trigger_index=5000)
    plot.set_state({"channel": 1})
    plot.update(w)
    gui.frames()
    assert plot.result is not None and plot.result.shape[0] <= 256 and plot.result.shape[1] <= 512
    # Axes: time from the trigger (20us after the first sample) in us, frequency in MHz up to Nyquist.
    assert dpg.get_item_label("spectrogram_x_axis") == "Time (us)"
    assert dpg.get_item_label("spectrogram_y_axis") == "Frequency (MHz)"
    image = dpg.get_item_configuration("spectrogram_image")
    assert list(image["bounds_min"]) == pytest.approx([-20.0, -125/256], abs=1e-6)
    assert list(image["bounds_max"]) == pytest.approx([19.936, 125 + 125/256], abs=1e-6)
    assert dpg.get_axis_limits("spectrogram_x_axis") == pytest.approx([-20.0, 19.936], abs=0.5)
    assert dpg.get_axis_limits("spectrogram_y_axis") == pytest.approx([-0.5, 125.5], abs=2.0)
    assert "FFT 256" in dpg.get_value("spectrogram_info")
    # Texture: 512 x 256 RGBA; nothing before the burst (darkest color of the map on the left, but
    # for the bottom rows: the mean of the record is not the one of this part), the chirp at the
    # end is at 65MHz: brightest row of the last column at 1 - 65/125 of the height.
    texture = plot.pixels
    assert texture.shape == (256, 512, 4)
    assert np.allclose(texture[:240, 5, :3], np.array([68, 1, 84])/255.0, atol=0.01)
    brightest = int(np.argmax(texture[:, -1, :3].sum(axis=1)))
    assert brightest == pytest.approx(256*(1 - 65/125.5), abs=6)
    # An origin given by the application (nominal position of the trigger when not triggered).
    plot.update(w, t0=10e-6, force=True)
    gui.frames()
    assert dpg.get_item_configuration("spectrogram_image")["bounds_min"][0] == pytest.approx(-10.0)
    assert dpg.get_axis_limits("spectrogram_x_axis")[0] == pytest.approx(-10.0, abs=0.5)
    # Same extent: the axes are left to the user (zoom kept).
    dpg.set_axis_limits("spectrogram_x_axis", 0.0, 5.0)
    gui.frames(1)
    dpg.set_axis_limits_auto("spectrogram_x_axis")
    plot.update(w, t0=10e-6, force=True)
    gui.frames()
    assert dpg.get_axis_limits("spectrogram_x_axis") == pytest.approx([0.0, 5.0], abs=0.01)
    # Settings.
    plot._on_fft_size(None, "1024")
    plot._on_range(None, "60")
    plot._on_channel(None, "CH1")
    gui.frames()
    assert plot.result.fft_size == 1024 and "FFT 1024" in dpg.get_value("spectrogram_info")
    scale = dpg.get_item_configuration("spectrogram_scale")
    assert scale["max_scale"] - scale["min_scale"] == pytest.approx(60.0) and scale["max_scale"] == 0.0
    state = json.loads(json.dumps(plot.get_state()))
    assert state == {"channel": 0, "fft_size": 1024, "range_db": 60.0}
    plot.set_state({"channel": 7, "fft_size": 1000, "range_db": 33})
    assert plot.get_state() == {"channel": 0, "fft_size": None, "range_db": 80.0}
    assert dpg.get_value("spectrogram_fft_size") == "Auto"
    plot.set_state(state)
    assert plot.get_state() == state
    plot.set_state({"fft_size": None, "range_db": 80})
    # Every kind of waveform.
    shown = {}
    for name, w in _gui_waveforms():
        plot.update(w, force=True)
        gui.frames(2)
        shown[name] = plot.result is not None
        if plot.result is None:
            assert dpg.get_value("spectrogram_info").startswith("CH1: ")
    for name in ("peak", "short", "empty", "channels 2 and 4"):
        assert not shown.pop(name)
    assert all(shown.values())
    plot._on_channel(None, "CH3")
    plot.update(_gui_waveforms()[1][1], force=True)
    assert plot.result is None and dpg.get_value("spectrogram_info") == "CH3: off"
    plot.update(None)
    # Rate limit.
    plot._on_channel(None, "CH1")
    result = plot.result
    plot.update(_gui_waveforms()[0][1])
    assert plot.result is result


def test_gui_filter_panel(gui):
    dpg, panel = gui.dpg, gui.filter
    name, w = _gui_waveforms()[0]
    assert panel.apply(w) is w and panel.apply(None) is None        # Off: same object.
    panel.update(w)
    panel.set_state({"enabled": True, "kind": "lowpass", "cutoff_hz": 4.5e6})
    gui.frames()
    f = panel.apply(w)
    assert f is not w and f.channel_list == w.channel_list and f.trigger_index == w.trigger_index
    assert "taps, transition 900kHz" in dpg.get_value("filter_status")
    assert analyze_waveform(f, 0).thd_db < -80 and analyze_waveform(w, 0).thd_db > -41   # H2, H3 of 3.03MHz removed.
    assert dpg.get_value("filter_low") == pytest.approx(4.5) and dpg.get_value("filter_low_unit") == "MHz"
    assert not dpg.get_item_configuration("filter_high_group")["show"]
    # Widgets: kind, cutoffs with units, channel.
    panel._on_kind(None, "Band-pass")
    assert dpg.get_item_configuration("filter_high_group")["show"]
    dpg.set_value("filter_low", 500.0)
    dpg.set_value("filter_low_unit", "kHz")
    dpg.set_value("filter_high", 4.5)
    dpg.set_value("filter_high_unit", "MHz")
    panel._on_frequency()
    panel._on_channel(None, "CH2")
    assert len(gui.changed) == 3
    state = json.loads(json.dumps(panel.get_state()))
    assert state == {"enabled": True, "kind": "bandpass", "cutoff_hz": 500e3, "cutoff_high_hz": 4.5e6, "channel": 1}
    f = panel.apply(w)
    assert f.raw_data[0] is w.raw_data[0] and f.raw_data[1].dtype == np.float64
    # Settings that cannot be applied: the waveform is displayed as it is, with the reason.
    panel.set_state({"cutoff_high_hz": 200e6})
    assert panel.apply(w) is w and "Nyquist" in dpg.get_value("filter_status")
    panel.set_state({"cutoff_hz": 5e6, "cutoff_high_hz": 1e6})
    assert panel.apply(w) is w and "above" in dpg.get_value("filter_status")
    panel.set_state({"kind": "highpass", "cutoff_hz": 10.0})
    assert panel.apply(w) is w and "longer record" in dpg.get_value("filter_status")
    panel.set_state({"kind": "?", "cutoff_hz": -3, "cutoff_high_hz": "x", "channel": 12})   # Invalid: ignored.
    assert panel.get_state() == {"enabled": True, "kind": "lowpass", "cutoff_hz": 10.0, "cutoff_high_hz": 1e6,
        "channel": None}
    panel.set_state(state)
    assert panel.get_state() == state
    # Every kind of waveform: a Waveform comes back, the same when it cannot be filtered.
    panel.set_state({"kind": "lowpass", "cutoff_hz": 4.5e6, "channel": None})
    for name, w in _gui_waveforms():
        f = panel.apply(w)
        gui.frames(1)
        assert isinstance(f, Waveform) and f.n_samples == w.n_samples and f.channel_list == w.channel_list
        if name in ("peak", "short", "empty"):
            assert f is w and dpg.get_value("filter_status") != ""
        else:
            assert f is not w, name
            assert "taps" in dpg.get_value("filter_status")
    panel._on_enable(None, False)
    assert panel.apply(w) is w and dpg.get_value("filter_status") == ""


def test_gui_correlation_panel(gui):
    dpg, panel = gui.dpg, gui.correlation
    t = _time(10000, 250e6)
    w = _waveform({0: np.sin(2*np.pi*3.03e6*t), 2: 0.5*np.sin(2*np.pi*3.03e6*(t - 1.3e-9))}, fs=250e6, range_v=2.5)
    panel.update(w)                                                 # Off: nothing computed.
    assert not panel.result.valid and dpg.get_value("correlation_delay") == "Delay: ---"
    panel.set_state({"enabled": True, "a": 0, "b": 2})
    panel.update(w)
    gui.frames()
    assert panel.result.valid and panel.result.delay_s == pytest.approx(1.3e-9, abs=0.04e-9)
    assert dpg.get_value("correlation_delay").startswith("Delay: 1.3")
    assert " ns (+0.3" in dpg.get_value("correlation_delay")
    assert dpg.get_value("correlation_phase").startswith("Phase: +1.4 deg at 3.03 MHz")
    assert dpg.get_value("correlation_coefficient").startswith("Corr:  +1.000")
    # Channels from the widgets: the other way round, then a channel that is off.
    dpg.set_value("correlation_a", "CH3")
    dpg.set_value("correlation_b", "CH1")
    panel._on_channel()
    assert panel.result.delay_s == pytest.approx(-1.3e-9, abs=0.04e-9)
    dpg.set_value("correlation_b", "CH2")
    panel._on_channel()
    assert dpg.get_value("correlation_delay") == "Delay: --- (channel off)"
    state = json.loads(json.dumps(panel.get_state()))
    assert state == {"enabled": True, "a": 2, "b": 1}
    panel.set_state({"a": 8, "b": None})
    assert panel.get_state() == {"enabled": True, "a": 0, "b": 1}
    # Every kind of waveform (CH1 > CH2).
    reasons = {}
    for name, w in _gui_waveforms():
        panel.update(w, force=True)
        gui.frames(1)
        reasons[name] = panel.result.reason if not panel.result.valid else "valid"
        if not panel.result.valid:
            assert panel.result.reason in dpg.get_value("correlation_delay")
    assert reasons["long"] == "valid" and reasons["few periods"] == "valid" and reasons["hires"] == "valid"
    assert reasons["clipped"] == "valid" and reasons["4 channels, triggered"] == "not correlated"   # 3.03 and 6.06MHz.
    assert reasons["1 channel"] == "channel off" and reasons["peak"] == "not on peak-detect data"
    assert reasons["dc"] == "no signal" and reasons["noise"] == "not correlated"
    assert reasons["short"] == "not enough samples" and reasons["empty"] == "not enough samples"
    panel.update(None)
    # Rate limit, then off.
    w = _gui_waveforms()[0][1]
    panel.update(w, force=True)
    result = panel.result
    panel.update(w)
    assert panel.result is result
    panel._on_enable(None, False)
    panel.throttle.reset()
    panel.update(w)
    assert panel.result is result


def test_gui_views_with_devices(gui):
    # Captures of the simulated board and of the emulator through the filter and the 4 views.
    scope = _device("demo")
    scope.configure_channels([0, 1], range_v=4.0)
    captures = [scope.capture([0, 1], 10000, samplerate=1e6), _sim_capture(n=10000, channels=(0, 1, 2, 3)),
        _sim_capture(n=5000, mode="hires", rate=62.5e6), _sim_capture(n=5000, mode="peak", rate=62.5e6)]
    scope.close()
    assert [w.mode for w in captures] == ["sample", "sample", "hires", "peak"]
    gui.filter.set_state({"enabled": True, "kind": "lowpass", "cutoff_hz": 100e3})
    gui.correlation.set_state({"enabled": True, "a": 0, "b": 1})
    for w in captures:
        for filtered in (w, gui.filter.apply(w)):
            gui.harmonics.update(filtered, force=True)
            gui.spectrogram.update(filtered, force=True)
            gui.correlation.update(filtered, force=True)
            gui.frames(2)
        if w.mode != "peak":
            assert filtered is not w and gui.spectrogram.result is not None
    assert gui.harmonics.result.reason == "not on peak-detect data"
    assert gui.spectrogram.result is None and gui.correlation.result.reason == "not on peak-detect data"
