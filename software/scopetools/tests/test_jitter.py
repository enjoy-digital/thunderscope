#!/usr/bin/env python3

# Jitter analysis and eye diagram: signals with a known answer (edge positions, injected jitter,
# bit rate, levels), corner cases, the signals of the emulator/simulated device, and the two GUI
# parts in a bare Dear PyGui context (needs a display: skipped otherwise).

import os

import numpy as np
import pytest

from scopetools.core.device import open_device, TriggerConfig
from scopetools.core.signal_library import apply_library_to_generator
from scopetools.core.waveform import Waveform, ChannelInfo
from scopetools.core.jitter import (find_edges, signal_levels, fit_clock, recover_clock, measure_jitter,
    analyze_jitter, measure_eye, analyze_eye, eye_histogram, eye_measurements, EyeAccumulator)

FS = 1e9

# Signals ------------------------------------------------------------------------------------------

def trapezoid(edge_times, n, fs=FS, rise=5e-9, first=-1.0):
    """Signal toggling between -1 and +1 V at edge_times (seconds, middle of each transition), with
    linear transitions of `rise` seconds: the crossings of 0 V are exactly at edge_times."""
    edge_times = np.asarray(edge_times, dtype=np.float64)
    levels = first*(-1.0)**np.arange(len(edge_times) + 1)
    xp = np.stack([edge_times - rise/2, edge_times + rise/2], axis=1).reshape(-1)
    fp = np.stack([levels[:-1], levels[1:]], axis=1).reshape(-1)
    return np.interp(np.arange(n)/fs, xp, fp)


def clock_edges(freq, n, fs=FS, duty=0.5, phase=0.123):
    """(rising, falling) ideal edge times of a clock over n samples (margins at both ends)."""
    period = 1/freq
    count  = int(n/fs/period) - 2
    rising = (phase + 1 + np.arange(count))*period
    return rising, rising + duty*period


def jittered_clock(freq, n, rising_error, fs=FS, rise=5e-9):
    """Clock whose rising edge i is displaced by rising_error[i] seconds; returns (volts, rising times)."""
    rising, falling = clock_edges(freq, n, fs)
    rising = rising + rising_error[:len(rising)]
    return trapezoid(np.stack([rising, falling], axis=1).reshape(-1), n, fs, rise), rising


def nrz(bits, unit_interval, n, fs=FS, rise=None, jitter=0.0, noise=0.0, seed=1, start=0.37):
    """NRZ data (-1/+1 V): returns (volts, edge times). jitter: RMS of each edge (seconds, Gaussian);
    noise: RMS in volts."""
    rng   = np.random.RandomState(seed)
    bits  = np.asarray(bits)
    k     = np.flatnonzero(bits[1:] != bits[:-1]) + 1
    edges = (start + k)*unit_interval
    edges = edges[edges < n/fs - unit_interval]
    edges = edges + jitter*rng.randn(len(edges))
    v     = trapezoid(edges, n, fs, rise if rise else 0.2*unit_interval, first=1.0 if bits[0] else -1.0)
    return v + noise*rng.randn(n), edges


def wave(v, fs=FS, range_v=2.5, ch=0, **kwargs):
    return Waveform.from_volts({ch: v}, sample_rate=fs, range_v=range_v, **kwargs)


def hires(v, fs=FS, range_v=2.5):
    """16-bit waveform, as returned by the devices in high-resolution mode."""
    res = range_v/65536
    raw = np.clip(np.round(np.asarray(v)/res), -32768, 32767).astype(np.int16)
    return Waveform(channels={0: ChannelInfo(index=0, range_v=range_v, resolution=res)}, raw_data={0: raw},
        sample_rate=fs, mode="hires")

# Edges --------------------------------------------------------------------------------------------

def test_signal_levels():
    v = trapezoid(np.arange(1, 40)*1e-6, 40000, rise=50e-9)*0.4 + 0.3
    base, top = signal_levels(v)
    assert abs(base + 0.1) < 1e-9 and abs(top - 0.7) < 1e-9
    assert signal_levels(np.full(10, 0.5)) == (0.5, 0.5)
    assert all(np.isnan(signal_levels(np.zeros(0))))
    # Overshoot does not move the levels (median, not extremes).
    v[1005:1010] += 0.5
    base, top = signal_levels(v)
    assert abs(top - 0.7) < 1e-9


def test_edges_exact_on_linear_transitions():
    # Linear transitions, no quantization: the interpolation is exact (well below 1 fs).
    times = 0.5e-6 + np.arange(30)*1.00037e-6
    v     = trapezoid(times, 32000, rise=20e-9)
    e     = find_edges(v, FS)
    assert len(e.rising) == 15 and len(e.falling) == 15
    assert np.max(np.abs(e.rising  - times[0::2])) < 1e-15
    assert np.max(np.abs(e.falling - times[1::2])) < 1e-15
    assert np.max(np.abs(e.all - times)) < 1e-15
    assert abs(e.threshold_v) < 1e-9 and abs(e.amplitude_v - 2.0) < 1e-9


def test_edges_threshold_and_offset():
    # Edges of 20 ns from -1 to 1 V: the crossing of +0.5 V is 5 ns after the one of 0 V (rising).
    times = 0.5e-6 + np.arange(20)*1e-6
    v     = trapezoid(times, 21000, rise=20e-9)
    e     = find_edges(v, FS, threshold=0.5)
    assert np.max(np.abs(e.rising  - (times[0::2] + 5e-9))) < 1e-15
    assert np.max(np.abs(e.falling - (times[1::2] - 5e-9))) < 1e-15
    # Default threshold at the mid level whatever the offset of the signal.
    e = find_edges(v*0.1 + 3.0, FS)
    assert abs(e.threshold_v - 3.0) < 1e-9
    assert np.max(np.abs(e.rising - times[0::2])) < 1e-13
    # Threshold outside of the signal: no edge.
    assert len(find_edges(v, FS, threshold=2.0).all) == 0


def test_edges_hysteresis_rejects_noise():
    # Slow sine with noise: many crossings of the mid level per edge, one edge reported per period.
    rng = np.random.RandomState(0)
    t   = np.arange(100000)/FS
    v   = np.sin(2*np.pi*100e3*t - 1.0) + 0.03*rng.randn(len(t))
    assert len(find_edges(v, FS).rising) == 10
    assert len(find_edges(v, FS, hysteresis=0.0).rising) > 10
    # Below min_amplitude: nothing.
    assert len(find_edges(v, FS, min_amplitude=3.0).all) == 0


def test_edges_sine_8_bits():
    # Quantized on 8 bits, 10.0123 MHz at 1 GS/s: timestamps within 150 ps of the true crossings
    # (36 ps RMS expected from the quantization).
    f = 10.0123e6
    t = np.arange(100000)/FS
    w = wave(np.sin(2*np.pi*f*t), range_v=2.0*256/254)
    e = find_edges(w.voltage(0), FS)
    truth = np.arange(1, len(e.rising) + 1)/f
    error = e.rising - truth
    assert len(error) > 990
    assert np.max(np.abs(error)) < 150e-12
    assert 20e-12 < np.std(error) < 50e-12

# Clock fit ----------------------------------------------------------------------------------------

def test_fit_clock():
    times = 1.5e-6 + np.arange(100)*1.0e-7
    fit   = fit_clock(times)
    assert abs(fit.period_s - 1e-7) < 1e-18 and abs(fit.t0_s - 1.5e-6) < 1e-15
    assert np.max(np.abs(fit.tie)) < 1e-15 and fit.locked
    # With edge numbers (missing edges).
    keep = np.array([0, 1, 4, 5, 9, 30, 31, 99])
    fit  = fit_clock(times[keep], keep)
    assert abs(fit.period_s - 1e-7) < 1e-18 and np.max(np.abs(fit.tie)) < 1e-15
    assert not fit_clock(times[:1]).locked and not fit_clock(np.zeros(0)).locked
    assert not fit_clock(np.full(5, 1e-6), np.zeros(5)).locked # No span of indexes.


@pytest.mark.parametrize("seed", [0, 1, 2])
def test_recover_clock_random_data(seed):
    # Random NRZ edges with 3% UI RMS jitter: unit interval within 1e-4, every edge on its bit.
    rng  = np.random.RandomState(seed)
    ui   = 8.6805e-6 # 115200 baud.
    bits = rng.randint(0, 2, 400)
    k    = np.flatnonzero(bits[1:] != bits[:-1]) + 1
    fit  = recover_clock(k*ui + 0.03*ui*rng.randn(len(k)))
    assert fit.locked
    assert abs(fit.period_s/ui - 1) < 1e-4
    assert np.array_equal(fit.index - fit.index[0], k - k[0])
    assert abs(fit.tie_rms_s/(0.03*ui) - 1) < 0.15


def test_recover_clock_long_runs_and_hint():
    ui = 1e-6
    # UART-like: bursts of bits separated by long idle times (hundreds of UI).
    k = np.concatenate([b*537 + np.array([0, 1, 3, 4, 7, 8, 9]) for b in range(6)])
    fit = recover_clock(k*ui*1.0001)
    assert fit.locked and abs(fit.period_s/(ui*1.0001) - 1) < 1e-9
    assert np.array_equal(fit.index, k)
    # No single-bit run (1100 pattern): seen as half the bit rate without the hint, right with it
    # (the hint can be 3% off).
    k = np.arange(100)*2
    assert abs(recover_clock(k*ui).period_s/(2*ui) - 1) < 1e-9
    fit = recover_clock(k*ui, unit_interval=1.03*ui)
    assert fit.locked and abs(fit.period_s/ui - 1) < 1e-9
    # Glitches on some edges (two more crossings, 2% UI apart): still locked on the same clock.
    rng  = np.random.RandomState(8)
    bits = rng.randint(0, 2, 300)
    k    = np.flatnonzero(bits[1:] != bits[:-1]) + 1
    glitches = np.concatenate([k[10:11], k[10:11] + 0.02, k[77:78] - 0.03, k[77:78] - 0.01])
    fit = recover_clock(np.sort(np.concatenate([k, glitches]))*ui)
    assert fit.locked and abs(fit.period_s/ui - 1) < 1e-4
    # Edges at random: no lock. Too few edges: no lock.
    rng = np.random.RandomState(3)
    assert not recover_clock(np.sort(rng.rand(300))).locked
    assert not recover_clock(np.array([1e-6, 2e-6])).locked
    assert not recover_clock(np.zeros(0)).locked

# Jitter: floor ------------------------------------------------------------------------------------

def test_floor_sine_8_bits():
    """Floor of an 8-bit 1 GS/s capture on a clean full-scale 10 MHz sine: 36 ps RMS of TIE (the
    value of the docstring), and the estimate of the result agrees with what is measured."""
    f = 10.0123e6
    t = np.arange(100000)/FS
    r = analyze_jitter(wave(np.sin(2*np.pi*f*t + 0.3), range_v=2.0*256/254), 0)
    assert r.ok and r.steady and r.edges_resolved and r.n_edges == 1001
    assert abs(r.frequency_hz/f - 1) < 1e-6
    assert 25e-12 < r.tie_rms_s < 45e-12
    assert abs(r.floor_rms_s - 36e-12) < 3e-12
    assert 0.6 < r.tie_rms_s/r.floor_rms_s < 1.4
    assert r.period_rms_s < 80e-12 and r.c2c_rms_s < 120e-12
    assert r.tie_pp_s < 200e-12
    # A quarter of the range: four times the floor.
    q = analyze_jitter(wave(0.25*np.sin(2*np.pi*f*t + 0.3), range_v=2.0*256/254), 0)
    assert abs(q.floor_rms_s/r.floor_rms_s - 4) < 0.4
    assert 0.6 < q.tie_rms_s/q.floor_rms_s < 1.4
    # 1 MHz: ten times slower edges, ten times the floor.
    s = analyze_jitter(wave(np.sin(2*np.pi*1.00123e6*t + 0.3), range_v=2.0*256/254), 0)
    assert abs(s.floor_rms_s/r.floor_rms_s - 10) < 1.0
    assert 0.5 < s.tie_rms_s/s.floor_rms_s < 1.5


def test_floor_unresolved_edges():
    # Ideal square (edges faster than a sample): timestamps uniform over a sample, 289 ps RMS.
    f = 10.0123e6
    t = np.arange(100000)/FS
    r = analyze_jitter(wave(np.where((f*t) % 1 < 0.5, 1.0, -1.0)), 0)
    assert r.ok and not r.edges_resolved
    assert abs(r.floor_rms_s - 288.7e-12) < 1e-12
    assert abs(r.tie_rms_s/288.7e-12 - 1) < 0.05
    assert r.tie_pp_s < 1.05e-9


def test_floor_hires_and_float():
    # 16 bits: floor 256 times lower; what remains on a 10 MHz sine is the interpolation (< 1 ps).
    f = 10.0123e6
    t = np.arange(100000)/FS
    r = analyze_jitter(hires(np.sin(2*np.pi*f*t + 0.3)), 0)
    assert r.ok and r.floor_rms_s < 0.3e-12 and r.tie_rms_s < 1e-12
    # Arrays without resolution: no floor estimate (resolved edges).
    r = measure_jitter(np.sin(2*np.pi*f*t), FS)
    assert r.ok and np.isnan(r.floor_rms_s) and r.tie_rms_s < 1e-12


def test_floor_is_well_below_injected_jitter():
    # The jitter injected in the tests below (500 ps RMS, 1 ns peak) is far above the floor of the
    # clean version of the same signal (5 ns edges, 8 bits): < 15 ps RMS.
    v, _ = jittered_clock(10.0123e6, 200000, np.zeros(3000))
    r = analyze_jitter(wave(v), 0)
    assert r.ok and r.tie_rms_s < 15e-12 and r.period_rms_s < 20e-12 and r.c2c_rms_s < 35e-12
    assert r.floor_rms_s < 15e-12

# Jitter: injected ---------------------------------------------------------------------------------

@pytest.mark.parametrize("seed", [0, 1])
def test_random_jitter(seed):
    """Independent Gaussian jitter of 500 ps RMS on each rising edge of a 10 MHz clock (2000 edges,
    8 bits, 1 GS/s): TIE = sigma, period = sqrt(2) sigma, cycle-to-cycle = sqrt(6) sigma, within 5%."""
    sigma = 500e-12
    rng   = np.random.RandomState(seed)
    v, rising = jittered_clock(10.0123e6, 200000, sigma*rng.randn(3000))
    r = analyze_jitter(wave(v), 0)
    assert r.ok and r.n_edges == len(rising)
    assert np.max(np.abs(r.edge_times - rising)) < 60e-12 # Each edge where it was put.
    assert abs(r.frequency_hz/10.0123e6 - 1) < 2e-6
    assert abs(r.tie_rms_s/sigma - 1) < 0.05
    assert abs(r.period_rms_s/(np.sqrt(2)*sigma) - 1) < 0.05
    assert abs(r.c2c_rms_s/(np.sqrt(6)*sigma) - 1) < 0.05
    # Peak to peak of 2000 Gaussian values: 6 to 8 sigma.
    assert 5.5*sigma < r.tie_pp_s < 8.5*sigma
    assert len(r.tie) == r.n_edges and len(r.periods) == r.n_edges - 1


def test_accumulated_jitter():
    # Each period drawn independently (random walk of the edges): period jitter = sigma (5%),
    # cycle-to-cycle = sqrt(2) sigma (5%); the TIE wanders much further.
    sigma   = 300e-12
    rng     = np.random.RandomState(5)
    v, _    = jittered_clock(10.0123e6, 200000, np.cumsum(sigma*rng.randn(3000)))
    r = analyze_jitter(wave(v), 0)
    assert abs(r.period_rms_s/sigma - 1) < 0.05
    assert abs(r.c2c_rms_s/(np.sqrt(2)*sigma) - 1) < 0.05
    assert r.tie_rms_s > 3*sigma


def test_sinusoidal_jitter():
    """Sinusoidal jitter of 1 ns peak at 200 kHz on a 10 MHz clock: TIE = 2 ns peak to peak and
    0.707 ns RMS within 3%, period jitter = 4 A sin(pi fm/f0) peak to peak within 10%."""
    amplitude, fm, f0 = 1e-9, 200e3, 10e6
    rising, _ = clock_edges(f0, 200000)
    error     = amplitude*np.sin(2*np.pi*fm*rising)
    v, _      = jittered_clock(f0, 200000, error)
    r = analyze_jitter(wave(v), 0)
    assert r.ok
    assert abs(r.tie_pp_s/(2*amplitude) - 1) < 0.03
    assert abs(r.tie_rms_s/(amplitude/np.sqrt(2)) - 1) < 0.03
    assert abs(r.period_pp_s/(4*amplitude*np.sin(np.pi*fm/f0)) - 1) < 0.10
    # The TIE is the injected modulation, edge by edge (within 50 ps).
    assert np.max(np.abs((r.tie - r.tie.mean()) - (error - error.mean()))) < 50e-12


def test_falling_edges_frequency_duty():
    # 30% duty cycle, jitter on the falling edges only.
    rng = np.random.RandomState(2)
    f   = 5.0031e6
    rising, falling = clock_edges(f, 200000, duty=0.3)
    falling = falling + 400e-12*rng.randn(len(falling))
    v = trapezoid(np.stack([rising, falling], axis=1).reshape(-1), 200000)
    w = wave(v)
    up, down = analyze_jitter(w, 0, edge="rising"), analyze_jitter(w, 0, edge="falling")
    assert abs(up.frequency_hz/f - 1) < 1e-7 and abs(down.frequency_hz/f - 1) < 2e-6
    assert abs(up.duty_percent - 30.0) < 0.05 and abs(down.duty_percent - 30.0) < 0.05
    assert up.tie_rms_s < 15e-12
    assert abs(down.tie_rms_s/400e-12 - 1) < 0.08
    assert analyze_jitter(w, 0, edge="bogus").edge == "rising" # Unknown edge: default.


def test_data_jitter():
    # 10 Mbit/s random NRZ with 300 ps RMS jitter per edge: bit rate within 1e-5, TIE within 8%.
    rng  = np.random.RandomState(4)
    ui   = 1/10.0017e6
    v, edges = nrz(rng.randint(0, 2, 2100), ui, 200000, jitter=300e-12, seed=7)
    w = wave(v)
    r = analyze_jitter(w, 0, edge="data")
    assert r.ok and r.n_edges == len(edges)
    assert abs(r.period_s/ui - 1) < 1e-5 and abs(r.frequency_hz*ui - 1) < 1e-5
    assert abs(r.tie_rms_s/300e-12 - 1) < 0.08
    assert np.isnan(r.period_rms_s) and np.isnan(r.c2c_rms_s) and np.isnan(r.duty_percent)
    # With the bit rate given (1% off): same result.
    g = analyze_jitter(w, 0, edge="data", bit_rate=1.01/ui)
    assert abs(g.period_s/r.period_s - 1) < 1e-9
    # Data analyzed as a clock: numbers, but flagged as not steady.
    c = analyze_jitter(w, 0, edge="rising")
    assert c.ok and not c.steady

# Jitter: corner cases -----------------------------------------------------------------------------

def test_jitter_no_signal():
    rng = np.random.RandomState(0)
    for v in (np.zeros(10000), np.full(10000, 0.7), 0.7 + 0.002*rng.randn(10000)):
        r = analyze_jitter(wave(v, range_v=4.0), 0)
        assert r.status == "no signal" and not r.ok and r.n_edges == 0
        assert np.isnan(r.tie_rms_s) and np.isnan(r.frequency_hz) and len(r.tie) == 0
    for n in (0, 1, 2, 3):
        assert not analyze_jitter(wave(np.zeros(n), range_v=4.0), 0).ok
        assert not measure_jitter(np.zeros(n), FS).ok
    assert not measure_jitter(np.full(100, np.nan), FS).ok
    assert not measure_jitter(np.sin(np.arange(1000)/10), 0.0).ok # No sample rate.


def test_jitter_too_few_edges():
    t = np.arange(10000)/FS
    # 3 rising edges: 2 periods, not enough for the statistics. 5: enough.
    r = analyze_jitter(wave(np.sin(2*np.pi*0.28e6*t - 1.0)), 0)
    assert r.status == "too few edges" and r.n_edges == 3 and np.isnan(r.tie_rms_s)
    r = analyze_jitter(wave(np.sin(2*np.pi*0.48e6*t - 1.0)), 0)
    assert r.ok and r.n_edges == 5 and abs(r.frequency_hz/0.48e6 - 1) < 1e-3
    # A single step.
    assert analyze_jitter(wave(np.where(t < 5e-6, -1.0, 1.0)), 0).status == "too few edges"


def test_jitter_clipped():
    # Sine twice the range: flat tops, the edges are still there (frequency within 1e-6).
    f = 10.0123e6
    t = np.arange(100000)/FS
    w = wave(2.0*np.sin(2*np.pi*f*t), range_v=2.0)
    assert w.clipped(0)
    r = analyze_jitter(w, 0)
    assert r.ok and abs(r.frequency_hz/f - 1) < 1e-6 and r.tie_rms_s < 40e-12
    assert abs(r.duty_percent - 50) < 0.1


def test_jitter_waveform_variants():
    f = 10.0123e6
    t = np.arange(50000)/FS
    v = np.sin(2*np.pi*f*t)
    # 1 to 4 channels, each with its own frequency.
    for n in (1, 2, 3, 4):
        w = Waveform.from_volts({ch: np.sin(2*np.pi*f*(ch + 1)*t) for ch in range(n)}, sample_rate=FS)
        for ch in range(n):
            assert abs(analyze_jitter(w, ch).frequency_hz/(f*(ch + 1)) - 1) < 1e-5
        assert analyze_jitter(w, n).status == "no channel"
    assert analyze_jitter(None, 0).status == "no channel"
    # Triggered or not: same result (the analysis does not use the trigger).
    a = analyze_jitter(wave(v), 0)
    b = analyze_jitter(wave(v, trigger_index=25000, trigger_fraction=0.3), 0)
    assert a.tie_rms_s == b.tie_rms_s and a.frequency_hz == b.frequency_hz
    # Peak-detect captures (min/max pairs) are refused.
    assert analyze_jitter(wave(v, mode="peak"), 0).status == "peak mode"
    assert analyze_eye(wave(v, mode="peak"), 0).status == "peak mode"
    # Other sample rates, offset of the channel.
    w = Waveform.from_volts({0: np.sin(2*np.pi*1e3*np.arange(50000)/1e6)}, sample_rate=1e6)
    w.channels[0].offset_v = 1.5
    r = analyze_jitter(w, 0)
    assert abs(r.frequency_hz/1e3 - 1) < 1e-5 and abs(r.threshold_v - 1.5) < 0.02
    # Float data (after processing) with NaN: no result, no exception.
    w = wave(v).replace(raw_data={0: np.full(1000, np.nan)})
    assert not analyze_jitter(w, 0).ok and not analyze_eye(w, 0).ok

# Eye ----------------------------------------------------------------------------------------------

def test_eye_nrz():
    """10 Mbit/s random NRZ, +/-1 V, 5 ns edges, 30 mV RMS noise, 300 ps RMS jitter, 8 bits at
    1 GS/s: bit rate within 1e-5, levels within 1%, height = 2 - 6*0.03 V within 3%, jitter of the
    crossings within 8%, width = UI - 6 sigma within 2%."""
    rng = np.random.RandomState(11)
    ui  = 1/10.0017e6
    v, edges = nrz(rng.randint(0, 2, 2100), ui, 200000, rise=5e-9, jitter=300e-12, noise=0.03, seed=3)
    sigma = np.hypot(300e-12, 0.03/(2.0/5e-9)) # Injected, plus the noise through the slew rate (75 ps).
    e = analyze_eye(wave(v), 0)
    assert e.ok and e.clock_edges == "both" and e.n_edges == len(edges)
    assert abs(e.unit_interval_s/ui - 1) < 1e-5 and abs(e.bit_rate_hz*ui - 1) < 1e-5
    m = e.measurements
    assert abs(m.one_v - 1.0) < 0.01 and abs(m.zero_v + 1.0) < 0.01
    assert abs(m.amplitude_v - 2.0) < 0.02
    assert abs(m.height_v/(2.0 - 6*0.03) - 1) < 0.03
    assert abs(m.top_v - 0.91) < 0.02 and abs(m.bottom_v + 0.91) < 0.02
    assert abs(m.jitter_rms_s/sigma - 1) < 0.08
    assert abs(m.width_s/(ui - 6*sigma) - 1) < 0.02
    assert abs(m.width_ui - m.width_s/e.unit_interval_s) < 1e-12
    # Folding: all the samples, in [0, 2) UI; the crossings at 0.5 and 1.5 UI, the eyes open at 1.0.
    assert len(e.phase_ui) == len(v) and e.phase_ui.min() >= 0 and e.phase_ui.max() < 2
    center = np.abs(e.phase_ui - 1.0) < 0.2
    assert np.min(np.abs(e.voltage[center])) > 0.8
    middle = np.abs(e.voltage) < 0.2
    distance = np.minimum(np.abs(e.phase_ui[middle] - 0.5), np.abs(e.phase_ui[middle] - 1.5))
    assert middle.sum() > 100 and np.max(distance) < 0.05


def test_eye_closed_and_few_samples():
    rng = np.random.RandomState(12)
    ui  = 1e-7
    # Levels at +/-1 V with 0.4 V RMS, crossings with 0.2 UI RMS: 6 sigma is more than the eye,
    # reported as 0 (closed), not negative.
    n = 1000.0
    levels = np.array([[n, -n, n*(1 + 0.16)], [n, n, n*(1 + 0.16)]])
    m = eye_measurements(levels, np.array([n, n*(0.2*ui)**2, -ui/2, ui/2]), ui)
    assert m.height_v == 0.0 and m.width_s == 0.0 and m.width_ui == 0.0
    assert abs(m.top_v + 0.2) < 1e-9 and abs(m.bottom_v - 0.2) < 1e-9 and abs(m.jitter_rms_s - 0.2*ui) < 1e-15
    # Moments without enough samples/edges: NaN, not numbers.
    m = eye_measurements(np.array([[3, 0, 0], [3, 3, 3]]), np.array([3, 0, 0, 0]), 1e-6)
    assert np.isnan(m.height_v) and np.isnan(m.width_s) and np.isnan(m.one_v)
    # 2.5 samples per UI only (4 Mbit/s at 10 MS/s): the fold still works (equivalent time).
    ui = 1/4.0013e6
    v, _ = nrz(rng.randint(0, 2, 4200), ui, 10000, fs=10e6, rise=0.6*ui)
    e = measure_eye(v, 10e6)
    assert e.ok and abs(e.unit_interval_s/ui - 1) < 1e-4
    assert abs(e.measurements.one_v - 1) < 0.01 and e.measurements.height_v > 1.9


def test_eye_clock_and_sine():
    t = np.arange(100000)/FS
    f = 10.0123e6
    # Sine and 50% clock: seen as 1010 data, UI = half a period.
    for v in (np.sin(2*np.pi*f*t), trapezoid(np.sort(np.concatenate(clock_edges(f, 100000))), 100000)):
        e = analyze_eye(wave(v), 0)
        assert e.ok and e.clock_edges == "both"
        assert abs(e.unit_interval_s*2*f - 1) < 1e-5
        m = e.measurements
        assert m.height_v > 1.7 and m.width_ui > 0.95
    # 40% duty cycle: not 1010 data, the clock is taken from the rising edges (UI = one period).
    rising, falling = clock_edges(f, 100000, duty=0.4)
    e = analyze_eye(wave(trapezoid(np.stack([rising, falling], axis=1).reshape(-1), 100000)), 0)
    assert e.ok and e.clock_edges == "rising" and abs(e.unit_interval_s*f - 1) < 1e-6
    assert e.n_edges == len(rising)


def test_eye_no_edges():
    rng = np.random.RandomState(0)
    for v in (np.zeros(10000), np.full(10000, -0.4), 0.002*rng.randn(10000)):
        e = analyze_eye(wave(v, range_v=4.0), 0)
        assert e.status == "no signal" and len(e.phase_ui) == 0
        assert np.isnan(e.measurements.height_v) and np.isnan(e.measurements.width_s)
    t = np.arange(10000)/FS
    assert analyze_eye(wave(np.where(t < 5e-6, -1.0, 1.0)), 0).status == "too few edges"
    assert analyze_eye(wave(np.zeros(0)), 0).status == "no signal"
    assert analyze_eye(None, 0).status == "no channel"
    # Noise alone using the range: edges at random, no clock.
    assert analyze_eye(wave(rng.randn(20000), range_v=8.0), 0).status == "no lock"
    # Hires waveform.
    ui = 1e-7
    v, _ = nrz(rng.randint(0, 2, 1000), ui, 100000)
    e = analyze_eye(hires(v), 0)
    assert e.ok and abs(e.unit_interval_s/ui - 1) < 1e-6 and abs(e.measurements.height_v - 2.0) < 1e-3


def test_eye_histogram_and_accumulator():
    phase = np.array([0.0, 0.999, 1.0, 1.999, 0.5, 0.5])
    volts = np.array([-1.0, -0.001, 0.0, 0.999, 5.0, -5.0]) # The last two are outside of the window.
    h = eye_histogram(phase, volts, -1.0, 1.0, cols=4, rows=2)
    assert h.shape == (2, 4) and h.sum() == 4
    assert h[0, 0] == 1 and h[0, 1] == 1 and h[1, 2] == 1 and h[1, 3] == 1
    assert eye_histogram(np.zeros(0), np.zeros(0), -1, 1).sum() == 0
    assert eye_histogram(phase, volts, 1.0, 1.0).sum() == 0

    rng = np.random.RandomState(1)
    ui  = 1e-7
    acc = EyeAccumulator(cols=64, rows=32)
    results = []
    for seed in range(3):
        v, _ = nrz(rng.randint(0, 2, 1000), ui, 100000, rise=5e-9, jitter=300e-12, noise=0.02, seed=seed)
        results.append(analyze_eye(wave(v), 0))
        assert acc.add(results[-1], -1.25, 1.25)
    assert acc.captures == 3 and acc.counts.sum() == 300000
    assert abs(acc.unit_interval_s/ui - 1) < 1e-5
    m = acc.measurements
    assert abs(m.height_v/(2 - 6*0.02) - 1) < 0.03 and abs(m.jitter_rms_s/300e-12 - 1) < 0.08
    assert m.jitter_pp_s >= max(r.measurements.jitter_pp_s for r in results)
    # Failed results are ignored; another bit rate or window restarts the accumulation.
    assert not acc.add(analyze_eye(wave(np.zeros(1000), range_v=4.0), 0), -1.25, 1.25)
    assert acc.captures == 3
    v, _ = nrz(rng.randint(0, 2, 1000), 2*ui, 100000)
    assert acc.add(analyze_eye(wave(v), 0), -1.25, 1.25) and acc.captures == 1
    assert acc.add(analyze_eye(wave(v), 0), -2.0, 2.0) and acc.captures == 1
    acc.clear()
    assert acc.captures == 0 and acc.counts.sum() == 0 and np.isnan(acc.measurements.height_v)

# Devices ------------------------------------------------------------------------------------------

@pytest.fixture
def demo():
    scope = open_device("demo")
    yield scope
    scope.close()


def test_demo_clock_jitter(demo):
    """"Clock Jitter" of the emulator: 1 MHz, 5 ns RMS on each edge (CH1), clean (CH2), edges on the
    sample grid: TIE = 5 ns within 15% (200 edges), period jitter = sqrt(2)*5 ns within 15%; the
    clean channel reads less than the floor of unresolved edges (289 ps)."""
    apply_library_to_generator("Clock Jitter", demo.signal_gen)
    for trigger in (None, TriggerConfig(source=0, type="rising", level=0.0)):
        w = demo.capture([0, 1], 200000, samplerate=1e9, trigger=trigger)
        assert (w.trigger_index is not None) == (trigger is not None)
        r = analyze_jitter(w, 0)
        assert r.ok and abs(r.frequency_hz/1e6 - 1) < 1e-4
        assert abs(r.tie_rms_s/5e-9 - 1) < 0.15
        assert abs(r.period_rms_s/(np.sqrt(2)*5e-9) - 1) < 0.15
        assert abs(r.duty_percent - 50) < 1.0
        c = analyze_jitter(w, 1)
        assert c.ok and not c.edges_resolved and abs(c.frequency_hz/1e6 - 1) < 1e-5
        assert c.tie_rms_s < 300e-12 and abs(c.floor_rms_s/288.7e-12 - 1) < 0.01
        assert r.tie_rms_s > 10*c.tie_rms_s


@pytest.mark.parametrize("name, rate, samplerate", [
    ("Serial NRZ (Eye Diagram)", 1e6,    100e6),
    ("PRBS-7 (Eye Diagram)",     1e6,    100e6),
    ("High-Speed Serial (Eye)",  10e6,   1e9),
    ("UART Data (Decode Demo)",  115200, 10e6),
])
def test_demo_data(demo, name, rate, samplerate):
    # Data signals of the emulator: bit rate within 1e-3, open eye at the levels of the generator
    # (+/-1.6 V within 5%), on 1 or 2 channels, 8 and 16 bits.
    apply_library_to_generator(name, demo.signal_gen)
    channels = sorted(demo.signal_gen.signal_configs)[:2] if "UART" not in name else [0]
    for mode in ("sample", "hires"):
        w = demo.capture(channels, 20000, samplerate=samplerate, mode=mode)
        for ch in channels:
            e = analyze_eye(w, ch)
            assert e.ok, (name, ch, e.status)
            assert abs(e.bit_rate_hz/rate - 1) < 1e-3
            m = e.measurements
            assert abs(m.one_v - 1.6) < 0.08 and abs(m.zero_v + 1.6) < 0.08
            assert m.height_v > 1.5 and m.width_ui > 0.8
            r = analyze_jitter(w, ch, edge="data")
            assert r.ok and abs(r.frequency_hz/rate - 1) < 1e-3
            assert abs(r.tie_rms_s - m.jitter_rms_s) < 1e-12


def test_demo_basic_signals(demo):
    # Sine, square (PWM 75%/25%), and a channel that is noise.
    apply_library_to_generator("PWM Signal (Decode Demo)", demo.signal_gen)
    w = demo.capture([0, 1], 20000, samplerate=1e6)
    for ch, duty in ((0, 75.0), (1, 25.0)):
        r = analyze_jitter(w, ch)
        assert r.ok and abs(r.frequency_hz/10e3 - 1) < 1e-3 and abs(r.duty_percent - duty) < 1.0
        assert analyze_eye(w, ch).ok
    demo.signal_gen.configure_channel(0, type="noise", amp=0.3, noise=0.0)
    demo.signal_gen.configure_channel(1, type="dc", offset=0.2, noise=0.0)
    w = demo.capture([0, 1], 20000, samplerate=1e6)
    assert analyze_eye(w, 0).status == "no lock" and analyze_jitter(w, 0, edge="data").status == "no lock"
    assert analyze_eye(w, 1).status == "no signal" and analyze_jitter(w, 1).status == "no signal"


def test_sim_device():
    # Simulated board of libthunderscope: same frequency as the measurements of the waveform.
    try:
        scope = open_device("sim:signal=square,freq=1e6")
    except (ImportError, OSError) as e:
        pytest.skip(f"device not available: {e}")
    try:
        for mode in ("sample", "hires"):
            w = scope.capture([0], 100000, samplerate=250e6, mode=mode,
                trigger=TriggerConfig(source=0, type="rising", level=0.0))
            assert w is not None
            r = analyze_jitter(w, 0)
            assert r.ok and r.n_edges > 100
            assert abs(r.frequency_hz/w.measure(0)["Freq"] - 1) < 1e-3
            assert r.tie_rms_s < 2/w.sample_rate
            e = analyze_eye(w, 0)
            assert e.ok and abs(e.bit_rate_hz/(2*r.frequency_hz) - 1) < 1e-3
    finally:
        scope.close()

# GUI ----------------------------------------------------------------------------------------------

COLORS = [(255, 220, 50), (50, 220, 255), (255, 80, 200), (80, 255, 120)]

def _waveforms():
    """Waveforms a view can receive: good and bad ones."""
    rng = np.random.RandomState(0)
    t   = np.arange(20000)/FS
    v, _ = nrz(rng.randint(0, 2, 300), 1e-7, 20000, jitter=200e-12, noise=0.02)
    sine = np.sin(2*np.pi*10.0123e6*t)
    return {
        "nrz":     wave(v),
        "sine":    wave(sine),
        "four":    Waveform.from_volts({ch: np.sin(2*np.pi*1e6*(ch + 1)*t) for ch in range(4)}, sample_rate=FS),
        "ch2only": wave(sine, ch=1),
        "hires":   hires(v),
        "trig":    wave(sine, trigger_index=10000, trigger_fraction=0.5),
        "clipped": wave(3*sine, range_v=2.0),
        "square":  wave(np.where((10.0123e6*t) % 1 < 0.5, 1.0, -1.0)),
        "dc":      wave(np.full(20000, 0.3), range_v=4.0),
        "noise":   wave(rng.randn(20000), range_v=8.0),
        "step":    wave(np.where(t < 1e-5, -1.0, 1.0)),
        "peak":    wave(sine, mode="peak"),
        "short":   wave(np.zeros(2)),
        "empty":   wave(np.zeros(0)),
        "long":    wave(np.sin(2*np.pi*100e6*np.arange(500000)/FS)), # 50000 edges: decimated trend.
    }


@pytest.fixture
def gui():
    if not os.environ.get("DISPLAY"):
        pytest.skip("no display")
    dpg = pytest.importorskip("dearpygui.dearpygui")
    dpg.create_context()
    dpg.create_viewport(title="test_jitter", width=1300, height=780)
    dpg.setup_dearpygui()
    dpg.show_viewport()
    yield dpg
    dpg.destroy_context()


def _frames(dpg, n=3):
    for _ in range(n):
        dpg.render_dearpygui_frame()


def test_gui_jitter_panel(gui):
    from scopetools.gui.jitter_panel import JitterPanel, format_time, format_frequency, time_unit, MAX_POINTS
    dpg = gui
    assert format_time(36.1e-12) == "36.1 ps" and format_time(1.5e-9) == "1.500 ns"
    assert format_time(2.5e-6) == "2.500 us" and format_time(3e-3) == "3.000 ms" and format_time(2.0) == "2.000 s"
    assert format_time(float("nan")) == "---" and format_frequency(float("nan")) == "---"
    assert format_frequency(10.0123e6) == "10.01230 MHz" and format_frequency(1500.0) == "1.50000 kHz"
    assert time_unit(5e-10) == (1e12, "ps") and time_unit(5e-8) == (1e9, "ns") and time_unit(5.0) == (1.0, "s")

    panel = JitterPanel(COLORS, max_rate_hz=None)
    with dpg.window(tag="test_window"):
        panel.create(width=660, height=130)
    waveforms = _waveforms()

    # Disabled: nothing computed.
    panel.update(waveforms["sine"])
    assert panel.result is None and dpg.get_value("jitter_status") == ""

    panel.set_state({"enabled": True})
    panel.update(None)
    for edge in ("Rise", "Fall", "Data"):
        panel._on_edge(None, edge)
        for plot in ("TIE hist", "TIE trend"):
            panel._on_plot(None, plot)
            for channel in ("CH1", "CH2", "CH4"):
                panel._on_ch(None, channel)
                for name, w in waveforms.items():
                    panel.update(w)
                    _frames(dpg, 1)
                    x, y = dpg.get_value("jitter_series")[:2]
                    assert len(x) == len(y) <= MAX_POINTS + 2, name
                    assert bool(len(x)) == panel.result.ok, name

    # The numbers shown are those of the analysis.
    panel.set_state({"channel": 0, "edge": "rising", "plot": "TIE hist"})
    panel.update(waveforms["sine"])
    _frames(dpg)
    assert panel.result.ok
    assert dpg.get_value("jitter_freq").startswith("Freq:    10.0123")
    assert f"Duty {panel.result.duty_percent:.1f}%" in dpg.get_value("jitter_freq")
    assert abs(panel.result.duty_percent - 50) < 0.5
    assert "ps RMS" in dpg.get_value("jitter_tie") and "ps RMS" in dpg.get_value("jitter_period")
    assert "edges | floor ~" in dpg.get_value("jitter_status")
    assert sum(dpg.get_value("jitter_series")[1])/2 == panel.result.n_edges # Histogram of all the edges.
    panel.update(waveforms["square"])
    assert "(fast edges)" in dpg.get_value("jitter_status")
    panel.update(waveforms["clipped"])
    assert "clipped" in dpg.get_value("jitter_status")
    panel.update(waveforms["nrz"])
    assert "not a clock" in dpg.get_value("jitter_status")
    panel.set_state({"edge": "data"})
    panel.update(waveforms["nrz"])
    assert dpg.get_value("jitter_freq").endswith("Mbit/s  UI 100.000 ns")
    assert "clock only" in dpg.get_value("jitter_period")
    for name, text in (("dc", "No signal"), ("peak", "peak-detect"), ("ch2only", "not captured"), ("step", "Too few"),
        ("noise", "not recovered")):
        panel.update(waveforms[name])
        _frames(dpg, 1)
        assert text in dpg.get_value("jitter_status"), name
        assert dpg.get_value("jitter_tie").endswith("---") and dpg.get_value("jitter_series")[0] == []

    # State: JSON-serializable round trip, bad values tolerated.
    state = panel.get_state()
    assert state == {"enabled": True, "channel": 0, "edge": "data", "plot": "TIE hist"}
    panel.set_state({"enabled": False, "channel": 9, "edge": "bogus", "plot": "bogus"})
    assert panel.get_state() == {"enabled": False, "channel": 3, "edge": "rising", "plot": "TIE hist"}
    panel.set_state(state)
    assert panel.get_state() == state and dpg.get_value("jitter_edge") == "Data"

    # Rate limit: at most max_rate_hz analyses per second, whatever the number of waveforms.
    limited = JitterPanel(COLORS, max_rate_hz=10.0)
    limited.enabled = True
    limited.update(waveforms["sine"])
    first = limited.result
    limited.update(waveforms["nrz"])
    assert first is not None and limited.result is first
    _frames(dpg)


def test_gui_eye_diagram(gui):
    from scopetools.gui.eye_diagram import EyeDiagram, EYE_COLS, EYE_ROWS
    from scopetools.gui.jitter_panel import limit_samples, MAX_SAMPLES
    dpg = gui
    eye = EyeDiagram(COLORS, max_rate_hz=None)
    with dpg.window(tag="test_window"):
        eye.create(height=560)
    waveforms = _waveforms()
    eye.update(None)
    _frames(dpg)

    # Accumulation of the captures, measurements shown.
    for _ in range(3):
        eye.update(waveforms["nrz"])
        _frames(dpg, 1)
    assert eye.eye.captures == 3 and eye.eye.counts.sum() == 3*20000
    assert "3 captures" in dpg.get_value("eye_info") and "Mbit/s | UI 100.000 ns" in dpg.get_value("eye_info")
    text = dpg.get_value("eye_measurements")
    assert "Height 1." in text and "Width 9" in text and "UI" in text
    assert dpg.get_value("eye_height_marker")[0] == [1.0, 1.0] and len(dpg.get_value("eye_width_marker")[0]) == 2
    image = eye._image()
    assert image.shape == (EYE_COLS*EYE_ROWS*4,) and image.dtype == np.float32
    assert 0.0 <= image.min() and image.max() <= 1.0
    # The texture is the density, top row = highest voltage: the one level is in the upper half.
    lit = image.reshape(EYE_ROWS, EYE_COLS, 4)[:, :, :3].sum(axis=2) > 0
    assert lit.sum() == (eye.eye.counts > 0).sum()
    assert lit[int(EYE_ROWS*0.1), EYE_COLS//2] and not lit[EYE_ROWS//2, EYE_COLS//2]

    # A capture without result keeps the picture and says why.
    for name, text in (("dc", "No signal"), ("peak", "peak-detect"), ("ch2only", "not captured"), ("step", "Too few"),
        ("noise", "not recovered"), ("empty", "No signal"), ("short", "No signal")):
        eye.update(waveforms[name])
        _frames(dpg, 1)
        assert text in dpg.get_value("eye_info"), name
        assert eye.eye.captures == 3

    # Every waveform, every channel, with and without persistence, given bit rate.
    for persist in (True, False):
        eye._on_persist(None, persist)
        for channel in ("CH1", "CH2", "CH4"):
            eye._on_ch(None, channel)
            assert eye.eye.captures == 0 and dpg.get_value("eye_measurements") == "Eye: ---"
            for name, w in waveforms.items():
                eye.update(w)
                _frames(dpg, 1)
                assert eye.eye.captures <= (len(waveforms) if persist else 1)
    eye._on_ch(None, "CH1")
    eye._on_bitrate(None, 10.0)
    eye.update(waveforms["nrz"])
    assert eye.result.ok and abs(eye.result.bit_rate_hz/10e6 - 1) < 1e-3
    eye._on_bitrate(None, 3.3) # Wrong bit rate: no lock, no exception.
    eye.update(waveforms["nrz"])
    assert not eye.result.ok and "set the bit rate" in dpg.get_value("eye_info")
    eye._on_clear()
    _frames(dpg)
    assert dpg.get_value("eye_height_marker")[0] == [] and eye._image().max() == 1.0 # Alpha only.

    # State.
    state = eye.get_state()
    assert state == {"channel": 0, "bit_rate": 3.3e6, "persist": False}
    eye.set_state({"channel": -3, "bit_rate": -1.0, "persist": True})
    assert eye.get_state() == {"channel": 0, "bit_rate": 0.0, "persist": True}
    eye.set_state({"channel": 1, "bit_rate": 2e6})
    assert dpg.get_value("eye_ch") == "CH2" and abs(dpg.get_value("eye_bitrate") - 2.0) < 1e-6

    # Rate limit.
    eye.set_state({"channel": 0, "bit_rate": 0.0})
    eye._throttle.period = 1/15.0
    eye.update(waveforms["nrz"])
    eye.update(waveforms["nrz"])
    assert eye.eye.captures == 1
    # Long captures: only the start is analyzed.
    assert limit_samples(waveforms["long"], 0).n_samples == MAX_SAMPLES < waveforms["long"].n_samples
    assert limit_samples(waveforms["nrz"], 0) is waveforms["nrz"] and limit_samples(waveforms["nrz"], 2) is waveforms["nrz"]
    _frames(dpg)


def test_gui_demo_stream(gui, demo):
    # Both parts fed by the emulator, as in the application (two channels, triggered captures).
    from scopetools.gui.jitter_panel import JitterPanel
    from scopetools.gui.eye_diagram import EyeDiagram
    dpg = gui
    eye, panel = EyeDiagram(COLORS, max_rate_hz=None), JitterPanel(COLORS, max_rate_hz=None)
    with dpg.window(tag="test_window"):
        eye.create(height=560)
        panel.create(height=130)
    panel.set_state({"enabled": True, "edge": "data"})
    apply_library_to_generator("PRBS-7 (Eye Diagram)", demo.signal_gen)
    for i in range(10):
        w = demo.capture([0, 1], 10000, samplerate=100e6, trigger=TriggerConfig(source=0, type="rising", level=0.0))
        eye.update(w)
        panel.update(w)
        _frames(dpg, 1)
    assert eye.eye.captures == 10 and panel.result.ok
    assert abs(eye.eye.unit_interval_s/1e-6 - 1) < 1e-3
    assert eye.eye.measurements.height_v > 2.0
