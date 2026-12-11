#!/usr/bin/env python3

# Tests of the pass/fail tools: mask test, event search, anomaly detection and measurement alerts.
# The cores are checked on synthesized signals with known answers (and on captures of the emulator
# and of the simulated device); the panels are built in a bare Dear PyGui context (needs a display).

import json
import os
import time

import numpy as np
import pytest

from scopetools.core import search as srch
from scopetools.core.alerts import AlertMonitor, AlertRule
from scopetools.core.anomaly import AnomalyDetector, student_to_sigma
from scopetools.core.device import TriggerConfig, open_device
from scopetools.core.mask_test import MaskTester, build_mask, check_mask, mask_bounds, moving_max, moving_min
from scopetools.core.waveform import ChannelInfo, Waveform

FS = 1e6  # Sample rate of the synthesized signals (Sa/s).

# Signals ------------------------------------------------------------------------------------------

def trapezoid(t, freq=1e3, amp=0.5, rise=5e-6):
    """Square wave of +/-amp with linear edges of `rise` seconds, rising through 0 V at t = 0."""
    period = 1.0/freq
    return amp*np.clip((period/4 - np.abs(((t + period/4) % period) - period/2))/(rise/2), -1, 1)

def make(n=4000, trig=2000, frac=0.0, noise=0.0, rng=None, signal=trapezoid, range_v=2.0, triggered=True,
    channels=(0,), **kwargs):
    """Waveform of `signal` with the trigger (t = 0) at sample trig - frac; returns (waveform, volts)."""
    t = (np.arange(n) - (trig - frac))/FS
    v = signal(t, **kwargs)
    if noise:
        v = v + rng.normal(0, noise, n)
    trigger = dict(trigger_index=trig, trigger_fraction=frac) if triggered else {}
    return Waveform.from_volts({ch: v for ch in channels}, sample_rate=FS, range_v=range_v, **trigger), v

def hires(v, range_v=2.0, **kwargs):
    """High-resolution (int16) waveform of v on channel 0."""
    info = ChannelInfo(index=0, range_v=range_v, resolution=range_v/65536)
    raw  = np.clip(np.round(np.asarray(v)/info.resolution), -32768, 32767).astype(np.int16)
    return Waveform(channels={0: info}, raw_data={0: raw}, sample_rate=FS, mode="hires", **kwargs)

def clock(n=4000, half=100, lo=0.0, hi=1.0):
    """Ideal clock: `half` samples low then `half` samples high, repeated."""
    return np.where((np.arange(n)//half) % 2 == 1, hi, lo).astype(np.float64)

def _demo(config, **channel):
    scope = open_device("demo", signal_configs={0: config})
    scope.configure_channel(0, **channel)
    return scope

# Mask test ----------------------------------------------------------------------------------------

def test_moving_extremes():
    rng = np.random.default_rng(0)
    x = rng.normal(size=500)
    for k in (0, 1, 2, 7, 100, 499, 5000):
        ref_max = np.array([x[max(0, i - k):i + k + 1].max() for i in range(len(x))])
        ref_min = np.array([x[max(0, i - k):i + k + 1].min() for i in range(len(x))])
        assert np.array_equal(moving_max(x, k), ref_max), k
        assert np.array_equal(moving_min(x, k), ref_min), k
    assert len(moving_max(np.zeros(0), 3)) == 0


def test_mask_envelope():
    ref, _ = make()
    v = ref.voltage(0)
    # Tolerances in seconds/volts: 3.2 us is rounded up to 4 samples at 1 MSa/s.
    mask = build_mask(ref, 0, x_tol=3.2e-6, y_tol=0.05)
    assert mask.x_tol_s == pytest.approx(4e-6) and mask.y_tol_v == 0.05
    inner = slice(4, -4)
    assert np.allclose(mask.upper[inner], (moving_max(v, 4) + 0.05)[inner])
    assert np.allclose(mask.lower[inner], (moving_min(v, 4) - 0.05)[inner])
    # No mask over the tolerance at the ends of the record (the reference is not known beyond them).
    assert np.isnan(mask.upper[:4]).all() and np.isnan(mask.lower[-4:]).all() and not np.isnan(mask.upper[inner]).any()
    assert mask.triggered and mask.t_start_s == pytest.approx(-2000/FS) and mask.time_s[2000] == pytest.approx(0.0)
    assert not mask.clipped and mask.n_samples == ref.n_samples
    # The X tolerance widens the envelope around the edges only (a Y offset would not).
    flat, edge = 1900, 2000
    assert mask.upper[flat] - v[flat] == pytest.approx(0.05) and mask.upper[edge] - v[edge] > 0.4
    # Tolerances in %: of the period (1 ms -> 2% = 20 samples) and of the amplitude (1 Vpp -> 10% = 0.1 V).
    mask = build_mask(ref, 0, x_tol=2.0, y_tol=10.0, x_unit="%", y_unit="%")
    assert mask.x_tol_s == pytest.approx(20e-6, abs=1e-6) and mask.y_tol_v == pytest.approx(0.1, rel=0.02)


def test_mask_pass_with_trigger_alignment():
    rng = np.random.default_rng(1)
    ref, _ = make(noise=0.005, rng=rng)
    tester = MaskTester()
    tester.set_reference(ref, 0, x_tol=1e-6, y_tol=0.06)
    # Same signal, other noise (12 sigma of margin), any sub-sample trigger position, and the trigger
    # elsewhere in the record: all pass.
    for i in range(200):
        w, _ = make(noise=0.005, rng=rng, frac=rng.uniform(0, 1), trig=2000 + int(rng.integers(-300, 300)))
        r = tester.test(w)
        assert r.tested and r.passed, (i, r)
        assert r.n_tested >= 4000 - 301
    assert (tester.total, tester.passed, tester.failed, tester.skipped) == (200, 200, 0, 0)
    assert tester.failure_rate == 0.0 and tester.first_failure is None


def test_mask_violation_position():
    ref, _ = make()
    mask = build_mask(ref, 0, x_tol=1e-6, y_tol=0.05)
    # 3-sample glitch of +0.2 V on a flat part, 150 samples after the trigger; trigger moved by 40.
    w, v = make(trig=2040)
    v = v.copy()
    v[2190:2193] += 0.2
    w = Waveform.from_volts({0: v}, sample_rate=FS, range_v=2.0, trigger_index=2040)
    r = check_mask(mask, w)
    assert r.tested and not r.passed
    assert r.n_violations == 3 and r.first_violation_index == 2190
    assert r.first_violation_time_s == pytest.approx(150/FS, abs=0.5/FS)  # Within half a sample.
    assert r.worst_excess_v == pytest.approx(0.15, abs=2.0/256)           # 0.2 V - 0.05 V, within a code.
    # Below the mask too.
    v[2190:2193] -= 0.4
    r = check_mask(mask, Waveform.from_volts({0: v}, sample_rate=FS, range_v=2.0, trigger_index=2040))
    assert not r.passed and r.n_violations == 3


def test_mask_time_tolerance():
    ref, _ = make()
    late = lambda t, **kw: trapezoid(t - 6e-6, **kw)  # Every edge 6 samples late.
    w, _ = make(signal=late)
    assert not check_mask(build_mask(ref, 0, x_tol=3e-6, y_tol=0.05), w).passed
    assert check_mask(build_mask(ref, 0, x_tol=8e-6, y_tol=0.05), w).passed
    # A voltage tolerance alone does not accept it: 20% of the amplitude and still out.
    assert not check_mask(build_mask(ref, 0, x_tol=0.0, y_tol=0.2), w).passed
    # Amplitude 15% high: out with 10% in Y whatever the X tolerance, in with 20%.
    w, _ = make(amp=0.575)
    assert not check_mask(build_mask(ref, 0, x_tol=20e-6, y_tol=0.05), w).passed
    assert check_mask(build_mask(ref, 0, x_tol=1e-6, y_tol=0.1), w).passed


def test_mask_not_comparable():
    ref, _ = make()
    tester = MaskTester(stop_on_fail=True)
    assert not tester.test(ref).tested and tester.total == 0 and tester.skipped == 0  # No mask yet.
    tester.set_reference(ref, 0, x_tol=1e-6, y_tol=0.05)
    free, _ = make(triggered=False)
    r = tester.test(free)
    assert not r.tested and r.reason == "not triggered"
    other_rate = ref.replace(ref.raw_data, sample_rate=2*FS)
    assert tester.test(other_rate).reason == "sample rate changed"
    assert tester.test(ref.replace(ref.raw_data, mode="peak")).reason == "acquisition mode changed"
    other_ch, _ = make(channels=(1,))
    assert not tester.test(other_ch).tested
    assert not tester.test(None).tested
    far = ref.replace(ref.raw_data, trigger_index=20000)  # Trigger so far that nothing overlaps.
    assert tester.test(far).reason == "outside the mask"
    assert (tester.total, tester.skipped) == (0, 6) and not tester.stop_requested

    # Reference not triggered: the mask is aligned on the first sample (levels, single shots).
    dc = lambda t, **kw: np.full(len(t), 0.3)
    ref, _ = make(signal=dc, triggered=False)
    mask = build_mask(ref, 0, y_tol=0.05)
    assert not mask.triggered and mask.t_start_s == 0.0
    assert check_mask(mask, make(signal=dc, triggered=False)[0]).passed
    r = check_mask(mask, make(signal=lambda t, **kw: np.full(len(t), 0.4), triggered=False)[0])
    assert not r.passed and r.n_violations == 4000 and r.first_violation_time_s == 0.0
    # No period in a DC level: the time tolerance cannot be a % of it.
    with pytest.raises(ValueError):
        build_mask(ref, 0, x_tol=1.0, x_unit="%")
    with pytest.raises(ValueError):
        build_mask(ref, 0, x_tol=2.5e-3)              # Longer than half the record.
    with pytest.raises(ValueError):
        build_mask(ref, 3)
    with pytest.raises(ValueError):
        build_mask(Waveform.from_volts({0: [0.0]}), 0)


def test_mask_counters_and_stop_on_fail():
    ref, _ = make()
    tester = MaskTester()
    tester.set_reference(ref, 0, x_tol=1e-6, y_tol=0.05)
    bad, _ = make(amp=0.7)
    for i, w in enumerate([ref, ref, bad, ref, bad]):
        tester.test(w)
        assert tester.stop_requested is False
    assert (tester.total, tester.passed, tester.failed) == (5, 3, 2)
    assert tester.failure_rate == pytest.approx(0.4)
    assert tester.first_failure_number == 3 and tester.first_failure.first_violation_time_s is not None
    assert tester.failed_waveform is bad
    tester.stop_on_fail = True
    assert tester.stop_requested                       # The last one failed.
    tester.test(ref)
    assert not tester.stop_requested                   # Follows the last waveform: nothing to acknowledge.
    tester.reset()
    assert (tester.total, tester.failed) == (0, 0) and tester.mask is not None


def test_mask_hires_peak_channels_clipped():
    rng = np.random.default_rng(2)
    t = (np.arange(4000) - 2000)/FS
    ref = hires(trapezoid(t), trigger_index=2000)
    mask = build_mask(ref, 0, x_tol=1e-6, y_tol=0.01)
    assert check_mask(mask, hires(trapezoid(t) + rng.normal(0, 0.001, 4000), trigger_index=2000)).passed
    r = check_mask(mask, hires(trapezoid(t) + 0.02, trigger_index=2000))
    assert not r.passed and r.worst_excess_v == pytest.approx(0.01, abs=1e-4)
    # Peak detect: at least one sample of X tolerance (min and max of a pair are the same instant).
    pairs = np.repeat(trapezoid(t[::2]), 2) + np.tile([-0.01, 0.01], 2000)
    peak  = Waveform.from_volts({0: pairs}, sample_rate=FS, range_v=2.0, trigger_index=2000, mode="peak")
    mask  = build_mask(peak, 0, x_tol=0.0, y_tol=0.02)
    assert mask.x_tol_s == pytest.approx(1/FS) and check_mask(mask, peak).passed
    # 4 channels: the mask is on its channel only.
    w4, _ = make(channels=(0, 1, 2, 3))
    mask = build_mask(w4, 2, x_tol=1e-6, y_tol=0.05)
    assert mask.channel == 2 and check_mask(mask, w4).passed
    assert not check_mask(mask, make(channels=(0, 1))[0]).tested
    # Clipped reference: flagged.
    assert build_mask(make(amp=2.0)[0], 0).clipped


def test_mask_bounds_for_display():
    ref, _ = make()
    mask = build_mask(ref, 0, x_tol=2e-6, y_tol=0.05)
    upper, lower = mask_bounds(mask, ref)
    assert np.array_equal(upper, mask.upper, equal_nan=True) and np.array_equal(lower, mask.lower, equal_nan=True)
    w, _ = make(trig=1990, frac=0.5)               # Shift of 10.5 samples.
    upper, lower = mask_bounds(mask, w)
    assert len(upper) == w.n_samples and np.isnan(upper[-13:]).all() and not np.isnan(upper[:-13]).any()
    assert upper[100] == max(mask.upper[110], mask.upper[111]) and lower[100] == min(mask.lower[110], mask.lower[111])
    assert mask_bounds(mask, make(triggered=False)[0]) is None


@pytest.mark.parametrize("name", ["demo", "sim"])
def test_mask_on_device(name):
    if name == "demo":
        scope = _demo({"type": "square", "freq": 1e4, "amp": 0.5, "offset": 0.0, "noise": 0.005}, range_v=4.0)
        rate, level = 5e6, 0.0
    else:
        try:
            scope = open_device("sim:signal=square,freq=1e5")
        except (ImportError, OSError) as e:
            pytest.skip(f"libthunderscope not available: {e}")
        rate, level = 125e6, 0.0
    try:
        trigger = TriggerConfig(source=0, type="rising", level=level, mode="normal", position=0.5)
        ref = scope.capture([0], 5000, samplerate=rate, trigger=trigger)
        assert ref is not None and ref.trigger_time is not None
        level = float(np.mean(ref.voltage(0)))     # Middle of the signal, whatever the device gives.
        trigger.level = level
        ref = scope.capture([0], 5000, samplerate=rate, trigger=trigger)
        tester = MaskTester()
        mask = tester.set_reference(ref, 0, x_tol=2.0, x_unit="%", y_tol=15.0, y_unit="%")
        assert mask.x_tol_s > 0 and mask.y_tol_v > 0
        for _ in range(50):
            tester.test(scope.capture([0], 5000, samplerate=rate, trigger=trigger))
        assert (tester.total, tester.failed) == (50, 0), tester.last_result
        # Same captures 30% of the amplitude higher: all fail.
        for _ in range(5):
            w = scope.capture([0], 5000, samplerate=rate, trigger=trigger)
            info = w.channels[0]
            shifted = Waveform(channels={0: ChannelInfo(**{**info.__dict__, "offset_v": info.offset_v + 2*mask.y_tol_v})},
                raw_data=w.raw_data, sample_rate=w.sample_rate, trigger_index=w.trigger_index,
                trigger_fraction=w.trigger_fraction, mode=w.mode)
            tester.test(shifted)
        assert tester.failed == 5 and tester.failure_rate == pytest.approx(5/55)
        # Without trigger: skipped, not failed.
        free = scope.capture([0], 5000, samplerate=rate)
        assert not tester.test(free).tested and tester.total == 55
    finally:
        scope.close()

# Search -------------------------------------------------------------------------------------------

def test_search_edges_interpolated():
    v = np.full(400, -1.0)
    v[101:200] = 1.0
    v[100] = -0.5            # Rising: -0.5 at 100, +1 at 101 -> crosses 0 at 100 + 1/3.
    v[200] = 0.25            # Falling: +1 at 199, 0.25 at 200, -1 at 201 -> crosses 0 at 200.2.
    v[301:] = 1.0            # Rising between 300 and 301 -> 300.5.
    r = srch.search_edges(v, FS, 0.0, hyst=0.5, slope="both")
    assert list(r.kind) == ["rising", "falling", "rising"] and r.count == len(r) == 3
    assert np.allclose(r.time_s*FS, [100 + 1/3, 200.2, 300.5], atol=1e-9)
    assert np.all(r.width_s == 0) and np.all(r.value_v == 0.0)
    assert np.allclose(srch.search_edges(v, FS, 0.0, slope="rising").time_s*FS, [100 + 1/3, 300.5])
    assert np.allclose(srch.search_edges(v, FS, 0.0, slope="falling").time_s*FS, [200.2])
    # Another level: the position follows it.
    assert srch.search_edges(v, FS, 0.5, slope="rising").time_s[0]*FS == pytest.approx(100 + 2/3)


def test_search_edges_hysteresis():
    rng = np.random.default_rng(3)
    # Slow noisy edges (100 samples of ramp, noise of 5% of the amplitude): one edge per transition
    # with hysteresis, several without.
    w, v = make(n=8000, trig=4000, rise=100e-6, noise=0.025, rng=rng)
    with_h = srch.search_edges(v, FS, 0.0, hyst=0.2, slope="both")
    assert len(with_h) == 15       # Edges every 500 samples; the one on sample 0 has no "before".
    assert list(with_h.kind[:2]) == ["rising", "falling"] or list(with_h.kind[:2]) == ["falling", "rising"]
    assert np.all(with_h.kind[1:] != with_h.kind[:-1])                  # Alternate.
    rising = with_h.time_s[with_h.kind == "rising"]
    assert np.allclose(np.diff(rising), 1e-3, atol=10e-6)               # Period within 1% (noise on the ramp).
    assert len(srch.search_edges(v, FS, 0.0, hyst=0.0, slope="both")) > 15


def test_search_pulses_by_width():
    v = np.zeros(2000)
    starts, widths = [100, 300, 600, 1000], [10, 20, 50, 100]
    for s, wd in zip(starts, widths):
        v[s:s + wd] = 1.0
    v[1900:] = 1.0  # Pulse cut by the end of the record: not reported.
    r = srch.search_pulses(v, FS, 0.5, hyst=0.2)
    assert np.allclose(r.time_s*FS, np.array(starts) - 0.5) and np.allclose(r.width_s*FS, widths)
    assert np.all(r.kind == "pulse+") and np.all(r.value_v == 1.0)
    assert np.allclose(srch.search_pulses(v, FS, 0.5, max_width=25e-6).width_s*FS, [10, 20])           # Shorter than.
    assert np.allclose(srch.search_pulses(v, FS, 0.5, min_width=25e-6).width_s*FS, [50, 100])          # Longer than.
    assert np.allclose(srch.search_pulses(v, FS, 0.5, min_width=15e-6, max_width=60e-6).width_s*FS, [20, 50])
    # Negative pulses: the gaps between the positive ones (the first low part has no falling edge).
    neg = srch.search_pulses(v, FS, 0.5, polarity="negative")
    assert np.allclose(neg.width_s*FS, [190, 280, 350, 800]) and np.all(neg.kind == "pulse-") and np.all(neg.value_v == 0)
    both = srch.search_pulses(v, FS, 0.5, polarity="both")
    assert len(both) == 8 and np.all(np.diff(both.time_s) > 0)
    # Width measured on interpolated crossings: 1.5 V/sample edges crossing 0.5 V.
    v = np.zeros(200); v[50:60] = [0.25, 1, 1, 1, 1, 1, 1, 1, 1, 0.75]   # Crosses 0.5 at 50 + 1/3...
    r = srch.search_pulses(v, FS, 0.5)
    assert r.time_s[0]*FS == pytest.approx(50 + 1/3) and r.width_s[0]*FS == pytest.approx(9.0)  # Ends at 59 + 1/3.


def test_search_glitches():
    v = clock()
    assert len(srch.search_glitches(v, FS, 0.5, hyst=0.2)) == 0     # Clean clock: nothing.
    v[1030:1033] = 1.0   # 3-sample positive glitch in a low part.
    v[2150:2152] = 0.0   # 2-sample negative glitch in a high part.
    r = srch.search_glitches(v, FS, 0.5, hyst=0.2)                  # Auto: < 1/4 of the median width.
    assert list(r.kind) == ["glitch+", "glitch-"]
    assert np.allclose(r.time_s*FS, [1029.5, 2149.5]) and np.allclose(r.width_s*FS, [3, 2])
    assert len(srch.search_glitches(v, FS, 0.5, hyst=0.2, max_width=2.5e-6)) == 1
    assert list(srch.search_glitches(v, FS, 0.5, polarity="positive").kind) == ["glitch+"]
    assert list(srch.search_glitches(v, FS, 0.5, polarity="negative").kind) == ["glitch-"]
    # With noise (2% of the amplitude) the same two events and nothing else.
    noisy = v + np.random.default_rng(4).normal(0, 0.02, len(v))
    r = srch.search_glitches(noisy, FS, 0.5, hyst=0.2)
    assert list(r.kind) == ["glitch+", "glitch-"] and np.allclose(r.time_s*FS, [1029.5, 2149.5], atol=0.2)


def test_search_runts():
    v = clock()
    assert len(srch.search_runts(v, FS, 0.25, 0.75)) == 0
    v[1020:1050] = 0.5   # Positive runt: half amplitude, in a low part.
    v[2130:2140] = 0.4   # Negative runt: falls to 0.4 from the high level.
    r = srch.search_runts(v, FS, 0.25, 0.75, hyst=0.05)
    assert list(r.kind) == ["runt+", "runt-"]
    assert np.allclose(r.time_s*FS, [1019.5, 2130 - 1 + 0.25/0.6]) and np.allclose(r.value_v, [0.5, 0.4])
    assert r.width_s[0]*FS == pytest.approx(30) and r.width_s[1]*FS == pytest.approx(10 - 0.25/0.6 + 0.35/0.6)
    assert list(srch.search_runts(v, FS, 0.25, 0.75, polarity="positive").kind) == ["runt+"]
    assert list(srch.search_runts(v, FS, 0.25, 0.75, polarity="negative").kind) == ["runt-"]
    # Slow edges (several samples between the thresholds) are not runts; noise on the levels neither.
    rng = np.random.default_rng(5)
    _, slow = make(n=8000, trig=4000, rise=40e-6, noise=0.02, rng=rng)
    assert len(srch.search_runts(slow, FS, -0.25, 0.25, hyst=0.1)) == 0
    # Levels close to a threshold: the noise crosses it, the excursion condition rejects it.
    near = clock(lo=0.24, hi=1.0) + rng.normal(0, 0.01, 4000)
    assert len(srch.search_runts(near, FS, 0.25, 0.75, hyst=0.0)) > 0
    assert len(srch.search_runts(near, FS, 0.25, 0.75, hyst=0.1)) == 0
    assert len(srch.search_runts(v, FS, 0.75, 0.25)) == 0   # Thresholds swapped: nothing, no error.


def test_search_window():
    v = clock(n=2000)
    v[650:850] = 0.5      # Stays at half level for 200 samples.
    v[1900:] = 0.5        # Enters the window and stays until the end.
    r = srch.search_window(v, FS, 0.3, 0.7)
    assert np.allclose(r.time_s*FS, [650, 1900]) and np.allclose(r.width_s*FS, [200, 100])
    assert np.all(r.kind == "inside") and np.allclose(r.value_v, 0.5)
    out = srch.search_window(v, FS, 0.3, 0.7, mode="outside")
    assert out.time_s[0]*FS == 850 and np.all(out.kind == "outside")     # The start of the record is not an entry.
    # Edges going through the window (10 samples) are removed with a minimum width.
    _, slow = make(n=4000, rise=50e-6)
    assert len(srch.search_window(slow, FS, -0.1, 0.1)) == 8
    assert len(srch.search_window(slow, FS, -0.1, 0.1, min_width=20e-6)) == 0
    assert len(srch.search_window(slow, FS, -0.1, 0.1, max_width=20e-6)) == 8


def test_search_degenerate_inputs():
    for v in (np.zeros(0), np.zeros(1), np.zeros(2), np.full(1000, 0.3)):
        assert len(srch.search_edges(v, FS, 0.0, 0.1)) == 0
        assert len(srch.search_pulses(v, FS, 0.0, 0.1, polarity="both")) == 0
        assert len(srch.search_glitches(v, FS, 0.0, 0.1)) == 0
        assert len(srch.search_runts(v, FS, -0.1, 0.1)) == 0
        assert len(srch.search_window(v, FS, -0.1, 0.1)) == 0
        w = Waveform.from_volts({0: v}, sample_rate=FS)
        for kind in srch.SEARCH_KINDS:
            assert len(srch.search(w, 0, kind)) == 0
    assert len(srch.search(None, 0, "rising")) == 0
    w, _ = make()
    assert len(srch.search(w, 1, "rising")) == 0 and len(srch.search(w, 0, "nothing")) == 0
    # One edge only: an edge, no pulse.
    step = np.where(np.arange(100) >= 50, 1.0, 0.0)
    assert len(srch.search_edges(step, FS, 0.5)) == 1 and len(srch.search_pulses(step, FS, 0.5, polarity="both")) == 0
    levels = srch.auto_levels(np.zeros(0))
    assert levels["level"] == 0.0


def test_search_waveform_auto_levels():
    rng = np.random.default_rng(6)
    # 8-bit, 4 channels, noisy, clipped (amplitude beyond the range): 4 periods, an edge every 500
    # samples from sample 0 (that one cannot be seen) -> 7 edges.
    w, _ = make(noise=0.01, rng=rng, channels=(0, 1, 2, 3))
    for ch in range(4):
        r = srch.search(w, ch, "edge")
        assert len(r) == 7
        assert np.allclose(np.diff(r.time_s[r.kind == "rising"]), 1e-3, atol=1e-6)   # 1 kHz within 1e-3.
    assert srch.search(w, 0, "rising").time_s[1]*FS == pytest.approx(2000, abs=0.5)  # The one at the trigger.
    clipped, _ = make(amp=3.0)
    assert clipped.clipped(0) and len(srch.search(clipped, 0, "edge")) == 7
    # Auto levels are not moved by a glitch: base 0, top 1 -> level 0.5, runt thresholds 0.25/0.75.
    v = clock(); v[1030:1033] = 3.0
    levels = srch.auto_levels(v)
    assert levels == pytest.approx({"level": 0.5, "hyst": 0.2, "low": 0.25, "high": 0.75})
    # Hires, with a runt and a glitch found with the automatic levels.
    v = clock(); v[1020:1050] = 0.5; v[2150:2152] = 0.0
    h = hires(v, range_v=4.0)
    assert list(srch.search(h, 0, "runt").kind) == ["runt+"]
    g = srch.search(h, 0, "glitch")
    assert list(g.kind) == ["glitch-"] and g.time_s[0]*FS == pytest.approx(2149.5, abs=0.01)
    assert len(srch.search(h, 0, "pulse+")) == 20 and len(srch.search(h, 0, "pulse+", min_width=150e-6)) == 0
    assert len(srch.search(h, 0, "pulse-", max_width=5e-6)) == 1
    assert len(srch.search(h, 0, "inside", min_width=20e-6)) == 1
    # Manual levels.
    assert len(srch.search(h, 0, "rising", level=0.9, hyst=0.05)) == 21   # 20 pulses + the end of the glitch.


def test_search_peak_detect():
    # Peak detect: each pair is (min, max) of two instants. A clean clock seen through it must not
    # show a glitch on its falling edges (min then max inside the pair of the edge).
    fine  = 1.0 - clock(n=8000, half=101)                # Falling edges on odd samples: inside a pair.
    fine[3101] = 0.0                                     # One-sample glitch in a high part.
    pairs = np.stack([fine.reshape(-1, 2).min(axis=1), fine.reshape(-1, 2).max(axis=1)], axis=1).ravel()
    w = Waveform.from_volts({0: pairs}, sample_rate=FS, range_v=4.0, mode="peak")
    truth = srch.search_edges(fine, FS, 0.5, slope="both")
    found = srch.search(w, 0, "edge")
    assert len(found) == len(truth) and list(found.kind) == list(truth.kind)
    assert np.allclose(found.time_s, truth.time_s, atol=2.01/FS)   # Within the two samples of a pair.
    g = srch.search(w, 0, "glitch")
    assert len(g) == 1 and g.kind[0] == "glitch-" and g.time_s[0]*FS == pytest.approx(3101, abs=2)
    # Without unfolding, the falling edges inside a pair look like glitches.
    assert len(srch.search_glitches(pairs, FS, 0.5, 0.2, max_width=5e-6)) > 30


def test_search_on_demo_capture():
    scope = _demo({"type": "square", "freq": 1e4, "amp": 0.5, "offset": 0.0, "noise": 0.01}, range_v=4.0)
    try:
        w = scope.capture([0], 10000, samplerate=5e6, trigger=TriggerConfig(source=0, level=0.0, mode="normal"))
        r = srch.search(w, 0, "rising")
        assert len(r) in (19, 20, 21)                                     # 2 ms of a 10 kHz clock.
        assert np.allclose(np.diff(r.time_s), 1e-4, atol=1.5/5e6)         # Period within 1.5 samples...
        assert np.mean(np.diff(r.time_s)) == pytest.approx(1e-4, rel=1e-3) # ... and 1e-3 in average.
        assert np.min(np.abs(r.time_s - w.trigger_time)) < 1.01/5e6       # An edge at the trigger.
        p = srch.search(w, 0, "pulse+")
        assert np.allclose(p.width_s, 0.5e-4, atol=1.5/5e6)               # Two edges: within 1.5 samples.
        assert len(srch.search(w, 0, "glitch")) == 0 and len(srch.search(w, 0, "runt")) == 0
    finally:
        scope.close()

# Anomaly detection --------------------------------------------------------------------------------

def test_student_to_sigma():
    # Converges to the identity; against known two-sided quantiles of Student's t (31 degrees of
    # freedom): t = 2.0395 for 5% (1.960 sigma), t = 3.633 for 0.1% (3.291 sigma). Within 1%.
    assert student_to_sigma(5.0, 1e7) == pytest.approx(5.0, rel=1e-4)
    assert student_to_sigma(2.0395, 31) == pytest.approx(1.960, rel=0.01)
    assert student_to_sigma(-3.633, 31) == pytest.approx(3.291, rel=0.01)
    assert student_to_sigma(2.3646, 7) == pytest.approx(1.960, rel=0.02)
    z = student_to_sigma(np.linspace(0, 50, 100), 31)
    assert np.all(np.diff(z) > 0)


def test_anomaly_learning():
    rng = np.random.default_rng(7)
    det = AnomalyDetector(n_learn=64)
    for i in range(64):
        assert not det.learned and det.n_learned == i
        r = det.check(make(noise=0.02, rng=rng)[0])
        assert r.status == "learning" and not r.is_anomaly
    assert det.learned and det.total == 0 and det.trigger_index == 2000 and det.sample_rate == FS
    _, clean = make()
    flat = np.abs(clean) == 0.5
    # Mean within 4 standard errors of the signal (+ half a code); sigma of the noise within 15% in
    # average over the flat parts (quantization adds 1/12 of a code squared: < 1%).
    assert np.max(np.abs(det.mean - clean)[flat]) < 4*0.02/8 + 1.0/256
    assert np.mean(det.sigma[flat]) == pytest.approx(0.02, rel=0.15)
    assert det.check(make(noise=0.02, rng=rng)[0]).status == "ok" and det.total == 1
    assert AnomalyDetector(n_learn=1).n_learn == 8   # Not less than MIN_LEARN.


def test_anomaly_no_false_positive():
    # 500 clean captures of 4000 points with gaussian noise, a random sub-sample trigger position
    # (jitter on the edges) and the default settings (64 learned, 6 sigma): no false alarm.
    rng = np.random.default_rng(8)
    det = AnomalyDetector()
    scores = []
    for _ in range(564):
        r = det.check(make(noise=0.02, rng=rng, frac=rng.uniform(0, 1))[0])
        assert r.status in ("learning", "ok"), r
        scores.append(r.score)
    assert det.total == 500 and det.n_anomalies == 0 and len(det.anomalies) == 0
    assert 3.0 < max(scores) < 6.0   # 2e6 points: the largest is expected around 5 sigma.


def test_anomaly_glitch_detected():
    rng = np.random.default_rng(9)
    det = AnomalyDetector(keep=4)
    for _ in range(64):
        det.check(make(noise=0.02, rng=rng)[0])
    # Glitch of 3 samples and 0.25 V (12 times the noise) 300 samples before the trigger.
    for k in range(6):
        w, v = make(noise=0.02, rng=rng)
        v[1700:1703] -= 0.25
        w = Waveform.from_volts({0: v}, sample_rate=FS, range_v=2.0, trigger_index=2000)
        r = det.check(w)
        assert r.is_anomaly and r.score > 6.0 and 1 <= r.n_points <= 3
        assert 1700 <= r.index <= 1702 and r.time_s == pytest.approx(-300/FS, abs=2.01/FS)
        assert r.deviation_v == pytest.approx(-0.25, abs=0.08)       # 4 sigma of noise.
        assert det.check(make(noise=0.02, rng=rng)[0]).status == "ok"
    assert det.n_anomalies == 6 and det.total == 12
    assert len(det.anomalies) == 4 and [a.number for a in det.anomalies] == [5, 7, 9, 11]   # The last 4.
    assert det.anomalies[-1].waveform is w and det.anomalies[-1].result is r
    # A whole waveform that changes (amplitude +50%: 12 sigma) is an anomaly too.
    assert det.check(make(noise=0.02, rng=rng, amp=0.75)[0]).n_points > 3000
    det.reset()
    assert not det.learned and det.total == 0 and len(det.anomalies) == 0 and det.mean is None


def test_anomaly_min_points():
    rng = np.random.default_rng(10)
    det = AnomalyDetector(min_points=3)
    for _ in range(64):
        det.check(make(noise=0.02, rng=rng)[0])
    _, v = make(noise=0.02, rng=rng)
    spike = v.copy(); spike[1000] += 0.4
    assert det.check(Waveform.from_volts({0: spike}, sample_rate=FS, range_v=2.0, trigger_index=2000)).status == "ok"
    opposite = v.copy(); opposite[1000:1003] += [0.4, -0.4, 0.4]     # Not on the same side.
    assert det.check(Waveform.from_volts({0: opposite}, sample_rate=FS, range_v=2.0, trigger_index=2000)).status == "ok"
    glitch = v.copy(); glitch[1000:1004] += 0.4
    r = det.check(Waveform.from_volts({0: glitch}, sample_rate=FS, range_v=2.0, trigger_index=2000))
    assert r.is_anomaly and r.n_points == 4 and 1000 <= r.index <= 1003
    det.min_points = 1
    assert det.check(Waveform.from_volts({0: spike}, sample_rate=FS, range_v=2.0, trigger_index=2000)).is_anomaly


def test_anomaly_time_tolerance():
    # Edges one sample late (0.2 V on the samples of the edges, 10 times the noise): not an anomaly
    # with the default tolerance of one sample, one without it. Two samples late: an anomaly.
    rng = np.random.default_rng(14)
    late = lambda samples: make(noise=0.02, rng=rng, signal=lambda t, **kw: trapezoid(t - samples/FS))[0]
    det, strict = AnomalyDetector(), AnomalyDetector(time_tolerance=0)
    for _ in range(64):
        w = make(noise=0.02, rng=rng)[0]
        det.check(w); strict.check(w)
    assert det.check(late(1)).status == "ok" and strict.check(late(1)).is_anomaly
    r = det.check(late(2))
    assert r.is_anomaly and r.index % 500 < 6                      # On an edge (every 500 samples).
    # A glitch on a flat part is seen the same with and without the tolerance.
    _, v = make(noise=0.02, rng=rng); v[1700:1703] += 0.25
    w = Waveform.from_volts({0: v}, sample_rate=FS, range_v=2.0, trigger_index=2000)
    assert det.check(w).is_anomaly and strict.check(w).is_anomaly


def test_anomaly_alignment_and_skips():
    rng = np.random.default_rng(11)
    det = AnomalyDetector()
    # A setup change while learning starts the learning again.
    for _ in range(10):
        det.check(make(noise=0.02, rng=rng, n=3000)[0])
    for _ in range(64):
        assert det.check(make(noise=0.02, rng=rng)[0]).status == "learning"
    assert det.learned and len(det.mean) == 4000
    # Trigger elsewhere in the record (other pre-trigger): compared on the common part, no alarm.
    r = det.check(make(noise=0.02, rng=rng, trig=1900)[0])
    assert r.status == "ok"
    w, v = make(noise=0.02, rng=rng, trig=1900)
    v[1000:1003] += 0.3
    r = det.check(Waveform.from_volts({0: v}, sample_rate=FS, range_v=2.0, trigger_index=1900))
    assert r.is_anomaly and 1000 <= r.index <= 1002 and r.time_s == pytest.approx(-900/FS, abs=2.01/FS)
    # Not comparable: skipped with the reason, never an anomaly.
    total = det.total
    assert det.check(make(triggered=False)[0]).reason == "not triggered"
    assert "setup changed" in det.check(make(n=2000, trig=1000)[0]).reason
    assert "setup changed" in det.check(make(range_v=4.0)[0]).reason
    assert det.check(make(channels=(1,))[0]).status == "skipped"
    assert det.check(None).status == "skipped"
    assert det.check(Waveform.from_volts({0: [0.0]}, sample_rate=FS)).status == "skipped"
    assert det.total == total and det.skipped == 6
    # Reference learned without trigger (a level): aligned on the first sample.
    det = AnomalyDetector()
    level = lambda t, **kw: np.full(len(t), 0.2)
    for _ in range(64):
        det.check(make(signal=level, noise=0.02, rng=rng, triggered=False)[0])
    assert det.learned and det.trigger_index is None
    assert det.check(make(signal=level, noise=0.02, rng=rng, triggered=False)[0]).status == "ok"
    r = det.check(make(signal=lambda t, **kw: np.where(np.arange(len(t)) == 700, 0.6, 0.2), noise=0.02, rng=rng,
        triggered=False)[0])
    assert r.is_anomaly and r.index == 700 and r.time_s == pytest.approx(700/FS)


def test_anomaly_quiet_signal_and_hires():
    # No noise at all: the learned sigma is 0, the half-code floor keeps a change of one code normal.
    det = AnomalyDetector()
    dc = np.full(1000, 0.25)
    for _ in range(64):
        det.check(Waveform.from_volts({0: dc}, sample_rate=FS, range_v=2.0))
    assert np.allclose(det.sigma, 0.5*2.0/256)
    one_code = dc.copy(); one_code[500] += 2.0/256
    assert det.check(Waveform.from_volts({0: one_code}, sample_rate=FS, range_v=2.0)).status == "ok"
    step = dc.copy(); step[500] += 8*2.0/256
    r = det.check(Waveform.from_volts({0: step}, sample_rate=FS, range_v=2.0))
    assert r.is_anomaly and r.index == 500 and r.n_points == 1
    # Hires (int16): 200 clean then a 3-sample glitch of 10 sigma.
    rng = np.random.default_rng(12)
    t = (np.arange(4000) - 2000)/FS
    det = AnomalyDetector()
    for _ in range(264):
        assert not det.check(hires(trapezoid(t) + rng.normal(0, 0.002, 4000), trigger_index=2000)).is_anomaly
    v = trapezoid(t) + rng.normal(0, 0.002, 4000)
    v[3000:3003] += 0.02
    r = det.check(hires(v, trigger_index=2000))
    assert r.is_anomaly and 3000 <= r.index <= 3002


def test_anomaly_adapt():
    rng = np.random.default_rng(13)
    drift = lambda i: 0.0005*i     # 25 mV/1000 waveforms... here 0.5 mV per waveform, noise 20 mV.
    fixed, adapt = AnomalyDetector(), AnomalyDetector(adapt=True, max_learn=64)
    for i in range(400):
        w = make(noise=0.02, rng=rng, signal=lambda t, **kw: trapezoid(t) + drift(i))[0]
        fixed.check(w)
        adapt.check(w)
    assert fixed.n_anomalies > 10       # 0.18 V of drift at the end: 9 sigma.
    assert adapt.n_anomalies == 0       # Followed.
    # Adapting does not learn the anomalies: a glitch is still one after many of them.
    for _ in range(50):
        _, v = make(noise=0.02, rng=rng, signal=lambda t, **kw: trapezoid(t) + drift(400))
        v[100:103] += 0.3
        assert adapt.check(Waveform.from_volts({0: v}, sample_rate=FS, range_v=2.0, trigger_index=2000)).is_anomaly


@pytest.mark.parametrize("signal", ["square", "sine"])
def test_anomaly_on_demo_captures(signal):
    # 300 captures of the emulator (noise of 40 mV rms on 1 V of amplitude, real trigger): no false
    # alarm; then a glitch of 4 samples added to a capture is found.
    scope = _demo({"type": signal, "freq": 1e4, "amp": 0.5, "offset": 0.0, "noise": 0.02}, range_v=4.0)
    try:
        # (Hysteresis of the trigger well above the noise: with the default one the sine sometimes
        # triggers on the wrong slope, and a reference learned on both is useless.)
        trigger = TriggerConfig(source=0, type="rising", level=0.0, hysteresis=0.3, mode="normal", position=0.5)
        det = AnomalyDetector()
        for _ in range(364):
            w = scope.capture([0], 5000, samplerate=5e6, trigger=trigger)
            assert w.trigger_index == 2500
            assert not det.check(w).is_anomaly
        assert det.total == 300 and det.n_anomalies == 0
        raw = w.raw_data[0].copy()
        raw[1100:1104] = np.clip(raw[1100:1104].astype(int) + 30, -128, 127)   # +0.47 V on a flat part.
        r = det.check(w.replace({0: raw}))
        assert r.is_anomaly and r.n_points >= 3 and 1100 <= r.index <= 1103
        assert r.time_s == pytest.approx(-1400/5e6, abs=4/5e6)
    finally:
        scope.close()

# Alerts -------------------------------------------------------------------------------------------

def _feed(rule, values):
    """Evaluates values; returns the list of 0/1 "became active"."""
    return [int(rule.evaluate(v, timestamp=100.0 + i)) for i, v in enumerate(values)]


def test_alert_hysteresis():
    # Value sitting on the limit: flickers without hysteresis, one alert with it.
    values = [1.0, 1.21, 1.19, 1.21, 1.19, 1.21, 1.1, 1.21]
    plain = AlertRule(condition=">", high=1.2)
    assert _feed(plain, values) == [0, 1, 0, 1, 0, 1, 0, 1] and plain.count == 4
    rule = AlertRule(condition=">", high=1.2, hysteresis=0.05)
    assert _feed(rule, values) == [0, 1, 0, 0, 0, 0, 0, 1]      # Ends at 1.1 (< 1.15), starts again.
    assert rule.count == 2 and rule.active and rule.last_trigger_time == 107.0 and rule.last_value == 1.21
    assert rule.name == "CH1 Vpp > 1.2"
    low = AlertRule(condition="<", low=1.0, hysteresis=0.1)
    assert _feed(low, [1.0, 0.99, 1.05, 0.99, 1.11, 0.99]) == [0, 1, 0, 0, 0, 1]
    # Exactly on the limit is not beyond it.
    assert _feed(AlertRule(condition=">", high=1.2), [1.2]) == [0]


def test_alert_hold():
    rule = AlertRule(condition=">", high=1.0, hold=3)
    assert _feed(rule, [2, 2, 0, 2, 2, 0, 2, 2, 2, 2, 2]) == [0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0]
    assert rule.active and rule.count == 1 and rule.last_trigger_time == 108.0
    # Ending needs the same number of good values in a row.
    assert _feed(rule, [0, 0, 2, 0, 0]) == [0]*5 and rule.active
    assert _feed(rule, [0]) == [0] and not rule.active
    # Values that are not numbers are ignored (state and streak kept).
    rule = AlertRule(condition=">", high=1.0, hold=2)
    assert _feed(rule, [2, float("nan"), None, 2]) == [0, 0, 0, 1]
    rule.reset()
    assert (rule.active, rule.count, rule.last_trigger_time, rule.last_value) == (False, 0, None, None)


def test_alert_windows():
    out = AlertRule(parameter="Freq", condition="outside", low=990.0, high=1010.0, hysteresis=2.0)
    assert _feed(out, [1000, 1011, 1009, 1007, 989, 995, 0]) == [0, 1, 0, 0, 1, 0, 1]
    assert out.count == 3 and out.name == "CH1 Freq outside [990, 1010]"
    inside = AlertRule(condition="inside", low=1.0, high=2.0, hysteresis=0.1)
    assert _feed(inside, [0.5, 1.0, 0.95, 2.05, 2.2, 2.0]) == [0, 1, 0, 0, 0, 1]
    assert not AlertRule(condition="outside", low=1.0, high=2.0).violated(1.0)   # Limits included in the window.


def test_alert_monitor_on_waveforms():
    t = np.arange(20000)/FS
    wave = lambda amp, freq=1e3: Waveform.from_volts({0: amp*np.sin(2*np.pi*freq*t), 1: 0.2*np.sign(np.sin(2*np.pi*500*t))},
        sample_rate=FS, range_v=4.0)
    mon = AlertMonitor()
    vpp  = mon.add(0, "Vpp", ">", high=1.2, hysteresis=0.05)
    freq = mon.add(0, "Freq", "outside", low=990, high=1010, hysteresis=2, hold=2)
    ch2  = mon.add(1, "Freq", "<", low=400)
    ch4  = mon.add(3, "Vpp", ">", high=0.0)                     # Channel not captured: never evaluated.
    assert mon.check(wave(0.5)) == [] and mon.active == []
    assert vpp.last_value == pytest.approx(1.0, abs=2*4.0/256)  # Vpp within a code on each side.
    assert freq.last_value == pytest.approx(1000, rel=1e-3) and ch2.last_value == pytest.approx(500, rel=1e-3)
    w = wave(0.7)
    events = mon.check(w)
    assert [e.rule for e in events] == [vpp] and events[0].value == pytest.approx(1.4, abs=2*4.0/256)
    assert events[0].timestamp == w.timestamp == vpp.last_trigger_time and "CH1 Vpp > 1.2" in events[0].message
    assert mon.check(wave(0.7)) == [] and vpp.count == 1        # Still active: not counted again.
    # Frequency out of the window: after 2 evaluations (hold).
    assert mon.check(wave(0.5, 1.05e3)) == [] and not vpp.active
    assert [e.rule for e in mon.check(wave(0.5, 1.05e3))] == [freq]
    # Signal lost (DC): Freq is 0, outside the window -> the alert stays; CH2 unchanged.
    dc = Waveform.from_volts({0: np.full(20000, 0.1), 1: 0.2*np.sign(np.sin(2*np.pi*500*t))}, sample_rate=FS, range_v=4.0)
    assert mon.check(dc) == [] and freq.active and freq.last_value == 0 and not ch2.active
    assert ch4.last_value is None and ch4.count == 0
    assert mon.total_count == 2 and mon.active == [freq] and len(mon.events) == 2 and mon.checked == 6
    # Measurements given by the caller are used as they are.
    events = mon.check(dc, measurements={0: {"Vpp": 5.0, "Freq": 1000.0}, 1: {"Freq": 100.0}})
    assert [e.rule for e in events] == [vpp, ch2]
    mon.reset()
    assert mon.total_count == 0 and len(mon.rules) == 4 and len(mon.events) == 0
    mon.clear()
    assert mon.rules == [] and mon.check(dc) == []
    with pytest.raises(ValueError):
        mon.add(condition="!=")
    assert mon.add(condition="inside", low=2.0, high=1.0).low == 1.0   # Limits put in order.


def test_alert_edge_cases():
    mon = AlertMonitor()
    rule = mon.add(0, "Vpp", ">", high=0.5)
    assert mon.check(None) == []
    assert mon.check(Waveform.from_volts({0: [0.0, 1.0]}, sample_rate=FS)) == [] and rule.last_value == 0  # Too few samples.
    assert mon.check(Waveform.from_volts({1: np.ones(100)}, sample_rate=FS)) == [] and mon.checked == 2
    # Hires and clipped waveforms.
    t = np.arange(10000)/FS
    assert len(mon.check(hires(0.4*np.sin(2*np.pi*1e3*t)))) == 1 and rule.last_value == pytest.approx(0.8, abs=1e-3)
    clipped = Waveform.from_volts({0: 3*np.sin(2*np.pi*1e3*t)}, sample_rate=FS, range_v=2.0)
    rule.reset()
    assert len(mon.check(clipped)) == 1 and rule.last_value == pytest.approx(2.0, abs=0.01)   # The range, not 6 V.

# GUI ----------------------------------------------------------------------------------------------

needs_display = pytest.mark.skipif(not os.environ.get("DISPLAY"), reason="no display")

@pytest.fixture
def gui():
    """Bare Dear PyGui context with the four panels in a window."""
    dpg = pytest.importorskip("dearpygui.dearpygui")
    from scopetools.gui.alert_panel import AlertPanel
    from scopetools.gui.anomaly_panel import AnomalyPanel
    from scopetools.gui.mask_panel import MaskPanel
    from scopetools.gui.search_panel import SearchPanel
    colors = {ch: (255, 255, 0, 255) for ch in range(4)}
    selected = {"search": [], "anomaly": []}
    dpg.create_context()
    dpg.create_viewport(title="test_passfail", width=1300, height=400)
    panels = {
        "mask":    MaskPanel(colors),
        "search":  SearchPanel(colors, on_select=selected["search"].append),
        "anomaly": AnomalyPanel(colors, on_select=selected["anomaly"].append),
        "alert":   AlertPanel(colors),
    }
    with dpg.window(tag="passfail_window"):
        with dpg.group(horizontal=True):
            for panel in panels.values():
                panel.create(height=130)
    dpg.setup_dearpygui()
    dpg.show_viewport()
    panels["selected"] = selected
    panels["dpg"] = dpg
    yield panels
    dpg.destroy_context()


def _frames(dpg, n=3):
    for _ in range(n):
        dpg.render_dearpygui_frame()


def _various_waveforms(rng):
    """What a panel can be given: 1 to 4 channels, not triggered, hires, peak, short, empty, DC."""
    t = (np.arange(4000) - 2000)/FS
    return [
        make(noise=0.01, rng=rng)[0],
        make(noise=0.01, rng=rng, channels=(0, 1))[0],
        make(noise=0.01, rng=rng, channels=(0, 1, 2, 3))[0],
        make(noise=0.01, rng=rng, channels=(1, 3))[0],
        make(noise=0.01, rng=rng, triggered=False)[0],
        make(noise=0.01, rng=rng, n=1000, trig=500)[0],
        make(amp=3.0)[0],
        hires(trapezoid(t), trigger_index=2000),
        Waveform.from_volts({0: np.repeat(trapezoid(t[::2]), 2)}, sample_rate=FS, range_v=2.0, trigger_index=2000, mode="peak"),
        Waveform.from_volts({0: np.full(4000, 0.1)}, sample_rate=FS, range_v=2.0),
        Waveform.from_volts({0: np.zeros(3)}, sample_rate=FS),
        Waveform.from_volts({0: np.zeros(0)}, sample_rate=FS),
        None,
    ]


@needs_display
def test_gui_tags_and_disabled(gui):
    dpg = gui["dpg"]
    prefixes = ("mask_", "search_", "anomaly_", "alert_", "passfail_")
    assert all(alias.startswith(prefixes) for alias in dpg.get_aliases()), dpg.get_aliases()
    rng = np.random.default_rng(20)
    # Disabled: update does nothing and the overlays are empty.
    for w in _various_waveforms(rng):
        for name in ("mask", "search", "anomaly", "alert"):
            gui[name].update(w)
    _frames(dpg)
    assert gui["mask"].envelope() is None and gui["mask"].bounds(make()[0]) == (None, None)
    assert not gui["mask"].stop_requested
    assert len(gui["search"].marks()) == 0 and gui["search"].selected_time() is None
    assert gui["anomaly"].selected_waveform() is None and gui["anomaly"].reference() is None
    assert gui["alert"].active == []
    for name in ("mask", "search", "anomaly", "alert"):
        json.dumps(gui[name].get_state())


@needs_display
def test_gui_mask_panel(gui):
    dpg, panel = gui["dpg"], gui["mask"]
    rng = np.random.default_rng(21)
    dpg.set_value("mask_enable", True); panel._on_enable(None, True)
    panel._on_set()                                          # No waveform yet: a message, no mask.
    assert panel.tester.mask is None and "no CH1" in dpg.get_value("mask_counts")
    ref = make(noise=0.005, rng=rng)[0]
    panel.update(ref)
    panel._on_set()
    assert panel.tester.mask is not None and dpg.get_value("mask_verdict") == "READY"
    time_s, upper, lower = panel.envelope()
    assert len(time_s) == len(upper) == len(lower) == 4000 and time_s[2000] == pytest.approx(0.0)
    assert np.all((upper > lower)[25:-25]) and np.isnan(upper[:20]).all()      # 2% of 1 ms: 20 samples.
    upper_w, lower_w = panel.bounds(ref)
    assert np.array_equal(upper_w, upper, equal_nan=True)
    for _ in range(20):
        panel.update(make(noise=0.005, rng=rng, frac=rng.uniform(0, 1))[0])
        _frames(dpg, 1)
    assert dpg.get_value("mask_verdict") == "PASS" and "Pass 20  Fail 0" in dpg.get_value("mask_counts")
    assert not panel.stop_requested
    dpg.set_value("mask_stop", True); panel._on_stop(None, True)
    panel.update(make(noise=0.005, rng=rng, amp=0.7)[0])
    assert dpg.get_value("mask_verdict") == "FAIL" and panel.stop_requested
    assert "first at" in dpg.get_value("mask_detail")
    panel.update(make(noise=0.005, rng=rng, triggered=False)[0])
    assert dpg.get_value("mask_verdict") == "SKIP" and not panel.stop_requested
    for w in _various_waveforms(rng):
        panel.update(w)
        panel.bounds(w)
        _frames(dpg, 1)
    assert panel.tester.total >= 21
    # Tolerances in other units rebuild the mask from the same reference and clear the counters.
    dpg.set_value("mask_x_tol", 5.0); dpg.set_value("mask_x_unit", "us")
    dpg.set_value("mask_y_tol", 50.0); dpg.set_value("mask_y_unit", "mV")
    panel._on_tolerance()
    mask = panel.tester.mask
    assert mask.x_tol_s == pytest.approx(5e-6) and mask.y_tol_v == pytest.approx(0.05) and panel.tester.total == 0
    panel._on_reset()
    # % of a period on a signal without period: message, no exception.
    panel.update(Waveform.from_volts({0: np.full(4000, 0.1)}, sample_rate=FS, range_v=2.0))
    dpg.set_value("mask_x_unit", "%"); panel._on_tolerance(); panel._on_set()
    assert panel.tester.mask is None and "period" in dpg.get_value("mask_counts") and panel.envelope() is None
    state = panel.get_state()
    panel.set_state(json.loads(json.dumps({**state, "channel": 2, "x_unit": "?", "y_tol": 3.0})))
    assert panel.get_state() == {**state, "channel": 2, "x_unit": "%", "y_tol": 3.0}
    _frames(dpg)


@needs_display
def test_gui_search_panel(gui):
    dpg, panel = gui["dpg"], gui["search"]
    rng = np.random.default_rng(22)
    v = clock(); v[1020:1050] = 0.5; v[2150:2152] = 0.0
    w = Waveform.from_volts({0: v}, sample_rate=FS, range_v=4.0)
    panel.update(w)                                          # Seen while disabled: used when enabled.
    dpg.set_value("search_enable", True); panel._on_enable(None, True)
    assert len(panel.result) == 21 and panel.selected_time() == pytest.approx(99.5/FS, abs=0.1/FS)
    assert dpg.get_value("search_status").startswith("1/21")
    assert dpg.get_value("search_level") == pytest.approx(0.5, abs=0.02)     # Auto level shown.
    panel._on_next(); panel._on_next(); panel._on_prev()
    assert panel.index == 1 and gui["selected"]["search"][-1] == panel.selected_time()
    panel.select(1000)
    assert panel.index == 20
    panel.select(-5)
    assert panel.index == 0
    assert np.array_equal(panel.marks(), panel.result.time_s) and len(panel.marks(max_count=5)) == 5
    counts = {}
    for label, kind in [("Falling edge", "falling"), ("Any edge", "edge"), ("Pulse +", "pulse+"), ("Pulse -", "pulse-"),
        ("Glitch", "glitch"), ("Runt", "runt"), ("In window", "inside"), ("Out of window", "outside")]:
        dpg.set_value("search_kind", label); panel._on_setting()
        assert panel.kind == kind
        counts[kind] = len(panel.result)
        _frames(dpg, 1)
    assert counts["glitch"] == 1 and counts["runt"] == 1 and counts["edge"] == 41 and counts["falling"] == 20
    dpg.set_value("search_kind", "Runt"); panel._on_setting()
    assert "runt+" in dpg.get_value("search_status") and panel.selected_time() == pytest.approx(1019.5/FS, abs=0.2/FS)
    # Manual levels and widths.
    dpg.set_value("search_auto", False); dpg.set_value("search_kind", "Pulse +")
    dpg.set_value("search_level", 0.5); dpg.set_value("search_hyst", 0.1)
    dpg.set_value("search_max_width", 50.0); dpg.set_value("search_unit", "us")
    panel._on_setting()
    assert len(panel.result) == 1 and panel.result.width_s[0] == pytest.approx(48e-6, rel=0.01)   # After the glitch.
    state = panel.get_state()
    json.dumps(state)
    # While running: any waveform, nothing raised; the rate limit skips most of them.
    for w2 in _various_waveforms(rng):
        panel._searched = 0.0
        panel.update(w2)
        panel.marks(); panel.selected_time()
        _frames(dpg, 1)
    panel.update(w)
    panel.update(make()[0])                                  # Within 100 ms: not searched yet.
    assert panel._last is not w and len(panel.result) == 1
    panel.set_state({"enabled": True, "kind": "glitch", "auto": True, "max_width": 0, "channel": 7, "time_unit": "?"})
    assert panel.kind == "glitch" and panel.channel == 3 and panel.time_unit == "us"
    assert dpg.get_value("search_status") == "No CH4"
    panel.set_state(state)
    assert panel.get_state() == state
    _frames(dpg)


@needs_display
def test_gui_anomaly_panel(gui):
    dpg, panel = gui["dpg"], gui["anomaly"]
    rng = np.random.default_rng(23)
    dpg.set_value("anomaly_enable", True); panel._on_enable(None, True)
    dpg.set_value("anomaly_n", 16); panel._on_setting()
    for i in range(16):
        panel.update(make(noise=0.02, rng=rng)[0])
        assert dpg.get_value("anomaly_verdict") == ("LEARN" if i < 15 else "READY")
        _frames(dpg, 1)
    for _ in range(50):
        panel.update(make(noise=0.02, rng=rng)[0])
    assert dpg.get_value("anomaly_verdict") == "NORMAL" and dpg.get_value("anomaly_counts").startswith("0 of 50")
    time_s, mean, sigma = panel.reference()
    assert len(time_s) == len(mean) == len(sigma) == 4000 and time_s[2000] == 0.0
    bad = []
    for k in range(10):                                      # More than the 8 kept.
        _, v = make(noise=0.02, rng=rng)
        v[500 + 100*k:503 + 100*k] += 0.4
        bad.append(Waveform.from_volts({0: v}, sample_rate=FS, range_v=2.0, trigger_index=2000))
        panel.update(bad[-1])
        assert dpg.get_value("anomaly_verdict") == "ANOMALY"
        _frames(dpg, 1)
    assert panel.selected_waveform() is bad[-1] and dpg.get_value("anomaly_detail").startswith("8/8")
    panel._on_prev(); panel._on_prev()
    assert panel.selected_waveform() is bad[-3] and gui["selected"]["anomaly"][-1] is bad[-3]
    panel._on_next()
    assert panel.selected_waveform() is bad[-2]
    _, v = make(noise=0.02, rng=rng); v[100:103] += 0.4
    panel.update(Waveform.from_volts({0: v}, sample_rate=FS, range_v=2.0, trigger_index=2000))
    assert panel.selected_waveform() is bad[-2]              # The selection stays on its record.
    for w in _various_waveforms(rng):
        panel.update(w)
        _frames(dpg, 1)
    assert dpg.get_value("anomaly_verdict") == "SKIP"
    panel._on_learn()
    assert dpg.get_value("anomaly_verdict") == "LEARN" and panel.selected_waveform() is None
    for w in _various_waveforms(rng):                        # Learning on anything: nothing raised.
        panel.update(w)
    state = panel.get_state()
    panel.set_state(json.loads(json.dumps({**state, "threshold": 100.0, "n_learn": 2, "channel": 1})))
    assert panel.get_state() == {**state, "threshold": 20.0, "n_learn": 8, "channel": 1}
    _frames(dpg)


@needs_display
def test_gui_alert_panel(gui):
    dpg, panel = gui["dpg"], gui["alert"]
    rng = np.random.default_rng(24)
    t = np.arange(10000)/FS
    wave = lambda amp: Waveform.from_volts({0: amp*np.sin(2*np.pi*1e3*t)}, sample_rate=FS, range_v=4.0)
    dpg.set_value("alert_enable", True); panel._on_enable(None, True)
    panel.update(wave(0.5))                                  # No rule: nothing.
    dpg.set_value("alert_limit", 1.2); dpg.set_value("alert_hold", 2)
    panel._on_add()
    rule = panel.monitor.rules[0]
    assert rule.name == "CH1 Vpp > 1.2" and rule.hold == 2 and rule.hysteresis == pytest.approx(0.024)
    dpg.set_value("alert_parameter", "Freq"); dpg.set_value("alert_condition", "outside")
    dpg.set_value("alert_limit", 990.0); dpg.set_value("alert_limit_high", 1010.0)
    panel._on_add()
    assert panel.monitor.rules[1].hysteresis == pytest.approx(0.4)   # 2% of the window.
    def feed(w):
        panel._next = 0.0                                    # (The load limit would skip some.)
        panel.update(w)
        _frames(dpg, 1)
    feed(wave(0.5))
    assert panel.active == [] and dpg.get_value("alert_rule_0").startswith("ok")
    feed(wave(0.7))
    assert panel.active == []                                # Hold: not yet.
    feed(wave(0.7))
    assert panel.active == [rule] and dpg.get_value("alert_rule_0").startswith("ALERT")
    assert "count 1" in dpg.get_value("alert_rule_0") and "never" not in dpg.get_value("alert_rule_0")
    assert dpg.get_value("alert_status") == "1 active, 1 triggered"
    assert dpg.is_item_shown("alert_rule_1") and not dpg.is_item_shown("alert_rule_2")
    for w in _various_waveforms(rng):
        feed(w)
    state = json.loads(json.dumps(panel.get_state()))
    assert len(state["rules"]) == 2 and state["enabled"]
    for _ in range(10):
        panel._on_add()
    assert len(panel.monitor.rules) == 6                     # Full: the others are refused.
    panel._on_reset()
    assert panel.monitor.total_count == 0
    panel._on_clear()
    assert panel.monitor.rules == [] and "No alert" in dpg.get_value("alert_status")
    panel.set_state(state)
    assert panel.get_state() == state
    panel.set_state({"rules": [{"condition": "?", "parameter": "Vpp"}, {"condition": ">", "parameter": "?"}]})
    assert panel.monitor.rules == [] and not panel.enabled
    _frames(dpg)


@needs_display
def test_gui_update_cost(gui):
    # Enabled panels on 10000-point records: bounded time per waveform (anomaly: every waveform).
    dpg = gui["dpg"]
    rng = np.random.default_rng(25)
    waves = [make(n=10000, trig=5000, noise=0.02, rng=rng)[0] for _ in range(40)]
    for name in ("mask", "search", "anomaly", "alert"):
        dpg.set_value(f"{name}_enable", True)
        gui[name]._on_enable(None, True)
    gui["mask"].update(waves[0]); gui["mask"]._on_set()
    gui["alert"].add_rule(0, "Vpp", ">", 0.5)
    start = time.perf_counter()
    for w in waves:
        for name in ("mask", "search", "anomaly", "alert"):
            gui[name].update(w)
    per_waveform = (time.perf_counter() - start)/len(waves)
    assert per_waveform < 0.02, per_waveform                 # Measured: about 1 ms.
    assert gui["mask"].tester.total == 40 and gui["anomaly"].detector.n_learned == 40
    _frames(dpg)
