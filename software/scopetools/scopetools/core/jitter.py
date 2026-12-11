#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Jitter analysis and eye diagram, from the edges of one capture.

Method: the edges are time-stamped by threshold crossing (mid level of the signal by default) with
hysteresis and linear interpolation between the two samples around the crossing. A clock of constant
frequency is fitted on the timestamps by least squares: its residuals are the TIE (time interval
error), the differences of the timestamps give the period and cycle-to-cycle jitter. For data
signals (NRZ), the unit interval is estimated from the spacing of the edges, and the samples are
folded on 2 UI with the fitted clock to build the eye.

Measurement floor (what an ideal, jitter-free signal reads; checked in tests/test_jitter.py). The
timestamp of an edge is only as good as the voltage of the two samples around it:

    sigma_t = sigma_v/slew rate         sigma_v = LSB/sqrt(12) (quantization) + noise of the input

- Full-scale sine, 8 bits, 1 GS/s: sigma_t = 0.36e-3/f, so 36ps RMS at 10MHz and 360ps RMS at 1MHz
  (TIE; the period jitter is sqrt(2) larger, the cycle-to-cycle jitter sqrt(6) larger). A signal
  using a quarter of the range reads four times more. High-resolution captures (int16) do better.
- Edges faster than the sample period (ideal square): the interpolation has nothing to work on, the
  timestamps are uniformly spread over one sample: 1/(fs*sqrt(12)) = 289ps RMS, 1ns peak to peak at
  1 GS/s. `edges_resolved` is False in this case.
- Above about fs/10, the linear interpolation of a sine adds its own (deterministic) error, of the
  order of the quantization floor (6ps RMS at 100MHz).

`JitterResult.floor_rms_s` is this estimate for the capture (quantization only, the noise of the
front-end is not known here): a jitter close to it is the instrument, not the signal. The jitter of
the sampling clock of the scope and the mismatch of the interleaved ADC cores add to it on hardware.

The statistics are those of one capture: peak-to-peak values grow with the number of edges, and no
random/deterministic decomposition (RJ/DJ, bathtub, total jitter at a BER) is attempted: it needs
orders of magnitude more edges than a capture holds to mean anything.
"""

from dataclasses import dataclass, field

import numpy as np

# Constants ----------------------------------------------------------------------------------------

HYSTERESIS_RATIO = 0.1   # Default hysteresis: +/-10% of the amplitude around the threshold.
MIN_RANGE_RATIO  = 0.02  # Below 2% of the range (5 codes of 8 bits), the "edges" are noise.
MIN_EDGES        = 4     # Edges needed for statistics (3 periods, 2 cycle-to-cycle values).
LOCK_RATIO       = 0.2   # Clock recovered when RMS(TIE) < 0.2 UI (0.29 UI: edges at random).
EYE_SPAN_UI      = 2.0   # Width of the eye diagram.
EYE_CENTER_UI    = 0.2   # Part of the UI (at its center) where the levels are measured.

def _empty():
    return np.zeros(0, dtype=np.float64)

# Edges --------------------------------------------------------------------------------------------

@dataclass
class Edges:
    """Edge timestamps of a signal (seconds from the first sample, sub-sample resolution)."""
    rising:       np.ndarray = field(default_factory=_empty)  # Seconds.
    falling:      np.ndarray = field(default_factory=_empty)  # Seconds.
    rising_index:  np.ndarray = field(default_factory=lambda: np.zeros(0, dtype=np.int64))  # Sample before each crossing.
    falling_index: np.ndarray = field(default_factory=lambda: np.zeros(0, dtype=np.int64))
    threshold_v:  float = float("nan")
    hysteresis_v: float = float("nan")  # Each side of the threshold.
    base_v:       float = float("nan")  # Low level of the signal.
    top_v:        float = float("nan")  # High level of the signal.

    @property
    def amplitude_v(self):
        return self.top_v - self.base_v

    @property
    def all(self):
        """Rising and falling edges, sorted (seconds)."""
        return np.sort(np.concatenate([self.rising, self.falling]))


def signal_levels(v):
    """(base, top) levels in volts: medians of the samples below/above the middle of the extremes.

    The median makes the levels insensitive to overshoot and to the time spent in the transitions;
    on a sine the two levels are at +/-0.7 of the amplitude, their middle is still the mid level."""
    v = np.asarray(v, dtype=np.float64)
    if not len(v):
        return float("nan"), float("nan")
    lo, hi = float(np.min(v)), float(np.max(v))
    if not hi > lo: # DC (or NaN).
        return lo, hi
    high = v > (lo + hi)/2
    return float(np.median(v[~high])), float(np.median(v[high]))


def _crossings(d, confirmed, rising, sample_rate):
    """Timestamps of the crossings of 0 by d, one per confirmed transition.

    confirmed: first sample beyond the hysteresis band after each transition. The crossing kept is
    the last one before it: always the same point of the edge when noise crosses several times."""
    if rising:
        candidates = np.flatnonzero((d[:-1] <  0) & (d[1:] >= 0))
    else:
        candidates = np.flatnonzero((d[:-1] >= 0) & (d[1:] <  0))
    if not len(confirmed) or not len(candidates):
        return _empty(), np.zeros(0, dtype=np.int64)
    # A crossing exists between the previous state and the confirmation, hence index >= 0.
    c    = candidates[np.searchsorted(candidates, confirmed, side="left") - 1]
    step = d[c + 1] - d[c]
    return (c - d[c]/step)/sample_rate, c


def find_edges(v, sample_rate, threshold=None, hysteresis=None, min_amplitude=0.0):
    """Edges of v (volts) by threshold crossing with hysteresis and linear interpolation.

    threshold:     volts (default: middle of the base/top levels).
    hysteresis:    volts each side of the threshold (default: 10% of the amplitude). An edge counts
                   once the signal has been below threshold - hysteresis then above
                   threshold + hysteresis (rising); its timestamp is the crossing of the threshold.
    min_amplitude: volts; no edge is reported for a signal with a smaller base-to-top amplitude.
    """
    v = np.asarray(v, dtype=np.float64)
    base, top = signal_levels(v)
    amplitude = top - base
    if threshold is None:
        threshold = (base + top)/2
    if hysteresis is None:
        hysteresis = HYSTERESIS_RATIO*amplitude
    edges = Edges(threshold_v=float(threshold), hysteresis_v=float(hysteresis), base_v=base, top_v=top)
    if len(v) < 3 or not amplitude > max(min_amplitude, 0.0) or not hysteresis >= 0 or not sample_rate > 0:
        return edges
    if not np.isfinite(threshold):
        return edges

    # State of each sample: +1 above the band, -1 below, 0 inside (keeps the previous state).
    d     = v - threshold
    state = np.zeros(len(v), dtype=np.int8)
    state[d >  hysteresis] =  1
    state[d < -hysteresis] = -1
    known = np.flatnonzero(state)
    if len(known) < 2:
        return edges
    s         = state[known]
    change    = np.flatnonzero(s[1:] != s[:-1])
    confirmed = known[change + 1]
    up        = s[change + 1] > 0

    edges.rising,  edges.rising_index  = _crossings(d, confirmed[up],  True,  sample_rate)
    edges.falling, edges.falling_index = _crossings(d, confirmed[~up], False, sample_rate)
    return edges

# Clock fit ----------------------------------------------------------------------------------------

@dataclass
class ClockFit:
    """Ideal clock (constant frequency) fitted on edge timestamps: edge i at t0_s + index[i]*period_s."""
    period_s: float = float("nan")
    t0_s:     float = float("nan")
    index:    np.ndarray = field(default_factory=lambda: np.zeros(0, dtype=np.int64))
    tie:      np.ndarray = field(default_factory=_empty)  # Seconds: timestamps - ideal clock.
    locked:   bool = False

    @property
    def tie_rms_s(self):
        return float(np.sqrt(np.mean(self.tie**2))) if len(self.tie) else float("nan")


def fit_clock(times, index=None):
    """Least-squares fit of times[i] = t0 + index[i]*period (index: 0, 1, 2... by default)."""
    times = np.asarray(times, dtype=np.float64)
    n     = len(times)
    index = np.arange(n, dtype=np.int64) if index is None else np.asarray(index, dtype=np.int64)
    if n < 2:
        return ClockFit(index=index)
    k   = index - index.mean() # Centered: better conditioned, and t0 follows from the means.
    den = float(np.sum(k*k))
    if not den > 0:
        return ClockFit(index=index)
    period = float(np.sum(k*(times - times.mean()))/den)
    t0     = float(times.mean() - period*index.mean())
    tie    = times - (t0 + period*index)
    locked = n >= MIN_EDGES and period > 0 and float(np.sqrt(np.mean(tie**2))) < LOCK_RATIO*period
    return ClockFit(period_s=period, t0_s=t0, index=index, tie=tie, locked=bool(locked))


def recover_clock(times, unit_interval=None):
    """Clock of a data signal from its edges (sorted timestamps, rising and falling).

    The edges of NRZ data are a whole number of unit intervals (UI) apart. The UI is first estimated
    from the shortest spacings (or taken from `unit_interval`, seconds, when the bit rate is known),
    each spacing is rounded to a number of UI, and the clock is fitted on all the edges.
    Without `unit_interval`, a signal that never has a single-bit run is seen with a UI too long:
    this cannot be known from the edges alone."""
    times = np.asarray(times, dtype=np.float64)
    if len(times) < 3:
        return ClockFit()
    d = np.diff(times)
    if unit_interval is None:
        # Shortest spacings: the 5th percentile rather than the minimum, for the odd glitch.
        shortest      = np.percentile(d, 5)
        unit_interval = float(np.median(d[d <= 1.5*shortest]))
    if not unit_interval > 0:
        return ClockFit()
    # (0 UI: the second edge of a glitch on an edge; both stay on the same bit boundary.)
    steps = np.rint(d/unit_interval).astype(np.int64)
    fit   = fit_clock(times, np.concatenate([[0], np.cumsum(steps)]))
    if not fit.period_s > 0:
        return fit
    # Second pass: with the fitted clock, an edge is numbered from its own position instead of the
    # sum of the rounded spacings before it (one wrong rounding no longer shifts all the next ones).
    index = np.rint((times - fit.t0_s)/fit.period_s).astype(np.int64)
    if np.any(index - index[0] != fit.index):
        refit = fit_clock(times, index - index[0])
        if refit.tie_rms_s < fit.tie_rms_s:
            fit = refit
    return fit

# Jitter -------------------------------------------------------------------------------------------

@dataclass
class JitterResult:
    """Jitter of one capture. Times in seconds, NaN when not measured.

    status: "ok", or why there is no result ("no channel", "peak mode", "no signal", "too few edges",
    "no lock" (data: the unit interval was not recovered))."""
    status:        str   = "no signal"
    edge:          str   = "rising"      # "rising", "falling" (clock) or "data" (both edges of NRZ data).
    n_edges:       int   = 0
    frequency_hz:  float = float("nan")  # Of the fitted clock (data: bit rate).
    period_s:      float = float("nan")  # Of the fitted clock (data: unit interval).
    duty_percent:  float = float("nan")  # Clock only.
    period_rms_s:  float = float("nan")  # Period jitter: standard deviation of the periods (clock only).
    period_pp_s:   float = float("nan")
    c2c_rms_s:     float = float("nan")  # Cycle-to-cycle: differences of consecutive periods (clock only).
    c2c_pp_s:      float = float("nan")
    tie_rms_s:     float = float("nan")  # Time interval error against the fitted clock.
    tie_pp_s:      float = float("nan")
    floor_rms_s:   float = float("nan")  # Estimated floor of the timestamps (see the module docstring).
    edges_resolved: bool = True          # False: edges faster than the sample period.
    steady:        bool  = False         # RMS(TIE) < 0.2 period: False on data or a modulated clock.
    threshold_v:   float = float("nan")
    edge_times:    np.ndarray = field(default_factory=_empty)  # Seconds from the first sample.
    tie:           np.ndarray = field(default_factory=_empty)  # Seconds, one per edge.
    periods:       np.ndarray = field(default_factory=_empty)  # Seconds (clock only).

    @property
    def ok(self):
        return self.status == "ok"


def _duty_percent(edges, period):
    """Mean time from each rising edge to the next falling edge, over the period (percent)."""
    rising, falling = edges.rising, edges.falling
    if not len(rising) or not len(falling) or not period > 0:
        return float("nan")
    i    = np.searchsorted(falling, rising, side="right")
    keep = i < len(falling)
    if not np.any(keep):
        return float("nan")
    return float(np.mean(falling[i[keep]] - rising[keep])/period*100)


def _floor(v, index, amplitude, sample_rate, resolution):
    """(floor RMS in seconds, edges resolved) from the slew rate at the crossings (index: sample
    before each crossing)."""
    if not len(index) or not amplitude > 0:
        return float("nan"), True
    step = float(np.median(np.abs(v[index + 1] - v[index])))
    # A crossing between two samples that are most of the amplitude apart: the edge is faster than
    # the sampling, its position inside the sample period is unknown (uniform).
    resolved = step < 0.5*amplitude
    floor    = 0.0 if resolved else 1/(sample_rate*np.sqrt(12))
    if resolution is None or not resolution > 0:
        return (float("nan") if resolved else float(floor)), bool(resolved)
    # Slew rate over about 20% of the amplitude around the crossing: between two samples only, it
    # would be a ratio of a few codes on a slow edge.
    m    = int(np.clip(0.1*amplitude/max(step, 1e-3*amplitude), 0, 1000))
    span = v[np.minimum(index + 1 + m, len(v) - 1)] - v[np.maximum(index - m, 0)]
    slew = float(np.median(np.abs(span)))*sample_rate/(2*m + 1)
    if slew > 0:
        floor = float(np.hypot(floor, resolution/np.sqrt(12)/slew))
    return float(floor), bool(resolved)


def measure_jitter(v, sample_rate, edge="rising", threshold=None, hysteresis=None, min_amplitude=0.0,
    resolution=None, bit_rate=None):
    """Jitter of the signal v (volts) sampled at sample_rate (Sa/s).

    edge:       "rising" or "falling": clock, one timestamp per period.
                "data": NRZ data, both edges, clock recovered from their spacing (TIE only).
    threshold, hysteresis, min_amplitude: see find_edges().
    resolution: volts per code of the samples, for the estimate of the floor.
    bit_rate:   bits/s, for "data" when it is known (else estimated).
    Returns a JitterResult."""
    edge   = edge if edge in ("rising", "falling", "data") else "rising"
    v      = np.asarray(v, dtype=np.float64)
    edges  = find_edges(v, sample_rate, threshold=threshold, hysteresis=hysteresis, min_amplitude=min_amplitude)
    result = JitterResult(edge=edge, threshold_v=edges.threshold_v)
    if edge == "data":
        times = edges.all
        index = np.concatenate([edges.rising_index, edges.falling_index])
    elif edge == "falling":
        times, index = edges.falling, edges.falling_index
    else:
        times, index = edges.rising, edges.rising_index
    result.n_edges    = len(times)
    result.edge_times = times
    if len(times) < MIN_EDGES:
        result.status = "too few edges" if len(edges.rising) + len(edges.falling) else "no signal"
        return result

    if edge == "data":
        fit = recover_clock(times, unit_interval=1/bit_rate if bit_rate else None)
        if not fit.locked:
            result.status = "no lock"
            return result
    else:
        fit = fit_clock(times)
        if not fit.period_s > 0:
            result.status = "too few edges"
            return result
        periods = np.diff(times)
        c2c     = np.diff(periods)
        result.periods      = periods
        result.period_rms_s = float(np.std(periods, ddof=1))
        result.period_pp_s  = float(np.ptp(periods))
        result.c2c_rms_s    = float(np.std(c2c, ddof=1))
        result.c2c_pp_s     = float(np.ptp(c2c))
        result.duty_percent = _duty_percent(edges, fit.period_s)

    result.status       = "ok"
    result.steady       = fit.locked
    result.period_s     = fit.period_s
    result.frequency_hz = 1/fit.period_s
    result.tie          = fit.tie
    result.tie_rms_s    = fit.tie_rms_s
    result.tie_pp_s     = float(np.ptp(fit.tie))
    result.floor_rms_s, result.edges_resolved = _floor(v, index, edges.amplitude_v, sample_rate, resolution)
    return result


def _channel(waveform, ch):
    """(status, volts, info): status is None when the channel can be analyzed."""
    if waveform is None or ch not in waveform.raw_data or ch not in waveform.channels:
        return "no channel", None, None
    if waveform.mode == "peak":
        # Min/max pairs: the samples are not in time order inside a pair, no timestamp to take.
        return "peak mode", None, None
    return None, waveform.voltage(ch), waveform.channels[ch]


def analyze_jitter(waveform, ch, edge="rising", threshold=None, hysteresis=None, bit_rate=None):
    """Jitter of a channel of a Waveform (see measure_jitter). Signals smaller than 2% of the range
    of the channel are reported as "no signal" rather than measured on their noise."""
    status, v, info = _channel(waveform, ch)
    if status:
        return JitterResult(status=status, edge=edge)
    return measure_jitter(v, waveform.sample_rate, edge=edge, threshold=threshold, hysteresis=hysteresis,
        min_amplitude=MIN_RANGE_RATIO*info.range_v, resolution=info.resolution, bit_rate=bit_rate)

# Eye diagram --------------------------------------------------------------------------------------

@dataclass
class EyeMeasurements:
    """Measurements of an eye. NaN when not measured (too few samples/edges)."""
    one_v:        float = float("nan")  # Mean of the high level at the center of the eye (volts).
    zero_v:       float = float("nan")  # Mean of the low level (volts).
    amplitude_v:  float = float("nan")  # one - zero.
    top_v:        float = float("nan")  # Top of the opening: one - 3 sigma of the high level.
    bottom_v:     float = float("nan")  # Bottom of the opening: zero + 3 sigma of the low level.
    height_v:     float = float("nan")  # top - bottom; 0: closed.
    width_s:      float = float("nan")  # UI - 6 sigma of the crossings (seconds); 0: closed.
    width_ui:     float = float("nan")
    jitter_rms_s: float = float("nan")  # Of the crossings (TIE against the recovered clock).
    jitter_pp_s:  float = float("nan")


@dataclass
class EyeResult:
    """Samples of one capture folded on 2 UI with the clock recovered from the edges.

    status: "ok", or "no channel", "peak mode", "no signal", "too few edges", "no lock".
    The crossings are at 0.5 and 1.5 UI, the centers of the eyes at 1.0 UI (complete) and 0/2 UI."""
    status:        str   = "no signal"
    unit_interval_s: float = float("nan")
    bit_rate_hz:   float = float("nan")
    n_edges:       int   = 0
    clock_edges:   str   = "both"        # "both", or "rising" (clock with a duty cycle far from 50%).
    threshold_v:   float = float("nan")
    phase_ui:      np.ndarray = field(default_factory=_empty)  # One per sample, in [0, 2).
    voltage:       np.ndarray = field(default_factory=_empty)  # Volts, one per sample.
    # Moments for the measurements (so that they can be accumulated over captures).
    level_moments: np.ndarray = field(default_factory=lambda: np.zeros((2, 3)))  # zero, one: n, sum, sum of squares.
    # TIE: n, sum of squares, min, max.
    tie_moments:   np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, np.inf, -np.inf]))

    @property
    def ok(self):
        return self.status == "ok"

    @property
    def measurements(self):
        return eye_measurements(self.level_moments, self.tie_moments, self.unit_interval_s)


def eye_measurements(level_moments, tie_moments, unit_interval, min_count=8):
    """EyeMeasurements from the moments of EyeResult (of one capture, or summed over several).

    Height and width use the usual 3 sigma definitions: they are estimates of the opening from the
    spread of the levels and of the crossings, not the extremes seen (which depend on the count)."""
    m = EyeMeasurements()
    (n0, s0, q0), (n1, s1, q1) = level_moments
    if n0 >= min_count and n1 >= min_count:
        m.zero_v, m.one_v = s0/n0, s1/n1
        sigma0 = np.sqrt(max(q0/n0 - m.zero_v**2, 0.0))
        sigma1 = np.sqrt(max(q1/n1 - m.one_v**2,  0.0))
        m.amplitude_v = m.one_v - m.zero_v
        m.top_v       = float(m.one_v  - 3*sigma1)
        m.bottom_v    = float(m.zero_v + 3*sigma0)
        m.height_v    = max(m.top_v - m.bottom_v, 0.0)
    n, q, lo, hi = tie_moments
    if n >= min_count and unit_interval > 0:
        m.jitter_rms_s = float(np.sqrt(q/n))
        m.jitter_pp_s  = float(hi - lo)
        m.width_s      = max(float(unit_interval - 6*m.jitter_rms_s), 0.0)
        m.width_ui     = m.width_s/unit_interval
    return m


def fold_eye(v, sample_rate, fit, threshold):
    """(phase in UI [0, 2), level moments) of the samples v against the clock `fit`."""
    position = (np.arange(len(v))/sample_rate - fit.t0_s)/fit.period_s  # In UI from an edge.
    phase    = np.mod(position + 0.5, EYE_SPAN_UI)
    center   = np.abs(np.mod(position, 1.0) - 0.5) <= EYE_CENTER_UI/2
    moments  = np.zeros((2, 3))
    for i, level in enumerate((v[center & (v < threshold)], v[center & (v >= threshold)])):
        moments[i] = len(level), np.sum(level), np.sum(level*level)
    return phase, moments


def measure_eye(v, sample_rate, bit_rate=None, threshold=None, hysteresis=None, min_amplitude=0.0):
    """Eye of the signal v (volts) sampled at sample_rate (Sa/s). See EyeResult.

    bit_rate: bits/s when known; else the unit interval is estimated from the edges (recover_clock).
    A clock or a sine is seen as 1010 data (UI: half a period); when its duty cycle is too far from
    50% for that, the clock is recovered from its rising edges only (UI: one period)."""
    v      = np.asarray(v, dtype=np.float64)
    edges  = find_edges(v, sample_rate, threshold=threshold, hysteresis=hysteresis, min_amplitude=min_amplitude)
    times  = edges.all
    result = EyeResult(threshold_v=edges.threshold_v, n_edges=len(times))
    if len(times) < MIN_EDGES:
        result.status = "too few edges" if len(times) else "no signal"
        return result
    fit = recover_clock(times, unit_interval=1/bit_rate if bit_rate else None)
    if not fit.locked and not bit_rate:
        rising = fit_clock(edges.rising)
        if rising.locked:
            fit, result.clock_edges, result.n_edges = rising, "rising", len(edges.rising)
    if not fit.locked:
        result.status = "no lock"
        return result
    result.status          = "ok"
    result.unit_interval_s = fit.period_s
    result.bit_rate_hz     = 1/fit.period_s
    result.voltage         = v
    result.phase_ui, result.level_moments = fold_eye(v, sample_rate, fit, edges.threshold_v)
    result.tie_moments     = np.array([len(fit.tie), np.sum(fit.tie**2), np.min(fit.tie), np.max(fit.tie)])
    return result


def analyze_eye(waveform, ch, bit_rate=None, threshold=None, hysteresis=None):
    """Eye of a channel of a Waveform (see measure_eye)."""
    status, v, info = _channel(waveform, ch)
    if status:
        return EyeResult(status=status)
    return measure_eye(v, waveform.sample_rate, bit_rate=bit_rate, threshold=threshold, hysteresis=hysteresis,
        min_amplitude=MIN_RANGE_RATIO*info.range_v)


def eye_histogram(phase_ui, voltage, v_min, v_max, cols=256, rows=160):
    """Density of the folded samples: counts[row, col], row 0 at v_min, col 0 at 0 UI (2 UI wide)."""
    counts = np.zeros((rows, cols), dtype=np.int64)
    if not len(phase_ui) or not v_max > v_min:
        return counts
    x    = np.minimum((phase_ui*(cols/EYE_SPAN_UI)).astype(np.int64), cols - 1)
    y    = np.floor((voltage - v_min)*(rows/(v_max - v_min))).astype(np.int64)
    keep = (y >= 0) & (y < rows) & (x >= 0)
    return np.bincount(y[keep]*cols + x[keep], minlength=rows*cols).reshape(rows, cols)


class EyeAccumulator:
    """Density and measurements of an eye over several captures (each with its own recovered clock).

    The accumulation restarts by itself when the voltage window or the unit interval (more than
    `ui_tolerance`, relative) changes: the previous captures were of another signal/setting."""
    def __init__(self, cols=256, rows=160, ui_tolerance=0.02):
        self.cols, self.rows = cols, rows
        self.ui_tolerance    = ui_tolerance
        self.clear()

    def clear(self):
        self.counts   = np.zeros((self.rows, self.cols), dtype=np.int64)
        self.captures = 0
        self.v_min, self.v_max = 0.0, 0.0
        self.unit_interval_s   = float("nan")
        self._ui_sum           = 0.0
        self._level_moments    = np.zeros((2, 3))
        self._tie_moments      = np.array([0.0, 0.0, np.inf, -np.inf])

    def add(self, result, v_min, v_max):
        """Adds an EyeResult (ignored unless ok), binned on [v_min, v_max] volts."""
        if not result.ok or not v_max > v_min:
            return False
        ui = result.unit_interval_s
        if self.captures and ((v_min, v_max) != (self.v_min, self.v_max) or
            abs(ui - self.unit_interval_s) > self.ui_tolerance*self.unit_interval_s):
            self.clear()
        self.v_min, self.v_max = v_min, v_max
        self.counts   += eye_histogram(result.phase_ui, result.voltage, v_min, v_max, self.cols, self.rows)
        self.captures += 1
        self._ui_sum  += ui
        self.unit_interval_s = self._ui_sum/self.captures
        self._level_moments += result.level_moments
        t, r = self._tie_moments, result.tie_moments
        self._tie_moments = np.array([t[0] + r[0], t[1] + r[1], min(t[2], r[2]), max(t[3], r[3])])
        return True

    @property
    def measurements(self):
        return eye_measurements(self._level_moments, self._tie_moments, self.unit_interval_s)
