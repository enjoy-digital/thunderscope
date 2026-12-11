#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

from dataclasses import dataclass, field

import numpy as np

# Event Search -------------------------------------------------------------------------------------

# Finds events in one record: edges, pulses by width, glitches, runts, level windows. All the
# functions take the voltage of a channel (V) and the sample rate (Sa/s) and return a SearchResult
# with times in seconds from the first sample. Crossings are interpolated between samples.

SEARCH_KINDS = ["rising", "falling", "edge", "pulse+", "pulse-", "glitch", "runt", "inside", "outside"]

@dataclass
class SearchResult:
    """Events sorted by time, as arrays of the same length."""
    time_s:  np.ndarray = field(default_factory=lambda: np.zeros(0))  # Start of the event (s).
    width_s: np.ndarray = field(default_factory=lambda: np.zeros(0))  # Duration (s), 0 for edges.
    kind:    np.ndarray = field(default_factory=lambda: np.zeros(0, dtype="U8"))
    value_v: np.ndarray = field(default_factory=lambda: np.zeros(0))  # Level/peak of the event (V).

    @property
    def count(self):
        return len(self.time_s)

    def __len__(self):
        return len(self.time_s)


def _result(time_s, width_s, kind, value_v):
    time_s = np.asarray(time_s, dtype=np.float64)
    kinds  = np.full(len(time_s), kind, dtype="U8") if isinstance(kind, str) else np.asarray(kind, dtype="U8")
    return SearchResult(time_s, np.asarray(width_s, dtype=np.float64), kinds, np.asarray(value_v, dtype=np.float64))

def _merge(*results):
    time_s = np.concatenate([r.time_s for r in results])
    order  = np.argsort(time_s, kind="stable")
    return SearchResult(time_s[order], np.concatenate([r.width_s for r in results])[order],
        np.concatenate([r.kind for r in results])[order], np.concatenate([r.value_v for r in results])[order])

def _select(result, keep):
    return SearchResult(result.time_s[keep], result.width_s[keep], result.kind[keep], result.value_v[keep])


def auto_levels(voltage):
    """Thresholds from the signal: dict of level, hyst (edges/pulses) and low, high (runts/windows), V.

    Base and top are the medians of the samples below and above the middle of the range, so a few
    glitches or runts do not move them. The range is that of the signal without its extreme 1% on
    each side (a glitch larger than the signal must not set the levels), unless this removes most of
    it (narrow pulses on a flat line are the signal). level: middle; hyst: 20% of the amplitude;
    low/high: 25%/75%."""
    v = np.asarray(voltage, dtype=np.float64)
    if not len(v):
        return {"level": 0.0, "hyst": 0.0, "low": 0.0, "high": 0.0}
    vmin, vmax = float(v.min()), float(v.max())
    p1, p99    = np.percentile(v, [1.0, 99.0])
    if p99 - p1 >= 0.25*(vmax - vmin):
        vmin, vmax = float(p1), float(p99)
    mid  = 0.5*(vmin + vmax)
    high = v >= mid
    top  = float(np.median(v[high]))
    base = float(np.median(v[~high])) if not high.all() else top
    amp  = top - base
    return {"level": base + 0.5*amp, "hyst": 0.2*amp, "low": base + 0.25*amp, "high": base + 0.75*amp}


def unfold_peak(voltage):
    """Peak-detect record (min, max pairs) put back in a plausible time order.

    Inside a pair the device gives min then max, whatever came first: on a falling edge this would be
    seen as high, low, high, low. Each pair is ordered in the direction the signal is going (from the
    middle of the previous pair to the middle of this one)."""
    v = np.asarray(voltage, dtype=np.float64)
    n = len(v)//2
    pairs = v[:2*n].reshape(n, 2).copy()
    mid   = pairs.mean(axis=1)
    falling = np.zeros(n, dtype=bool)
    falling[1:] = mid[1:] < mid[:-1]
    pairs[falling] = pairs[falling, ::-1]
    return pairs.ravel()


def find_crossings(voltage, level, hyst=0.0):
    """Crossings of level with a hysteresis band of hyst volts centred on it.

    A rising crossing is counted when the signal, after having been below level - hyst/2, reaches
    level + hyst/2 (and the opposite for a falling one): the noise around the level adds nothing.
    Returns (rising, falling): positions of the crossings of `level` in samples (fractional)."""
    v = np.asarray(voltage, dtype=np.float64)
    none = np.zeros(0)
    if len(v) < 2:
        return none, none
    h     = 0.5*abs(hyst)
    index = np.arange(len(v))
    state = np.where(v >= level + h, 1, np.where(v < level - h, -1, 0))
    known = np.flatnonzero(state)
    if len(known) < 2:
        return none, none
    s      = state[known]
    change = np.flatnonzero(s[1:] != s[:-1]) + 1
    at     = known[change]                    # First sample in the new state.
    up     = at[s[change] > 0]
    down   = at[s[change] < 0]
    # Position of the crossing of level itself: after the last sample on the other side of it.
    last_below = np.maximum.accumulate(np.where(v < level, index, -1))
    last_above = np.maximum.accumulate(np.where(v >= level, index, -1))
    i = last_below[up]
    rising  = i + (level - v[i])/(v[i + 1] - v[i])
    i = last_above[down]
    falling = i + (v[i] - level)/(v[i] - v[i + 1])
    return rising, falling


def search_edges(voltage, sample_rate, level, hyst=0.0, slope="both"):
    """Edges crossing level. slope: "rising", "falling" or "both". value_v: the level."""
    rising, falling = find_crossings(voltage, level, hyst)
    results = []
    if slope in ("rising", "both"):
        results.append(_result(rising/sample_rate, np.zeros(len(rising)), "rising", np.full(len(rising), level)))
    if slope in ("falling", "both"):
        results.append(_result(falling/sample_rate, np.zeros(len(falling)), "falling", np.full(len(falling), level)))
    return _merge(*results) if results else SearchResult()


def _pulses(voltage, sample_rate, level, hyst, positive):
    """Complete pulses of one polarity: start (s), width (s), extreme voltage of each pulse (V)."""
    v = np.asarray(voltage, dtype=np.float64)
    rising, falling = find_crossings(v, level, hyst)
    start, end = (rising, falling) if positive else (falling, rising)
    if not len(start) or not len(end):
        return np.zeros(0), np.zeros(0), np.zeros(0)
    # The edges alternate: the end of a pulse is the next edge of the other direction.
    j    = np.searchsorted(end, start, side="right")
    keep = j < len(end)
    start, end = start[keep], end[j[keep]]
    if not len(start):
        return np.zeros(0), np.zeros(0), np.zeros(0)
    # Extreme between the two crossings (samples ceil(start)..floor(end)).
    bounds = np.empty(2*len(start), dtype=np.int64)
    bounds[0::2] = np.ceil(start)
    bounds[1::2] = np.minimum(np.floor(end) + 1, len(v) - 1)
    bounds[1::2] = np.maximum(bounds[1::2], bounds[0::2]) # (reduceat needs increasing indices.)
    extreme = (np.maximum if positive else np.minimum).reduceat(v, bounds)[0::2]
    return start/sample_rate, (end - start)/sample_rate, extreme


def search_pulses(voltage, sample_rate, level, hyst=0.0, polarity="positive", min_width=None, max_width=None):
    """Pulses by width (only the pulses with both edges in the record).

    polarity:  "positive", "negative" or "both".
    min_width: keep the pulses longer than this (s), None: no limit.
    max_width: keep the pulses shorter than this (s), None: no limit. Both: between.
    value_v: highest (positive pulse) or lowest (negative pulse) voltage of the pulse."""
    results = []
    for positive in (True, False):
        if polarity in ("positive" if positive else "negative", "both"):
            t, w, x = _pulses(voltage, sample_rate, level, hyst, positive)
            results.append(_result(t, w, "pulse+" if positive else "pulse-", x))
    if not results:
        return SearchResult()
    result = _merge(*results)
    keep   = np.ones(len(result), dtype=bool)
    if min_width is not None:
        keep &= result.width_s > min_width
    if max_width is not None:
        keep &= result.width_s < max_width
    return _select(result, keep)


def search_glitches(voltage, sample_rate, level, hyst=0.0, max_width=None, polarity="both"):
    """Pulses of either polarity shorter than max_width (s).

    max_width=None: a quarter of the median width of the pulses of the record (what is much
    shorter than the normal pulses of the signal). A glitch that does not cross the hysteresis band
    is not seen here: it is a runt (search_runts)."""
    result = search_pulses(voltage, sample_rate, level, hyst, polarity="both")
    if not len(result):
        return result
    if max_width is None:
        max_width = 0.25*float(np.median(result.width_s))
    keep = result.width_s < max_width
    if polarity != "both":
        keep &= result.kind == ("pulse+" if polarity == "positive" else "pulse-")
    result = _select(result, keep)
    result.kind = np.where(result.kind == "pulse+", "glitch+", "glitch-").astype("U8")
    return result


def search_runts(voltage, sample_rate, low, high, hyst=0.0, polarity="both"):
    """Runts: pulses that cross one threshold and come back without reaching the other one.

    Positive runt: rises above low then falls below it without reaching high. Negative runt: falls
    below high then rises above it without reaching low.
    hyst: the runt must go at least this far (V) beyond the threshold it crosses (noise of a level
    close to a threshold is not a runt).
    time_s/width_s: between the two crossings of that threshold. value_v: extreme of the runt."""
    v = np.asarray(voltage, dtype=np.float64)
    if len(v) < 3 or not high > low:
        return SearchResult()
    zone   = np.where(v < low, 0, np.where(v >= high, 2, 1))
    starts = np.concatenate(([0], np.flatnonzero(zone[1:] != zone[:-1]) + 1))
    if len(starts) < 3:
        return SearchResult()
    z    = zone[starts]
    vmax = np.maximum.reduceat(v, starts)
    vmin = np.minimum.reduceat(v, starts)
    mid  = np.arange(1, len(starts) - 1)      # Runs with a run before and after.
    results = []
    if polarity in ("positive", "both"):
        r = mid[(z[mid] == 1) & (z[mid - 1] == 0) & (z[mid + 1] == 0) & (vmax[mid] >= low + hyst)]
        s, e = starts[r], starts[r + 1]
        t0 = s - 1 + (low - v[s - 1])/(v[s] - v[s - 1])
        t1 = e - 1 + (v[e - 1] - low)/(v[e - 1] - v[e])
        results.append(_result(t0/sample_rate, (t1 - t0)/sample_rate, "runt+", vmax[r]))
    if polarity in ("negative", "both"):
        r = mid[(z[mid] == 1) & (z[mid - 1] == 2) & (z[mid + 1] == 2) & (vmin[mid] <= high - hyst)]
        s, e = starts[r], starts[r + 1]
        t0 = s - 1 + (v[s - 1] - high)/(v[s - 1] - v[s])
        t1 = e - 1 + (high - v[e - 1])/(v[e] - v[e - 1])
        results.append(_result(t0/sample_rate, (t1 - t0)/sample_rate, "runt-", vmin[r]))
    return _merge(*results) if results else SearchResult()


def search_window(voltage, sample_rate, low, high, mode="inside", min_width=None, max_width=None):
    """Intervals where the signal is inside [low, high] (mode="inside") or outside it ("outside").

    Only the intervals whose start is in the record (the signal is seen entering); one that lasts
    until the end of the record has the width seen. min_width/max_width (s) as for the pulses:
    min_width removes the edges that just go through the window.
    time_s: first sample in the interval. value_v: mean voltage over the interval."""
    v = np.asarray(voltage, dtype=np.float64)
    if len(v) < 2:
        return SearchResult()
    inside = (v >= low) & (v <= high)
    m      = inside if mode == "inside" else ~inside
    change = np.diff(m.astype(np.int8))
    starts = np.flatnonzero(change == 1) + 1
    if not len(starts):
        return SearchResult()
    ends = np.flatnonzero(change == -1) + 1
    ends = ends[np.searchsorted(ends, starts[0], side="right"):] # Drop the end of an interval started before.
    if len(ends) < len(starts):
        ends = np.append(ends, len(v))
    csum   = np.concatenate(([0.0], np.cumsum(v)))
    result = _result(starts/sample_rate, (ends - starts)/sample_rate, mode, (csum[ends] - csum[starts])/(ends - starts))
    keep   = np.ones(len(result), dtype=bool)
    if min_width is not None:
        keep &= result.width_s > min_width
    if max_width is not None:
        keep &= result.width_s < max_width
    return _select(result, keep)


def search(waveform, channel, kind, level=None, hyst=None, low=None, high=None, min_width=None, max_width=None):
    """Search in a channel of a Waveform. kind: one of SEARCH_KINDS.

    level/hyst (edges, pulses, glitches) and low/high (runts, windows) in volts; None: from the
    signal (auto_levels; for runts hyst is then 10% of the amplitude). min_width/max_width in seconds.
    Peak-detect waveforms are searched after unfold_peak (times stay right, the rate being that of
    the min/max points)."""
    if waveform is None or channel not in waveform.raw_data or kind not in SEARCH_KINDS:
        return SearchResult()
    v = waveform.voltage(channel)
    if waveform.mode == "peak":
        v = unfold_peak(v)
    if len(v) < 2:
        return SearchResult()
    fs   = waveform.sample_rate
    auto = auto_levels(v)
    if kind in ("runt", "inside", "outside"):
        low  = auto["low"]  if low  is None else low
        high = auto["high"] if high is None else high
        if kind == "runt":
            return search_runts(v, fs, low, high, hyst=0.5*auto["hyst"] if hyst is None else hyst)
        return search_window(v, fs, low, high, mode=kind, min_width=min_width, max_width=max_width)
    level = auto["level"] if level is None else level
    hyst  = auto["hyst"]  if hyst  is None else hyst
    if kind in ("rising", "falling", "edge"):
        return search_edges(v, fs, level, hyst, slope="both" if kind == "edge" else kind)
    if kind == "glitch":
        return search_glitches(v, fs, level, hyst, max_width=max_width)
    return search_pulses(v, fs, level, hyst, polarity="positive" if kind == "pulse+" else "negative",
        min_width=min_width, max_width=max_width)
