#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Trend of a measurement over time: value/time ring, running statistics and histogram.

Made to run for hours at several hundred waveforms per second: the memory is allocated once (two
float64 arrays), the statistics are updated incrementally and nothing grows with time.
"""

import math
from dataclasses import dataclass

import numpy as np

# Measurements -------------------------------------------------------------------------------------

# Keys of Waveform.measure() with their units.
UNITS = {
    "Vmax": "V", "Vmin": "V", "Vpp": "V", "Vtop": "V", "Vbase": "V", "Vamp": "V", "Vmean": "V", "Vrms": "V",
    "Overshoot": "%", "Preshoot": "%",
    "Freq": "Hz", "Period": "s", "Rise": "s", "Fall": "s", "+Width": "s", "-Width": "s", "Duty": "%",
}
MEASUREMENTS = list(UNITS)

# Waveform.measure() returns 0 for these when it found no edge/period: 0 is "not measured", not a value.
ZERO_IS_INVALID = ("Freq", "Period", "Rise", "Fall", "+Width", "-Width", "Duty")


def measurement_value(measurements, key):
    """Value of a measurement (float), None when it was not measured (no edges, unknown key, nan)."""
    value = measurements.get(key)
    if value is None:
        return None
    value = float(value)
    if not math.isfinite(value) or (value == 0.0 and key in ZERO_IS_INVALID):
        return None
    return value


def format_value(value, unit, digits=5):
    """Engineering notation with the unit ("9.9998 MHz", "12.5 %"); "---" for None/nan."""
    if value is None or not math.isfinite(value):
        return "---"
    if unit == "%" or value == 0.0:
        return f"{value:.{digits}g} {unit}"
    exponent = min(max(int(math.floor(math.log10(abs(value))/3)), -4), 3)
    prefix   = {-4: "p", -3: "n", -2: "u", -1: "m", 0: "", 1: "k", 2: "M", 3: "G"}[exponent]
    return f"{value/10.0**(3*exponent):.{digits}g} {prefix}{unit}"

# Running Statistics -------------------------------------------------------------------------------

@dataclass
class TrendStats:
    """Statistics of the values added since the last reset (units of the measurement)."""
    count:   int   = 0     # Values added.
    mean:    float = 0.0
    sigma:   float = 0.0   # Sample standard deviation (n - 1), 0 below two values.
    min:     float = 0.0
    max:     float = 0.0
    last:    float = 0.0
    invalid: int   = 0     # Waveforms on which the measurement could not be made.


class RunningStats:
    """Mean/sigma/min/max updated value by value (Welford: no stored values, stable over 1e9 values)."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.count = 0
        self.mean  = 0.0
        self._m2   = 0.0   # Sum of the squared deviations from the mean.
        self.min   = math.inf
        self.max   = -math.inf
        self.last  = 0.0

    def add(self, value):
        self.count += 1
        delta       = value - self.mean
        self.mean  += delta/self.count
        self._m2   += delta*(value - self.mean)
        self.min    = min(self.min, value)
        self.max    = max(self.max, value)
        self.last   = value

    @property
    def sigma(self):
        return math.sqrt(self._m2/(self.count - 1)) if self.count > 1 else 0.0

# Histogram ----------------------------------------------------------------------------------------

MIN_BINS = 8
MAX_BINS = 128

def auto_histogram(values, max_bins=MAX_BINS):
    """Histogram with automatic bins. Returns (edges, counts), len(edges) == len(counts) + 1.

    - All the values equal: one bin around the value.
    - Values on a regular grid (Vmax, Vpp... are multiples of the ADC step): one bin per step, centered
      on the values, so that the histogram has no comb of empty/double bins.
    - Otherwise: Freedman-Diaconis width (2*IQR/n^(1/3)), between MIN_BINS and max_bins bins.
    """
    values = np.asarray(values, dtype=np.float64)
    values = values[np.isfinite(values)]
    if not len(values):
        return np.zeros(2), np.zeros(1, dtype=np.int64)
    lo, hi = float(values.min()), float(values.max())
    if hi == lo:
        half = max(abs(lo)*1e-6, 1e-12)
        return np.array([lo - half, lo + half]), np.array([len(values)], dtype=np.int64)

    # Quantized values: a few distinct values, all on the grid of the smallest difference.
    distinct = np.unique(values)
    if len(distinct) <= max_bins:
        step  = float(np.min(np.diff(distinct)))
        index = (distinct - lo)/step
        n     = int(round((hi - lo)/step)) + 1
        if step > (hi - lo)*1e-9 and n <= max_bins and np.allclose(index, np.round(index), atol=1e-3):
            edges = lo - step/2 + step*np.arange(n + 1)
            counts, _ = np.histogram(values, bins=edges)
            return edges, counts

    q1, q3 = np.percentile(values, [25, 75])
    width  = 2.0*(q3 - q1)/len(values)**(1/3)
    bins   = int(math.ceil((hi - lo)/width)) if width > 0 else int(math.sqrt(len(values)))
    bins   = min(max(bins, MIN_BINS), max_bins)
    counts, edges = np.histogram(values, bins=bins, range=(lo, hi))
    return edges, counts

# Trend --------------------------------------------------------------------------------------------

class Trend:
    """Ring of the last `capacity` (time, value) points with the statistics of all the points.

    Memory: 16 bytes per point, allocated once (1.6MB for the default 100000 points: 1h at 28 points/s,
    the older points are overwritten). The statistics (`stats`) cover every point since reset(), also
    the ones that left the ring; the histogram and the plot cover the ring.
    """
    def __init__(self, capacity=100_000):
        self.capacity = max(int(capacity), 1)
        self._t       = np.empty(self.capacity, dtype=np.float64)
        self._v       = np.empty(self.capacity, dtype=np.float64)
        self._running = RunningStats()
        self.reset()

    @property
    def nbytes(self):
        return self._t.nbytes + self._v.nbytes

    def __len__(self):
        return self._count

    def reset(self):
        self._head    = 0   # Next point written.
        self._count   = 0   # Points in the ring.
        self._invalid = 0
        self._running.reset()

    def add(self, t, value):
        """Adds a point (t in seconds, e.g. time.time()); None/nan count as invalid. O(1)."""
        if value is None or not math.isfinite(value):
            self._invalid += 1
            return False
        self._t[self._head] = t
        self._v[self._head] = value
        self._head  = (self._head + 1) % self.capacity
        self._count = min(self._count + 1, self.capacity)
        self._running.add(float(value))
        return True

    def data(self):
        """(times, values) of the ring, oldest first (copies)."""
        if self._count < self.capacity:
            return self._t[:self._count].copy(), self._v[:self._count].copy()
        order = np.r_[self._head:self.capacity, 0:self._head]
        return self._t[order], self._v[order]

    def decimated(self, max_points=2000):
        """(times, values) for drawing: at most ~max_points points, min and max of each interval kept
        (in their order), so that a single outlier stays visible whatever the length of the ring."""
        t, v = self.data()
        n    = len(v)
        if n <= max_points:
            return t, v
        step = int(math.ceil(2*n/max_points))
        m    = (n//step)*step
        idx  = np.arange(0, m, step)
        blk  = v[:m].reshape(-1, step)
        pair = np.sort(np.stack([idx + blk.argmin(axis=1), idx + blk.argmax(axis=1)], axis=1), axis=1).ravel()
        pair = np.r_[pair, np.arange(m, n)]   # (The last, incomplete, interval as it is.)
        return t[pair], v[pair]

    def histogram(self, max_bins=MAX_BINS):
        """(edges, counts) of the values of the ring, with automatic bins (see auto_histogram)."""
        return auto_histogram(self._v[:self._count], max_bins)

    @property
    def stats(self):
        r = self._running
        if not r.count:
            return TrendStats(invalid=self._invalid)
        return TrendStats(count=r.count, mean=r.mean, sigma=r.sigma, min=r.min, max=r.max, last=r.last,
            invalid=self._invalid)


class MeasurementTrend(Trend):
    """Trend of one measurement (key of Waveform.measure()) of one channel.

    min_interval (seconds) limits the rate of the measurements: Waveform.measure() is the cost of
    update() (milliseconds for 10k samples), the ring and the statistics are negligible.
    """
    def __init__(self, channel=0, key="Freq", capacity=100_000, min_interval=0.0):
        Trend.__init__(self, capacity)
        self.channel      = channel
        self.key          = key
        self.min_interval = min_interval

    @property
    def unit(self):
        return UNITS.get(self.key, "")

    def reset(self):
        Trend.reset(self)
        self._last_time = None

    def select(self, channel, key):
        """Changes the channel/measurement; the previous points have another meaning: reset."""
        if (channel, key) != (self.channel, self.key):
            self.channel, self.key = channel, key
            self.reset()

    def update(self, waveform, now, measurements=None):
        """Measures the waveform and adds the point at time `now` (seconds).

        measurements: result of waveform.measure(channel) when the caller already has it.
        Returns the value added, None when nothing was added (channel absent, rate limit, no edges).
        """
        if waveform is None or self.channel not in waveform.raw_data:
            return None
        if self._last_time is not None and 0 <= now - self._last_time < self.min_interval:
            return None
        self._last_time = now
        if measurements is None:
            measurements = waveform.measure(self.channel)
        value = measurement_value(measurements, self.key)
        self.add(now, value)
        return value
