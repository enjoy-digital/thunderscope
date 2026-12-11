#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
from dataclasses import dataclass

from scopetools.core.waveform import top_base, hysteresis_edges, edges_period

# High-Precision Frequency Counter -----------------------------------------------------------------

@dataclass
class CounterResult:
    """Frequency counter measurement with statistics."""
    frequency:   float = 0.0  # Hz, current measurement.
    period:      float = 0.0  # Seconds, current measurement.
    duty_cycle:  float = 0.0  # Percent.
    edge_count:  int   = 0    # Number of edges in the measurement window.
    precision:   float = 0.0  # Measurement precision (Hz).
    # Statistics over multiple measurements.
    freq_mean:   float = 0.0
    freq_std:    float = 0.0
    freq_min:    float = 0.0
    freq_max:    float = 0.0
    count:       int   = 0


class FrequencyCounter:
    """Dedicated high-precision frequency counter.

    Uses interpolated threshold crossings (edges found with hysteresis) with reciprocal counting
    for maximum precision. Accumulates measurements for statistics.
    """
    def __init__(self):
        self.channel = 0
        self.threshold = 0.0       # Crossing threshold (V).
        self.auto_threshold = True # Auto-detect threshold from signal.
        self._history = []
        self._max_history = 1000

    def measure(self, waveform):
        """Perform a high-precision frequency measurement.

        Uses sub-sample interpolation at zero crossings for better
        precision than the basic measurement.
        """
        if waveform is None or self.channel not in waveform.raw_data:
            return CounterResult()

        voltage, sr = waveform.analysis_view(self.channel)
        n = len(voltage)

        if n < 4:
            return CounterResult()

        # Auto-threshold: middle of the top and base levels (a glitch does not move it).
        vtop, vbase = top_base(voltage, waveform.channels[self.channel].resolution)
        if self.auto_threshold:
            self.threshold = float((vtop + vbase) / 2)
        threshold = self.threshold

        # Edges with hysteresis (Schmitt trigger: +/-10% of the amplitude around the threshold, an
        # edge needs the whole swing), timed at the interpolated crossing of the threshold.
        hyst = 0.1 * (vtop - vbase)
        if hyst <= 0:
            return CounterResult()
        rising, falling = hysteresis_edges(voltage, threshold, hyst)
        rising_times  = rising / sr
        falling_times = falling / sr

        if len(rising_times) < 2:
            return CounterResult(edge_count=len(rising_times))

        # Reciprocal counting: measure total time over many periods.
        total_time = float(rising_times[-1] - rising_times[0])
        avg_period = edges_period(rising) / sr
        if avg_period <= 0:
            return CounterResult(edge_count=len(rising_times))

        frequency = 1.0 / avg_period
        precision = 1.0 / (total_time * sr) * frequency if total_time > 0 else 0

        # Duty cycle: high time from each rising edge to the falling edge before the next one.
        duty = 0.0
        if len(falling_times):
            k     = np.searchsorted(falling_times, rising_times, side="right")
            ok    = k < len(falling_times)
            high  = falling_times[k[ok]] - rising_times[ok]
            limit = np.append(np.diff(rising_times), np.inf)[ok]
            high  = high[high < limit]
            if len(high):
                duty = float(min(np.median(high) / avg_period * 100, 100.0))

        # Accumulate statistics.
        self._history.append(frequency)
        if len(self._history) > self._max_history:
            self._history = self._history[-self._max_history:]

        arr = np.array(self._history)

        return CounterResult(
            frequency=frequency,
            period=avg_period,
            duty_cycle=duty,
            edge_count=len(rising_times),
            precision=precision,
            freq_mean=float(np.mean(arr)),
            freq_std=float(np.std(arr)),
            freq_min=float(np.min(arr)),
            freq_max=float(np.max(arr)),
            count=len(arr),
        )

    def reset(self):
        self._history.clear()
