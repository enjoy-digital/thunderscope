#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
from dataclasses import dataclass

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

    Uses interpolated zero-crossing with reciprocal counting for
    maximum precision. Accumulates measurements for statistics.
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

        voltage = waveform.voltage(self.channel)
        sr = waveform.sample_rate
        n = len(voltage)

        if n < 4:
            return CounterResult()

        # Auto-threshold: midpoint of signal.
        if self.auto_threshold:
            self.threshold = float((np.max(voltage) + np.min(voltage)) / 2)

        threshold = self.threshold

        # Find crossings with hysteresis to reject noise bouncing.
        # State machine: LOW -> RISING -> HIGH -> FALLING -> LOW.
        vpp = np.max(voltage) - np.min(voltage)
        hyst = vpp * 0.1  # 10% of Vpp hysteresis band.
        thresh_hi = threshold + hyst
        thresh_lo = threshold - hyst

        rising_times = []
        falling_times = []
        state = "low" if voltage[0] < threshold else "high"

        for i in range(n - 1):
            if state == "low":
                # In low state: look for rising crossing of threshold.
                if voltage[i] < threshold and voltage[i + 1] >= threshold:
                    frac = (threshold - voltage[i]) / (voltage[i + 1] - voltage[i] + 1e-30)
                    rising_times.append((i + frac) / sr)
                    state = "rising"
            elif state == "rising":
                # Must go above thresh_hi to confirm the transition.
                if voltage[i] >= thresh_hi:
                    state = "high"
                elif voltage[i] < thresh_lo:
                    state = "low"  # False alarm, went back down.
            elif state == "high":
                # In high state: look for falling crossing of threshold.
                if voltage[i] >= threshold and voltage[i + 1] < threshold:
                    frac = (voltage[i] - threshold) / (voltage[i] - voltage[i + 1] + 1e-30)
                    falling_times.append((i + frac) / sr)
                    state = "falling"
            elif state == "falling":
                if voltage[i] <= thresh_lo:
                    state = "low"
                elif voltage[i] > thresh_hi:
                    state = "high"  # False alarm.

        if len(rising_times) < 2:
            return CounterResult(edge_count=len(rising_times))

        # Reciprocal counting: measure total time over many periods.
        periods = np.diff(rising_times)
        total_time = rising_times[-1] - rising_times[0]
        n_periods = len(periods)
        avg_period = total_time / n_periods

        frequency = 1.0 / avg_period if avg_period > 0 else 0
        precision = 1.0 / (total_time * sr) * frequency if total_time > 0 else 0

        # Duty cycle from rising/falling pairs.
        duty = 0.0
        if rising_times and falling_times:
            high_times = []
            for rt in rising_times:
                for ft in falling_times:
                    if ft > rt:
                        high_times.append(ft - rt)
                        break
            if high_times and avg_period > 0:
                duty = float(np.mean(high_times) / avg_period * 100)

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
