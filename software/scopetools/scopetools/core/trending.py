#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np

# Parameter Trending -------------------------------------------------------------------------------

class ParameterTrend:
    """Tracks a measurement parameter over time across captures.

    Stores the value of a selected measurement for each capture and
    provides the trend data for plotting.
    """
    def __init__(self, max_points=10000):
        self.max_points = max_points
        self.parameter = "Freq"   # Which measurement to track.
        self.channel = 0          # Which channel.
        self.values = []          # Measured values over time.
        self.timestamps = []      # Capture timestamps.
        self.enabled = False

    def reset(self):
        self.values.clear()
        self.timestamps.clear()

    def record(self, waveform):
        """Record the tracked parameter from a waveform capture."""
        if not self.enabled or waveform is None:
            return
        if self.channel not in waveform.raw_data:
            return

        measurements = waveform.measure(self.channel)
        value = measurements.get(self.parameter, 0)

        self.values.append(value)
        self.timestamps.append(waveform.timestamp)

        if len(self.values) > self.max_points:
            self.values = self.values[-self.max_points:]
            self.timestamps = self.timestamps[-self.max_points:]

    @property
    def trend_data(self):
        """Return (x, y) arrays for plotting."""
        if not self.values:
            return np.array([]), np.array([])
        x = np.arange(len(self.values))
        y = np.array(self.values)
        return x, y

    @property
    def summary(self):
        """Return summary statistics of the trend."""
        if not self.values:
            return {}
        arr = np.array(self.values)
        return {
            "count": len(arr),
            "current": float(arr[-1]),
            "mean": float(np.mean(arr)),
            "min": float(np.min(arr)),
            "max": float(np.max(arr)),
            "std": float(np.std(arr)),
            "drift": float(arr[-1] - arr[0]) if len(arr) > 1 else 0,
        }
