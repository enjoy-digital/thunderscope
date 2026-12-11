#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
from dataclasses import dataclass, field

# Anomaly Detection --------------------------------------------------------------------------------

@dataclass
class AnomalyResult:
    """Result of anomaly detection on a waveform capture."""
    is_anomaly:     bool  = False
    score:          float = 0.0    # Anomaly score (0 = normal, higher = more anomalous).
    reasons:        list  = field(default_factory=list)  # Human-readable reasons.
    measurements:   dict  = field(default_factory=dict)  # Current measurements.
    z_scores:       dict  = field(default_factory=dict)  # Z-scores of each measurement.


class AnomalyDetector:
    """Statistical anomaly detection for oscilloscope waveforms.

    Maintains running statistics of key measurements and flags captures
    that deviate significantly (>N sigma) from the norm.
    """
    def __init__(self, threshold_sigma=3.0, warmup=20):
        self.threshold = threshold_sigma
        self.warmup = warmup          # Min captures before detection starts.
        self.enabled = False
        self._history = {}            # {key: [values]}
        self._count = 0
        self._tracked = ["Vpp", "Vrms", "Freq", "Rise", "Fall", "Duty"]
        self.anomaly_count = 0
        self.total_count = 0

    def reset(self):
        self._history.clear()
        self._count = 0
        self.anomaly_count = 0
        self.total_count = 0

    def check(self, waveform, channel=0):
        """Check a waveform for anomalies.

        Args:
            waveform: Waveform object.
            channel:  Channel to analyze.

        Returns:
            AnomalyResult.
        """
        if not self.enabled or waveform is None:
            return AnomalyResult()
        if channel not in waveform.raw_data:
            return AnomalyResult()

        measurements = waveform.measure(channel)
        self.total_count += 1

        # Accumulate history.
        for key in self._tracked:
            val = measurements.get(key, 0)
            if key not in self._history:
                self._history[key] = []
            self._history[key].append(val)
            # Limit history length.
            if len(self._history[key]) > 10000:
                self._history[key] = self._history[key][-5000:]

        self._count += 1

        # Not enough data yet.
        if self._count < self.warmup:
            return AnomalyResult(measurements=measurements)

        # Compute z-scores.
        z_scores = {}
        reasons = []
        max_score = 0.0

        for key in self._tracked:
            vals = np.array(self._history[key])
            current = measurements.get(key, 0)
            mean = np.mean(vals[:-1])  # Exclude current from reference.
            std = np.std(vals[:-1])

            if std > 0:
                z = abs(current - mean) / std
            else:
                z = 0

            z_scores[key] = z
            max_score = max(max_score, z)

            if z > self.threshold:
                reasons.append(f"{key}: {current:.4f} ({z:.1f}sigma from mean {mean:.4f})")

        is_anomaly = max_score > self.threshold
        if is_anomaly:
            self.anomaly_count += 1

        return AnomalyResult(
            is_anomaly=is_anomaly,
            score=max_score,
            reasons=reasons,
            measurements=measurements,
            z_scores=z_scores,
        )
