#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
from dataclasses import dataclass, field

# Pass/Fail Mask Testing ---------------------------------------------------------------------------

@dataclass
class MaskTestResult:
    """Result of a mask test."""
    passed:          bool
    total_tests:     int   = 0
    pass_count:      int   = 0
    fail_count:      int   = 0
    violation_count: int   = 0  # Number of samples outside mask.
    first_violation: int   = -1 # Sample index of first violation (-1 if none).

@dataclass
class Mask:
    """Voltage mask defined by upper and lower bounds over time."""
    upper: np.ndarray = field(default_factory=lambda: np.array([]))
    lower: np.ndarray = field(default_factory=lambda: np.array([]))
    n_samples: int = 0

    @classmethod
    def from_waveform(cls, waveform, channel, tolerance_pct=10.0):
        """Create a mask from a reference waveform.

        Args:
            waveform:      Reference Waveform object.
            channel:       Channel index to use.
            tolerance_pct: Tolerance as percentage of Vpp.

        Returns:
            Mask object with upper/lower bounds.
        """
        voltage = waveform.voltage(channel)
        vpp = np.max(voltage) - np.min(voltage)
        margin = vpp * tolerance_pct / 100.0

        return cls(
            upper=voltage + margin,
            lower=voltage - margin,
            n_samples=len(voltage),
        )

    @classmethod
    def from_bounds(cls, upper, lower):
        """Create a mask from explicit upper/lower arrays."""
        assert len(upper) == len(lower)
        return cls(
            upper=np.array(upper, dtype=np.float64),
            lower=np.array(lower, dtype=np.float64),
            n_samples=len(upper),
        )


class MaskTester:
    """Pass/fail mask testing engine."""
    def __init__(self):
        self.mask = None
        self.channel = 0
        self.total_tests = 0
        self.pass_count = 0
        self.fail_count = 0

    def set_mask(self, mask):
        """Set the test mask."""
        self.mask = mask
        self.total_tests = 0
        self.pass_count = 0
        self.fail_count = 0

    def create_mask_from_waveform(self, waveform, channel, tolerance_pct=10.0):
        """Create and set mask from a reference waveform."""
        self.channel = channel
        self.mask = Mask.from_waveform(waveform, channel, tolerance_pct)

    def test(self, waveform):
        """Test a waveform against the mask.

        Returns:
            MaskTestResult.
        """
        if self.mask is None or self.channel not in waveform.raw_data:
            return MaskTestResult(passed=True)

        voltage = waveform.voltage(self.channel)
        n = min(len(voltage), self.mask.n_samples)

        v = voltage[:n]
        upper = self.mask.upper[:n]
        lower = self.mask.lower[:n]

        violations = np.where((v > upper) | (v < lower))[0]
        passed = len(violations) == 0

        self.total_tests += 1
        if passed:
            self.pass_count += 1
        else:
            self.fail_count += 1

        return MaskTestResult(
            passed=passed,
            total_tests=self.total_tests,
            pass_count=self.pass_count,
            fail_count=self.fail_count,
            violation_count=len(violations),
            first_violation=int(violations[0]) if len(violations) > 0 else -1,
        )
