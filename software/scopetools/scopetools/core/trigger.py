#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np

# Software Trigger Engine --------------------------------------------------------------------------

class SoftwareTrigger:
    """Software trigger engine for aligning waveform display.

    Searches captured data for a trigger condition and returns the
    sample index where the display should start.
    """
    def __init__(self):
        self.mode      = "auto"      # "auto", "edge", "pulse"
        self.source    = 0           # Channel index.
        self.level     = 0.0         # Trigger level in volts.
        self.slope     = "rising"    # "rising", "falling", "both"
        self.holdoff   = 0           # Holdoff in samples.
        # Pulse width trigger.
        self.pulse_condition = ">"   # ">", "<", "="
        self.pulse_width     = 1e-6  # Pulse width in seconds.
        self.pulse_tolerance = 0.1   # Tolerance for "=" condition (fraction).

    def find_trigger(self, waveform):
        """Find trigger point in waveform data.

        Returns:
            Sample index of the trigger point, or 0 if not found (auto mode).
        """
        if self.source not in waveform.raw_data:
            return 0

        voltage = waveform.voltage(self.source)

        if self.mode == "auto":
            # Auto: try edge trigger, fall back to start if not found.
            idx = self._find_edge(voltage)
            return idx if idx >= 0 else 0

        elif self.mode == "edge":
            idx = self._find_edge(voltage)
            return idx if idx >= 0 else -1  # -1 = no trigger (don't display).

        elif self.mode == "pulse":
            idx = self._find_pulse(voltage, waveform.sample_rate)
            return idx if idx >= 0 else -1

        return 0

    def apply_trigger(self, waveform):
        """Apply trigger to waveform, returning a new Waveform starting at trigger point.

        In auto mode, always returns data (possibly from start).
        In edge/pulse mode, returns None if trigger not found.
        """
        idx = self.find_trigger(waveform)

        if idx < 0:
            return None  # No trigger found in normal/pulse mode.

        if idx == 0:
            return waveform  # Already aligned.

        # Slice waveform from trigger point.
        from scopetools.core.waveform import Waveform
        new_raw = {}
        for ch, data in waveform.raw_data.items():
            new_raw[ch] = data[idx:]

        return Waveform(
            channels=waveform.channels,
            raw_data=new_raw,
            sample_rate=waveform.sample_rate,
            timestamp=waveform.timestamp,
        )

    def _find_edge(self, voltage):
        """Find edge trigger point."""
        n = len(voltage)
        if n < 2:
            return -1

        level = self.level
        holdoff = max(0, self.holdoff)

        # Pre-compute crossings.
        above = voltage >= level
        below = ~above

        i = holdoff
        while i < n - 1:
            if self.slope in ("rising", "both"):
                if below[i] and above[i + 1]:
                    return i + 1
            if self.slope in ("falling", "both"):
                if above[i] and below[i + 1]:
                    return i + 1
            i += 1

        return -1

    def _find_pulse(self, voltage, sample_rate):
        """Find pulse width trigger point."""
        n = len(voltage)
        if n < 2:
            return -1

        level = self.level
        target_samples = self.pulse_width * sample_rate
        tolerance = self.pulse_tolerance

        above = voltage >= level

        i = 0
        while i < n - 1:
            # Look for rising edge.
            if not above[i] and above[i + 1]:
                start = i + 1
                # Find falling edge.
                j = start + 1
                while j < n and above[j]:
                    j += 1
                if j < n:
                    pulse_len = j - start
                    match = False
                    if self.pulse_condition == ">":
                        match = pulse_len > target_samples
                    elif self.pulse_condition == "<":
                        match = pulse_len < target_samples
                    elif self.pulse_condition == "=":
                        match = abs(pulse_len - target_samples) <= target_samples * tolerance
                    if match:
                        return start
                    i = j
                else:
                    break
            else:
                i += 1

        return -1
