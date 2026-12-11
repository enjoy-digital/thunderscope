#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
from dataclasses import dataclass

# PWM Decoder --------------------------------------------------------------------------------------

@dataclass
class PWMPulse:
    """A decoded PWM pulse."""
    timestamp:   float   # Start time in seconds.
    sample_idx:  int     # Sample index.
    period:      float   # Period in seconds.
    duty_cycle:  float   # Duty cycle (0-100%).
    frequency:   float   # Frequency in Hz.
    pulse_width: float   # High time in seconds.

    def __repr__(self):
        return (f"PWM(t={self.timestamp*1e6:.1f}us, "
                f"f={self.frequency:.0f}Hz, duty={self.duty_cycle:.1f}%)")


def decode_pwm(voltage, sample_rate, threshold=None):
    """Decode PWM signal: measure period, duty cycle, and frequency per cycle.

    Args:
        voltage:     Voltage array.
        sample_rate: Sample rate in Sa/s.
        threshold:   Voltage threshold. Auto-detected if None.

    Returns:
        List of PWMPulse objects (one per complete PWM cycle).
    """
    n = len(voltage)
    if n < 4:
        return []

    if threshold is None:
        threshold = (np.max(voltage) + np.min(voltage)) / 2.0

    digital = (voltage > threshold).astype(np.int8)

    pulses = []
    # Find rising edges.
    rising = []
    falling = []
    for i in range(n - 1):
        if digital[i] == 0 and digital[i + 1] == 1:
            rising.append(i + 1)
        elif digital[i] == 1 and digital[i + 1] == 0:
            falling.append(i + 1)

    # Match rising->falling->rising for each complete cycle.
    for ri in range(len(rising) - 1):
        r_start = rising[ri]
        r_end = rising[ri + 1]
        period_s = (r_end - r_start) / sample_rate

        # Find falling edge between these two rising edges.
        fall = None
        for f in falling:
            if r_start < f < r_end:
                fall = f
                break

        if fall is not None:
            high_time = (fall - r_start) / sample_rate
            duty = high_time / period_s * 100
            freq = 1.0 / period_s if period_s > 0 else 0

            pulses.append(PWMPulse(
                timestamp=r_start / sample_rate,
                sample_idx=r_start,
                period=period_s,
                duty_cycle=duty,
                frequency=freq,
                pulse_width=high_time,
            ))

    return pulses


def format_pwm(pulses, mode="summary"):
    """Format PWM decode results."""
    if not pulses:
        return "No PWM pulses detected"
    if mode == "summary":
        freqs = [p.frequency for p in pulses]
        duties = [p.duty_cycle for p in pulses]
        return (f"{len(pulses)} cycles | "
                f"f={np.mean(freqs):.0f}Hz (std={np.std(freqs):.1f}) | "
                f"duty={np.mean(duties):.1f}% (std={np.std(duties):.1f}%)")
    lines = []
    for p in pulses:
        lines.append(f"[{p.timestamp*1e6:8.1f}us] f={p.frequency:.0f}Hz duty={p.duty_cycle:.1f}%")
    return "\n".join(lines)
