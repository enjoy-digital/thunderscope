#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
from dataclasses import dataclass

from scopetools.core.waveform import top_base, hysteresis_edges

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

    The edges are found with hysteresis (+/-10% of the amplitude around the threshold: noise on a
    slow edge does not make cycles) and timed at the interpolated crossing of the threshold.

    Args:
        voltage:     Voltage array.
        sample_rate: Sample rate in Sa/s.
        threshold:   Voltage threshold. Auto-detected if None (middle of the top and base levels).

    Returns:
        List of PWMPulse objects (one per complete PWM cycle).
    """
    voltage = np.asarray(voltage, dtype=np.float64)
    n = len(voltage)
    if n < 4:
        return []

    vtop, vbase = top_base(voltage)
    if threshold is None:
        threshold = (vtop + vbase) / 2.0
    hyst = 0.1 * (vtop - vbase)
    if hyst <= 0:
        return []
    rising, falling = hysteresis_edges(voltage, threshold, hyst)

    pulses = []
    # Match rising->falling->rising for each complete cycle.
    for ri in range(len(rising) - 1):
        r_start = rising[ri]
        r_end = rising[ri + 1]
        period_s = (r_end - r_start) / sample_rate

        # Falling edge between these two rising edges.
        k = np.searchsorted(falling, r_start, side="right")
        if k < len(falling) and falling[k] < r_end and period_s > 0:
            high_time = (falling[k] - r_start) / sample_rate
            pulses.append(PWMPulse(
                timestamp=float(r_start / sample_rate),
                sample_idx=int(np.ceil(r_start)),
                period=float(period_s),
                duty_cycle=float(high_time / period_s * 100),
                frequency=float(1.0 / period_s),
                pulse_width=float(high_time),
            ))

    return pulses


def pwm_summary(pulses):
    """(frequency, duty cycle in %) of the cycles as a whole: number of cycles over their time, high
    time over their time (the mean of the frequencies of the cycles is biased upwards)."""
    total = sum(p.period for p in pulses)
    if total <= 0:
        return 0.0, 0.0
    return len(pulses) / total, sum(p.pulse_width for p in pulses) / total * 100


def format_pwm(pulses, mode="summary"):
    """Format PWM decode results."""
    if not pulses:
        return "No PWM pulses detected"
    if mode == "summary":
        freqs = [p.frequency for p in pulses]
        duties = [p.duty_cycle for p in pulses]
        freq, duty = pwm_summary(pulses)
        return (f"{len(pulses)} cycles | "
                f"f={freq:.0f}Hz (std={np.std(freqs):.1f}) | "
                f"duty={duty:.1f}% (std={np.std(duties):.1f}%)")
    lines = []
    for p in pulses:
        lines.append(f"[{p.timestamp*1e6:8.1f}us] f={p.frequency:.0f}Hz duty={p.duty_cycle:.1f}%")
    return "\n".join(lines)
