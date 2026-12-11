#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
from dataclasses import dataclass

# Power Analysis -----------------------------------------------------------------------------------

@dataclass
class PowerResult:
    """Power analysis measurement results."""
    # DC measurements.
    v_mean:      float = 0.0  # DC average voltage.
    v_ripple_pp: float = 0.0  # AC ripple peak-peak.
    v_ripple_rms:float = 0.0  # AC ripple RMS.
    # Power measurements (requires voltage + current channels).
    p_mean:      float = 0.0  # Average power (W).
    p_rms:       float = 0.0  # RMS power (W).
    p_peak:      float = 0.0  # Peak instantaneous power (W).
    # Efficiency (requires input + output power).
    efficiency:  float = 0.0  # Efficiency (%).
    # Switching.
    switch_freq: float = 0.0  # Switching frequency (Hz).
    switch_loss: float = 0.0  # Estimated switching loss (W).


def analyze_power_rail(voltage, sample_rate):
    """Analyze a power rail signal (DC + ripple).

    Args:
        voltage: Voltage array of the power rail.
        sample_rate: Sample rate in Sa/s.

    Returns:
        PowerResult with DC, ripple, and switching measurements.
    """
    n = len(voltage)
    if n < 10:
        return PowerResult()

    v_mean = float(np.mean(voltage))
    ac = voltage - v_mean  # Remove DC.
    v_ripple_pp = float(np.max(ac) - np.min(ac))
    v_ripple_rms = float(np.sqrt(np.mean(ac ** 2)))

    # Detect switching frequency from AC component.
    switch_freq = 0.0
    if v_ripple_rms > 1e-6:
        fft = np.fft.rfft(ac * np.hanning(n))
        freqs = np.fft.rfftfreq(n, d=1.0 / sample_rate)
        mag = np.abs(fft)
        peak_idx = 1 + np.argmax(mag[1:])
        switch_freq = float(freqs[peak_idx])

    return PowerResult(
        v_mean=v_mean,
        v_ripple_pp=v_ripple_pp,
        v_ripple_rms=v_ripple_rms,
        switch_freq=switch_freq,
    )


def analyze_power(v_voltage, v_current, sample_rate):
    """Analyze power from voltage and current channels.

    Args:
        v_voltage: Voltage channel array (V).
        v_current: Current channel array (A or proportional).
        sample_rate: Sample rate in Sa/s.

    Returns:
        PowerResult with power measurements.
    """
    n = min(len(v_voltage), len(v_current))
    if n < 10:
        return PowerResult()

    v = v_voltage[:n]
    i = v_current[:n]
    p_inst = v * i  # Instantaneous power.

    result = analyze_power_rail(v, sample_rate)
    result.p_mean = float(np.mean(p_inst))
    result.p_rms = float(np.sqrt(np.mean(p_inst ** 2)))
    result.p_peak = float(np.max(np.abs(p_inst)))

    return result


def compute_efficiency(p_input, p_output):
    """Compute power conversion efficiency."""
    if p_input > 0:
        return (p_output / p_input) * 100.0
    return 0.0
