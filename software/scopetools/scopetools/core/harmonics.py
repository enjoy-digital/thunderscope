#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
from dataclasses import dataclass, field

# Harmonics Analysis -------------------------------------------------------------------------------

@dataclass
class HarmonicInfo:
    """Single harmonic measurement."""
    number:    int     # Harmonic number (1=fundamental, 2=2nd, etc.).
    frequency: float   # Hz.
    magnitude: float   # Linear magnitude.
    mag_db:    float   # dB relative to fundamental.
    phase_deg: float   # Phase in degrees.

@dataclass
class HarmonicsResult:
    """Complete harmonics analysis."""
    fundamental_hz: float = 0.0
    harmonics: list = field(default_factory=list)  # List of HarmonicInfo.
    thd_pct:   float = 0.0
    thd_db:    float = 0.0


def analyze_harmonics(voltage, sample_rate, n_harmonics=10, window="hanning"):
    """Analyze individual harmonics of a signal.

    Returns the amplitude and phase of each harmonic relative to the fundamental.

    Args:
        voltage:     Voltage array.
        sample_rate: Sample rate in Sa/s.
        n_harmonics: Number of harmonics to extract.
        window:      FFT window function.

    Returns:
        HarmonicsResult with list of HarmonicInfo.
    """
    n = len(voltage)
    if n < 64:
        return HarmonicsResult()

    # Apply window.
    if window == "hanning":
        w = np.hanning(n)
    elif window == "blackman":
        w = np.blackman(n)
    else:
        w = np.ones(n)

    fft_vals = np.fft.rfft(voltage * w)
    freqs = np.fft.rfftfreq(n, d=1.0 / sample_rate)
    magnitude = np.abs(fft_vals) * 2.0 / np.sum(w)
    phase = np.angle(fft_vals)

    # Find fundamental (highest peak, skip DC).
    dc_skip = max(1, len(magnitude) // 200)
    fund_idx = dc_skip + np.argmax(magnitude[dc_skip:])
    fund_freq = float(freqs[fund_idx])
    fund_mag = float(magnitude[fund_idx])

    if fund_mag <= 0 or fund_freq <= 0:
        return HarmonicsResult()

    harmonics = []
    harmonic_power = 0.0

    for h in range(1, n_harmonics + 1):
        h_freq = fund_freq * h
        if h_freq >= sample_rate / 2:
            break
        h_idx = int(round(h_freq / (sample_rate / n)))
        if h_idx >= len(magnitude):
            break

        # Take peak within +/- 2 bins for better accuracy.
        lo = max(0, h_idx - 2)
        hi = min(len(magnitude), h_idx + 3)
        peak_local = lo + np.argmax(magnitude[lo:hi])

        mag = float(magnitude[peak_local])
        mag_db = 20 * np.log10(max(mag / fund_mag, 1e-15))
        ph = float(np.degrees(phase[peak_local]))

        harmonics.append(HarmonicInfo(
            number=h,
            frequency=float(freqs[peak_local]),
            magnitude=mag,
            mag_db=mag_db,
            phase_deg=ph,
        ))

        if h >= 2:
            harmonic_power += mag ** 2

    thd_ratio = np.sqrt(harmonic_power) / fund_mag if fund_mag > 0 else 0
    thd_pct = thd_ratio * 100
    thd_db = 20 * np.log10(max(thd_ratio, 1e-15))

    return HarmonicsResult(
        fundamental_hz=fund_freq,
        harmonics=harmonics,
        thd_pct=thd_pct,
        thd_db=thd_db,
    )
