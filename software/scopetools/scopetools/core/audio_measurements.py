#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
from dataclasses import dataclass

# Audio / RF Spectral Measurements -----------------------------------------------------------------

@dataclass
class SpectralMeasurements:
    """Audio/RF spectral measurement results."""
    thd:            float = 0.0  # Total Harmonic Distortion (%).
    thd_db:         float = 0.0  # THD in dB.
    snr:            float = 0.0  # Signal-to-Noise Ratio (dB).
    sinad:          float = 0.0  # Signal-to-Noise-and-Distortion (dB).
    enob:           float = 0.0  # Effective Number of Bits.
    sfdr:           float = 0.0  # Spurious-Free Dynamic Range (dB).
    fundamental_hz: float = 0.0  # Detected fundamental frequency.
    fundamental_db: float = 0.0  # Fundamental magnitude.
    n_harmonics:    int   = 0    # Number of harmonics found.
    channel_power:  float = 0.0  # Total channel power (dBFS).


def measure_spectral(voltage, sample_rate, n_harmonics=6, window="hanning"):
    """Compute audio/RF spectral measurements.

    Measures THD, SNR, SINAD, ENOB, SFDR from a voltage waveform.

    Args:
        voltage:     Voltage array.
        sample_rate: Sample rate in Sa/s.
        n_harmonics: Number of harmonics to include in THD.
        window:      FFT window function.

    Returns:
        SpectralMeasurements dataclass.
    """
    n = len(voltage)
    if n < 64:
        return SpectralMeasurements()

    # Apply window.
    if window == "hanning":
        w = np.hanning(n)
    elif window == "blackman":
        w = np.blackman(n)
    else:
        w = np.ones(n)

    # Windowed FFT.
    windowed = voltage * w
    fft_vals = np.fft.rfft(windowed)
    freqs = np.fft.rfftfreq(n, d=1.0 / sample_rate)
    magnitude = np.abs(fft_vals) * 2.0 / np.sum(w)
    magnitude[0] /= 2.0  # DC.

    # Power spectrum.
    power = magnitude ** 2

    # Find fundamental (highest peak, excluding DC).
    dc_bins = max(1, int(n * 10 / sample_rate))  # Skip first ~10Hz.
    fund_idx = dc_bins + np.argmax(power[dc_bins:])
    fund_freq = freqs[fund_idx]
    # Sum power around the fundamental peak (±3 bins) to capture window leakage.
    fund_lo = max(0, fund_idx - 3)
    fund_hi = min(len(power), fund_idx + 4)
    fund_power = np.sum(power[fund_lo:fund_hi])
    fund_mag_db = 10 * np.log10(max(fund_power, 1e-30))

    if fund_power <= 0:
        return SpectralMeasurements(fundamental_hz=fund_freq)

    # Find harmonics.
    harmonic_power = 0.0
    found_harmonics = 0
    for h in range(2, n_harmonics + 2):
        h_freq = fund_freq * h
        if h_freq >= sample_rate / 2:
            break
        h_idx = int(round(h_freq / (sample_rate / n)))
        if h_idx < len(power):
            # Take peak within +/- 2 bins.
            lo = max(0, h_idx - 2)
            hi = min(len(power), h_idx + 3)
            harmonic_power += np.max(power[lo:hi])
            found_harmonics += 1

    # THD.
    thd_ratio = np.sqrt(harmonic_power / fund_power) if fund_power > 0 else 0
    thd_pct = thd_ratio * 100
    thd_db = 20 * np.log10(max(thd_ratio, 1e-15))

    # Noise power: total minus fundamental and harmonics (including their window leakage).
    # Exclude ±3 bins around each peak to avoid counting leakage as noise.
    signal_bins = set(range(fund_lo, fund_hi))
    for h in range(2, n_harmonics + 2):
        h_freq = fund_freq * h
        if h_freq >= sample_rate / 2:
            break
        h_idx = int(round(h_freq / (sample_rate / n)))
        for b in range(max(0, h_idx - 3), min(len(power), h_idx + 4)):
            signal_bins.add(b)
    noise_power_sum = sum(power[i] for i in range(dc_bins, len(power)) if i not in signal_bins)
    total_power = np.sum(power[dc_bins:])
    noise_power = max(noise_power_sum, 1e-30)

    # SNR.
    snr = 10 * np.log10(fund_power / noise_power)

    # SINAD = Signal / (Noise + Distortion).
    sinad = 10 * np.log10(fund_power / (noise_power + harmonic_power))

    # ENOB (Effective Number of Bits).
    enob = (sinad - 1.76) / 6.02

    # SFDR: ratio of fundamental to largest spur.
    # Find the largest non-fundamental, non-harmonic peak.
    spur_power = 0.0
    for i in range(dc_bins, len(power)):
        is_fund = abs(i - fund_idx) <= 2
        is_harmonic = False
        for h in range(2, n_harmonics + 2):
            h_idx = int(round(fund_freq * h / (sample_rate / n)))
            if abs(i - h_idx) <= 2:
                is_harmonic = True
                break
        if not is_fund and not is_harmonic:
            spur_power = max(spur_power, power[i])
    sfdr = 10 * np.log10(fund_power / max(spur_power, 1e-30))

    # Channel power (total power in dBFS).
    channel_power = 10 * np.log10(max(total_power, 1e-30))

    return SpectralMeasurements(
        thd=thd_pct,
        thd_db=thd_db,
        snr=snr,
        sinad=sinad,
        enob=enob,
        sfdr=sfdr,
        fundamental_hz=fund_freq,
        fundamental_db=fund_mag_db,
        n_harmonics=found_harmonics,
        channel_power=channel_power,
    )
