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
    sfdr:           float = 0.0  # Spurious-Free Dynamic Range (dBc, harmonics included).
    fundamental_hz: float = 0.0  # Detected fundamental frequency (interpolated).
    fundamental_db: float = 0.0  # Fundamental amplitude (dB re 1 V peak, as Waveform.fft()).
    n_harmonics:    int   = 0    # Number of harmonics found.
    channel_power:  float = 0.0  # Total AC power (dBV RMS).
    valid:          bool  = False  # False: no result (reason says why), the figures are 0.
    reason:         str   = ""


# Half width of the main lobe summed for a tone (bins), per window.
_LOBE = {"blackmanharris": 6, "blackman": 6, "hanning": 12, "rectangular": 12}
# Periods of the fundamental needed in the record: below, the lobes of the fundamental, of DC and of
# the harmonics overlap.
MIN_PERIODS = 2*_LOBE["blackmanharris"] + 1

def _window(name, n):
    if name == "hanning":
        return np.hanning(n)
    if name == "blackman":
        return np.blackman(n)
    if name == "rectangular":
        return np.ones(n)
    # 4-term Blackman-Harris: side lobes at -92 dB, a tone that is not on a bin stays in its lobe.
    k = 2*np.pi*np.arange(n)/n
    return 0.35875 - 0.48829*np.cos(k) + 0.14128*np.cos(2*k) - 0.01168*np.cos(3*k)


def measure_spectral(voltage, sample_rate, n_harmonics=6, window="blackmanharris"):
    """Compute audio/RF spectral measurements.

    Measures THD, SNR, SINAD, ENOB, SFDR from a voltage waveform (the mean is removed).

    The power of the fundamental and of each harmonic is the sum of the bins of its lobe (the
    signal does not have to be on a bin); the harmonics above Nyquist are measured where they
    alias. The noise is the rest of the spectrum, scaled to the whole band. SFDR is against the
    largest line outside the fundamental (harmonic or not).

    Args:
        voltage:     Voltage array.
        sample_rate: Sample rate in Sa/s.
        n_harmonics: Number of harmonics to include in THD.
        window:      "blackmanharris" (default), "blackman", "hanning", "rectangular".

    Returns:
        SpectralMeasurements dataclass; valid is False (figures at 0) when the record is too short
        or holds less than MIN_PERIODS periods of the fundamental.
    """
    voltage = np.asarray(voltage, dtype=np.float64)
    n = len(voltage)
    if n < 64:
        return SpectralMeasurements(reason="record too short")
    lobe = _LOBE.get(window, _LOBE["blackmanharris"])

    # Power per bin, of the signal without its mean: the sum of the bins is the mean square.
    w = _window(window, n)
    v = voltage - np.mean(voltage)
    power = np.abs(np.fft.rfft(v * w))**2 * 2.0 / (n * np.sum(w**2))
    m = len(power)
    if m <= 4*lobe:
        return SpectralMeasurements(reason="record too short")
    power[:lobe] = 0.0  # Rest of DC and of the drift.
    total_power = float(np.sum(power))
    channel_power = 10 * np.log10(max(total_power, 1e-30))

    # Fundamental: highest bin, power over its lobe, frequency from the centroid of the lobe.
    fund_idx = int(np.argmax(power))
    def lobe_of(i):
        return slice(max(i - lobe, 0), min(i + lobe + 1, m))
    fund_power = float(np.sum(power[lobe_of(fund_idx)]))
    if fund_power <= 0:
        return SpectralMeasurements(reason="no signal")
    bins = np.arange(m)
    fund_bin  = float(np.sum(bins[lobe_of(fund_idx)] * power[lobe_of(fund_idx)]) / fund_power)
    fund_freq = fund_bin * sample_rate / n
    fund_mag_db = 10 * np.log10(2 * fund_power)
    if fund_idx <= 2*lobe:
        return SpectralMeasurements(fundamental_hz=fund_freq, fundamental_db=fund_mag_db,
            channel_power=channel_power, reason=f"less than {MIN_PERIODS} periods in the record")

    used = np.zeros(m, dtype=bool)
    used[:lobe] = True
    used[lobe_of(fund_idx)] = True

    # Harmonics (folded when above Nyquist); one that falls on the fundamental or on another
    # harmonic cannot be separated and is skipped.
    harmonic_power = 0.0
    found_harmonics = 0
    for h in range(2, n_harmonics + 2):
        h_bin = (h * fund_bin) % n
        if h_bin > n / 2:
            h_bin = n - h_bin
        h_idx = int(round(h_bin))
        if h_idx >= m or used[lobe_of(h_idx)].any():
            continue
        harmonic_power += float(np.sum(power[lobe_of(h_idx)]))
        used[lobe_of(h_idx)] = True
        found_harmonics += 1

    # Noise: the rest, scaled from the bins it was measured on to the whole band.
    n_free = int(np.count_nonzero(~used))
    noise_power = float(np.sum(power[~used])) * m / n_free if n_free else 0.0
    noise_power = max(noise_power, 1e-30)

    thd_ratio = np.sqrt(harmonic_power / fund_power)
    thd_pct = thd_ratio * 100
    thd_db = 20 * np.log10(max(thd_ratio, 1e-15))
    snr = 10 * np.log10(fund_power / noise_power)
    sinad = 10 * np.log10(fund_power / (noise_power + harmonic_power))
    enob = (sinad - 1.76) / 6.02

    # SFDR: fundamental against the largest line outside its lobe (peak bins of both).
    spurs = power.copy()
    spurs[lobe_of(fund_idx)] = 0.0
    sfdr = 10 * np.log10(power[fund_idx] / max(float(np.max(spurs)), 1e-30))

    return SpectralMeasurements(
        thd=float(thd_pct),
        thd_db=float(thd_db),
        snr=float(snr),
        sinad=float(sinad),
        enob=float(enob),
        sfdr=float(sfdr),
        fundamental_hz=float(fund_freq),
        fundamental_db=float(fund_mag_db),
        n_harmonics=found_harmonics,
        channel_power=float(channel_power),
        valid=True,
    )
