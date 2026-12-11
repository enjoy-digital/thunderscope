#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
from dataclasses import dataclass

# Cross-Correlation Analysis -----------------------------------------------------------------------

@dataclass
class CorrelationResult:
    """Cross-correlation analysis results."""
    lags:        np.ndarray  # Lag values in samples.
    correlation: np.ndarray  # Normalized cross-correlation (-1 to +1).
    peak_lag:    int = 0     # Lag at maximum correlation.
    peak_value:  float = 0.0 # Maximum correlation value.
    delay_s:     float = 0.0 # Time delay at peak (seconds).


def cross_correlate(voltage_a, voltage_b, sample_rate, max_lag=None):
    """Compute normalized cross-correlation between two signals.

    Args:
        voltage_a: First channel voltage array.
        voltage_b: Second channel voltage array.
        sample_rate: Sample rate in Sa/s.
        max_lag: Maximum lag in samples (None = auto, N/4).

    Returns:
        CorrelationResult.
    """
    n = min(len(voltage_a), len(voltage_b))
    a = voltage_a[:n] - np.mean(voltage_a[:n])
    b = voltage_b[:n] - np.mean(voltage_b[:n])

    if max_lag is None:
        max_lag = n // 4

    max_lag = min(max_lag, n - 1)

    # Normalized cross-correlation using FFT for efficiency.
    norm_a = np.sqrt(np.sum(a ** 2))
    norm_b = np.sqrt(np.sum(b ** 2))

    if norm_a == 0 or norm_b == 0:
        lags = np.arange(-max_lag, max_lag + 1)
        return CorrelationResult(
            lags=lags,
            correlation=np.zeros_like(lags, dtype=float),
        )

    # FFT-based cross-correlation.
    fft_size = 1 << int(np.ceil(np.log2(2 * n - 1)))
    fft_a = np.fft.rfft(a, n=fft_size)
    fft_b = np.fft.rfft(b, n=fft_size)
    xcorr_full = np.fft.irfft(fft_a * np.conj(fft_b), n=fft_size)

    # Normalize.
    xcorr_full = xcorr_full / (norm_a * norm_b)

    # Extract the relevant lags.
    lags = np.arange(-max_lag, max_lag + 1)
    correlation = np.zeros(len(lags))

    for i, lag in enumerate(lags):
        idx = lag % fft_size
        correlation[i] = xcorr_full[idx]

    # Find peak.
    peak_idx = np.argmax(np.abs(correlation))
    peak_lag = int(lags[peak_idx])
    peak_value = float(correlation[peak_idx])
    delay_s = peak_lag / sample_rate

    return CorrelationResult(
        lags=lags,
        correlation=correlation,
        peak_lag=peak_lag,
        peak_value=peak_value,
        delay_s=delay_s,
    )
