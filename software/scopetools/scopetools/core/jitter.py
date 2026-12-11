#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
from dataclasses import dataclass, field

# Jitter Analysis (EZJIT-class) -------------------------------------------------------------------

@dataclass
class JitterResult:
    """Jitter analysis results."""
    # Period jitter.
    periods:     np.ndarray = field(default_factory=lambda: np.array([]))
    period_mean: float = 0.0
    period_std:  float = 0.0  # = RMS period jitter.
    # TIE (Time Interval Error).
    tie:         np.ndarray = field(default_factory=lambda: np.array([]))
    tie_rms:     float = 0.0
    tie_pp:      float = 0.0
    # Jitter decomposition.
    tj:          float = 0.0  # Total jitter (peak-peak at BER=1e-12).
    rj:          float = 0.0  # Random jitter (RMS).
    dj:          float = 0.0  # Deterministic jitter (peak-peak).
    # Histogram data.
    hist_bins:   np.ndarray = field(default_factory=lambda: np.array([]))
    hist_counts: np.ndarray = field(default_factory=lambda: np.array([]))
    # Bathtub curve.
    bathtub_ber: np.ndarray = field(default_factory=lambda: np.array([]))
    bathtub_ui:  np.ndarray = field(default_factory=lambda: np.array([]))


def analyze_jitter(voltage, sample_rate, threshold=None, n_histogram_bins=128):
    """Perform jitter analysis on a clock/data signal.

    Measures period jitter, TIE, and decomposes into RJ/DJ components.

    Args:
        voltage:     numpy array of voltage values.
        sample_rate: Sample rate in Sa/s.
        threshold:   Crossing threshold (auto-detected if None).
        n_histogram_bins: Number of bins for jitter histogram.

    Returns:
        JitterResult dataclass.
    """
    n = len(voltage)
    if n < 10:
        return JitterResult()

    if threshold is None:
        threshold = (np.max(voltage) + np.min(voltage)) / 2.0

    # Find rising edge crossings with interpolation for sub-sample accuracy.
    crossings = []
    for i in range(n - 1):
        if voltage[i] < threshold and voltage[i + 1] >= threshold:
            # Linear interpolation for exact crossing time.
            frac = (threshold - voltage[i]) / (voltage[i + 1] - voltage[i])
            crossing_time = (i + frac) / sample_rate
            crossings.append(crossing_time)

    if len(crossings) < 3:
        return JitterResult()

    crossings = np.array(crossings)

    # Period jitter: consecutive edge-to-edge times.
    periods = np.diff(crossings)
    period_mean = np.mean(periods)
    period_std = np.std(periods)

    # TIE (Time Interval Error): deviation from ideal clock.
    ideal_times = np.arange(len(crossings)) * period_mean + crossings[0]
    tie = crossings - ideal_times
    tie_rms = np.std(tie)
    tie_pp = np.max(tie) - np.min(tie)

    # Jitter decomposition (simplified dual-Dirac model).
    # RJ = RMS of the jitter distribution (Gaussian component).
    # DJ = peak-peak of the deterministic component.
    # TJ(BER) = DJ + 2 * N(BER) * RJ, where N(1e-12) ≈ 14.069.
    rj = period_std
    dj = tie_pp - 6 * rj  # Approximate: TIE_pp minus 6-sigma of random.
    dj = max(0, dj)
    n_ber = 14.069  # For BER = 1e-12.
    tj = dj + 2 * n_ber * rj

    # Jitter histogram (period jitter distribution).
    hist_counts, hist_edges = np.histogram(periods, bins=n_histogram_bins)
    hist_bins = (hist_edges[:-1] + hist_edges[1:]) / 2.0

    # Bathtub curve (CDF-based BER estimation).
    bathtub_ui, bathtub_ber = _compute_bathtub(tie, period_mean)

    return JitterResult(
        periods=periods,
        period_mean=period_mean,
        period_std=period_std,
        tie=tie,
        tie_rms=tie_rms,
        tie_pp=tie_pp,
        tj=tj,
        rj=rj,
        dj=dj,
        hist_bins=hist_bins,
        hist_counts=hist_counts,
        bathtub_ber=bathtub_ber,
        bathtub_ui=bathtub_ui,
    )


def _compute_bathtub(tie, period_mean):
    """Compute bathtub curve from TIE data."""
    if len(tie) < 10 or period_mean <= 0:
        return np.array([]), np.array([])

    # Normalize TIE to unit intervals.
    tie_ui = tie / period_mean

    sigma = np.std(tie_ui)
    if sigma <= 0:
        return np.array([]), np.array([])

    # Sweep threshold across the UI.
    ui_points = np.linspace(-0.5, 0.5, 200)
    ber = np.zeros_like(ui_points)

    for i, threshold in enumerate(ui_points):
        # BER = erfc(threshold / (sigma * sqrt(2))) / 2
        # Use complementary error function.
        left_ber = 0.5 * _erfc((-0.5 - threshold) / (sigma * np.sqrt(2)))
        right_ber = 0.5 * _erfc((0.5 - threshold) / (sigma * np.sqrt(2)))
        ber[i] = left_ber + right_ber

    # Clamp to avoid log(0).
    ber = np.maximum(ber, 1e-18)

    return ui_points, ber


def _erfc(x):
    """Complementary error function approximation."""
    # Abramowitz and Stegun approximation.
    t = 1.0 / (1.0 + 0.3275911 * np.abs(x))
    poly = t * (0.254829592 + t * (-0.284496736 + t * (1.421413741 +
           t * (-1.453152027 + t * 1.061405429))))
    result = poly * np.exp(-x * x)
    return np.where(x >= 0, result, 2.0 - result)
