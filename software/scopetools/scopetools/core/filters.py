#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np

# Digital Filters ----------------------------------------------------------------------------------

def _sinc_filter(cutoff_norm, num_taps, filter_type="lowpass"):
    """Generate FIR filter coefficients using windowed-sinc method.

    Args:
        cutoff_norm: Normalized cutoff frequency (0.0 to 0.5 of sample rate).
        num_taps:    Number of filter taps (odd recommended).
        filter_type: "lowpass" or "highpass".

    Returns:
        numpy array of FIR coefficients.
    """
    n = np.arange(num_taps)
    mid = (num_taps - 1) / 2.0

    # Sinc function.
    with np.errstate(divide="ignore", invalid="ignore"):
        h = np.where(
            n == mid,
            2 * cutoff_norm,
            np.sin(2 * np.pi * cutoff_norm * (n - mid)) / (np.pi * (n - mid))
        )

    # Apply Blackman window.
    w = 0.42 - 0.5 * np.cos(2 * np.pi * n / (num_taps - 1)) + \
        0.08 * np.cos(4 * np.pi * n / (num_taps - 1))
    h = h * w

    # Normalize.
    h = h / np.sum(h)

    if filter_type == "highpass":
        # Spectral inversion.
        h = -h
        h[int(mid)] += 1.0

    return h


class DigitalFilter:
    """Configurable digital filter for scope channels.

    Supports low-pass, high-pass, band-pass, and band-stop filters.
    Pure numpy implementation (no scipy dependency).
    """
    def __init__(self):
        self.enabled     = False
        self.filter_type = "lowpass"   # "lowpass", "highpass", "bandpass", "bandstop"
        self.cutoff_low  = 1e6        # Low cutoff frequency (Hz).
        self.cutoff_high = 10e6       # High cutoff frequency (Hz, for bandpass/bandstop).
        self.num_taps    = 101        # Filter order.

    def apply(self, voltage, sample_rate):
        """Apply filter to voltage data.

        Args:
            voltage:     numpy array of voltage values.
            sample_rate: Sample rate in Sa/s.

        Returns:
            Filtered voltage array.
        """
        if not self.enabled:
            return voltage

        nyquist = sample_rate / 2.0

        if self.filter_type == "lowpass":
            cutoff_norm = min(self.cutoff_low / sample_rate, 0.499)
            h = _sinc_filter(cutoff_norm, self.num_taps, "lowpass")
            return np.convolve(voltage, h, mode="same")

        elif self.filter_type == "highpass":
            cutoff_norm = min(self.cutoff_low / sample_rate, 0.499)
            h = _sinc_filter(cutoff_norm, self.num_taps, "highpass")
            return np.convolve(voltage, h, mode="same")

        elif self.filter_type == "bandpass":
            # Bandpass = lowpass(high) - lowpass(low).
            lo_norm = min(self.cutoff_low / sample_rate, 0.499)
            hi_norm = min(self.cutoff_high / sample_rate, 0.499)
            h_lo = _sinc_filter(lo_norm, self.num_taps, "lowpass")
            h_hi = _sinc_filter(hi_norm, self.num_taps, "lowpass")
            h_bp = h_hi - h_lo
            h_bp[self.num_taps // 2] += 1.0  # Adjust DC.
            # Actually: bandpass = highpass(low) convolved with lowpass(high).
            h_hp = _sinc_filter(lo_norm, self.num_taps, "highpass")
            h_lp = _sinc_filter(hi_norm, self.num_taps, "lowpass")
            result = np.convolve(voltage, h_hp, mode="same")
            result = np.convolve(result, h_lp, mode="same")
            return result

        elif self.filter_type == "bandstop":
            # Bandstop = complement of bandpass.
            lo_norm = min(self.cutoff_low / sample_rate, 0.499)
            hi_norm = min(self.cutoff_high / sample_rate, 0.499)
            h_hp = _sinc_filter(lo_norm, self.num_taps, "highpass")
            h_lp = _sinc_filter(hi_norm, self.num_taps, "lowpass")
            bp = np.convolve(voltage, h_hp, mode="same")
            bp = np.convolve(bp, h_lp, mode="same")
            return voltage - bp

        return voltage
