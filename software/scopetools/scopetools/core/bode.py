#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
from dataclasses import dataclass, field

# Bode Plot (Frequency Response) -------------------------------------------------------------------

@dataclass
class BodeResult:
    """Frequency response measurement results."""
    frequencies: np.ndarray = field(default_factory=lambda: np.array([]))
    gain_db:     np.ndarray = field(default_factory=lambda: np.array([]))
    phase_deg:   np.ndarray = field(default_factory=lambda: np.array([]))


def compute_bode(waveform, ch_input=0, ch_output=1, freq_min=None, freq_max=None):
    """Compute frequency response (Bode plot) from input/output channels.

    Uses FFT-based transfer function estimation: H(f) = FFT(output) / FFT(input).

    Args:
        waveform:  Waveform with both input and output channels.
        ch_input:  Input channel index (stimulus).
        ch_output: Output channel index (response).
        freq_min:  Min frequency to include (Hz), or None for auto.
        freq_max:  Max frequency to include (Hz), or None for Nyquist.

    Returns:
        BodeResult with frequency, gain (dB), and phase (degrees).
    """
    if ch_input not in waveform.raw_data or ch_output not in waveform.raw_data:
        return BodeResult()

    v_in = waveform.voltage(ch_input)
    v_out = waveform.voltage(ch_output)
    n = min(len(v_in), len(v_out))
    sr = waveform.sample_rate

    # Apply window.
    w = np.hanning(n)
    fft_in = np.fft.rfft(v_in[:n] * w)
    fft_out = np.fft.rfft(v_out[:n] * w)
    freqs = np.fft.rfftfreq(n, d=1.0 / sr)

    # Transfer function H(f) = Output / Input.
    # Avoid division by zero.
    min_mag = np.max(np.abs(fft_in)) * 1e-6
    safe_in = np.where(np.abs(fft_in) > min_mag, fft_in, min_mag)
    h = fft_out / safe_in

    gain_db = 20 * np.log10(np.maximum(np.abs(h), 1e-12))
    phase_deg = np.degrees(np.angle(h))

    # Unwrap phase for continuous plot.
    phase_deg = np.unwrap(np.radians(phase_deg))
    phase_deg = np.degrees(phase_deg)

    # Frequency range filter.
    if freq_min is None:
        freq_min = freqs[1] if len(freqs) > 1 else 0
    if freq_max is None:
        freq_max = freqs[-1]

    mask = (freqs >= freq_min) & (freqs <= freq_max)

    return BodeResult(
        frequencies=freqs[mask],
        gain_db=gain_db[mask],
        phase_deg=phase_deg[mask],
    )
