#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import time
from dataclasses import dataclass, field

import numpy as np

# Channel Info -------------------------------------------------------------------------------------

@dataclass
class ChannelInfo:
    """Per-channel configuration snapshot at capture time."""
    index:      int
    coupling:   str   = "dc"    # "ac" or "dc"
    range_v:    float = 10.0    # Full-scale voltage range
    resolution: float = 10/256  # Volts per ADC count
    bwl:        str   = "full"  # "full" or "20mhz"
    offset_v:   float = 0.0     # Voltage offset

# Waveform -----------------------------------------------------------------------------------------

@dataclass
class Waveform:
    """Universal waveform data container.

    Holds raw ADC data (uint8) for one or more channels along with
    channel configuration and timing information.
    """
    channels:    dict             # {ch_index: ChannelInfo}
    raw_data:    dict             # {ch_index: np.ndarray (uint8)}
    sample_rate: float = 1e9     # Sa/s
    timestamp:   float = field(default_factory=time.time)

    @property
    def n_samples(self):
        """Number of samples (from longest channel)."""
        if not self.raw_data:
            return 0
        return max(len(d) for d in self.raw_data.values())

    @property
    def duration(self):
        """Capture duration in seconds."""
        return self.n_samples / self.sample_rate

    @property
    def time_axis(self):
        """Time array in seconds."""
        return np.arange(self.n_samples) / self.sample_rate

    def voltage(self, ch):
        """Convert raw ADC data to voltage for a given channel."""
        info = self.channels[ch]
        raw  = self.raw_data[ch].astype(np.float64)
        return (raw - 128) * info.resolution + info.offset_v

    @property
    def channel_list(self):
        """Sorted list of channel indices."""
        return sorted(self.channels.keys())

    # FFT / Spectrum -------------------------------------------------------------------------------

    def fft(self, ch, window="hanning"):
        """Compute FFT of a channel's voltage data.

        Args:
            ch:     Channel index.
            window: Window function: "hanning", "blackman", "rectangular".

        Returns:
            (frequencies, magnitudes_db): Tuple of numpy arrays.
                frequencies: Hz array (positive frequencies only).
                magnitudes_db: Magnitude in dB (20*log10).
        """
        v = self.voltage(ch)
        n = len(v)

        # Apply window.
        if window == "hanning":
            w = np.hanning(n)
        elif window == "blackman":
            w = np.blackman(n)
        elif window == "rectangular":
            w = np.ones(n)
        else:
            w = np.hanning(n)

        windowed = v * w

        # Compute FFT.
        fft_vals = np.fft.rfft(windowed)
        freqs    = np.fft.rfftfreq(n, d=1.0 / self.sample_rate)

        # Magnitude in dB (avoid log(0)).
        magnitude = np.abs(fft_vals) * 2.0 / n
        magnitude[0] /= 2.0  # DC component.
        magnitude_db = 20 * np.log10(np.maximum(magnitude, 1e-12))

        return freqs, magnitude_db

    # Math Channels --------------------------------------------------------------------------------

    def math(self, op, ch_a, ch_b=None):
        """Compute a math operation on channel data.

        Args:
            op:   Operation string: "a+b", "a-b", "a*b", "fft".
            ch_a: First channel index.
            ch_b: Second channel index (not needed for "fft").

        Returns:
            numpy array of computed values (voltage for a+b/a-b/a*b,
            or magnitude_db for fft).
        """
        va = self.voltage(ch_a)
        op = op.lower()

        if op == "a+b":
            return va + self.voltage(ch_b)
        elif op == "a-b":
            return va - self.voltage(ch_b)
        elif op == "a*b":
            return va * self.voltage(ch_b)
        elif op == "fft":
            _, mag_db = self.fft(ch_a)
            return mag_db
        elif op == "invert":
            return -va
        elif op == "abs":
            return np.abs(va)
        else:
            raise ValueError(f"Unknown math operation: {op!r}")

    def __repr__(self):
        chs = ", ".join(f"CH{c}" for c in self.channel_list)
        return (
            f"Waveform({chs}, "
            f"{self.n_samples} samples, "
            f"{self.sample_rate/1e6:.1f} MSa/s, "
            f"{self.duration*1e6:.1f} us)"
        )
