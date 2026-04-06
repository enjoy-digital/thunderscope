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

    # Extended Measurements --------------------------------------------------------------------

    def measure(self, ch):
        """Compute all auto-measurements for a channel.

        Returns:
            Dict of measurement name -> value.
        """
        v = self.voltage(ch)
        n = len(v)
        _zero = {"Vmax": 0, "Vmin": 0, "Vpp": 0, "Vtop": 0, "Vbase": 0, "Vamp": 0,
                 "Vmean": 0, "Vrms": 0, "Overshoot": 0, "Preshoot": 0,
                 "Freq": 0, "Period": 0, "Rise": 0, "Fall": 0,
                 "+Width": 0, "-Width": 0, "Duty": 0}
        if n < 4:
            return _zero

        dt = 1.0 / self.sample_rate

        # Voltage measurements.
        vmin = float(np.min(v))
        vmax = float(np.max(v))
        vpp = vmax - vmin
        vmean = float(np.mean(v))
        vrms = float(np.sqrt(np.mean(v ** 2)))

        # Vtop/Vbase (histogram method: top and bottom clusters).
        hist, bin_edges = np.histogram(v, bins=64)
        bin_centers = (bin_edges[:-1] + bin_edges[1:]) / 2
        mid = len(hist) // 2
        vbase = float(bin_centers[np.argmax(hist[:mid])])
        vtop = float(bin_centers[mid + np.argmax(hist[mid:])])
        vamp = vtop - vbase

        # Overshoot / Preshoot (%).
        overshoot = ((vmax - vtop) / vamp * 100) if vamp > 0 else 0
        preshoot = ((vbase - vmin) / vamp * 100) if vamp > 0 else 0

        # Time measurements using threshold crossings.
        mid_level = (vtop + vbase) / 2
        low_level = vbase + 0.1 * vamp
        high_level = vtop - 0.1 * vamp

        # Frequency / Period.
        centered = v - mid_level
        crossings = np.where(np.diff(np.signbit(centered)))[0]
        rising_crossings = []
        for c in crossings:
            if c + 1 < n and centered[c] < 0 and centered[c + 1] >= 0:
                rising_crossings.append(c)

        freq = 0.0
        period = 0.0
        if len(rising_crossings) >= 2:
            periods = np.diff(rising_crossings) * dt
            period = float(np.mean(periods))
            freq = 1.0 / period if period > 0 else 0

        # Rise time (10% to 90%).
        rise_time = self._measure_transition_time(v, low_level, high_level, dt, rising=True)

        # Fall time (90% to 10%).
        fall_time = self._measure_transition_time(v, high_level, low_level, dt, rising=False)

        # Pulse widths and duty cycle.
        pos_width, neg_width, duty = self._measure_pulse_widths(v, mid_level, dt)

        return {
            "Vmax":      vmax,
            "Vmin":      vmin,
            "Vpp":       vpp,
            "Vtop":      vtop,
            "Vbase":     vbase,
            "Vamp":      vamp,
            "Vmean":     vmean,
            "Vrms":      vrms,
            "Overshoot": overshoot,
            "Preshoot":  preshoot,
            "Freq":      freq,
            "Period":    period,
            "Rise":      rise_time,
            "Fall":      fall_time,
            "+Width":    pos_width,
            "-Width":    neg_width,
            "Duty":      duty,
        }

    @staticmethod
    def _measure_transition_time(v, level_start, level_end, dt, rising=True):
        """Measure average transition time between two levels."""
        n = len(v)
        times = []
        i = 0
        while i < n - 1:
            if rising:
                if v[i] <= level_start and v[i + 1] > level_start:
                    start = i
                    j = i + 1
                    while j < n and v[j] < level_end:
                        j += 1
                    if j < n:
                        times.append((j - start) * dt)
                    i = j
                else:
                    i += 1
            else:
                if v[i] >= level_start and v[i + 1] < level_start:
                    start = i
                    j = i + 1
                    while j < n and v[j] > level_end:
                        j += 1
                    if j < n:
                        times.append((j - start) * dt)
                    i = j
                else:
                    i += 1
        return float(np.mean(times)) if times else 0.0

    @staticmethod
    def _measure_pulse_widths(v, threshold, dt):
        """Measure positive/negative pulse widths and duty cycle."""
        above = v >= threshold
        edges = np.where(np.diff(above.astype(np.int8)))[0]

        if len(edges) < 2:
            return 0.0, 0.0, 0.0

        pos_widths = []
        neg_widths = []

        for i in range(len(edges) - 1):
            width = (edges[i + 1] - edges[i]) * dt
            if above[edges[i] + 1]:
                pos_widths.append(width)
            else:
                neg_widths.append(width)

        pos_w = float(np.mean(pos_widths)) if pos_widths else 0.0
        neg_w = float(np.mean(neg_widths)) if neg_widths else 0.0
        total = pos_w + neg_w
        duty = (pos_w / total * 100) if total > 0 else 0.0

        return pos_w, neg_w, duty

    def __repr__(self):
        chs = ", ".join(f"CH{c}" for c in self.channel_list)
        return (
            f"Waveform({chs}, "
            f"{self.n_samples} samples, "
            f"{self.sample_rate/1e6:.1f} MSa/s, "
            f"{self.duration*1e6:.1f} us)"
        )
