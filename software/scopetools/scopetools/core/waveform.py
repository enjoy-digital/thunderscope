#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import time
from dataclasses import dataclass, field
from typing import Optional

import numpy as np

# Channel Info -------------------------------------------------------------------------------------

@dataclass
class ChannelInfo:
    """Per-channel configuration snapshot at capture time."""
    index:      int
    coupling:   str   = "dc"    # "ac" or "dc"
    range_v:    float = 10.0    # Full-scale voltage range (peak-to-peak)
    resolution: float = 10/256  # Volts per code of the raw data
    bwl:        str   = "full"  # "full" or "<n>mhz"
    offset_v:   float = 0.0     # Voltage of code 0 (center of the range)
    probe:      float = 1.0     # Probe attenuation (already included in resolution/offset_v)

# Analysis Helpers ---------------------------------------------------------------------------------

def top_base(v, resolution=None):
    """Top and base levels of a signal (volts): mean of the most populated histogram bin of the upper
    and of the lower half; the maximum/minimum when the half has no flat part (sine, triangle, ramp:
    less than 5% of its samples in the bin). Bins are whole numbers of ADC codes (resolution)."""
    v = np.asarray(v, dtype=np.float64)
    if not len(v):
        return 0.0, 0.0
    vmin, vmax = float(np.min(v)), float(np.max(v))
    span = vmax - vmin
    if span <= 0:
        return vmax, vmin
    width = span/64
    lo    = vmin
    if resolution and resolution > 0:
        width = max(1, int(np.ceil(span/resolution/64)))*resolution
        lo    = vmin - resolution/2
    n_bins = max(2, int(np.ceil((vmax - lo)/width + 1e-9)))
    index  = np.minimum(((v - lo)/width).astype(np.int64), n_bins - 1)
    mid    = (vmin + vmax)/2
    upper  = v >= mid
    levels = []
    for half, extreme in ((upper, vmax), (~upper, vmin)):
        n_half = int(np.count_nonzero(half))
        if not n_half:
            levels.append(extreme)
            continue
        h = np.bincount(index[half], minlength=n_bins)
        b = int(np.argmax(h))
        if h[b] < 0.05*n_half:
            levels.append(extreme)
        else:
            levels.append(float(np.mean(v[half & (index == b)])))
    return levels[0], levels[1]

def schmitt(v, mid, hyst):
    """Logic state of a signal (bool array) with hysteresis: high above mid + hyst, low below
    mid - hyst, unchanged in between (before the first known state: compared to mid)."""
    v     = np.asarray(v, dtype=np.float64)
    known = (v > mid + hyst) | (v < mid - hyst)
    last  = np.maximum.accumulate(np.where(known, np.arange(len(v)), -1))
    state = v[np.maximum(last, 0)] > mid
    return np.where(last >= 0, state, v > mid)

def _rising_edges(v, mid, hyst, low=None, high=None):
    """Rising edges of v through mid with hysteresis (mid - hyst to mid + hyst).

    Returns (t_mid, t_low, t_high) in samples (interpolated): the crossing of mid (mean of the first
    and of the last one of the edge, for noisy edges), and when low/high are given the last crossing
    of low before it and the first crossing of high after it (NaN when the signal does not reach the
    level between this edge and its neighbours)."""
    n     = len(v)
    empty = np.zeros(0)
    if n < 2:
        return empty, empty, empty
    index = np.arange(n)
    state = np.where(v > mid + hyst, 1, np.where(v < mid - hyst, -1, 0))
    known = np.flatnonzero(state)
    if len(known) < 2:
        return empty, empty, empty
    s    = state[known]
    k    = np.flatnonzero((s[:-1] < 0) & (s[1:] > 0))
    a, b = known[k], known[k + 1]  # Last sample below the band, first sample above it.
    if not len(a):
        return empty, empty, empty

    def last_below(level):  # Last index <= i with v < level (-1: none).
        return np.maximum.accumulate(np.where(v < level, index, -1))
    def first_at(level):    # First index >= i with v >= level (n: none).
        return np.minimum.accumulate(np.where(v >= level, index, n)[::-1])[::-1]
    def cross(i, level):    # Crossing of level between the samples i and i + 1.
        d = v[i + 1] - v[i]
        return i + np.where(d != 0, (level - v[i])/np.where(d != 0, d, 1.0), 0.5)

    first = first_at(mid)[a] - 1
    last  = last_below(mid)[b]
    t_mid = 0.5*(cross(first, mid) + cross(last, mid))
    t_low = t_high = np.full(len(a), np.nan)
    if low is not None and high is not None:
        j  = last_below(low)[b]
        ok = j >= np.concatenate(([0], b[:-1]))
        j  = np.clip(j, 0, n - 2)
        t_low = np.where(ok, cross(j, low), np.nan)
        m  = first_at(high)[a]
        ok = (m < n) & (m <= np.concatenate((a[1:], [n])))
        m  = np.clip(m, 1, n - 1)
        t_high = np.where(ok, cross(m - 1, high), np.nan)
    return t_mid, t_low, t_high

def edges_period(edges):
    """Period (in samples) from the times of the edges of one direction: time between the first and
    the last one over the number of periods. Each interval counts for its number of median
    periods: 0 for an edge seen twice (noise), 2 for a missed one. 0 without 2 edges."""
    edges = np.asarray(edges, dtype=np.float64)
    if len(edges) < 2 or edges[-1] <= edges[0]:
        return 0.0
    intervals = np.diff(edges)
    median    = float(np.median(intervals))
    count     = int(np.sum(np.round(intervals/median))) if median > 0 else 0
    if count < 1:
        count = len(intervals)
    return float((edges[-1] - edges[0])/count)

def hysteresis_edges(v, mid, hyst):
    """Edges of a signal through mid with hysteresis: (rising, falling) times in samples (float,
    interpolated). The two lists alternate."""
    v = np.asarray(v, dtype=np.float64)
    return _rising_edges(v, mid, hyst)[0], _rising_edges(-v, -mid, hyst)[0]

# Waveform -----------------------------------------------------------------------------------------

@dataclass
class Waveform:
    """Universal waveform data container.

    Holds the samples of one or more channels as signed codes (int8 from the ADC, int16 in
    high-resolution mode, float after processing) with what is needed to convert them to volts:
    volts = code * resolution + offset_v.
    """
    channels:    dict             # {ch_index: ChannelInfo}
    raw_data:    dict             # {ch_index: np.ndarray (signed codes)}
    sample_rate: float = 1e9     # Sa/s
    timestamp:   float = field(default_factory=time.time)
    trigger_index:    Optional[int] = None  # Sample of the trigger (None: not triggered).
    trigger_fraction: float = 0.0           # Sub-sample position of the trigger (0..1).
    mode:        str   = "sample"           # "sample", "peak" (min/max pairs), "hires".
    clipped_channels: Optional[frozenset] = None  # Channels at the limits of the ADC, when the raw data
                                                  # can no longer tell (average of captures); else None.

    @classmethod
    def from_volts(cls, volts, sample_rate=1e9, range_v=None, **kwargs):
        """Waveform from {ch: array of volts}, quantized on 8 bits over range_v (default: fitted)."""
        channels, raw_data = {}, {}
        for ch, v in volts.items():
            v = np.asarray(v, dtype=np.float64)
            r = range_v if range_v else max(2.0*float(np.max(np.abs(v))) if len(v) else 0.0, 1e-9)*256/254
            res = r/256
            raw_data[ch] = np.clip(np.round(v/res), -128, 127).astype(np.int8)
            channels[ch] = ChannelInfo(index=ch, range_v=r, resolution=res)
        return cls(channels=channels, raw_data=raw_data, sample_rate=sample_rate, **kwargs)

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
        """Time array in seconds (from the first sample)."""
        return np.arange(self.n_samples) / self.sample_rate

    @property
    def trigger_time(self):
        """Time of the trigger from the first sample (seconds), None when not triggered."""
        if self.trigger_index is None:
            return None
        return (self.trigger_index - self.trigger_fraction) / self.sample_rate

    def voltage(self, ch):
        """Convert the raw data of a channel to volts."""
        info = self.channels[ch]
        return self.raw_data[ch].astype(np.float64) * info.resolution + info.offset_v

    def clipped(self, ch):
        """True when the channel reaches the limits of the ADC range: 8-bit codes, 16-bit codes of
        the high resolution mode (8-bit codes * 256), or the channels listed in clipped_channels
        (processed data, e.g. the average of captures)."""
        if self.clipped_channels is not None:
            return ch in self.clipped_channels
        raw = self.raw_data[ch]
        if not len(raw):
            return False
        if raw.dtype == np.int8:
            return bool(raw.min() <= -128 or raw.max() >= 127)
        if raw.dtype == np.int16:
            return bool(raw.min() <= -128*256 or raw.max() >= 127*256)
        return False

    def analysis_view(self, ch):
        """(volts, sample_rate) of a channel for measurements, spectrum and decoders.

        A peak detect waveform is min,max pairs at twice the rate: as samples they alternate at half
        the sample rate, which is not in the signal. Its view is the mean of each pair at
        sample_rate/2 (approximate: the extremes are in voltage(), the RMS of the noise is lost).
        The other modes: voltage(ch) and sample_rate."""
        v = self.voltage(ch)
        if self.mode != "peak" or len(v) < 2:
            return v, self.sample_rate
        pairs = v[:len(v) & ~1].reshape(-1, 2)
        return pairs.mean(axis=1), self.sample_rate/2

    def replace(self, raw_data, **kwargs):
        """Copy with other raw data (same channels/timing unless overridden)."""
        fields = dict(channels=self.channels, sample_rate=self.sample_rate, timestamp=self.timestamp,
            trigger_index=self.trigger_index, trigger_fraction=self.trigger_fraction, mode=self.mode,
            clipped_channels=self.clipped_channels)
        fields.update(kwargs)
        return Waveform(raw_data=raw_data, **fields)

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
                magnitudes_db: Amplitude in dB re 1 V peak (20*log10): a sine of 1 V amplitude on
                    a bin reads 0 dB with every window (-3.01 dB for dBV RMS), 1 V DC reads 0 dB.

        Peak detect waveforms: spectrum of analysis_view() (half the points, up to sample_rate/4).
        """
        v, sample_rate = self.analysis_view(ch)
        n = len(v)
        if n == 0:
            return np.zeros(0), np.zeros(0)

        # Apply window.
        if window == "blackman":
            w = np.blackman(n)
        elif window == "rectangular":
            w = np.ones(n)
        else:
            w = np.hanning(n)
        gain = float(np.sum(w))
        if gain <= 0:  # Windows of 1 or 2 points are all zeros.
            w, gain = np.ones(n), float(n)

        # Compute FFT.
        fft_vals = np.fft.rfft(v * w)
        freqs    = np.fft.rfftfreq(n, d=1.0 / sample_rate)

        # Amplitude in dB, corrected for the gain of the window (avoid log(0)).
        magnitude = np.abs(fft_vals) * 2.0 / gain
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
            Dict of measurement name -> value. A time measurement that could not be made (no edge,
            no period) is 0.

        Vmax/Vmin/Vpp are the extremes of the samples (the min/max pairs of a peak detect waveform);
        the rest is measured on analysis_view(). Edges are found with a hysteresis of +/-10% of the
        amplitude around the middle and their times are interpolated between the samples.
        """
        full = self.voltage(ch)
        v, sample_rate = self.analysis_view(ch)
        n = len(v)
        _zero = {"Vmax": 0, "Vmin": 0, "Vpp": 0, "Vtop": 0, "Vbase": 0, "Vamp": 0,
                 "Vmean": 0, "Vrms": 0, "Overshoot": 0, "Preshoot": 0,
                 "Freq": 0, "Period": 0, "Rise": 0, "Fall": 0,
                 "+Width": 0, "-Width": 0, "Duty": 0}
        if n < 4:
            return _zero

        dt = 1.0 / sample_rate

        # Voltage measurements.
        vmin = float(np.min(full))
        vmax = float(np.max(full))
        vpp = vmax - vmin
        vmean = float(np.mean(v))
        vrms = float(np.sqrt(np.mean(v ** 2)))

        # Vtop/Vbase (histogram method: top and bottom clusters).
        vtop, vbase = top_base(v, self.channels[ch].resolution)
        vamp = vtop - vbase

        # Overshoot / Preshoot (%).
        overshoot = ((vmax - vtop) / vamp * 100) if vamp > 0 else 0
        preshoot = ((vbase - vmin) / vamp * 100) if vamp > 0 else 0

        freq = period = rise_time = fall_time = pos_width = neg_width = duty = 0.0
        if vamp > 0:
            mid_level  = (vtop + vbase) / 2
            low_level  = vbase + 0.1 * vamp
            high_level = vtop - 0.1 * vamp
            hyst       = 0.1 * vamp
            rising, r_low, r_high  = _rising_edges(v, mid_level, hyst, low_level, high_level)
            falling, f_high, f_low = _rising_edges(-v, -mid_level, hyst, -high_level, -low_level)

            # Frequency / Period: time between the first and the last edge of the same direction,
            # over the number of periods given by the median period (an edge counted twice on a
            # noisy signal does not change it).
            edges = rising if len(rising) >= len(falling) else falling
            period = float(edges_period(edges) * dt)
            freq   = 1.0 / period if period > 0 else 0.0

            # Rise time (10% to 90%) and fall time (90% to 10%).
            rise_time = self._mean_positive((r_high - r_low) * dt)
            fall_time = self._mean_positive((f_low - f_high) * dt)

            # Pulse widths (between consecutive edges at the middle) and duty cycle.
            times = np.concatenate((rising, falling))
            kinds = np.concatenate((np.ones(len(rising), dtype=bool), np.zeros(len(falling), dtype=bool)))
            order = np.argsort(times, kind="stable")
            times, kinds = times[order], kinds[order]
            widths = np.diff(times) * dt
            pos_width = self._median_positive(widths[kinds[:-1] & ~kinds[1:]])
            neg_width = self._median_positive(widths[~kinds[:-1] & kinds[1:]])
            if period > 0 and pos_width > 0:
                duty = min(pos_width / period * 100, 100.0)
            elif pos_width > 0 and neg_width > 0:
                duty = pos_width / (pos_width + neg_width) * 100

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
    def _mean_positive(values):
        """Mean of the valid (finite, > 0) values, 0 when there is none."""
        values = np.asarray(values, dtype=np.float64)
        values = values[np.isfinite(values) & (values > 0)]
        return float(np.mean(values)) if len(values) else 0.0

    @staticmethod
    def _median_positive(values):
        """Median of the valid (finite, > 0) values, 0 when there is none."""
        values = np.asarray(values, dtype=np.float64)
        values = values[np.isfinite(values) & (values > 0)]
        return float(np.median(values)) if len(values) else 0.0

    def __repr__(self):
        chs = ", ".join(f"CH{c}" for c in self.channel_list)
        return (
            f"Waveform({chs}, "
            f"{self.n_samples} samples, "
            f"{self.sample_rate/1e6:.1f} MSa/s, "
            f"{self.duration*1e6:.1f} us)"
        )
