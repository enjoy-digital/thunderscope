#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

from dataclasses import dataclass

import numpy as np

from scopetools.core.harmonics import get_window

# Spectrogram --------------------------------------------------------------------------------------
#
# Short-time Fourier transform of one record: the spectrum of the signal against the time inside the
# capture (frequency or amplitude modulation, bursts, chirps, hops). All the samples are used (the
# segments overlap by half), then the columns are averaged in power and the rows reduced to their
# maximum so that the result has a bounded size whatever the length of the record: a short burst
# lowers in level when averaged with its neighbours but cannot fall between two columns.

MIN_SAMPLES   = 32
FFT_SIZES     = (64, 128, 256, 512, 1024, 2048, 4096)
FLOOR_DB      = -200.0

@dataclass
class Spectrogram:
    """Power of a signal against time (columns) and frequency (rows)."""
    power_db:     np.ndarray  # [rows, columns], dBV (0dB: sine of 1V RMS); row 0 is the lowest frequency.
    t_start:      float       # Time of the start of the first column, from the first sample (s).
    t_end:        float       # Time of the end of the last column (s).
    f_start:      float       # Frequency of the bottom of the first row (Hz).
    f_end:        float       # Frequency of the top of the last row (Hz).
    fft_size:     int         # Samples per segment.
    resolution_hz: float      # Frequency resolution (-3dB width of a tone: 1.44 bins with the Hann window).
    resolution_s:  float      # Time resolution: duration of a segment (s).

    @property
    def shape(self):
        return self.power_db.shape

    def times(self):
        """Center of the columns (s)."""
        columns = self.power_db.shape[1]
        return self.t_start + (np.arange(columns) + 0.5)*(self.t_end - self.t_start)/columns

    def frequencies(self):
        """Center of the rows (Hz)."""
        rows = self.power_db.shape[0]
        return self.f_start + (np.arange(rows) + 0.5)*(self.f_end - self.f_start)/rows


def auto_fft_size(n_samples):
    """FFT size giving about as many time steps (half-overlapped) as frequency bins: n/(N/2) = N/2."""
    target = 2*np.sqrt(max(n_samples, 1))
    return min(FFT_SIZES, key=lambda size: abs(np.log(size/target)))


def spectrogram(voltage, sample_rate, fft_size=None, window="hann", max_columns=512, max_rows=256):
    """Spectrogram of a signal.

    Args:
        voltage:     Samples (V), uniformly sampled.
        sample_rate: Sa/s.
        fft_size:    Samples per segment (None: auto_fft_size()); reduced to the record when longer.
                     Frequency resolution ~ sample_rate/fft_size, time resolution fft_size/sample_rate.
        window:      Window of the segments (see core/harmonics.py).
        max_columns: Maximum number of time columns (successive segments are averaged in power).
        max_rows:    Maximum number of frequency rows (adjacent bins are reduced to their maximum).

    Returns:
        Spectrogram, or None when the record is too short. The mean of the record is removed first
        (the offset of a channel would else fill the first rows).
    """
    v = np.asarray(voltage, dtype=np.float64)
    n = len(v)
    if n < MIN_SAMPLES or sample_rate <= 0 or not np.all(np.isfinite(v)):
        return None
    if fft_size is None:
        fft_size = auto_fft_size(n)
    fft_size = int(min(max(fft_size, 16), n))
    fft_size -= fft_size % 2
    hop      = fft_size//2
    n_seg    = (n - fft_size)//hop + 1
    w        = get_window(window, fft_size)[0]
    v        = v - np.mean(v)

    # Segments as a view on the record (no copy before the product with the window). The FFTs are
    # done by blocks to bound the memory (about 32MB) with 1M samples and small segments.
    segments = np.lib.stride_tricks.as_strided(v, shape=(n_seg, fft_size),
        strides=(hop*v.strides[0], v.strides[0]), writeable=False)
    group    = int(np.ceil(n_seg/max_columns))
    columns  = int(np.ceil(n_seg/group))
    n_bins   = fft_size//2 + 1
    power    = np.empty((columns, n_bins))
    block    = max((1 << 21)//fft_size//group, 1)*group  # Segments per block: multiple of the group.
    for start in range(0, n_seg, block):
        spectrum = np.fft.rfft(segments[start:start + block]*w, axis=1)
        p        = spectrum.real**2 + spectrum.imag**2
        count    = len(p)
        full     = count//group
        c0       = start//group
        if full:
            power[c0:c0 + full] = p[:full*group].reshape(full, group, n_bins).mean(axis=1)
        if count > full*group:
            power[c0 + full] = p[full*group:].mean(axis=0)  # Last column: the segments that remain.
    # Amplitude scale: a sine of 1V RMS reads 0dB at its bin.
    power *= 2/np.sum(w)**2

    # Rows: maximum of adjacent bins (a narrow line stays visible when the display has less rows).
    rows_group = int(np.ceil(n_bins/max_rows))
    if rows_group > 1:
        rows = int(np.ceil(n_bins/rows_group))
        pad  = rows*rows_group - n_bins
        if pad:
            power = np.concatenate((power, np.zeros((columns, pad))), axis=1)
        power = power.reshape(columns, rows, rows_group).max(axis=2)
    else:
        rows = n_bins
    with np.errstate(divide="ignore"):
        power_db = np.maximum(10*np.log10(power.T), FLOOR_DB)

    bin_hz = sample_rate/fft_size
    return Spectrogram(
        power_db      = power_db,
        t_start       = 0.0,
        t_end         = ((n_seg - 1)*hop + fft_size)/sample_rate,
        f_start       = -0.5*bin_hz,
        f_end         = (rows*rows_group - 0.5)*bin_hz,
        fft_size      = fft_size,
        resolution_hz = 1.44*bin_hz,
        resolution_s  = fft_size/sample_rate,
    )


def spectrogram_waveform(waveform, ch, fft_size=None, window="hann", max_columns=512, max_rows=256):
    """spectrogram() of a channel of a Waveform; None when the channel is off, the record too short
    or in peak-detect mode (min/max pairs)."""
    if ch not in waveform.raw_data or waveform.mode == "peak":
        return None
    return spectrogram(waveform.voltage(ch), waveform.sample_rate, fft_size, window, max_columns, max_rows)
