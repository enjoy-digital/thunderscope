#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

from dataclasses import dataclass, field

import numpy as np

from scopetools.core.filters import fast_fft_length

# Cross-Correlation --------------------------------------------------------------------------------
#
# Delay and phase between two channels.
#
# Sign convention (the one of the delay/phase measurements of the scopes): the delay is positive when
# the second signal (b) is late on the first one (a), b(t) = a(t - delay); the phase is
# 360 * frequency * delay, positive when b lags a.
#
# The delay is found in three steps:
# 1. Maximum of the cross-correlation (computed by FFT): delay to one sample.
# 2. Parabola through the 3 points around the maximum: a first sub-sample estimate (biased by up
#    to a few percent of a sample, the peak of a correlation is not a parabola).
# 3. Slope of the phase of the cross-spectrum of the two records aligned on this estimate, weighted
#    by the power of the cross-spectrum (least squares on phase = -2*pi*f*delay). The records are
#    windowed (Hann), so a sine with a non-integer number of periods is handled as well as a
#    wide-band signal.
#
# With a periodic signal the delay is only defined modulo the period: the correlation is the biased
# one (decreasing with the lag), so the maximum taken is the one closest to a delay of zero.

MIN_SAMPLES        = 64
MIN_PEAK           = 0.2   # Normalized correlation under which two signals are not correlated.
PERIODIC_TOLERANCE = 0.02  # Maxima of the correlation of a periodic signal: equal within this.

@dataclass
class CorrelationResult:
    """Cross-correlation of two signals a and b."""
    valid:         bool  = False
    reason:        str   = ""    # Why not valid.
    delay_s:       float = 0.0   # Delay of b on a (seconds), positive when b is late.
    delay_samples: float = 0.0   # Same in samples (fractional).
    coefficient:   float = 0.0   # Correlation coefficient without delay (Pearson, -1..1).
    peak:          float = 0.0   # Normalized correlation at the delay (1: same shape).
    frequency_hz:  float = 0.0   # Main common frequency (0 when not found).
    phase_deg:     float = 0.0   # Phase of b on a at this frequency, -180..180, positive when b lags.
    lags_s:        np.ndarray = field(default_factory=lambda: np.zeros(0), repr=False)  # Seconds.
    correlation:   np.ndarray = field(default_factory=lambda: np.zeros(0), repr=False)  # -1..1.


def _xcorr(a, b, max_lag):
    """Cross-correlation of two zero-mean arrays: (lags, r, cross-spectrum, FFT length) or None."""
    n    = len(a)
    norm = np.sqrt(np.sum(a*a)*np.sum(b*b))
    if n < 2 or not norm > 0:
        return None
    # Zero padding so that the lags asked do not wrap around.
    n_fft = fast_fft_length(n + max_lag)
    cross = np.conj(np.fft.rfft(a, n_fft))*np.fft.rfft(b, n_fft)/norm
    r     = np.fft.irfft(cross, n_fft)
    lags  = np.arange(-max_lag, max_lag + 1)
    return lags, np.concatenate((r[n_fft - max_lag:], r[:max_lag + 1])), cross, n_fft


def _xcorr_at(cross, n_fft, lag):
    """Value of the correlation at a fractional lag (band-limited interpolation, from its spectrum)."""
    terms = (cross*np.exp(2j*np.pi*np.arange(len(cross))*lag/n_fft)).real
    total = 2*np.sum(terms) - terms[0]
    if n_fft % 2 == 0:
        total -= terms[-1]
    return float(total/n_fft)


def cross_correlation(a, b, max_lag=None):
    """Normalized cross-correlation of two arrays of the same length, mean removed.

    Returns:
        (lags, r): lags in samples (-max_lag..max_lag) and r[lag] = sum(a[i]*b[i + lag]) / sqrt(sum(a^2)
        * sum(b^2)) (biased estimator, 1 for identical signals at lag 0); None when a signal is constant.
    """
    a = np.asarray(a, dtype=np.float64)
    b = np.asarray(b, dtype=np.float64)
    n = len(a)
    max_lag = n - 1 if max_lag is None else int(min(max(max_lag, 1), n - 1))
    xcorr   = _xcorr(a - np.mean(a), b - np.mean(b), max_lag) if n >= 2 else None
    return None if xcorr is None else xcorr[:2]


def _hann(n):
    return 0.5 - 0.5*np.cos(2*np.pi*np.arange(n)/(n - 1))


def _refine(a, b, lag, delta, sample_rate):
    """Step 3: (delay in samples, main common frequency in Hz, phase of b on a in degrees) from the
    cross-spectrum of the overlapping parts of a and b, b advanced by the integer lag."""
    n = len(a)
    m = n - abs(lag)
    delay, frequency_hz, phase_deg = lag + delta, 0.0, 0.0
    if m < MIN_SAMPLES:
        return delay, frequency_hz, phase_deg
    sa = a[max(-lag, 0):max(-lag, 0) + m]
    sb = b[max(lag, 0):max(lag, 0) + m]
    w  = _hann(m)
    cross = np.conj(np.fft.rfft((sa - np.mean(sa))*w))*np.fft.rfft((sb - np.mean(sb))*w)
    omega = 2*np.pi*np.arange(len(cross))/m  # Radians per sample.
    # Residual phase once the delay of the parabola is removed: small, so it does not wrap.
    phase  = np.angle(cross*np.exp(1j*omega*delta))
    weight = np.abs(cross)**2
    weight[0] = 0.0
    if m % 2 == 0:
        weight[-1] = 0.0  # Nyquist bin: real, its phase carries no delay.
    den = float(np.sum(weight*omega*omega))
    if den > 0:
        correction = -float(np.sum(weight*omega*phase))/den
        if abs(correction) < 1.0:  # (Else the phases are not those of a delay: keep the parabola.)
            delay = lag + delta + correction

    # Main common frequency (power centroid of the largest lobe of the cross-spectrum: +/-2 bins
    # with the Hann window) and phase there.
    mag = np.abs(cross)
    k   = 3 + int(np.argmax(mag[3:])) if len(mag) > 8 else 0
    if 3 <= k < len(mag) - 2 and mag[k] > 0:
        bins = np.arange(k - 2, k + 3)
        k0   = float(np.sum(bins*mag[bins])/np.sum(mag[bins]))
        frequency_hz = k0*sample_rate/m
        # All the bins of the lobe of a tone have the same phase (the two windows are aligned).
        lobe_phase = float(np.angle(np.sum(cross[bins])))
        phase_deg  = np.degrees(2*np.pi*k0/m*lag - lobe_phase)
        phase_deg  = float((phase_deg + 180.0) % 360.0 - 180.0)
    return delay, frequency_hz, phase_deg


def measure_delay(a, b, sample_rate, max_lag=None, max_points=2000):
    """Delay, phase and correlation between two signals sampled together.

    Args:
        a, b:        Samples of the two signals (same length, else the common part is used).
        sample_rate: Sa/s.
        max_lag:     Largest delay looked for, in samples (None: half of the record).
        max_points:  Maximum number of points of the correlation returned for display (around the
                     peak, at full resolution).

    Returns:
        CorrelationResult; not valid when the signals are not correlated (normalized peak under
        max(0.2, 5/sqrt(samples)): the maximum of the correlation of two noises would else be read
        as a delay). Accuracy checked in the tests: 0.01 sample on noiseless 8-bit signals.
    """
    a = np.asarray(a, dtype=np.float64)
    b = np.asarray(b, dtype=np.float64)
    n = min(len(a), len(b))
    if n < MIN_SAMPLES:
        return CorrelationResult(reason="not enough samples")
    a, b = a[:n], b[:n]
    if not (np.all(np.isfinite(a)) and np.all(np.isfinite(b))):
        return CorrelationResult(reason="invalid samples")
    a = a - np.mean(a)
    b = b - np.mean(b)
    max_lag = n//2 if max_lag is None else int(min(max(max_lag, 1), n - 2))
    xcorr   = _xcorr(a, b, max_lag)
    if xcorr is None:
        return CorrelationResult(reason="no signal")
    lags, r, cross, n_fft = xcorr
    coefficient = float(r[max_lag])

    # 1. Maximum, 2. parabola.
    i     = int(np.argmax(r))
    lag   = int(lags[i])
    peak  = float(r[i])
    delta = 0.0
    if 0 < i < len(r) - 1:
        curvature = r[i - 1] - 2*r[i] + r[i + 1]
        if curvature < 0:
            delta = float(np.clip(0.5*(r[i - 1] - r[i + 1])/curvature, -0.5, 0.5))
    # 3. Phase slope.
    delay, frequency_hz, phase_deg = _refine(a, b, lag, delta, sample_rate)
    peak = max(peak, _xcorr_at(cross, n_fft, delay))
    if peak < max(MIN_PEAK, 5/np.sqrt(n)):
        return CorrelationResult(reason="not correlated", coefficient=coefficient, peak=peak)

    # Periodic signal: the maxima of the correlation are one period apart and almost equal; sampled
    # at integer lags, the largest one is not always the closest to zero (period of a few samples).
    # Take the closest to zero when the correlation there is as good.
    if frequency_hz > 0:
        period = sample_rate/frequency_hz
        nearer = delay - np.round(delay/period)*period
        if abs(nearer) < abs(delay) - 0.5:
            value = _xcorr_at(cross, n_fft, nearer)
            if value >= peak - PERIODIC_TOLERANCE:
                lag   = int(np.round(nearer))
                delta = float(nearer - lag)
                delay, frequency_hz, phase_deg = _refine(a, b, lag, delta, sample_rate)
                peak  = max(value, _xcorr_at(cross, n_fft, delay))
                i     = lag + max_lag

    # Correlation for display: bounded number of points, centered on the peak.
    if len(r) > max_points:
        lo = int(np.clip(i - max_points//2, 0, len(r) - max_points))
        lags, r = lags[lo:lo + max_points], r[lo:lo + max_points]

    return CorrelationResult(
        valid         = True,
        delay_s       = float(delay/sample_rate),
        delay_samples = float(delay),
        coefficient   = coefficient,
        peak          = float(min(peak, 1.0)),
        frequency_hz  = float(frequency_hz),
        phase_deg     = float(phase_deg),
        lags_s        = lags/sample_rate,
        correlation   = np.array(r),
    )


def correlate_waveform(waveform, ch_a, ch_b, max_lag_s=None):
    """measure_delay() between two channels of a Waveform (delay of ch_b on ch_a).

    Not valid on peak-detect data (min/max pairs).
    """
    if ch_a not in waveform.raw_data or ch_b not in waveform.raw_data:
        return CorrelationResult(reason="channel off")
    if waveform.mode == "peak":
        return CorrelationResult(reason="not on peak-detect data")
    max_lag = None if max_lag_s is None else int(round(max_lag_s*waveform.sample_rate))
    return measure_delay(waveform.voltage(ch_a), waveform.voltage(ch_b), waveform.sample_rate, max_lag)
