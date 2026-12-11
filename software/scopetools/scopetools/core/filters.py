#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

from dataclasses import dataclass

import numpy as np

# Digital Filters ----------------------------------------------------------------------------------
#
# Linear-phase FIR filters designed by the windowed-sinc method with a Kaiser window: the stop-band
# attenuation and the width of the transition band are the specification, the number of taps follows
# from them (Kaiser's formula). The cutoff frequencies are the -6dB points, in the middle of the
# transition bands.
#
# The filters have an odd number of taps (symmetric around the center tap) and are applied with their
# group delay removed, so the response is zero-phase: the edges of the trace stay where they are
# against the trigger. A single pass is used (not forward-backward), so the attenuation obtained is
# the one specified.
#
# The convolution is done by FFT: the cost is the one of 3 FFTs of the record, whatever the number of
# taps (about 0.1s for 1M samples).

KINDS = ("lowpass", "highpass", "bandpass", "bandstop")

DEFAULT_ATTENUATION_DB = 60.0  # 8-bit samples: 60dB puts what is rejected under 1/4 LSB of full scale.
MIN_ATTENUATION_DB     = 21.0  # Rectangular window (Kaiser's formulas are defined from there).
MAX_ATTENUATION_DB     = 120.0
MIN_SAMPLES            = 16

@dataclass
class FirDesign:
    """FIR filter with its specification (the one obtained, which can differ from the one asked)."""
    taps:           np.ndarray  # Coefficients (odd count, symmetric).
    kind:           str         # "lowpass", "highpass", "bandpass", "bandstop".
    sample_rate:    float       # Sa/s.
    cutoff_hz:      float       # -6dB point (the low one for bandpass/bandstop).
    cutoff_high_hz: float       # High -6dB point (bandpass/bandstop), else 0.
    transition_hz:  float       # Width of each transition band (pass-band edge to stop-band edge).
    attenuation_db: float       # Stop-band attenuation (and pass-band ripple: 20*log10(1 +/- 10^(-A/20))).
    widened:        bool        # True when the transition was widened to respect max_taps.

    @property
    def n_taps(self):
        return len(self.taps)

    @property
    def edge_samples(self):
        """Samples at each end of a record that depend on samples extrapolated beyond the record."""
        return (len(self.taps) - 1)//2


def kaiser_beta(attenuation_db):
    """Shape parameter of the Kaiser window for a stop-band attenuation (Kaiser 1974)."""
    a = attenuation_db
    if a > 50:
        return 0.1102*(a - 8.7)
    if a >= 21:
        return 0.5842*(a - 21)**0.4 + 0.07886*(a - 21)
    return 0.0


def kaiser_taps(attenuation_db, transition_hz, sample_rate):
    """Number of taps (odd) for an attenuation and a transition width (Kaiser's formula)."""
    delta_w = 2*np.pi*transition_hz/sample_rate
    n = int(np.ceil((attenuation_db - 7.95)/(2.285*delta_w))) + 1
    return max(n | 1, 3)


def kaiser_transition(attenuation_db, n_taps, sample_rate):
    """Transition width (Hz) obtained with n_taps (inverse of kaiser_taps)."""
    return (attenuation_db - 7.95)/(2.285*(n_taps - 1))*sample_rate/(2*np.pi)


def max_transition_hz(kind, sample_rate, cutoff_hz, cutoff_high_hz=None):
    """Widest transition band that keeps the pass-band and stop-band edges between 0 and Nyquist
    (and, for bandpass/bandstop, that keeps the two transitions apart)."""
    nyquist = sample_rate/2
    limit   = 2*min(cutoff_hz, nyquist - cutoff_hz)
    if kind in ("bandpass", "bandstop"):
        limit = min(limit, 2*(nyquist - cutoff_high_hz), cutoff_high_hz - cutoff_hz)
    return limit


def design_fir(kind, sample_rate, cutoff_hz, cutoff_high_hz=None, transition_hz=None,
    attenuation_db=DEFAULT_ATTENUATION_DB, max_taps=None):
    """Design a zero-phase FIR filter (Kaiser windowed-sinc).

    Args:
        kind:           "lowpass", "highpass", "bandpass" or "bandstop".
        sample_rate:    Sa/s.
        cutoff_hz:      -6dB frequency (Hz); the low one for bandpass/bandstop.
        cutoff_high_hz: High -6dB frequency (Hz) for bandpass/bandstop.
        transition_hz:  Width of the transition bands (Hz). None: 20% of the (lowest) cutoff, limited
                        to what fits between 0 and Nyquist and between the two cutoffs.
        attenuation_db: Stop-band attenuation (21 to 120dB); obtained within 2dB (Kaiser's formulas
                        are empirical), with a pass-band ripple of the same level.
        max_taps:       Maximum number of taps (None: no limit). When the specification needs more,
                        the transition is widened (FirDesign.widened); ValueError when the transition
                        would then not fit around the cutoffs.

    Returns:
        FirDesign. Pass-band gain 1 (exactly 1 at DC for lowpass/bandstop, exactly 0 at DC for
        highpass/bandpass).

    Raises:
        ValueError with a message for the user when the specification cannot be met.
    """
    if kind not in KINDS:
        raise ValueError(f"unknown filter {kind!r}")
    if not np.isfinite(sample_rate) or sample_rate <= 0:
        raise ValueError("invalid sample rate")
    if not MIN_ATTENUATION_DB <= attenuation_db <= MAX_ATTENUATION_DB:
        raise ValueError(f"attenuation out of {MIN_ATTENUATION_DB:g}..{MAX_ATTENUATION_DB:g}dB")
    nyquist = sample_rate/2
    band    = kind in ("bandpass", "bandstop")
    cutoffs = [cutoff_hz, cutoff_high_hz] if band else [cutoff_hz]
    for f in cutoffs:
        if f is None or not np.isfinite(f) or f <= 0:
            raise ValueError("cutoff must be > 0")
        if f >= nyquist:
            raise ValueError(f"cutoff {_hz(f)} not under Nyquist ({_hz(nyquist)})")
    if band and cutoff_high_hz <= cutoff_hz:
        raise ValueError("high cutoff must be above low cutoff")

    limit = max_transition_hz(kind, sample_rate, cutoff_hz, cutoff_high_hz)
    if transition_hz is None:
        transition_hz = min(0.2*cutoff_hz, limit)
    elif not np.isfinite(transition_hz) or transition_hz <= 0:
        raise ValueError("transition must be > 0")
    elif transition_hz > limit*(1 + 1e-9):
        raise ValueError(f"transition {_hz(transition_hz)} too wide for these cutoffs (max {_hz(limit)})")

    n_taps  = kaiser_taps(attenuation_db, transition_hz, sample_rate)
    widened = False
    if max_taps is not None and n_taps > max_taps:
        n_taps = (int(max_taps) - 1) | 1  # Largest odd number <= max_taps.
        if n_taps < 3:
            raise ValueError("record too short for a filter")
        transition_hz = kaiser_transition(attenuation_db, n_taps, sample_rate)
        widened       = True
        if transition_hz > limit:
            # The filter that the record allows cannot separate the pass-band from the stop-band.
            raise ValueError(f"cutoff too close to 0/Nyquist/other cutoff for {n_taps} taps "
                f"(transition {_hz(transition_hz)}, max {_hz(limit)}): use a longer record")

    # Ideal low-pass responses truncated by the window, each normalized to a gain of exactly 1 at DC;
    # the other kinds are built from them and from the unit impulse (spectral inversion), which is
    # valid because the number of taps is odd.
    m      = np.arange(n_taps) - (n_taps - 1)//2
    window = np.kaiser(n_taps, kaiser_beta(attenuation_db))

    def lowpass(f):
        h = 2*f/sample_rate*np.sinc(2*f/sample_rate*m)*window
        return h/np.sum(h)

    delta = (m == 0).astype(np.float64)
    if kind == "lowpass":
        taps = lowpass(cutoff_hz)
    elif kind == "highpass":
        taps = delta - lowpass(cutoff_hz)
    elif kind == "bandpass":
        taps = lowpass(cutoff_high_hz) - lowpass(cutoff_hz)
    else:
        taps = delta - (lowpass(cutoff_high_hz) - lowpass(cutoff_hz))
    return FirDesign(taps=taps, kind=kind, sample_rate=float(sample_rate), cutoff_hz=float(cutoff_hz),
        cutoff_high_hz=float(cutoff_high_hz) if band else 0.0, transition_hz=float(transition_hz),
        attenuation_db=float(attenuation_db), widened=widened)


def _hz(f):
    """Frequency for the messages."""
    for scale, unit in ((1e9, "GHz"), (1e6, "MHz"), (1e3, "kHz")):
        if abs(f) >= scale:
            return f"{f/scale:.4g}{unit}"
    return f"{f:.4g}Hz"


def fast_fft_length(n):
    """Smallest length >= n of the form 2^a * {1, 9/8, 5/4, 45/32, 3/2, 25/16, 27/16, 15/8} (factors
    2, 3 and 5 only): the FFT of a record of any length (a prime one for instance) is then never
    slow, for at most 12.5% of padding."""
    n = int(n)
    if n <= 64:
        return max(n, 1)
    p = 1 << (n - 1).bit_length()  # Power of 2 >= n.
    for k in (36, 40, 45, 48, 50, 54, 60, 64):
        if p*k//64 >= n:
            return p*k//64
    return p


def frequency_response(taps, sample_rate, n_points=8192):
    """Response of a zero-phase FIR: (frequencies in Hz from 0 to Nyquist, real gain)."""
    taps = np.asarray(taps, dtype=np.float64)
    n    = max(2*(int(n_points) - 1), len(taps))
    # Rotating the center tap to index 0 removes the linear phase: the transform is real.
    h    = np.zeros(n)
    half = (len(taps) - 1)//2
    h[:half + 1] = taps[half:]
    if half:
        h[-half:] = taps[:half]
    return np.fft.rfftfreq(n, 1/sample_rate), np.fft.rfft(h).real


def fir_filter(x, taps):
    """Apply a symmetric FIR to an array without delay (output aligned with the input, same length).

    The record is extended at both ends by its odd reflection around the end points (x[0] and x[-1]
    are centers of symmetry), which continues the level and the slope of the signal: a filter with a
    gain of 1 at DC leaves a constant or a ramp unchanged up to the ends, and there is no step at the
    ends as with zero padding. The first and last (len(taps) - 1)/2 samples still depend on this
    extrapolation.
    """
    x    = np.asarray(x, dtype=np.float64)
    taps = np.asarray(taps, dtype=np.float64)
    n    = len(x)
    if n == 0:
        return x.copy()
    half = (len(taps) - 1)//2
    pad  = min(half, n - 1)
    if pad:
        x = np.concatenate((2*x[0] - x[pad:0:-1], x, 2*x[-1] - x[-2:-pad - 2:-1]))
    n_fft = fast_fft_length(len(x) + len(taps) - 1)
    y     = np.fft.irfft(np.fft.rfft(x, n_fft)*np.fft.rfft(taps, n_fft), n_fft)
    return y[pad + half:pad + half + n]


# Waveform -----------------------------------------------------------------------------------------

def default_max_taps(n_samples):
    """Number of taps allowed for a record: half of it, so that at least half of the filtered record
    does not depend on the extrapolation at the ends."""
    return max(n_samples//2, 0)


def filter_waveform(waveform, kind, cutoff_hz, cutoff_high_hz=None, transition_hz=None,
    attenuation_db=DEFAULT_ATTENUATION_DB, channels=None, design=None):
    """Filter the channels of a waveform.

    Args:
        waveform: Waveform ("sample" or "hires" mode).
        kind, cutoff_hz, cutoff_high_hz, transition_hz, attenuation_db: See design_fir(). The number
            of taps is limited to half of the record (the transition is widened when needed).
        channels: Channels to filter (None: all); the others are passed unchanged.
        design:   FirDesign to use instead of designing one (same sample rate).

    Returns:
        (waveform, design): a new Waveform (same channels, sample rate, trigger and mode) and the
        FirDesign used.

        The filtered data are float64 codes in the scale of the channel (volts = code*resolution +
        offset_v, as for the averaged waveforms of core/acquisition.py): nothing is rounded to the
        ADC codes, so the resolution gained by the filter is kept, and the values are not limited to
        the ADC range (the overshoot of a filtered edge is not clipped).

    Raises:
        ValueError: specification that cannot be met, record too short, or peak-detect waveform
        (interleaved min/max pairs are not a uniformly sampled signal).
    """
    if waveform.mode == "peak":
        raise ValueError("no filter on peak-detect data")
    n = waveform.n_samples
    if n < MIN_SAMPLES:
        raise ValueError("record too short for a filter")
    if design is None:
        design = design_fir(kind, waveform.sample_rate, cutoff_hz, cutoff_high_hz, transition_hz,
            attenuation_db, max_taps=default_max_taps(n))
    elif design.sample_rate != waveform.sample_rate:
        raise ValueError("filter designed for another sample rate")
    raw_data = {}
    for ch, raw in waveform.raw_data.items():
        if (channels is not None and ch not in channels) or len(raw) < MIN_SAMPLES:
            raw_data[ch] = raw
            continue
        info     = waveform.channels[ch]
        filtered = fir_filter(waveform.voltage(ch), design.taps)
        # The filter is applied to the volts (a high-pass removes offset_v with the rest of the DC).
        raw_data[ch] = (filtered - info.offset_v)/info.resolution
    return waveform.replace(raw_data), design


class DigitalFilter:
    """Filter settings with the design kept between waveforms (it only depends on the settings, on
    the sample rate and on the record length)."""
    def __init__(self):
        self.enabled        = False
        self.kind           = "lowpass"
        self.cutoff_hz      = 1e6
        self.cutoff_high_hz = 10e6
        self.transition_hz  = None  # None: automatic.
        self.attenuation_db = DEFAULT_ATTENUATION_DB
        self.channels       = None  # None: all.
        self.design         = None  # Last design used.
        self._key           = None

    def get_design(self, sample_rate, n_samples):
        """Design for a sample rate and a record length (ValueError when not possible)."""
        key = (self.kind, self.cutoff_hz, self.cutoff_high_hz, self.transition_hz, self.attenuation_db,
            sample_rate, n_samples)
        if key != self._key:
            self.design, self._key = None, None
            self.design = design_fir(self.kind, sample_rate, self.cutoff_hz, self.cutoff_high_hz,
                self.transition_hz, self.attenuation_db, max_taps=default_max_taps(n_samples))
            self._key = key
        return self.design

    def apply(self, waveform):
        """Filtered Waveform; the same object when disabled. ValueError as filter_waveform()."""
        if not self.enabled:
            return waveform
        if waveform.mode == "peak":
            raise ValueError("no filter on peak-detect data")
        if waveform.n_samples < MIN_SAMPLES:
            raise ValueError("record too short for a filter")
        design = self.get_design(waveform.sample_rate, waveform.n_samples)
        return filter_waveform(waveform, self.kind, self.cutoff_hz, channels=self.channels, design=design)[0]
