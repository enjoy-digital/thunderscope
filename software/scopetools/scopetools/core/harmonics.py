#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

from dataclasses import dataclass, field

import numpy as np

# Harmonics Analysis -------------------------------------------------------------------------------
#
# Levels of the harmonics of a periodic signal and the usual ratios of an ADC test (THD, SNR, SINAD,
# SFDR), from one windowed FFT of the record. The sampling is not coherent on a scope (the record
# does not hold an integer number of periods), so:
#
# - The power of a tone is the sum of the power of the bins of its main lobe, divided by the sum of
#   the squared window (Parseval). It does not depend on where the tone falls between two bins: no
#   scalloping loss (up to 1.4dB with the peak bin of a Hann window, 0.8dB with Blackman-Harris).
# - The frequency of the fundamental is the power centroid of its main lobe (exact for a tone alone
#   with a window that goes to zero at its ends, a few 1e-4 bin in practice).
# - The harmonics are looked for at the multiples of this frequency, folded in the first Nyquist
#   zone when above half the sample rate (a scope has no anti-aliasing filter matched to the sample
#   rate: with a decimated capture, the folded harmonics are really there).
# - The noise power of the bins of a harmonic (estimated from the median of the other bins) is
#   removed from its power, so a harmonic under the noise does not read as the noise of 9 bins.

# Window: (cosine-sum coefficients, half-width of the main lobe in bins, half-width of the guard band
# around the fundamental for the noise). The side lobes of the fundamental beyond the guard band are
# counted as noise: under -75dBc in total with these values, except for the rectangular window that
# is only right with coherent sampling.
WINDOWS = {
    "rectangular":    ((1.0,),                                 1, 1),
    "hann":           ((0.5, 0.5),                             2, 16),  # Side lobes from -31dB, 18dB/octave.
    "blackman":       ((0.42, 0.5, 0.08),                      3, 8),   # Side lobes from -58dB, 18dB/octave.
    "blackmanharris": ((0.35875, 0.48829, 0.14128, 0.01168),   4, 4),   # 4 terms, side lobes at -92dB.
}
DEFAULT_WINDOW = "blackmanharris"
# A fundamental is a tone when its power is this many times the noise power of its bins (else the
# largest lobe of a noise would be taken for a signal).
TONE_RATIO = 10.0
WINDOW_ALIASES = {"hanning": "hann", "rect": "rectangular", "none": "rectangular", "bh4": "blackmanharris"}

MIN_SAMPLES = 64
TINY        = 1e-300

@dataclass
class Harmonic:
    """One harmonic (number 1 is the fundamental)."""
    number:       int
    frequency_hz: float  # True frequency (number * fundamental).
    alias_hz:     float  # Frequency where it is measured (= frequency_hz when not folded).
    aliased:      bool   # Folded from above Nyquist.
    vrms:         float  # RMS amplitude (V), noise of its bins removed; 0 when hidden.
    level_dbc:    float  # Level against the fundamental (dBc); -inf when vrms is 0.
    phase_deg:    float  # Phase against the fundamental (0 when all are cosines in phase), -180..180.
    detected:     bool   # Above the noise of its bins (at least 3dB over it).
    hidden:       bool   # Falls on DC, on the fundamental or on Nyquist once folded: not measurable.

@dataclass
class HarmonicsResult:
    """Harmonics and distortion/noise ratios of a signal."""
    valid:            bool  = False
    reason:           str   = ""     # Why not valid.
    window:           str   = ""     # Window used.
    fundamental_hz:   float = 0.0
    fundamental_vrms: float = 0.0    # RMS amplitude of the fundamental (V).
    periods:          float = 0.0    # Periods of the fundamental in the record.
    harmonics:        list  = field(default_factory=list)  # Harmonic, from number 1.
    thd_pct:          float = 0.0    # Harmonics 2..n against the fundamental (%, amplitude ratio).
    thd_db:           float = 0.0    # Same (dBc, negative).
    thdn_db:          float = 0.0    # Harmonics + noise against the fundamental (dBc) = -SINAD.
    snr_db:           float = 0.0    # Fundamental against the noise (all but DC, fundamental, harmonics).
    sinad_db:         float = 0.0    # Fundamental against noise + harmonics.
    enob_bits:        float = 0.0    # (SINAD - 1.76)/6.02: bits for a signal at full scale only.
    sfdr_db:          float = 0.0    # Fundamental against the largest other tone, harmonics included (dBc).
    spur_hz:          float = 0.0    # Frequency of that tone.
    noise_vrms:       float = 0.0    # RMS noise from DC to Nyquist (V).


def get_window(name, n):
    """(window array, half-width of its main lobe in bins, guard half-width, name)."""
    name = str(name).lower()
    name = WINDOW_ALIASES.get(name, name)
    if name not in WINDOWS:
        raise ValueError(f"unknown window {name!r}")
    coefficients, half_width, guard = WINDOWS[name]
    # Symmetric window on n points (zero at both ends, except the rectangular one).
    x = 2*np.pi*np.arange(n)/max(n - 1, 1)
    w = np.full(n, coefficients[0])
    for k, a in enumerate(coefficients[1:], 1):
        w += (-1)**k*a*np.cos(k*x)
    return w, half_width, guard, name


def fold_frequency(frequency_hz, sample_rate):
    """Frequency seen after sampling: (frequency in 0..sample_rate/2, True when the spectrum is
    mirrored (odd Nyquist zone folded an odd number of times: the phase is conjugated))."""
    f = np.mod(frequency_hz, sample_rate)
    mirrored = f > sample_rate/2
    return np.where(mirrored, sample_rate - f, f), mirrored


def _db(ratio):
    """Power ratio in dB (-inf for 0)."""
    return float(10*np.log10(ratio)) if ratio > 0 else float("-inf")


def analyze_harmonics(voltage, sample_rate, n_harmonics=10, window=DEFAULT_WINDOW, fundamental_hz=None):
    """Analyze the harmonics of a signal.

    Args:
        voltage:        Samples (V), uniformly sampled.
        sample_rate:    Sa/s.
        n_harmonics:    Highest harmonic number (>= 2); THD is computed on harmonics 2..n_harmonics.
        window:         "blackmanharris" (needs >= 9 periods in the record), "blackman" (7), "hann" (5)
                        or "rectangular" (3, right for coherent sampling only). With less than about
                        10 periods, Hann and Blackman read the side lobes of the fundamental in the
                        bins of the harmonics (about -45dBc with Hann at 5 periods).
        fundamental_hz: Approximate frequency of the fundamental (within 2 bins); None: the largest
                        tone of the spectrum.

    Returns:
        HarmonicsResult; valid is False (with a reason) when there is no measurable fundamental.
    """
    v = np.asarray(voltage, dtype=np.float64)
    n = len(v)
    if n < MIN_SAMPLES:
        return HarmonicsResult(reason="not enough samples")
    if not np.all(np.isfinite(v)):
        return HarmonicsResult(reason="invalid samples")
    n_harmonics = max(int(n_harmonics), 2)
    # (A constant is not exactly its mean in floating point: compare to the level.)
    if not np.ptp(v) > 1e-12*np.max(np.abs(v)):
        return HarmonicsResult(reason="no signal")
    v = v - np.mean(v)
    w, hw, guard, window = get_window(window, n)
    spectrum = np.fft.rfft(v*w)
    # One-sided power per bin, scaled so that the sum over the lobe of a tone is its RMS power (V^2)
    # and the sum over all the bins is the mean square of the (windowed) signal.
    power = 2*(spectrum.real**2 + spectrum.imag**2)/(n*np.sum(w*w))
    n_bins = len(power)
    span   = 2*hw + 1
    if n_bins < 4*span:
        return HarmonicsResult(reason="not enough samples", window=window)

    # Power of the lobe centered on each bin (sliding sum over the main lobe).
    cumulative = np.concatenate(([0.0], np.cumsum(power)))
    lobe       = np.full(n_bins, 0.0)
    lobe[hw:n_bins - hw] = cumulative[span:] - cumulative[:n_bins - span + 1]

    # Fundamental: largest lobe that does not touch the lobe of DC (bins 0..hw).
    first = 2*hw + 1
    if fundamental_hz is None:
        k1 = first + int(np.argmax(lobe[first:n_bins - hw]))
    else:
        guess = int(round(fundamental_hz*n/sample_rate))
        lo, hi = max(guess - 2, first), min(guess + 3, n_bins - hw)
        if lo >= hi:
            return HarmonicsResult(reason="fundamental out of range", window=window)
        k1 = lo + int(np.argmax(lobe[lo:hi]))
    # (The sliding sum is flat within a bin around a tone: center on the largest bin.)
    k1 = max(k1 - hw, first) + int(np.argmax(power[max(k1 - hw, first):min(k1 + hw + 1, n_bins - hw)]))
    bins   = np.arange(k1 - hw, k1 + hw + 1)
    p_fund = float(np.sum(power[bins]))
    if p_fund <= 0 or k1 < first:
        return HarmonicsResult(reason="no signal", window=window)
    k0 = float(np.sum(bins*power[bins])/p_fund)  # Fractional bin of the fundamental.
    f0 = k0*sample_rate/n
    # A fundamental under the first usable bin (its lobe would touch the one of DC) shows as power
    # there larger than the one of the tone found, which is then one of its harmonics.
    if k0 < first - 0.5 or float(np.sum(power[1:first])) > p_fund:
        return HarmonicsResult(reason=f"needs {first} periods in the record", window=window)

    # Harmonics: positions (fractional bins) folded in the first Nyquist zone.
    numbers          = np.arange(1, n_harmonics + 1)
    folded, mirrored = fold_frequency(numbers*k0, n)
    centers          = np.rint(folded).astype(int)
    aliased          = numbers*k0 > n/2
    # Not measurable: on the lobe of DC or of Nyquist (the lobe is then folded on itself), or on the
    # fundamental.
    hidden = (centers < first) | (centers > n_bins - 1 - hw) | (np.abs(centers - k1) < span)
    hidden[0] = False

    # Bins of the fundamental, of the harmonics and of DC.
    offsets    = np.arange(-hw, hw + 1)
    harm_bins  = np.clip(centers[:, None] + offsets[None, :], 0, n_bins - 1)
    fund_mask  = np.zeros(n_bins, dtype=bool)
    fund_mask[bins] = True
    harm_mask  = np.zeros(n_bins, dtype=bool)
    harm_mask[harm_bins[1:][~hidden[1:]].ravel()] = True
    harm_mask &= ~fund_mask
    dc_mask    = np.zeros(n_bins, dtype=bool)
    dc_mask[:hw + 1] = True
    harm_mask &= ~dc_mask
    noise_mask = ~(fund_mask | harm_mask | dc_mask)
    noise_mask[max(k1 - guard, 0):k1 + guard + 1] = False

    # Noise: mean power per bin of the remaining bins, applied to all the bins from DC to Nyquist
    # (the bins excluded hold noise too). The median gives the level of the noise without the spurs,
    # used to correct the harmonics (power of a noise bin: exponential law, mean = median/ln(2)).
    n_noise = int(np.count_nonzero(noise_mask))
    if n_noise:
        p_noise = float(np.sum(power[noise_mask]))/n_noise*n_bins
        floor   = float(np.median(power[noise_mask]))/np.log(2)
    else:
        p_noise, floor = 0.0, 0.0
    # (A quantized noiseless sine has "noise" bins that are not a noise: no more than their mean.)
    floor = min(floor, p_noise/n_bins)

    if p_fund < TONE_RATIO*span*p_noise/n_bins:
        return HarmonicsResult(reason="no periodic signal", window=window)

    raw     = np.sum(power[harm_bins], axis=1)
    p_harm  = np.maximum(raw - span*floor, 0.0)
    p_harm[hidden] = 0.0
    detected = (raw > 2*span*floor) & ~hidden
    p_fund_c = max(p_fund - span*floor, TINY)
    # THD from the harmonics that are above the noise (the others would only add the fluctuations of
    # the noise), on the union of their bins (two harmonics folded on the same bins are counted once).
    thd_mask = np.zeros(n_bins, dtype=bool)
    thd_mask[harm_bins[1:][detected[1:]].ravel()] = True
    thd_mask &= harm_mask
    p_thd = max(float(np.sum(power[thd_mask])) - int(np.count_nonzero(thd_mask))*floor, 0.0)

    # Phases, referred to the first sample: the window is symmetric around (n - 1)/2, which adds a
    # linear phase of -pi*(n - 1)/n per bin of distance between the tone and the bin read.
    phases = np.angle(spectrum[centers]) + np.pi*(centers - folded)*(n - 1)/n
    phases = np.where(mirrored, -phases, phases)
    relative = np.degrees(phases - numbers*phases[0])
    relative = (relative + 180.0) % 360.0 - 180.0

    harmonics = []
    for i, number in enumerate(numbers):
        harmonics.append(Harmonic(
            number       = int(number),
            frequency_hz = float(number*f0),
            alias_hz     = float(folded[i]*sample_rate/n),
            aliased      = bool(aliased[i]),
            vrms         = float(np.sqrt(p_harm[i])),
            level_dbc    = _db(p_harm[i]/p_fund_c),
            phase_deg    = float(relative[i]) if detected[i] else 0.0,
            detected     = bool(detected[i]),
            hidden       = bool(hidden[i]),
        ))

    # Largest tone outside of the fundamental (lobes that share no bin with it or with its guard
    # band), DC excluded.
    spur = lobe.copy()
    spur[:first] = 0.0
    spur[max(k1 - guard - hw, 0):k1 + guard + hw + 1] = 0.0
    k_spur = int(np.argmax(spur))
    p_spur = float(spur[k_spur])
    # (The sliding sum is flat around a tone: its frequency is the one of the largest bin of the lobe.)
    k_spur = max(k_spur - hw, 0) + int(np.argmax(power[max(k_spur - hw, 0):k_spur + hw + 1]))

    thd = np.sqrt(p_thd/p_fund_c)
    return HarmonicsResult(
        valid            = True,
        window           = window,
        fundamental_hz   = float(f0),
        fundamental_vrms = float(np.sqrt(p_fund_c)),
        periods          = float(k0),
        harmonics        = harmonics,
        thd_pct          = float(100*thd),
        thd_db           = _db(p_thd/p_fund_c),
        thdn_db          = _db((p_thd + p_noise)/p_fund_c),
        snr_db           = -_db(p_noise/p_fund_c),
        sinad_db         = -_db((p_thd + p_noise)/p_fund_c),
        enob_bits        = float((-_db((p_thd + p_noise)/p_fund_c) - 1.76)/6.02),
        sfdr_db          = -_db(p_spur/p_fund_c),
        spur_hz          = float(k_spur*sample_rate/n),
        noise_vrms       = float(np.sqrt(p_noise)),
    )


def analyze_waveform(waveform, ch, n_harmonics=10, window=DEFAULT_WINDOW, fundamental_hz=None):
    """analyze_harmonics() on a channel of a Waveform (not valid on peak-detect data, where the
    samples are min/max pairs)."""
    if ch not in waveform.raw_data:
        return HarmonicsResult(reason="channel off")
    if waveform.mode == "peak":
        return HarmonicsResult(reason="not on peak-detect data")
    result = analyze_harmonics(waveform.voltage(ch), waveform.sample_rate, n_harmonics, window, fundamental_hz)
    if result.valid and waveform.clipped(ch):
        result.reason = "clipped"  # Valid figures of a clipped signal: the distortion is the clipping.
    return result
