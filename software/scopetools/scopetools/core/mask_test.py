#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

from dataclasses import dataclass
from typing import Optional

import numpy as np

# Mask Test ----------------------------------------------------------------------------------------

# Pass/fail test of waveforms against an envelope built from a reference (golden) waveform:
#   upper(t) = max of the reference over [t - x_tol, t + x_tol] + y_tol
#   lower(t) = min of the reference over [t - x_tol, t + x_tol] - y_tol
# The mask is positioned in time relative to the trigger of the reference, and the tested waveforms
# are placed on it with their own trigger (sub-sample position included).

@dataclass
class Mask:
    """Envelope of a channel. upper/lower in volts, one point per sample of the reference (NaN over
    the time tolerance at both ends of the record: not tested)."""
    channel:     int
    upper:       np.ndarray
    lower:       np.ndarray
    sample_rate: float            # Sa/s of the reference (the tested waveforms must have the same).
    t_start_s:   float            # Time of the first point from the trigger (s, negative: before it).
    triggered:   bool             # False: reference not triggered, the mask is aligned on the first sample.
    x_tol_s:     float            # Time tolerance applied (s).
    y_tol_v:     float            # Voltage tolerance applied (V).
    mode:        str  = "sample"  # Acquisition mode of the reference.
    clipped:     bool = False     # The reference reached the limits of the ADC (mask not trustworthy).

    @property
    def n_samples(self):
        return len(self.upper)

    @property
    def time_s(self):
        """Time of the points from the trigger (s) (from the first sample when not triggered)."""
        return self.t_start_s + np.arange(len(self.upper))/self.sample_rate


@dataclass
class MaskResult:
    """Test of one waveform. tested=False: not comparable with the mask (see reason), not counted."""
    tested:                 bool  = False
    passed:                 bool  = True
    reason:                 str   = ""
    n_tested:               int   = 0    # Samples compared with the mask.
    n_violations:           int   = 0    # Samples outside the mask.
    first_violation_index:  int   = -1   # Sample of the tested waveform (-1: none).
    first_violation_time_s: Optional[float] = None  # From the trigger (first sample if mask not triggered).
    worst_excess_v:         float = 0.0  # Largest distance outside the mask (V).


def moving_max(x, half_width):
    """Maximum of x over a centred window of 2*half_width + 1 samples (edges: window clipped).

    van Herk/Gil-Werman: maxima accumulated forward and backward inside blocks of the size of the
    window, so the cost does not depend on the width of the window."""
    return _moving_extreme(np.asarray(x, dtype=np.float64), int(half_width), np.maximum)

def moving_min(x, half_width):
    """Minimum of x over a centred window of 2*half_width + 1 samples (edges: window clipped)."""
    return _moving_extreme(np.asarray(x, dtype=np.float64), int(half_width), np.minimum)

def _moving_extreme(x, k, func):
    n = len(x)
    if k <= 0 or n == 0:
        return x.copy()
    k  = min(k, n)                  # Wider than the record changes nothing.
    w  = 2*k + 1
    xp = np.pad(x, k, mode="edge")  # Edge value: neutral for a min/max of the clipped window.
    xp = np.pad(xp, (0, (-len(xp)) % w), mode="edge")
    blocks  = xp.reshape(-1, w)
    forward = func.accumulate(blocks, axis=1).ravel()
    reverse = func.accumulate(blocks[:, ::-1], axis=1)[:, ::-1].ravel()
    # Window [i, i + w - 1] of xp (centred on sample i of x): end of a block + start of the next one.
    return func(reverse[:n], forward[w - 1:w - 1 + n])


def build_mask(waveform, channel, x_tol=0.0, y_tol=0.0, x_unit="s", y_unit="V"):
    """Mask from a reference waveform.

    x_tol: time tolerance, in seconds (x_unit="s") or in % of the period of the reference ("%").
    y_tol: voltage tolerance, in volts (y_unit="V") or in % of the peak-to-peak amplitude of the
           reference ("%").
    The time tolerance is rounded up to a whole number of samples. In peak-detect mode it is at
    least one sample, the min and max of a pair being two views of the same instant.
    Raises ValueError when the mask cannot be built (no data, "%" of a period that is not
    measurable, time tolerance longer than half the record).
    """
    if waveform is None or channel not in waveform.raw_data:
        raise ValueError(f"no CH{channel + 1} in the reference")
    v = waveform.voltage(channel)
    if len(v) < 2:
        raise ValueError("reference too short")
    if x_tol < 0 or y_tol < 0:
        raise ValueError("negative tolerance")
    fs = float(waveform.sample_rate)

    x_tol_s = float(x_tol)
    if x_unit == "%":
        period = waveform.measure(channel)["Period"]
        if period <= 0:
            raise ValueError("no period in the reference: give the time tolerance in seconds")
        x_tol_s = x_tol/100.0*period
    y_tol_v = float(y_tol)
    if y_unit == "%":
        y_tol_v = y_tol/100.0*float(v.max() - v.min())

    k = int(np.ceil(x_tol_s*fs - 1e-9))
    if waveform.mode == "peak":
        k = max(k, 1)
    if 2*k >= len(v):
        raise ValueError("time tolerance longer than the record")
    upper = moving_max(v, k) + y_tol_v
    lower = moving_min(v, k) - y_tol_v
    if k:
        # What the reference does within the tolerance outside the record is not known: no mask there.
        upper[:k] = upper[-k:] = np.nan
        lower[:k] = lower[-k:] = np.nan
    trigger_time = waveform.trigger_time
    return Mask(
        channel     = channel,
        upper       = upper,
        lower       = lower,
        sample_rate = fs,
        t_start_s   = -trigger_time if trigger_time is not None else 0.0,
        triggered   = trigger_time is not None,
        x_tol_s     = k/fs,
        y_tol_v     = y_tol_v,
        mode        = waveform.mode,
        clipped     = waveform.clipped(channel),
    )


def mask_bounds(mask, waveform):
    """Mask placed on the samples of a waveform: (upper, lower) in volts, one value per sample of the
    waveform, NaN where the mask does not cover it. None when they cannot be aligned.

    The sub-sample part of the shift takes the widest of the two neighbouring points of the mask, so
    that the alignment itself never makes the mask tighter than it was built."""
    if mask is None or waveform is None or mask.channel not in waveform.raw_data:
        return None
    if abs(waveform.sample_rate - mask.sample_rate) > 1e-6*mask.sample_rate or waveform.mode != mask.mode:
        return None
    trigger_time = waveform.trigger_time
    if mask.triggered and trigger_time is None:
        return None
    # Position in the mask of sample 0 of the waveform.
    shift = ((-trigger_time if mask.triggered else 0.0) - mask.t_start_s)*mask.sample_rate
    k     = int(np.floor(shift + 1e-6))
    frac  = shift - k
    n     = len(waveform.raw_data[mask.channel])
    upper = np.full(n, np.nan)
    lower = np.full(n, np.nan)
    two   = frac > 1e-3                      # Between two points of the mask.
    i0    = max(0, -k)                       # First/last + 1 samples of the waveform that are covered.
    i1    = min(n, mask.n_samples - k - (1 if two else 0))
    if i1 > i0:
        upper[i0:i1] = mask.upper[i0 + k:i1 + k]
        lower[i0:i1] = mask.lower[i0 + k:i1 + k]
        if two:
            upper[i0:i1] = np.maximum(upper[i0:i1], mask.upper[i0 + k + 1:i1 + k + 1])
            lower[i0:i1] = np.minimum(lower[i0:i1], mask.lower[i0 + k + 1:i1 + k + 1])
    return upper, lower


def check_mask(mask, waveform):
    """Compares a waveform with a mask (on the part of the waveform covered by the mask)."""
    if mask is None:
        return MaskResult(reason="no mask")
    if waveform is None or mask.channel not in waveform.raw_data:
        return MaskResult(reason=f"no CH{mask.channel + 1}")
    if abs(waveform.sample_rate - mask.sample_rate) > 1e-6*mask.sample_rate:
        return MaskResult(reason="sample rate changed")
    if waveform.mode != mask.mode:
        return MaskResult(reason="acquisition mode changed")
    if mask.triggered and waveform.trigger_time is None:
        # Without trigger the position of the signal in the record is arbitrary: nothing to compare.
        return MaskResult(reason="not triggered")
    upper, lower = mask_bounds(mask, waveform)
    v        = waveform.voltage(mask.channel)
    n_tested = int(np.count_nonzero(~np.isnan(upper)))
    if n_tested == 0:
        return MaskResult(reason="outside the mask")
    with np.errstate(invalid="ignore"):
        excess = np.maximum(v - upper, lower - v) # > 0 outside the mask (NaN where not covered).
        bad    = excess > 0
    index = np.flatnonzero(bad)
    if not len(index):
        return MaskResult(tested=True, passed=True, n_tested=n_tested)
    first  = int(index[0])
    origin = waveform.trigger_time if mask.triggered else 0.0
    return MaskResult(
        tested                 = True,
        passed                 = False,
        n_tested               = n_tested,
        n_violations           = len(index),
        first_violation_index  = first,
        first_violation_time_s = first/waveform.sample_rate - origin,
        worst_excess_v         = float(excess[index].max()),
    )


class MaskTester:
    """Mask and pass/fail counters over the waveforms given to test()."""
    def __init__(self, stop_on_fail=False):
        self.mask         = None
        self.stop_on_fail = stop_on_fail
        self.reset()

    def reset(self):
        """Clears the counters (the mask is kept)."""
        self.total          = 0     # Waveforms tested.
        self.passed         = 0
        self.failed         = 0
        self.skipped        = 0     # Waveforms that could not be compared (not counted in total).
        self.last_result    = None
        self.first_failure  = None  # MaskResult of the first failed waveform.
        self.first_failure_number = 0  # Its number (1 = first waveform tested).
        self.failed_waveform = None # Last waveform that failed.

    def set_mask(self, mask):
        self.mask = mask
        self.reset()

    def set_reference(self, waveform, channel, **tolerances):
        """Builds the mask from a reference waveform (see build_mask) and clears the counters."""
        self.set_mask(build_mask(waveform, channel, **tolerances))
        return self.mask

    @property
    def failure_rate(self):
        """Failed/tested (0..1)."""
        return self.failed/self.total if self.total else 0.0

    @property
    def stop_requested(self):
        """True when stop on fail is set and the last tested waveform failed."""
        r = self.last_result
        return bool(self.stop_on_fail and r is not None and r.tested and not r.passed)

    def test(self, waveform):
        result = check_mask(self.mask, waveform)
        if self.mask is None:
            return result
        if not result.tested:
            self.skipped += 1
            # A skipped waveform must not keep (or raise) a stop request.
            self.last_result = result
            return result
        self.total += 1
        if result.passed:
            self.passed += 1
        else:
            self.failed += 1
            self.failed_waveform = waveform
            if self.first_failure is None:
                self.first_failure        = result
                self.first_failure_number = self.total
        self.last_result = result
        return result
