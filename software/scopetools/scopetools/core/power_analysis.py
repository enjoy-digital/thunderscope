#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Power analysis from a voltage channel and a current channel.

Average power, RMS values and power factor only mean something over an integer number of periods: the
analysis finds the periods of the voltage (else of the current) and computes over the largest whole
number of them, with the ends of the window interpolated between samples. When no period is found
(DC, less than one period, noise) the whole capture is used and the result says so (`periodic`).
"""

import math
from dataclasses import dataclass
from typing import Optional

import numpy as np

# Result -------------------------------------------------------------------------------------------

@dataclass
class PowerResult:
    """Power measurements. All zero with valid=False when there is nothing to analyze (see note)."""
    valid:        bool  = False
    p_avg_w:      float = 0.0   # Average (real, active) power P = mean(v*i), watts. Negative: power flows back.
    s_va:         float = 0.0   # Apparent power S = Vrms*Irms, volt-amperes.
    q_var:        float = 0.0   # Non-active power sqrt(S^2 - P^2), var (>= 0; reactive power for sine waves).
    power_factor: float = 0.0   # P/S, -1..1 (0 when S is 0).
    phase_deg:    Optional[float] = None  # Phase of the voltage fundamental from the current one, degrees
                                          # (> 0: the current lags). None when not periodic.
    v_rms:        float = 0.0   # Volts.
    i_rms:        float = 0.0   # Amperes.
    v_mean:       float = 0.0   # Volts (DC part).
    i_mean:       float = 0.0   # Amperes (DC part).
    p_max_w:      float = 0.0   # Maximum of the instantaneous power over the capture, watts.
    p_min_w:      float = 0.0   # Minimum of the instantaneous power over the capture, watts.
    energy_j:     float = 0.0   # Integral of the instantaneous power over the whole capture, joules.
    duration_s:   float = 0.0   # Duration of the capture, seconds.
    periodic:     bool  = False # True: P, S, Q, PF, RMS and means are over `periods` whole periods.
    periods:      int   = 0     # Whole periods used (0 when not periodic).
    frequency_hz: float = 0.0   # Frequency of the reference (0 when not periodic).
    window_s:     float = 0.0   # Duration the measurements are computed over, seconds.
    reference:    str   = ""    # "voltage" or "current": signal the periods were found on.
    note:         str   = ""    # Why the result is limited ("not periodic: whole capture", "CH2 clipped"...).

# Periods ------------------------------------------------------------------------------------------

MAX_PERIOD_SPREAD = 0.15   # Relative standard deviation of the periods above which the signal is not periodic.

def find_periods(x):
    """Rising crossings of the middle level of a signal, with hysteresis and sub-sample position.

    Returns the positions of the crossings (float sample indexes, increasing) when the signal is
    periodic: at least two crossings (one whole period), regularly spaced (noise crosses its middle
    level at irregular intervals and is rejected). Else None.
    """
    x = np.asarray(x, dtype=np.float64)
    if len(x) < 4:
        return None
    lo, hi = float(x.min()), float(x.max())
    if hi <= lo:
        return None
    mid  = (hi + lo)/2
    hyst = 0.1*(hi - lo)
    # State machine in vector form: among the samples outside of the hysteresis band, a rising
    # crossing is a sample above the band that follows a sample below it.
    state = np.where(x > mid + hyst, 1, np.where(x < mid - hyst, -1, 0))
    known = np.flatnonzero(state)
    if len(known) < 2:
        return None
    s      = state[known]
    rising = (s[:-1] < 0) & (s[1:] > 0)
    below, above = known[:-1][rising], known[1:][rising]   # Last sample under the band, first sample over it.
    if len(above) < 2:
        return None
    # Crossing of the middle level itself: the last one between the two samples, interpolated.
    cross = np.flatnonzero((x[:-1] < mid) & (x[1:] >= mid))
    k     = cross[np.searchsorted(cross, above, side="left") - 1]
    k     = np.maximum(k, below)
    pos   = k + (mid - x[k])/(x[k + 1] - x[k])
    periods = np.diff(pos)
    if len(periods) >= 2 and np.std(periods) > MAX_PERIOD_SPREAD*np.mean(periods):
        return None
    return pos


def _window_mean(y, a, b):
    """Mean of a sampled signal (linear between samples) from position a to b (float sample indexes)."""
    ia, ib = int(math.ceil(a)), int(math.floor(b))
    ya, yb = np.interp([a, b], [ia - 1, ia, ib, ib + 1], [y[max(ia - 1, 0)], y[ia], y[ib], y[min(ib + 1, len(y) - 1)]])
    inner  = y[ia:ib + 1]
    # Trapezoids: whole samples, then the two partial intervals at the ends.
    area   = float(np.sum(inner)) - (inner[0] + inner[-1])/2 + (ya + inner[0])*(ia - a)/2 + (inner[-1] + yb)*(b - ib)/2
    return float(area/(b - a))

# Analysis -----------------------------------------------------------------------------------------

def instantaneous_power(v, i):
    """Instantaneous power p(t) = v(t)*i(t), watts (arrays of volts and amperes, same sample rate)."""
    n = min(len(v), len(i))
    return np.asarray(v[:n], dtype=np.float64)*np.asarray(i[:n], dtype=np.float64)


def analyze_power(v, i, sample_rate):
    """Power measurements from the voltage (volts) and the current (amperes) sampled at sample_rate (Hz).

    Returns a PowerResult. Cost: a few passes over the arrays (about 1ms for 10k samples).
    """
    n = min(len(v), len(i))
    if n < 4 or sample_rate <= 0:
        return PowerResult(note="not enough samples")
    v = np.asarray(v[:n], dtype=np.float64)
    i = np.asarray(i[:n], dtype=np.float64)
    p = v*i
    r = PowerResult(valid=True, duration_s=n/sample_rate)
    r.p_max_w  = float(p.max())
    r.p_min_w  = float(p.min())
    r.energy_j = float(p.sum())/sample_rate

    # Window: whole periods of the voltage, else of the current (DC supply with a pulsed load).
    pos = find_periods(v)
    r.reference = "voltage"
    if pos is None:
        pos = find_periods(i)
        r.reference = "current"
    if pos is None:
        r.reference = ""
        r.note      = "not periodic: whole capture"
        a, b        = 0.0, float(n - 1)
    else:
        a, b           = float(pos[0]), float(pos[-1])
        r.periodic     = True
        r.periods      = len(pos) - 1
        r.frequency_hz = r.periods*sample_rate/(b - a)
    r.window_s = (b - a)/sample_rate

    r.v_mean  = _window_mean(v, a, b)
    r.i_mean  = _window_mean(i, a, b)
    r.v_rms   = math.sqrt(_window_mean(v*v, a, b))
    r.i_rms   = math.sqrt(_window_mean(i*i, a, b))
    r.p_avg_w = _window_mean(p, a, b)
    r.s_va    = r.v_rms*r.i_rms
    r.q_var   = math.sqrt(max(r.s_va**2 - r.p_avg_w**2, 0.0))
    if r.s_va > 0:
        r.power_factor = min(max(r.p_avg_w/r.s_va, -1.0), 1.0)

    if r.periodic:
        # Phase between the fundamentals (correlation with one turn per period over the window).
        turn = np.exp(-2j*np.pi*r.periods*(np.arange(n) - a)/(b - a))
        v1 = complex(_window_mean((v*turn).real, a, b), _window_mean((v*turn).imag, a, b))
        i1 = complex(_window_mean((i*turn).real, a, b), _window_mean((i*turn).imag, a, b))
        # (A fundamental under 0.1% of the RMS value has no usable phase.)
        if abs(v1) > 1e-3*r.v_rms and abs(i1) > 1e-3*r.i_rms:
            r.phase_deg = (math.degrees(np.angle(v1) - np.angle(i1)) + 180.0) % 360.0 - 180.0
    return r


def analyze_waveform(waveform, v_channel, i_channel, scale_a_per_v=1.0):
    """Power measurements from two channels of a waveform.

    The current is the voltage of i_channel times scale_a_per_v (amperes per volt: 1/R for a shunt of
    R ohms, the sensitivity of a current probe). Peak-detect waveforms (min/max pairs) are refused.
    """
    if waveform is None or v_channel not in waveform.raw_data or i_channel not in waveform.raw_data:
        return PowerResult(note="channel not captured")
    if waveform.mode == "peak":
        return PowerResult(note="not in peak detect mode")
    r = analyze_power(waveform.voltage(v_channel), waveform.voltage(i_channel)*scale_a_per_v, waveform.sample_rate)
    clipped = [f"CH{ch + 1}" for ch in dict.fromkeys((v_channel, i_channel)) if waveform.clipped(ch)]
    if clipped:
        r.note = (r.note + "; " if r.note else "") + " and ".join(clipped) + " clipped"
    return r
