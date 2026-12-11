#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

from collections import deque
from dataclasses import dataclass
from typing import Optional

import numpy as np

# Anomaly Detection --------------------------------------------------------------------------------

# Learns what the signal normally looks like (mean and standard deviation of each point of the
# record, the records being aligned on the trigger) from the first waveforms, then flags the
# waveforms with points too far from it to be noise.
#
# The threshold is in "sigma" of a normal distribution whatever the number of waveforms learned:
# the deviation of a point is a Student t (the standard deviation is itself an estimate), converted
# to the normal deviate of the same probability. Without this, a reference learned on a few tens of
# waveforms gives false alarms at 5-6 sigma on records of thousands of points.

MIN_LEARN = 8

@dataclass
class AnomalyResult:
    """Check of one waveform.

    status: "learning" (added to the reference), "ok", "anomaly", "skipped" (see reason)."""
    status:      str   = "skipped"
    reason:      str   = ""
    score:       float = 0.0   # Largest deviation of a point (equivalent sigma).
    n_points:    int   = 0     # Points beyond the threshold.
    index:       int   = -1    # Sample of the largest deviation (in the waveform).
    time_s:      Optional[float] = None  # Its time from the trigger (first sample if not triggered).
    deviation_v: float = 0.0   # Its distance from the mean (V, signed).

    @property
    def is_anomaly(self):
        return self.status == "anomaly"


@dataclass
class AnomalyRecord:
    """An anomalous waveform kept for inspection."""
    waveform: object
    result:   AnomalyResult
    number:   int            # Number of the waveform since the reference was learned (1 = first).


def student_to_sigma(t, dof):
    """Normal deviate with the same tail probability as |t| of a Student distribution (Wallace 1959).

    Exact for dof -> infinity, within about 1% for dof >= 7 over the range of use (up to 10 sigma)."""
    t = np.abs(np.asarray(t, dtype=np.float64))
    return np.sqrt(dof*np.log1p(t*t/dof))*(8.0*dof + 1.0)/(8.0*dof + 3.0)


class AnomalyDetector:
    """Reference (mean/standard deviation per point) of a channel and detection.

    channel:    channel watched.
    n_learn:    waveforms used to learn the reference (at least MIN_LEARN). With few of them the
                standard deviations are poorly known and a larger deviation is needed to reach the
                threshold: 6 sigma is reached at 7.3 standard deviations with 64, 8.3 with 32.
    threshold:  deviation of a point flagged as abnormal (equivalent sigma). 6 sigma: one false
                point in 5e8 with gaussian noise, so less than one false alarm in 50000 records of
                10000 points.
    min_points: consecutive points beyond the threshold, on the same side, to flag the waveform.
    time_tolerance: samples (0: none). A point is compared with the reference at its position and
                at the positions within this distance, and flagged only if abnormal against all of
                them: an edge that moves by a sample is not an anomaly.
    adapt:      keep learning from the normal waveforms after n_learn (follows slow drifts; the
                reference then weighs the last max_learn waveforms).
    keep:       number of anomalous waveforms kept.

    The standard deviation of a point is never taken below half a code of the ADC: a point whose
    learning samples were all the same code is not "infinitely far" from the next code.
    An anomaly present in the waveforms learned becomes part of the reference: learn on a good signal.
    """
    def __init__(self, channel=0, n_learn=64, threshold=6.0, min_points=1, time_tolerance=1, adapt=False, keep=8,
        max_learn=1024):
        self.channel    = channel
        self.n_learn    = max(int(n_learn), MIN_LEARN)
        self.threshold  = float(threshold)
        self.min_points = max(int(min_points), 1)
        self.time_tolerance = max(int(time_tolerance), 0)
        self.adapt      = adapt
        self.max_learn  = max_learn
        self.anomalies  = deque(maxlen=keep)
        self.reset()

    def reset(self):
        """Forgets the reference and the counters: the next waveforms are learned."""
        self._n         = 0     # Waveforms in the reference.
        self._mean      = None  # V per point.
        self._var       = None  # V^2 per point (population variance).
        self._setup     = None
        self._trigger   = None  # Trigger sample of the reference (None: not triggered).
        self._floor     = 0.0
        self.total      = 0     # Waveforms checked after learning.
        self.n_anomalies = 0
        self.skipped    = 0
        self.last_result = None
        self.anomalies.clear()

    # Reference.

    @property
    def learned(self):
        return self._n >= self.n_learn

    @property
    def n_learned(self):
        return self._n

    @property
    def mean(self):
        """Mean of the reference (V per point), None before the first waveform."""
        return self._mean

    @property
    def sigma(self):
        """Standard deviation of the reference (V per point, unbiased, with the half-code floor)."""
        if self._var is None or self._n < 2:
            return None
        return np.sqrt(np.maximum(self._var*self._n/(self._n - 1), self._floor**2))

    @property
    def sample_rate(self):
        """Sample rate of the reference (Sa/s), None before the first waveform."""
        return self._setup[0] if self._setup is not None else None

    @property
    def trigger_index(self):
        """Trigger sample of the reference (None: not triggered, aligned on the first sample)."""
        return self._trigger

    def _setup_of(self, waveform):
        info = waveform.channels[self.channel]
        return (float(waveform.sample_rate), len(waveform.raw_data[self.channel]), waveform.mode,
            float(info.resolution), float(info.offset_v), waveform.trigger_index is not None)

    def _accumulate(self, v):
        # Running mean/variance; exact up to max_learn waveforms, exponential forgetting after.
        self._n = min(self._n + 1, self.max_learn)
        a = 1.0/self._n
        d = v - self._mean
        self._mean = self._mean + a*d
        self._var  = (1.0 - a)*(self._var + a*d*d)

    def _overlap(self, waveform):
        """Slices (reference, waveform) of the points in common once the triggers are aligned."""
        shift = 0 if self._trigger is None else waveform.trigger_index - self._trigger
        n     = len(self._mean)
        r0, r1 = max(0, -shift), min(n, n - shift)
        return slice(r0, r1), slice(r0 + shift, r1 + shift)

    # Check.

    def check(self, waveform):
        result = self._check(waveform)
        if result.status == "skipped":
            self.skipped += 1
        self.last_result = result
        return result

    def _check(self, waveform):
        if waveform is None or self.channel not in waveform.raw_data:
            return AnomalyResult(reason=f"no CH{self.channel + 1}")
        v = waveform.voltage(self.channel)
        if len(v) < 2:
            return AnomalyResult(reason="no samples")
        setup = self._setup_of(waveform)

        if not self.learned:
            if setup != self._setup:
                # First waveform, or the setup changed while learning: start again from this one.
                self.reset()
                self._setup   = setup
                self._trigger = waveform.trigger_index
                self._floor   = 0.5*abs(waveform.channels[self.channel].resolution)
                self._mean    = np.zeros(len(v))
                self._var     = np.zeros(len(v))
            if self._trigger is not None and waveform.trigger_index != self._trigger:
                return AnomalyResult(reason="trigger position changed while learning")
            self._accumulate(v)
            return AnomalyResult(status="learning")

        if setup != self._setup:
            changed = "trigger" if setup[:5] == self._setup[:5] else "setup"
            return AnomalyResult(reason="not triggered" if changed == "trigger" and self._trigger is not None
                else f"{changed} changed: learn again")
        ref, cur = self._overlap(waveform)
        if ref.stop - ref.start < 2:
            return AnomalyResult(reason="trigger position changed: learn again")

        n   = self._n
        dof = n - 1
        x   = v[cur]
        d   = x - self._mean[ref]
        # Standard error of a new point against a mean of n points.
        se  = np.sqrt(np.maximum(self._var*n/dof, self._floor**2)*(1.0 + 1.0/n))
        z   = student_to_sigma(d/se[ref], dof)
        if self.time_tolerance > 0:
            # A point is abnormal only if it is so against its neighbours in time too: the records
            # are aligned to a whole sample, so an edge sits up to a sample earlier or later than
            # in the reference, and the rare positions may not have been seen while learning.
            # (Only the points that can matter need the comparison: the score is exact above half
            # the threshold.)
            index = np.flatnonzero(z > 0.5*self.threshold)
            step  = 2 if waveform.mode == "peak" else 1   # Min with min, max with max.
            for s in range(-self.time_tolerance*step, self.time_tolerance*step + 1, step):
                if s:
                    j = index + ref.start + s
                    known = (j >= 0) & (j < len(self._mean))
                    j = np.clip(j, 0, len(self._mean) - 1)
                    # At the ends of the record a neighbour is missing: the point cannot be judged.
                    zs = np.where(known, student_to_sigma((x[index] - self._mean[j])/se[j], dof), 0.0)
                    z[index] = np.minimum(z[index], zs)
        beyond = z > self.threshold
        if self.min_points > 1 and beyond.any():
            beyond = _runs(beyond & (d > 0), self.min_points) | _runs(beyond & (d < 0), self.min_points)
        self.total += 1
        worst = int(np.argmax(np.where(beyond, z, 0.0))) if beyond.any() else int(np.argmax(z))
        index = worst + cur.start
        origin = waveform.trigger_time if self._trigger is not None else 0.0
        result = AnomalyResult(
            status      = "anomaly" if beyond.any() else "ok",
            score       = float(z[worst]),
            n_points    = int(np.count_nonzero(beyond)),
            index       = index,
            time_s      = index/waveform.sample_rate - origin,
            deviation_v = float(d[worst]),
        )
        if result.is_anomaly:
            self.n_anomalies += 1
            self.anomalies.append(AnomalyRecord(waveform=waveform, result=result, number=self.total))
        elif self.adapt and cur.start == ref.start:
            self._accumulate(v)
        return result


def _runs(flags, length):
    """Points that belong to a run of at least `length` consecutive True."""
    if length <= 1:
        return flags
    c = np.concatenate(([0], np.cumsum(flags)))
    full  = (c[length:] - c[:-length]) == length     # Windows of `length` points all True (by start).
    marks = np.zeros(len(flags) + 1, dtype=np.int64)
    start = np.flatnonzero(full)
    np.add.at(marks, start, 1)
    np.add.at(marks, start + length, -1)
    return np.cumsum(marks[:-1]) > 0
