#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import math
from collections import deque
from dataclasses import dataclass
from typing import Optional

# Measurement Alerts -------------------------------------------------------------------------------

# Limit tests on the measurements of Waveform.measure(ch): "CH1 Vpp > 1.2", "CH2 Freq outside
# [0.99e6, 1.01e6]"... An alert becomes active when its condition was true for `hold` consecutive
# evaluations, and inactive when the value came back inside the limits by more than `hysteresis`
# for `hold` consecutive evaluations: a value sitting on a limit does not make it flicker.

CONDITIONS = [">", "<", "outside", "inside"]

@dataclass
class AlertRule:
    """One limit test. Limits and hysteresis in the unit of the measurement (V, Hz, s, %).

    ">":       value > high.          "<":      value < low.
    "outside": value < low or > high. "inside": low <= value <= high.
    A measurement that Waveform.measure() could not make is 0 (e.g. Freq without signal) and is
    tested as such: "Freq outside [a, b]" fires when the signal is lost."""
    channel:    int   = 0
    parameter:  str   = "Vpp"
    condition:  str   = ">"
    low:        float = 0.0
    high:       float = 0.0
    hysteresis: float = 0.0
    hold:       int   = 1
    # State.
    active:            bool  = False
    count:             int   = 0     # Number of times the alert became active.
    last_trigger_time: Optional[float] = None  # Timestamp of the waveform that activated it last (s, epoch).
    last_value:        Optional[float] = None
    _streak:           int   = 0     # Consecutive evaluations asking for a change of state.

    @property
    def name(self):
        if self.condition == ">":
            limits = f"{self.high:g}"
        elif self.condition == "<":
            limits = f"{self.low:g}"
        else:
            limits = f"[{self.low:g}, {self.high:g}]"
        return f"CH{self.channel + 1} {self.parameter} {self.condition} {limits}"

    def violated(self, value):
        """Condition of the alert on a value."""
        if self.condition == ">":
            return value > self.high
        if self.condition == "<":
            return value < self.low
        inside = self.low <= value <= self.high
        return inside if self.condition == "inside" else not inside

    def cleared(self, value):
        """Value back on the good side of the limits by more than the hysteresis."""
        h = abs(self.hysteresis)
        if self.condition == ">":
            return value < self.high - h or (h == 0 and value <= self.high)
        if self.condition == "<":
            return value > self.low + h or (h == 0 and value >= self.low)
        if self.condition == "outside":
            if h == 0:
                return self.low <= value <= self.high
            return self.low + h < value < self.high - h
        return value < self.low - h or value > self.high + h

    def evaluate(self, value, timestamp=None):
        """Takes a new value; returns True when the alert becomes active with it."""
        if value is None or not math.isfinite(value):
            return False # No value: the state is kept.
        self.last_value = float(value)
        change = self.cleared(value) if self.active else self.violated(value)
        self._streak = self._streak + 1 if change else 0
        if self._streak < max(int(self.hold), 1):
            return False
        self._streak = 0
        self.active  = not self.active
        if self.active:
            self.count += 1
            self.last_trigger_time = timestamp
        return self.active

    def reset(self):
        self.active, self.count, self.last_trigger_time, self.last_value, self._streak = False, 0, None, None, 0


@dataclass
class AlertEvent:
    """An alert that became active."""
    rule:      AlertRule
    value:     float
    timestamp: Optional[float]  # Timestamp of the waveform (s, epoch).

    @property
    def message(self):
        return f"{self.rule.name}: {self.value:g}"


class AlertMonitor:
    """Set of alert rules evaluated on waveforms."""
    def __init__(self, history=50):
        self.rules   = []
        self.events  = deque(maxlen=history)  # Last AlertEvent.
        self.checked = 0                      # Waveforms evaluated.

    def add(self, channel=0, parameter="Vpp", condition=">", low=0.0, high=0.0, hysteresis=0.0, hold=1):
        """Adds a rule and returns it. For ">" the limit is high, for "<" it is low."""
        if condition not in CONDITIONS:
            raise ValueError(f"unknown condition {condition!r}")
        if condition in ("outside", "inside") and low > high:
            low, high = high, low
        rule = AlertRule(channel=channel, parameter=parameter, condition=condition, low=float(low), high=float(high),
            hysteresis=abs(float(hysteresis)), hold=max(int(hold), 1))
        self.rules.append(rule)
        return rule

    def clear(self):
        """Removes the rules and the events."""
        self.rules.clear()
        self.events.clear()
        self.checked = 0

    def reset(self):
        """Clears the states, counts and events (the rules are kept)."""
        for rule in self.rules:
            rule.reset()
        self.events.clear()
        self.checked = 0

    @property
    def active(self):
        """Rules currently active."""
        return [rule for rule in self.rules if rule.active]

    @property
    def total_count(self):
        return sum(rule.count for rule in self.rules)

    def check(self, waveform, measurements=None):
        """Evaluates the rules on a waveform; returns the list of AlertEvent newly active.

        measurements: {ch: dict of Waveform.measure(ch)} already computed (else computed here, once
        per channel used). Rules on a channel that is not in the waveform keep their state."""
        if waveform is None or not self.rules:
            return []
        cache = dict(measurements) if measurements else {}
        fired = []
        self.checked += 1
        for rule in self.rules:
            if rule.channel not in waveform.raw_data:
                continue
            if rule.channel not in cache:
                cache[rule.channel] = waveform.measure(rule.channel)
            value = cache[rule.channel].get(rule.parameter)
            if rule.evaluate(value, waveform.timestamp):
                event = AlertEvent(rule=rule, value=float(value), timestamp=waveform.timestamp)
                self.events.append(event)
                fired.append(event)
        return fired
