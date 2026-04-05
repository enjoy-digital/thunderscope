#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
from dataclasses import dataclass

# Waveform Search ----------------------------------------------------------------------------------

@dataclass
class SearchEvent:
    """A found event in the waveform."""
    sample_idx: int          # Sample index.
    timestamp:  float        # Time in seconds.
    event_type: str          # "rising_edge", "falling_edge", "pulse", "runt", "zone".
    value:      float = 0.0  # Associated value (voltage, width, etc.).

    def __repr__(self):
        return f"[{self.timestamp*1e6:.2f}us] {self.event_type} val={self.value:.4f}"


def search_edges(voltage, sample_rate, threshold, slope="rising"):
    """Find all edge crossings."""
    events = []
    for i in range(len(voltage) - 1):
        if slope in ("rising", "both"):
            if voltage[i] < threshold and voltage[i + 1] >= threshold:
                events.append(SearchEvent(
                    sample_idx=i, timestamp=i / sample_rate,
                    event_type="rising_edge", value=float(voltage[i + 1])))
        if slope in ("falling", "both"):
            if voltage[i] >= threshold and voltage[i + 1] < threshold:
                events.append(SearchEvent(
                    sample_idx=i, timestamp=i / sample_rate,
                    event_type="falling_edge", value=float(voltage[i + 1])))
    return events


def search_pulses(voltage, sample_rate, threshold, min_width=0, max_width=float("inf")):
    """Find all pulses matching width criteria."""
    events = []
    above = voltage >= threshold
    i = 0
    while i < len(voltage) - 1:
        if not above[i] and above[i + 1]:
            start = i + 1
            j = start
            while j < len(voltage) and above[j]:
                j += 1
            width_s = (j - start) / sample_rate
            if min_width <= width_s <= max_width:
                events.append(SearchEvent(
                    sample_idx=start, timestamp=start / sample_rate,
                    event_type="pulse", value=width_s))
            i = j
        else:
            i += 1
    return events


def search_runts(voltage, sample_rate, low_threshold, high_threshold):
    """Find runt pulses (cross low threshold but not high threshold)."""
    events = []
    i = 0
    while i < len(voltage) - 1:
        if voltage[i] < low_threshold and voltage[i + 1] >= low_threshold:
            start = i + 1
            j = start
            reached_high = False
            while j < len(voltage) and voltage[j] >= low_threshold:
                if voltage[j] >= high_threshold:
                    reached_high = True
                    break
                j += 1
            if not reached_high and j > start:
                peak = float(np.max(voltage[start:j]))
                events.append(SearchEvent(
                    sample_idx=start, timestamp=start / sample_rate,
                    event_type="runt", value=peak))
            i = j if j > i else i + 1
        else:
            i += 1
    return events


def search_zone(voltage, time_axis, t_start, t_end, v_low, v_high, mode="enter"):
    """Find events where signal enters or exits a graphical zone.

    Args:
        mode: "enter" = signal enters zone, "exit" = signal exits zone.
    """
    events = []
    in_zone = np.zeros(len(voltage), dtype=bool)
    mask = (time_axis >= t_start) & (time_axis <= t_end)
    in_zone[mask] = (voltage[mask] >= v_low) & (voltage[mask] <= v_high)

    for i in range(len(in_zone) - 1):
        if mode == "enter" and not in_zone[i] and in_zone[i + 1]:
            events.append(SearchEvent(
                sample_idx=i + 1, timestamp=time_axis[i + 1],
                event_type="zone_enter", value=float(voltage[i + 1])))
        elif mode == "exit" and in_zone[i] and not in_zone[i + 1]:
            events.append(SearchEvent(
                sample_idx=i + 1, timestamp=time_axis[i + 1],
                event_type="zone_exit", value=float(voltage[i + 1])))
    return events
