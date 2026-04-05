#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
import dearpygui.dearpygui as dpg

# Measurements Panel -------------------------------------------------------------------------------

VOLTAGE_MEASUREMENTS = ["Vmax", "Vmin", "Vpp", "Vtop", "Vbase", "Vamp", "Vmean", "Vrms", "Overshoot", "Preshoot"]
TIME_MEASUREMENTS    = ["Freq", "Period", "Rise", "Fall", "+Width", "-Width", "Duty"]
ALL_MEASUREMENTS     = VOLTAGE_MEASUREMENTS + TIME_MEASUREMENTS

DEFAULT_DISPLAY = ["Vpp", "Vrms", "Freq", "Duty"]

def _format_value(key, value):
    """Format a measurement value for display."""
    if value is None or value == 0:
        return "---"
    if key in ("Freq",):
        if value >= 1e6:   return f"{value/1e6:.2f}MHz"
        if value >= 1e3:   return f"{value/1e3:.2f}kHz"
        return f"{value:.1f}Hz"
    if key in ("Period", "Rise", "Fall", "+Width", "-Width"):
        if value >= 1e-3:  return f"{value*1e3:.3f}ms"
        if value >= 1e-6:  return f"{value*1e6:.3f}us"
        return f"{value*1e9:.1f}ns"
    if key in ("Duty", "Overshoot", "Preshoot"):
        return f"{value:.1f}%"
    # Voltage.
    if abs(value) >= 1.0:  return f"{value:.3f}V"
    return f"{value*1e3:.1f}mV"

class MeasurementsPanel:
    """Extended auto-measurements with statistics (current/mean/min/max over captures)."""
    def __init__(self, channel_colors):
        self.channel_colors = channel_colors
        self.displayed = list(DEFAULT_DISPLAY)
        self.show_stats = False
        # Statistics accumulators: {ch: {key: [values]}}
        self._stats = {ch: {} for ch in range(4)}
        self._stats_depth = 64  # Keep last N values.

    def create(self, width=400, height=160):
        with dpg.child_window(width=width, height=height, tag="meas_panel"):
            with dpg.group(horizontal=True):
                dpg.add_text("Measurements", color=(100, 180, 255))
                dpg.add_spacer(width=10)
                dpg.add_checkbox(label="Stats", tag="meas_stats",
                                 callback=self._on_stats)

            dpg.add_separator()

            with dpg.group(horizontal=True):
                dpg.add_combo(
                    ALL_MEASUREMENTS,
                    default_value="Vpp",
                    tag="meas_add",
                    width=80,
                )
                dpg.add_button(label="+",     callback=self._on_add, width=25)
                dpg.add_button(label="Reset",  callback=self._on_reset, width=45)
                dpg.add_button(label="Clear",  callback=self._on_clear_stats, width=45)

            dpg.add_separator()

            for ch in range(4):
                dpg.add_text(
                    f"CH{ch + 1}: ---",
                    tag=f"meas_ch{ch}",
                    color=self.channel_colors[ch],
                )

    def _on_add(self):
        meas = dpg.get_value("meas_add")
        if meas and meas not in self.displayed:
            self.displayed.append(meas)

    def _on_reset(self):
        self.displayed = list(DEFAULT_DISPLAY)

    def _on_stats(self, sender, value):
        self.show_stats = value

    def _on_clear_stats(self):
        self._stats = {ch: {} for ch in range(4)}

    def update(self, waveform):
        if waveform is None:
            return

        for ch in range(4):
            tag = f"meas_ch{ch}"
            if ch not in waveform.raw_data:
                dpg.set_value(tag, f"CH{ch + 1}: OFF")
                continue

            measurements = waveform.measure(ch)

            # Accumulate statistics.
            for key in self.displayed:
                val = measurements.get(key, 0)
                if key not in self._stats[ch]:
                    self._stats[ch][key] = []
                self._stats[ch][key].append(val)
                if len(self._stats[ch][key]) > self._stats_depth:
                    self._stats[ch][key] = self._stats[ch][key][-self._stats_depth:]

            # Format display.
            parts = []
            for key in self.displayed:
                val = measurements.get(key, 0)
                if self.show_stats and key in self._stats[ch] and len(self._stats[ch][key]) > 1:
                    vals = self._stats[ch][key]
                    mean_v = np.mean(vals)
                    parts.append(f"{key}={_format_value(key, val)}(avg:{_format_value(key, mean_v)})")
                else:
                    parts.append(f"{key}={_format_value(key, val)}")

            dpg.set_value(tag, f"CH{ch + 1}: " + "  ".join(parts))
