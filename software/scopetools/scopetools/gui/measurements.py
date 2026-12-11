#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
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
STATS_DEPTH = 128

def _valid(key, value):
    """False for "not measured": None, NaN, and 0 for the time measurements (Waveform.measure()
    returns 0 when it found no edge/period; 0 is a value for a voltage)."""
    if value is None:
        return False
    try:
        if not np.isfinite(value):
            return False
    except TypeError:
        return False
    return not (key in TIME_MEASUREMENTS and value == 0)

def _fmt(key, value, statistic=False):
    """Format measurement value with proper engineering units ("---": not measured).
    statistic: the value is a statistic (standard deviation...), for which 0 is a value."""
    if not (_valid(key, value) or (statistic and value is not None and np.isfinite(value))):
        return "---"
    if key in ("Freq",):
        if value >= 1e6:   return f"{value/1e6:.2f}M"
        if value >= 1e3:   return f"{value/1e3:.2f}k"
        return f"{value:.1f}"
    if key in ("Period", "Rise", "Fall", "+Width", "-Width"):
        if abs(value) >= 1.0:   return f"{value:.3f}s"
        if abs(value) >= 1e-3:  return f"{value*1e3:.3f}ms"
        if abs(value) >= 1e-6:  return f"{value*1e6:.3f}us"
        return f"{value*1e9:.1f}ns"
    if key in ("Duty", "Overshoot", "Preshoot"):
        return f"{value:.1f}%"
    if abs(value) >= 1.0:  return f"{value:.3f}V"
    return f"{value*1e3:.1f}mV"


class MeasurementsPanel:
    """Professional measurement panel with statistics table.

    Shows Current | Mean | Min | Max | StdDev per measurement.
    """
    def __init__(self, channel_colors):
        self.channel_colors = channel_colors
        self.displayed = list(DEFAULT_DISPLAY)
        self.active_channel = 0  # Channel shown in stats table.
        self.show_table = True
        # Stats: {ch: {key: [values]}}
        self._stats = {ch: {} for ch in range(4)}

    def create(self, width=800, height=160):
        with dpg.child_window(width=width, height=height, tag="meas_panel"):
            with dpg.group(horizontal=True):
                dpg.add_text("Measurements", color=(100, 180, 255))
                dpg.add_spacer(width=8)

                dpg.add_combo(["CH1","CH2","CH3","CH4"], default_value="CH1",
                              tag="meas_ch_select", callback=self._on_ch_select, width=55)
                dpg.add_spacer(width=5)

                dpg.add_combo(ALL_MEASUREMENTS, default_value="Vpp",
                              tag="meas_add", width=70)
                b = dpg.add_button(label="+", callback=self._on_add, width=20)
                with dpg.tooltip(b): dpg.add_text("Add measurement to display")
                b = dpg.add_button(label="Reset", callback=self._on_reset, width=40)
                with dpg.tooltip(b): dpg.add_text("Reset to default measurements")
                b = dpg.add_button(label="Clear Stats", callback=self._on_clear, width=65)
                with dpg.tooltip(b): dpg.add_text("Clear statistics accumulators")

            dpg.add_separator()

            # Statistics table header.
            with dpg.table(tag="meas_table", header_row=True, borders_innerH=True,
                           borders_outerH=True, borders_innerV=True, borders_outerV=True,
                           resizable=True):
                dpg.add_table_column(label="Meas",   width_fixed=True, init_width_or_weight=55)
                dpg.add_table_column(label="Current", width_fixed=True, init_width_or_weight=80)
                dpg.add_table_column(label="Mean",   width_fixed=True, init_width_or_weight=80)
                dpg.add_table_column(label="Min",    width_fixed=True, init_width_or_weight=80)
                dpg.add_table_column(label="Max",    width_fixed=True, init_width_or_weight=80)
                dpg.add_table_column(label="StdDev", width_fixed=True, init_width_or_weight=80)
                dpg.add_table_column(label="Count",  width_fixed=True, init_width_or_weight=50)

                # Pre-create rows for each measurement slot.
                for i in range(6):  # Max 6 visible measurements.
                    with dpg.table_row(tag=f"meas_row_{i}"):
                        for col in range(7):
                            dpg.add_text("---", tag=f"meas_cell_{i}_{col}")

    def _on_ch_select(self, sender, value):
        self.active_channel = int(value[2]) - 1

    def _on_add(self):
        meas = dpg.get_value("meas_add")
        if meas and meas not in self.displayed:
            self.displayed.append(meas)
            if len(self.displayed) > 6:
                self.displayed = self.displayed[-6:]

    def _on_reset(self):
        self.displayed = list(DEFAULT_DISPLAY)

    def _on_clear(self):
        self._stats = {ch: {} for ch in range(4)}

    def update(self, waveform):
        if waveform is None:
            return

        ch = self.active_channel
        if ch not in waveform.raw_data:
            for i in range(6):
                for col in range(7):
                    dpg.set_value(f"meas_cell_{i}_{col}", "---")
            return

        measurements = waveform.measure(ch)
        color = self.channel_colors.get(ch, (200, 200, 200, 255))

        for i in range(6):
            if i < len(self.displayed):
                key = self.displayed[i]
                val = measurements.get(key, 0)

                # Accumulate stats (of the measurements that were made only).
                if key not in self._stats[ch]:
                    self._stats[ch][key] = []
                if _valid(key, val):
                    self._stats[ch][key].append(val)
                if len(self._stats[ch][key]) > STATS_DEPTH:
                    self._stats[ch][key] = self._stats[ch][key][-STATS_DEPTH:]

                vals = self._stats[ch][key]
                count = len(vals)
                mean_v = np.mean(vals) if count > 0 else None
                min_v = np.min(vals) if count > 0 else None
                max_v = np.max(vals) if count > 0 else None
                std_v = np.std(vals) if count > 1 else None

                dpg.set_value(f"meas_cell_{i}_0", key)
                dpg.set_value(f"meas_cell_{i}_1", _fmt(key, val))
                dpg.set_value(f"meas_cell_{i}_2", _fmt(key, mean_v))
                dpg.set_value(f"meas_cell_{i}_3", _fmt(key, min_v))
                dpg.set_value(f"meas_cell_{i}_4", _fmt(key, max_v))
                dpg.set_value(f"meas_cell_{i}_5", _fmt(key, std_v, statistic=True))
                dpg.set_value(f"meas_cell_{i}_6", str(count))

                # Color the cells.
                for col in range(7):
                    dpg.configure_item(f"meas_cell_{i}_{col}", color=color)
            else:
                for col in range(7):
                    dpg.set_value(f"meas_cell_{i}_{col}", "")
