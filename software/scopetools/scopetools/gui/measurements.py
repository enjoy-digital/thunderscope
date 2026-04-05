#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
import dearpygui.dearpygui as dpg

# Measurements Panel -------------------------------------------------------------------------------

# Available measurement types.
VOLTAGE_MEASUREMENTS = ["Vmax", "Vmin", "Vpp", "Vtop", "Vbase", "Vamp", "Vmean", "Vrms", "Overshoot", "Preshoot"]
TIME_MEASUREMENTS    = ["Freq", "Period", "Rise", "Fall", "+Width", "-Width", "Duty"]
ALL_MEASUREMENTS     = VOLTAGE_MEASUREMENTS + TIME_MEASUREMENTS

# Default displayed measurements.
DEFAULT_DISPLAY = ["Vpp", "Vrms", "Freq", "Duty"]

def _format_measurement(key, value):
    """Format a measurement value for display."""
    if value is None or value == 0:
        return "---"
    if key in ("Freq",):
        if value >= 1e6:
            return f"{value/1e6:.2f}MHz"
        elif value >= 1e3:
            return f"{value/1e3:.2f}kHz"
        return f"{value:.1f}Hz"
    elif key in ("Period", "Rise", "Fall", "+Width", "-Width"):
        if value >= 1e-3:
            return f"{value*1e3:.3f}ms"
        elif value >= 1e-6:
            return f"{value*1e6:.3f}us"
        return f"{value*1e9:.1f}ns"
    elif key in ("Duty", "Overshoot", "Preshoot"):
        return f"{value:.1f}%"
    else:
        # Voltage.
        if abs(value) >= 1.0:
            return f"{value:.3f}V"
        return f"{value*1e3:.2f}mV"

class MeasurementsPanel:
    """Extended auto-measurements display panel."""
    def __init__(self, channel_colors):
        self.channel_colors = channel_colors
        self.displayed = list(DEFAULT_DISPLAY)

    def create(self, width=400, height=160):
        with dpg.child_window(width=width, height=height, tag="meas_panel"):
            dpg.add_text("Measurements", color=(100, 180, 255))
            dpg.add_separator()

            # Measurement selector.
            dpg.add_combo(
                ALL_MEASUREMENTS,
                default_value="Vpp",
                label="Add",
                tag="meas_add",
                width=80,
            )
            with dpg.group(horizontal=True):
                dpg.add_button(label="+", callback=self._on_add, width=30)
                dpg.add_button(label="Reset", callback=self._on_reset, width=50)

            dpg.add_separator()

            # Per-channel measurement display.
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

    def update(self, waveform):
        """Compute and display measurements for each active channel."""
        if waveform is None:
            return

        for ch in range(4):
            tag = f"meas_ch{ch}"
            if ch not in waveform.raw_data:
                dpg.set_value(tag, f"CH{ch + 1}: ---")
                continue

            measurements = waveform.measure(ch)
            parts = []
            for key in self.displayed:
                val = measurements.get(key, 0)
                parts.append(f"{key}={_format_measurement(key, val)}")

            text = f"CH{ch + 1}: " + "  ".join(parts)
            dpg.set_value(tag, text)
