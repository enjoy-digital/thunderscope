#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

# Channel Panel ------------------------------------------------------------------------------------

RANGE_OPTIONS = [
    "5mV", "10mV", "20mV", "50mV", "100mV", "200mV", "500mV",
    "1V", "2V", "5V", "10V", "20V", "50V", "100V",
]

RANGE_VALUES = {
    "5mV": 0.04, "10mV": 0.08, "20mV": 0.16, "50mV": 0.4,
    "100mV": 0.8, "200mV": 1.6, "500mV": 4.0,
    "1V": 8.0, "2V": 16.0, "5V": 40.0, "10V": 80.0,
    "20V": 160.0, "50V": 400.0, "100V": 800.0,
}

class ChannelPanel:
    """Per-channel control panel widget."""
    def __init__(self, ch, color, on_changed_callback):
        self.ch = ch
        self.color = color
        self.on_changed = on_changed_callback
        self.enabled = (ch == 0)  # Only CH0 enabled by default.
        self.range_v = 10.0
        self.coupling = "dc"
        self.bwl = "full"
        self.offset = 0.0

    def create(self, width=195, height=160):
        """Create the channel panel widget."""
        r, g, b, a = self.color
        with dpg.child_window(width=width, height=height, tag=f"ch_panel_{self.ch}"):
            # Channel header with color.
            dpg.add_text(f"CH {self.ch + 1}", color=self.color)
            dpg.add_separator()

            # Enable/Disable.
            dpg.add_checkbox(
                label="Enable",
                default_value=self.enabled,
                tag=f"ch{self.ch}_enable",
                callback=self._on_enable,
            )

            # Range.
            dpg.add_combo(
                RANGE_OPTIONS,
                default_value="10V",
                label="Range",
                tag=f"ch{self.ch}_range",
                callback=self._on_range,
                width=80,
            )

            # Coupling.
            dpg.add_combo(
                ["DC", "AC"],
                default_value="DC",
                label="Coupling",
                tag=f"ch{self.ch}_coupling",
                callback=self._on_coupling,
                width=80,
            )

            # Bandwidth.
            dpg.add_combo(
                ["Full", "20MHz"],
                default_value="Full",
                label="BWL",
                tag=f"ch{self.ch}_bwl",
                callback=self._on_bwl,
                width=80,
            )

            # Vertical offset.
            dpg.add_slider_float(
                label="Offset",
                default_value=0.0,
                min_value=-5.0,
                max_value=5.0,
                tag=f"ch{self.ch}_offset",
                callback=self._on_offset,
                width=80,
            )

    def _on_enable(self, sender, value):
        self.enabled = value
        self.on_changed()

    def _on_range(self, sender, value):
        self.range_v = RANGE_VALUES.get(value, 10.0)
        self.on_changed()

    def _on_coupling(self, sender, value):
        self.coupling = value.lower()
        self.on_changed()

    def _on_bwl(self, sender, value):
        self.bwl = "full" if value == "Full" else "20mhz"
        self.on_changed()

    def _on_offset(self, sender, value):
        self.offset = value
        self.on_changed()
