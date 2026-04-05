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

PROBE_OPTIONS = ["1x", "10x", "100x"]
PROBE_VALUES  = {"1x": 1.0, "10x": 10.0, "100x": 100.0}

class ChannelPanel:
    """Per-channel control panel with probe compensation."""
    def __init__(self, ch, color, on_changed_callback):
        self.ch = ch
        self.color = color
        self.on_changed = on_changed_callback
        self.enabled = (ch == 0)
        self.range_v = 10.0
        self.coupling = "dc"
        self.bwl = "full"
        self.offset = 0.0
        self.probe = 1.0  # Probe attenuation factor.

    @property
    def effective_range(self):
        """Range adjusted for probe attenuation."""
        return self.range_v * self.probe

    def create(self, width=195, height=160):
        with dpg.child_window(width=width, height=height, tag=f"ch_panel_{self.ch}"):
            dpg.add_text(f"CH {self.ch + 1}", color=self.color)
            dpg.add_separator()

            cb = dpg.add_checkbox(
                label="Enable", default_value=self.enabled,
                tag=f"ch{self.ch}_enable", callback=self._on_enable)
            with dpg.tooltip(cb):
                dpg.add_text("Enable/disable this channel")

            with dpg.group(horizontal=True):
                r = dpg.add_combo(
                    RANGE_OPTIONS, default_value="10V", label="",
                    tag=f"ch{self.ch}_range", callback=self._on_range, width=65)
                with dpg.tooltip(r):
                    dpg.add_text("Voltage range (full-scale)")

                p = dpg.add_combo(
                    PROBE_OPTIONS, default_value="1x", label="",
                    tag=f"ch{self.ch}_probe", callback=self._on_probe, width=50)
                with dpg.tooltip(p):
                    dpg.add_text("Probe attenuation (1x/10x/100x)")

            with dpg.group(horizontal=True):
                c = dpg.add_combo(
                    ["DC", "AC"], default_value="DC", label="",
                    tag=f"ch{self.ch}_coupling", callback=self._on_coupling, width=45)
                with dpg.tooltip(c):
                    dpg.add_text("Input coupling: DC (all signals) or AC (blocks DC offset)")

                b = dpg.add_combo(
                    ["Full", "20MHz"], default_value="Full", label="",
                    tag=f"ch{self.ch}_bwl", callback=self._on_bwl, width=60)
                with dpg.tooltip(b):
                    dpg.add_text("Bandwidth limit: Full or 20MHz (reduces HF noise)")

            o = dpg.add_slider_float(
                label="Pos", default_value=0.0, min_value=-5.0, max_value=5.0,
                tag=f"ch{self.ch}_offset", callback=self._on_offset, width=80)
            with dpg.tooltip(o):
                dpg.add_text("Vertical position offset (V)")

    def _on_enable(self, sender, value):
        self.enabled = value
        self.on_changed()

    def _on_range(self, sender, value):
        self.range_v = RANGE_VALUES.get(value, 10.0)
        self.on_changed()

    def _on_probe(self, sender, value):
        self.probe = PROBE_VALUES.get(value, 1.0)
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
