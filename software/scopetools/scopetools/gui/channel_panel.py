#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

# Channel Panel ------------------------------------------------------------------------------------

# V/div steps in 1-2-5 sequence (full-scale range = v_div * 8 divs).
VDIV_STEPS = [
    ("5mV",   0.005), ("10mV",  0.010), ("20mV",  0.020),
    ("50mV",  0.050), ("100mV", 0.100), ("200mV", 0.200), ("500mV", 0.500),
    ("1V",    1.0),   ("2V",    2.0),   ("5V",    5.0),
    ("10V",  10.0),   ("20V",  20.0),   ("50V",  50.0),   ("100V", 100.0),
]

# Maps for legacy compatibility.
RANGE_OPTIONS = [label for label, _ in VDIV_STEPS]
RANGE_VALUES = {label: val * 8.0 for label, val in VDIV_STEPS}  # Full-scale = v_div * 8.

PROBE_OPTIONS = ["1x", "10x", "100x"]
PROBE_VALUES  = {"1x": 1.0, "10x": 10.0, "100x": 100.0}

class ChannelPanel:
    """Per-channel control panel with +/- V/div buttons like a real scope."""
    def __init__(self, ch, color, on_changed_callback):
        self.ch = ch
        self.color = color
        self.on_changed = on_changed_callback
        self.enabled = (ch == 0)
        self._vdiv_index = 6   # Default: 500mV/div (range=4V, good for demo signals).
        self.coupling = "dc"
        self.bwl = "full"
        self.offset = 0.0
        self.probe = 1.0

    @property
    def v_div(self):
        return VDIV_STEPS[self._vdiv_index][1]

    @property
    def v_div_label(self):
        return VDIV_STEPS[self._vdiv_index][0]

    @property
    def range_v(self):
        return self.v_div * 8.0

    @property
    def effective_range(self):
        return self.range_v * self.probe

    def create(self, width=195, height=160):
        with dpg.child_window(width=width, height=height, tag=f"ch_panel_{self.ch}"):
            # Header.
            with dpg.group(horizontal=True):
                dpg.add_text(f"CH{self.ch + 1}", color=self.color)
                dpg.add_spacer(width=5)
                cb = dpg.add_checkbox(
                    label="On", default_value=self.enabled,
                    tag=f"ch{self.ch}_enable", callback=self._on_enable)
                with dpg.tooltip(cb):
                    dpg.add_text("Enable/disable channel")

            dpg.add_separator()

            # V/div with +/- buttons.
            with dpg.group(horizontal=True):
                b = dpg.add_button(label="-", callback=self._on_vdiv_down, width=22,
                                   tag=f"ch{self.ch}_vdiv_down")
                with dpg.tooltip(b):
                    dpg.add_text("Decrease V/div (zoom in)")

                dpg.add_text(f"{self.v_div_label}/div",
                             tag=f"ch{self.ch}_vdiv_display",
                             color=(255, 255, 255))

                b = dpg.add_button(label="+", callback=self._on_vdiv_up, width=22,
                                   tag=f"ch{self.ch}_vdiv_up")
                with dpg.tooltip(b):
                    dpg.add_text("Increase V/div (zoom out)")

                dpg.add_spacer(width=3)
                p = dpg.add_combo(
                    PROBE_OPTIONS, default_value="1x", label="",
                    tag=f"ch{self.ch}_probe", callback=self._on_probe, width=42)
                with dpg.tooltip(p):
                    dpg.add_text("Probe attenuation")

            # Coupling + BWL.
            with dpg.group(horizontal=True):
                c = dpg.add_combo(
                    ["DC", "AC"], default_value="DC", label="",
                    tag=f"ch{self.ch}_coupling", callback=self._on_coupling, width=40)
                with dpg.tooltip(c):
                    dpg.add_text("DC: all signals / AC: blocks DC offset")

                b = dpg.add_combo(
                    ["Full", "20MHz"], default_value="Full", label="",
                    tag=f"ch{self.ch}_bwl", callback=self._on_bwl, width=55)
                with dpg.tooltip(b):
                    dpg.add_text("Bandwidth limit")

            # Vertical offset.
            o = dpg.add_slider_float(
                label="Pos", default_value=0.0, min_value=-5.0, max_value=5.0,
                tag=f"ch{self.ch}_offset", callback=self._on_offset, width=80)
            with dpg.tooltip(o):
                dpg.add_text("Vertical position offset (V)")

    def _on_enable(self, sender, value):
        self.enabled = value
        self.on_changed()

    def _on_vdiv_up(self):
        if self._vdiv_index < len(VDIV_STEPS) - 1:
            self._vdiv_index += 1
            self._update_vdiv()

    def _on_vdiv_down(self):
        if self._vdiv_index > 0:
            self._vdiv_index -= 1
            self._update_vdiv()

    def _update_vdiv(self):
        dpg.set_value(f"ch{self.ch}_vdiv_display", f"{self.v_div_label}/div")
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
