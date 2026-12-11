#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
import dearpygui.dearpygui as dpg

from scopetools.core.filters import DigitalFilter

# Filter Panel -------------------------------------------------------------------------------------

FILTER_TYPES = ["Low-pass", "High-pass", "Band-pass", "Band-stop"]
FILTER_TYPE_MAP = {
    "Low-pass":  "lowpass",
    "High-pass": "highpass",
    "Band-pass": "bandpass",
    "Band-stop": "bandstop",
}

class FilterPanel:
    """Digital filter configuration panel."""
    def __init__(self):
        self.filter = DigitalFilter()

    def create(self, width=220, height=160):
        with dpg.child_window(width=width, height=height):
            dpg.add_text("Filter", color=(100, 180, 255))
            dpg.add_separator()

            dpg.add_checkbox(label="Enable", tag="flt_enable",
                             callback=self._on_enable)

            dpg.add_combo(
                FILTER_TYPES,
                default_value="Low-pass",
                label="Type",
                tag="flt_type",
                callback=self._on_type,
                width=90,
            )

            dpg.add_input_float(
                label="Cutoff (MHz)",
                default_value=1.0,
                tag="flt_cutoff",
                callback=self._on_cutoff,
                width=80,
                min_value=0.001,
                step=0.1,
            )

            dpg.add_input_float(
                label="High (MHz)",
                default_value=10.0,
                tag="flt_cutoff_high",
                callback=self._on_cutoff_high,
                width=80,
                min_value=0.001,
                step=0.1,
            )

    def _on_enable(self, sender, value):
        self.filter.enabled = value

    def _on_type(self, sender, value):
        self.filter.filter_type = FILTER_TYPE_MAP.get(value, "lowpass")

    def _on_cutoff(self, sender, value):
        self.filter.cutoff_low = value * 1e6

    def _on_cutoff_high(self, sender, value):
        self.filter.cutoff_high = value * 1e6

    def apply(self, waveform):
        """Apply filter to waveform voltage data (modifies display, not raw data).

        Returns:
            Dict {ch: filtered_voltage} or None if filter disabled.
        """
        if not self.filter.enabled or waveform is None:
            return None

        filtered = {}
        for ch in waveform.channel_list:
            v = waveform.voltage(ch)
            filtered[ch] = self.filter.apply(v, waveform.sample_rate)
        return filtered
