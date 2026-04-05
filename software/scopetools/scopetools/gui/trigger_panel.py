#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

from scopetools.core.trigger import SoftwareTrigger

# Trigger Panel ------------------------------------------------------------------------------------

class TriggerPanel:
    """Advanced trigger settings panel with edge and pulse width modes."""
    def __init__(self):
        self.trigger = SoftwareTrigger()

    def create(self, width=220, height=160):
        with dpg.child_window(width=width, height=height):
            dpg.add_text("Trigger", color=(100, 180, 255))
            dpg.add_separator()

            dpg.add_combo(
                ["Auto", "Edge", "Pulse Width"],
                default_value="Auto",
                label="Type",
                tag="trig_type",
                callback=self._on_type,
                width=100,
            )

            dpg.add_combo(
                ["CH1", "CH2", "CH3", "CH4"],
                default_value="CH1",
                label="Source",
                tag="trig_source",
                callback=self._on_source,
                width=60,
            )

            dpg.add_input_float(
                label="Level (V)",
                default_value=0.0,
                tag="trig_level",
                callback=self._on_level,
                width=80,
                step=0.1,
            )

            # Edge options.
            dpg.add_combo(
                ["Rising", "Falling", "Both"],
                default_value="Rising",
                label="Slope",
                tag="trig_slope",
                callback=self._on_slope,
                width=80,
            )

            # Pulse width options (hidden by default, shown when Pulse mode selected).
            dpg.add_combo(
                [">", "<", "="],
                default_value=">",
                label="Cond",
                tag="trig_pulse_cond",
                callback=self._on_pulse_cond,
                width=50,
            )

            dpg.add_input_float(
                label="Width (us)",
                default_value=1.0,
                tag="trig_pulse_width",
                callback=self._on_pulse_width,
                width=80,
                step=0.1,
                min_value=0.01,
            )

    def _on_type(self, sender, value):
        mode_map = {"Auto": "auto", "Edge": "edge", "Pulse Width": "pulse"}
        self.trigger.mode = mode_map.get(value, "auto")

    def _on_source(self, sender, value):
        self.trigger.source = int(value[2]) - 1

    def _on_level(self, sender, value):
        self.trigger.level = value

    def _on_slope(self, sender, value):
        self.trigger.slope = value.lower()

    def _on_pulse_cond(self, sender, value):
        self.trigger.pulse_condition = value

    def _on_pulse_width(self, sender, value):
        self.trigger.pulse_width = value * 1e-6  # Convert us to seconds.

    def apply(self, waveform):
        """Apply trigger to waveform.

        Returns:
            Triggered Waveform, or None if no trigger found (normal/pulse mode).
        """
        return self.trigger.apply_trigger(waveform)
