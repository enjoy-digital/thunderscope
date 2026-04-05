#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

# Trigger Panel ------------------------------------------------------------------------------------

class TriggerPanel:
    """Trigger settings panel."""
    def __init__(self):
        self.mode = "auto"
        self.source = 0
        self.offset = 128

    def create(self):
        with dpg.child_window(width=180, height=120):
            dpg.add_text("Trigger", color=(100, 180, 255))
            dpg.add_separator()

            dpg.add_combo(
                ["Auto", "Normal", "Single"],
                default_value="Auto",
                label="Mode",
                tag="trig_mode",
                callback=self._on_mode,
                width=80,
            )

            dpg.add_combo(
                ["CH1", "CH2", "CH3", "CH4"],
                default_value="CH1",
                label="Source",
                tag="trig_source",
                callback=self._on_source,
                width=80,
            )

            dpg.add_slider_int(
                label="Level",
                default_value=128,
                min_value=0,
                max_value=255,
                tag="trig_offset",
                callback=self._on_offset,
                width=80,
            )

    def _on_mode(self, sender, value):
        self.mode = value.lower()

    def _on_source(self, sender, value):
        self.source = int(value[2]) - 1

    def _on_offset(self, sender, value):
        self.offset = value
