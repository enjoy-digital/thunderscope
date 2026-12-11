#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

from scopetools.core.acquisition import AcquisitionProcessor

# Acquisition Panel --------------------------------------------------------------------------------

class AcquirePanel:
    """Acquisition mode selector panel."""
    def __init__(self, on_changed_callback=None):
        self.on_changed = on_changed_callback if on_changed_callback else (lambda: None)
        self.processor = AcquisitionProcessor()

    def create(self, width=175, height=160):
        with dpg.child_window(width=width, height=height):
            dpg.add_text("Acquire", color=(100, 180, 255))
            dpg.add_separator()

            dpg.add_combo(
                ["Normal", "Average", "Peak Detect", "High Res"],
                default_value="Normal",
                label="Mode",
                tag="acq_mode",
                callback=self._on_mode,
                width=90,
            )

            dpg.add_combo(
                [str(n) for n in AcquisitionProcessor.AVERAGE_COUNTS],
                default_value="16",
                label="Avg N",
                tag="acq_avg_count",
                callback=self._on_avg_count,
                width=90,
            )

    def _on_mode(self, sender, value):
        mode_map = {
            "Normal": "normal",
            "Average": "average",
            "Peak Detect": "peak",
            "High Res": "hires",
        }
        self.processor.mode = mode_map.get(value, "normal")
        self.processor.reset()
        self.on_changed()

    def _on_avg_count(self, sender, value):
        self.processor.average_count = int(value)
        self.processor.reset()

    def process(self, waveform):
        """Apply acquisition processing to waveform."""
        return self.processor.process(waveform)

    # State (presets/session).

    def get_state(self):
        return {"mode": self.processor.mode, "avg_count": self.processor.average_count}

    def set_state(self, state):
        labels = {"normal": "Normal", "average": "Average", "peak": "Peak Detect", "hires": "High Res"}
        mode = state.get("mode", self.processor.mode)
        self.processor.mode = mode if mode in labels else "normal"
        count = int(state.get("avg_count", self.processor.average_count))
        self.processor.average_count = count if count in AcquisitionProcessor.AVERAGE_COUNTS else 16
        self.processor.reset()
        dpg.set_value("acq_mode", labels[self.processor.mode])
        dpg.set_value("acq_avg_count", str(self.processor.average_count))
