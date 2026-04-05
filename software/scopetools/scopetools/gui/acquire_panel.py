#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

from scopetools.core.acquisition import AcquisitionProcessor

# Acquisition Panel --------------------------------------------------------------------------------

class AcquirePanel:
    """Acquisition mode selector panel."""
    def __init__(self):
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

    def _on_avg_count(self, sender, value):
        self.processor.average_count = int(value)
        self.processor.reset()

    def process(self, waveform):
        """Apply acquisition processing to waveform."""
        return self.processor.process(waveform)
