#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

from scopetools.core.data_logger import DataLogger

# Data Logger Panel (NI/Bloomberg-style) -----------------------------------------------------------

class LoggerPanel:
    """Continuous data logging to CSV."""
    def __init__(self):
        self.logger = DataLogger()

    def create(self, width=250, height=130):
        with dpg.child_window(width=width, height=height):
            dpg.add_text("Data Log", color=(100, 180, 255))
            dpg.add_separator()

            with dpg.group(horizontal=True):
                b = dpg.add_button(label="Start", callback=self._on_start, width=50)
                with dpg.tooltip(b): dpg.add_text("Start logging measurements to CSV")
                dpg.add_button(label="Stop", callback=self._on_stop, width=45)
                dpg.add_input_text(default_value="scope_log.csv", tag="log_file", width=120)

            dpg.add_text("", tag="log_status", color=(150, 150, 150))

    def _on_start(self):
        filepath = dpg.get_value("log_file")
        self.logger.start(filepath=filepath, parameters=["Vpp", "Freq", "Vrms"],
                          channels=[0, 1, 2, 3])
        dpg.set_value("log_status", f"Logging to {filepath}...")

    def _on_stop(self):
        count = self.logger.count
        self.logger.stop()
        dpg.set_value("log_status", f"Stopped ({count} rows)")

    def log(self, waveform):
        self.logger.log(waveform)
        if self.logger.enabled and self.logger.count % 10 == 0:
            dpg.set_value("log_status",
                f"Logging... {self.logger.count} rows")
