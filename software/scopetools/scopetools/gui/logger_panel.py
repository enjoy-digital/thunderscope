#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import os
import time

import dearpygui.dearpygui as dpg

from scopetools.core.data_logger import DataLogger
from scopetools.core.trending import MEASUREMENTS

# Data Logger Panel --------------------------------------------------------------------------------

DEFAULT_KEYS = ["Vpp", "Vrms", "Freq"]

class LoggerPanel:
    """Logs chosen measurements of chosen channels to a CSV file at a chosen interval.

    update() must be called for every waveform, whatever is visible (it returns at once when the
    logger is stopped or when no row is due). stop() is to be called when the application closes.
    """
    def __init__(self, channel_colors, clock=time.time):
        self.channel_colors = channel_colors
        self.clock    = clock
        self.logger   = DataLogger()
        self.path     = "scope_log.csv"
        self.interval = 1.0          # Seconds.
        self.channels = [0]
        self.keys     = list(DEFAULT_KEYS)

    def create(self, width=380, height=130):
        with dpg.file_dialog(directory_selector=False, show=False, callback=self._on_file, tag="logger_file_dialog",
            default_filename="scope_log", width=500, height=400):
            dpg.add_file_extension(".csv", color=(0, 255, 0, 255))

        with dpg.child_window(width=width, height=height):
            with dpg.group(horizontal=True):
                dpg.add_text("Data Log", color=(100, 180, 255))
                dpg.add_text("Stopped", tag="logger_status", color=(150, 150, 150))
            dpg.add_separator()
            with dpg.group(horizontal=True):
                dpg.add_input_text(default_value=self.path, tag="logger_path", width=-45, callback=self._on_path)
                dpg.add_button(label="...", tag="logger_browse", callback=lambda: dpg.show_item("logger_file_dialog"), width=35)
            with dpg.group(horizontal=True):
                for ch in range(4):
                    dpg.add_checkbox(label=f"CH{ch + 1}", tag=f"logger_ch{ch}", default_value=ch in self.channels,
                        callback=self._on_selection)
                b = dpg.add_button(label="Meas...", tag="logger_meas")
                with dpg.tooltip(b):
                    dpg.add_text("Measurements to log", tag="logger_meas_tip")
                with dpg.popup(b, mousebutton=dpg.mvMouseButton_Left, tag="logger_meas_popup"):
                    with dpg.table(header_row=False, width=260):
                        for _ in range(3):
                            dpg.add_table_column()
                        for row in range(0, len(MEASUREMENTS), 3):
                            with dpg.table_row():
                                for key in MEASUREMENTS[row:row + 3]:
                                    dpg.add_checkbox(label=key, tag=f"logger_key_{key}", default_value=key in self.keys,
                                        callback=self._on_selection)
            with dpg.group(horizontal=True):
                dpg.add_button(label="Start", tag="logger_start", callback=self._on_start, width=50)
                i = dpg.add_input_float(label="s", tag="logger_interval", default_value=self.interval, min_value=0.0,
                    min_clamped=True, step=0, format="%.3g", width=60, callback=self._on_interval)
                with dpg.tooltip(i):
                    dpg.add_text("Interval between rows (0: every waveform)")
        self._on_selection()

    # Callbacks.

    def _on_path(self, sender, value):
        self.path = value

    def _on_file(self, sender, app_data):
        path = app_data.get("file_path_name", "")
        if path:
            self.path = path if path.endswith(".csv") else path + ".csv"
            dpg.set_value("logger_path", self.path)

    def _on_interval(self, sender, value):
        self.interval = max(float(value), 0.0)

    def _on_selection(self, sender=None, value=None):
        self.channels = [ch for ch in range(4) if dpg.get_value(f"logger_ch{ch}")]
        self.keys     = [key for key in MEASUREMENTS if dpg.get_value(f"logger_key_{key}")]
        dpg.set_value("logger_meas_tip", "Measurements to log:\n" + (", ".join(self.keys) or "none"))

    def _on_start(self, sender=None, value=None):
        if self.logger.running:
            self.stop()
        else:
            self.start()

    # Actions (also for the application and the tests).

    def start(self):
        """Starts logging with the settings of the panel. Returns True on success (else see the status).
        The settings are those at the start: changes apply to the next start."""
        self.path     = dpg.get_value("logger_path")
        self.interval = max(float(dpg.get_value("logger_interval")), 0.0)
        columns = [(ch, key) for ch in self.channels for key in self.keys]
        try:
            self.logger.start(os.path.expanduser(self.path), columns, self.interval, now=self.clock())
        except (OSError, ValueError) as e:
            dpg.set_value("logger_status", f"Error: {e}")
            return False
        self._refresh()
        return True

    def stop(self):
        """Stops logging and closes the file."""
        self.logger.stop()
        self._refresh()

    def _refresh(self):
        log = self.logger
        dpg.configure_item("logger_start", label="Stop" if log.running else "Start")
        if log.error:
            dpg.set_value("logger_status", f"Error: {log.error}")
        elif log.running:
            dpg.set_value("logger_status", f"Logging: {log.rows} rows")
        else:
            dpg.set_value("logger_status", f"Stopped ({log.rows} rows)" if log.rows else "Stopped")

    # Interface.

    def update(self, waveform):
        """Writes a row when one is due (measures the logged channels then, nothing otherwise)."""
        if not self.logger.running:
            return
        try:
            if self.logger.log(waveform, self.clock()) or not self.logger.running:
                self._refresh()
        except Exception as e:
            dpg.set_value("logger_status", f"Error: {e}")

    # State (presets/session): the settings, not the fact that it runs (no file written by surprise).

    def get_state(self):
        return {"path": self.path, "interval": self.interval, "channels": list(self.channels), "keys": list(self.keys)}

    def set_state(self, state):
        self.path     = str(state.get("path", self.path))
        self.interval = max(float(state.get("interval", self.interval)), 0.0)
        channels      = [int(ch) for ch in state.get("channels", self.channels)]
        keys          = state.get("keys", self.keys)
        dpg.set_value("logger_path", self.path)
        dpg.set_value("logger_interval", self.interval)
        for ch in range(4):
            dpg.set_value(f"logger_ch{ch}", ch in channels)
        for key in MEASUREMENTS:
            dpg.set_value(f"logger_key_{key}", key in keys)
        self._on_selection()
