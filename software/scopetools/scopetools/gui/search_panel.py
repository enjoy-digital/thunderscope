#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

from scopetools.core.search import search_edges, search_pulses, search_runts

# Waveform Search Panel ----------------------------------------------------------------------------

class SearchPanel:
    """Waveform search: find all occurrences of events and build results table."""
    def __init__(self):
        self.channel = 0
        self.search_type = "edge"
        self.threshold = 0.0
        self.events = []
        self._current_idx = 0

    def create(self, width=400, height=155):
        with dpg.child_window(width=width, height=height):
            dpg.add_text("Waveform Search", color=(100, 180, 255))
            dpg.add_separator()

            with dpg.group(horizontal=True):
                dpg.add_combo(["CH1","CH2","CH3","CH4"], default_value="CH1",
                              tag="search_ch", callback=self._on_ch, width=55)
                dpg.add_combo(["Edge", "Pulse", "Runt"], default_value="Edge",
                              tag="search_type", callback=self._on_type, width=65)
                dpg.add_input_float(default_value=0.0, tag="search_threshold",
                                    label="Thr", width=60, step=0.1)
                b = dpg.add_button(label="Search", callback=self._on_search, width=55)
                with dpg.tooltip(b): dpg.add_text("Find all matching events in current waveform")

            with dpg.group(horizontal=True):
                dpg.add_button(label="< Prev", callback=self._on_prev, width=55)
                dpg.add_button(label="Next >", callback=self._on_next, width=55)
                dpg.add_text("", tag="search_result_text", color=(200, 200, 200))

            dpg.add_text("", tag="search_event_detail", color=(255, 200, 80))

    def _on_ch(self, sender, value):
        self.channel = int(value[2]) - 1

    def _on_type(self, sender, value):
        self.search_type = value.lower()

    def _on_search(self):
        """Run search on current waveform."""
        if hasattr(self, '_on_search_cb') and self._on_search_cb:
            self._on_search_cb()

    def _on_prev(self):
        if self.events and self._current_idx > 0:
            self._current_idx -= 1
            self._show_current()

    def _on_next(self):
        if self.events and self._current_idx < len(self.events) - 1:
            self._current_idx += 1
            self._show_current()

    def _show_current(self):
        if not self.events:
            dpg.set_value("search_event_detail", "No events")
            return
        ev = self.events[self._current_idx]
        dpg.set_value("search_result_text",
            f"Event {self._current_idx + 1}/{len(self.events)}")
        dpg.set_value("search_event_detail", repr(ev))

    def search_waveform(self, waveform):
        """Perform search on the given waveform."""
        if waveform is None or self.channel not in waveform.raw_data:
            return

        voltage = waveform.voltage(self.channel)
        threshold = dpg.get_value("search_threshold")

        if self.search_type == "edge":
            self.events = search_edges(voltage, waveform.sample_rate, threshold, slope="both")
        elif self.search_type == "pulse":
            self.events = search_pulses(voltage, waveform.sample_rate, threshold)
        elif self.search_type == "runt":
            low = threshold - 0.1
            high = threshold + 0.1
            self.events = search_runts(voltage, waveform.sample_rate, low, high)

        self._current_idx = 0
        dpg.set_value("search_result_text", f"Found {len(self.events)} events")
        self._show_current()
