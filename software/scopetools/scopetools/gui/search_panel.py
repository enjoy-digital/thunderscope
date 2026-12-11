#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import time

import numpy as np
import dearpygui.dearpygui as dpg

from scopetools.core.search import SearchResult, auto_levels, search

# Search Panel -------------------------------------------------------------------------------------

KINDS = {
    "Rising edge":  "rising",
    "Falling edge": "falling",
    "Any edge":     "edge",
    "Pulse +":      "pulse+",
    "Pulse -":      "pulse-",
    "Glitch":       "glitch",
    "Runt":         "runt",
    "In window":    "inside",
    "Out of window": "outside",
}
TWO_LEVELS  = ("runt", "inside", "outside")  # Kinds using Low/High instead of Level.
TIME_UNITS  = {"ns": 1e-9, "us": 1e-6, "ms": 1e-3}
MAX_RATE_HZ = 10.0                           # Searches per second while running.

def _fmt_time(t):
    a = abs(t)
    if a >= 1.0:  return f"{t:.5g}s"
    if a >= 1e-3: return f"{t*1e3:.5g}ms"
    if a >= 1e-6: return f"{t*1e6:.5g}us"
    return f"{t*1e9:.5g}ns"


class SearchPanel:
    """Search of events (edges, pulses, glitches, runts, level windows) in the current waveform.

    The search runs on the waveforms given to update() (at most MAX_RATE_HZ times per second) and
    again when a setting changes. The application draws the markers (marks()) and centres the view
    on the selected event (selected_time(), or the on_select(time_s) callback called by < and >)."""
    def __init__(self, channel_colors, on_select=None):
        self.channel_colors = channel_colors
        self.on_select = on_select
        self.enabled   = False
        self.channel   = 0
        self.kind      = "rising"
        self.auto      = True     # Levels from the signal.
        self.level     = 0.0      # V (Low for the kinds with two levels).
        self.high      = 0.0      # V.
        self.hyst      = 0.0      # V.
        self.min_width = 0.0      # In time_unit, 0: no limit.
        self.max_width = 0.0
        self.time_unit = "us"
        self.result    = SearchResult()
        self.index     = 0        # Selected event.
        self._last     = None     # Last waveform seen.
        self._searched = 0.0

    def create(self, width=520, height=130):
        with dpg.child_window(width=width, height=height):
            with dpg.group(horizontal=True):
                dpg.add_text("Search", color=(100, 180, 255))
                dpg.add_checkbox(label="On", tag="search_enable", callback=self._on_enable)
                dpg.add_combo(["CH1", "CH2", "CH3", "CH4"], default_value="CH1", tag="search_ch",
                    callback=self._on_setting, width=55)
                dpg.add_combo(list(KINDS), default_value="Rising edge", tag="search_kind",
                    callback=self._on_setting, width=115)
                c = dpg.add_checkbox(label="Auto levels", default_value=True, tag="search_auto", callback=self._on_setting)
                with dpg.tooltip(c):
                    dpg.add_text("Levels from the signal: middle of base/top with 20% of hysteresis,\n"
                        "25%/75% for runts and windows")
            dpg.add_separator()
            with dpg.group(horizontal=True):
                dpg.add_text("Level", tag="search_level_label")
                i = dpg.add_input_float(default_value=0.0, tag="search_level", callback=self._on_setting, on_enter=True,
                    width=65, step=0, format="%.3f")
                with dpg.tooltip(i):
                    dpg.add_text("Threshold (V); low threshold for runts and windows")
                dpg.add_text("High")
                i = dpg.add_input_float(default_value=0.0, tag="search_high", callback=self._on_setting, on_enter=True,
                    width=65, step=0, format="%.3f")
                with dpg.tooltip(i):
                    dpg.add_text("High threshold (V) for runts and windows")
                dpg.add_text("Hyst")
                i = dpg.add_input_float(default_value=0.0, tag="search_hyst", callback=self._on_setting, on_enter=True,
                    width=60, step=0, format="%.3f", min_value=0.0, min_clamped=True)
                with dpg.tooltip(i):
                    dpg.add_text("Edges/pulses: hysteresis band (V) centred on the level\n"
                        "Runts: how far (V) beyond the threshold crossed a runt must go")
            with dpg.group(horizontal=True):
                dpg.add_text("Width >")
                i = dpg.add_input_float(default_value=0.0, tag="search_min_width", callback=self._on_setting,
                    on_enter=True, width=65, step=0, format="%.4g", min_value=0.0, min_clamped=True)
                with dpg.tooltip(i):
                    dpg.add_text("Pulses/windows longer than this (0: no limit)")
                dpg.add_text("<")
                i = dpg.add_input_float(default_value=0.0, tag="search_max_width", callback=self._on_setting,
                    on_enter=True, width=65, step=0, format="%.4g", min_value=0.0, min_clamped=True)
                with dpg.tooltip(i):
                    dpg.add_text("Pulses/windows/glitches shorter than this (0: no limit;\n"
                        "glitches: a quarter of the median pulse width)")
                dpg.add_combo(list(TIME_UNITS), default_value="us", tag="search_unit", callback=self._on_setting, width=45)
            with dpg.group(horizontal=True):
                dpg.add_button(label="<", tag="search_prev", callback=self._on_prev, width=25)
                dpg.add_button(label=">", tag="search_next", callback=self._on_next, width=25)
                dpg.add_text("", tag="search_status", color=(255, 200, 80))

    # Callbacks.

    def _on_enable(self, sender, value):
        self.enabled = bool(value)
        self._run()

    def _on_setting(self):
        self.channel   = int(dpg.get_value("search_ch")[2]) - 1
        self.kind      = KINDS.get(dpg.get_value("search_kind"), "rising")
        self.auto      = bool(dpg.get_value("search_auto"))
        self.level     = dpg.get_value("search_level")
        self.high      = dpg.get_value("search_high")
        self.hyst      = max(dpg.get_value("search_hyst"), 0.0)
        self.min_width = max(dpg.get_value("search_min_width"), 0.0)
        self.max_width = max(dpg.get_value("search_max_width"), 0.0)
        self.time_unit = dpg.get_value("search_unit")
        dpg.set_value("search_level_label", "Low  " if self.kind in TWO_LEVELS else "Level")
        self._run()

    def _on_prev(self):
        self.select(self.index - 1)

    def _on_next(self):
        self.select(self.index + 1)

    # Interface.

    def select(self, index):
        """Selects an event (clamped to the events found) and tells the application."""
        if not len(self.result):
            return
        self.index = min(max(int(index), 0), len(self.result) - 1)
        self._show()
        if self.on_select is not None:
            self.on_select(self.selected_time())

    def selected_time(self):
        """Time of the selected event (seconds from the first sample), None without event."""
        if not self.enabled or not len(self.result):
            return None
        return float(self.result.time_s[self.index])

    def marks(self, max_count=500):
        """Times of the events found (seconds from the first sample) for the markers of the plot;
        with more than max_count events, those around the selected one."""
        if not self.enabled:
            return np.zeros(0)
        times = self.result.time_s
        if len(times) > max_count:
            start = min(max(self.index - max_count//2, 0), len(times) - max_count)
            times = times[start:start + max_count]
        return times

    def update(self, waveform):
        if waveform is None:
            return
        self._last = waveform
        if not self.enabled:
            return
        now = time.monotonic()
        if now - self._searched < 1.0/MAX_RATE_HZ:
            return
        self._searched = now
        self._run()

    def _run(self):
        waveform = self._last
        if not self.enabled or waveform is None:
            self.result = SearchResult()
            self._show()
            return
        scale  = TIME_UNITS.get(self.time_unit, 1e-6)
        params = dict(min_width=self.min_width*scale if self.min_width > 0 else None,
            max_width=self.max_width*scale if self.max_width > 0 else None)
        if not self.auto:
            if self.kind in TWO_LEVELS:
                params.update(low=self.level, high=self.high, hyst=self.hyst)
            else:
                params.update(level=self.level, hyst=self.hyst)
        elif self.channel in waveform.raw_data:
            # Show the levels used, so that the manual setting starts from them.
            levels = auto_levels(waveform.voltage(self.channel))
            two    = self.kind in TWO_LEVELS
            dpg.set_value("search_level", levels["low"] if two else levels["level"])
            dpg.set_value("search_high",  levels["high"])
            dpg.set_value("search_hyst",  0.5*levels["hyst"] if self.kind == "runt" else levels["hyst"])
        self.result = search(waveform, self.channel, self.kind, **params)
        self.index  = min(self.index, max(len(self.result) - 1, 0))
        self._show()

    def _show(self):
        r = self.result
        if not self.enabled:
            text = ""
        elif self._last is None or self.channel not in self._last.raw_data:
            text = f"No CH{self.channel + 1}"
        elif not len(r):
            text = "0 events"
        else:
            i = self.index
            width = f"  width {_fmt_time(r.width_s[i])}" if r.width_s[i] > 0 else ""
            text = f"{i + 1}/{len(r)}  {r.kind[i]}  t={_fmt_time(r.time_s[i])}{width}  {r.value_v[i]:.3f}V"
        dpg.set_value("search_status", text)

    # State (presets/session).

    def get_state(self):
        return {"enabled": self.enabled, "channel": self.channel, "kind": self.kind, "auto": self.auto,
            "level": self.level, "high": self.high, "hyst": self.hyst, "min_width": self.min_width,
            "max_width": self.max_width, "time_unit": self.time_unit}

    def set_state(self, state):
        kind = state.get("kind", self.kind)
        unit = state.get("time_unit", self.time_unit)
        dpg.set_value("search_enable",    bool(state.get("enabled", self.enabled)))
        dpg.set_value("search_ch",        f"CH{min(max(int(state.get('channel', self.channel)), 0), 3) + 1}")
        dpg.set_value("search_kind",      {v: k for k, v in KINDS.items()}.get(kind, "Rising edge"))
        dpg.set_value("search_auto",      bool(state.get("auto", self.auto)))
        dpg.set_value("search_level",     float(state.get("level", self.level)))
        dpg.set_value("search_high",      float(state.get("high", self.high)))
        dpg.set_value("search_hyst",      float(state.get("hyst", self.hyst)))
        dpg.set_value("search_min_width", float(state.get("min_width", self.min_width)))
        dpg.set_value("search_max_width", float(state.get("max_width", self.max_width)))
        dpg.set_value("search_unit",      unit if unit in TIME_UNITS else "us")
        self.enabled = bool(dpg.get_value("search_enable"))
        self._on_setting()
