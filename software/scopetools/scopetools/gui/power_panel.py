#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import time

import dearpygui.dearpygui as dpg

from scopetools.core.power_analysis import PowerResult, analyze_waveform
from scopetools.core.trending import format_value

# Power Panel --------------------------------------------------------------------------------------

CHANNELS        = ["CH1", "CH2", "CH3", "CH4"]
UPDATE_INTERVAL = 0.1   # Seconds between analyses (numbers are not readable faster).
COLUMN_1        = 16    # Characters.
COLUMN_2        = 22

class PowerPanel:
    """Power from a voltage channel and a current channel (shunt or current probe, scale in A/V).

    Works on the waveform it is given: does not need every waveform. Disabled by default.
    """
    def __init__(self, channel_colors, clock=time.time):
        self.channel_colors = channel_colors
        self.clock     = clock
        self.enabled   = False
        self.v_channel = 0
        self.i_channel = 1
        self.scale     = 1.0             # Amperes per volt of the current channel.
        self.result    = PowerResult()   # Last result.
        self._last     = float("-inf")

    def create(self, width=480, height=130):
        with dpg.child_window(width=width, height=height):
            with dpg.group(horizontal=True):
                dpg.add_text("Power", color=(100, 180, 255))
                dpg.add_checkbox(label="On", tag="power_enable", callback=self._on_enable)
                dpg.add_text("V")
                dpg.add_combo(CHANNELS, default_value=CHANNELS[self.v_channel], tag="power_v_channel", callback=self._on_channel, width=50)
                dpg.add_text("I")
                dpg.add_combo(CHANNELS, default_value=CHANNELS[self.i_channel], tag="power_i_channel", callback=self._on_channel, width=50)
                i = dpg.add_input_float(label="A/V", tag="power_scale", default_value=self.scale, step=0, format="%.4g", width=60,
                    callback=self._on_scale)
                with dpg.tooltip(i):
                    dpg.add_text("Current per volt of the current channel:\n1/R for a shunt of R ohms (0.1 ohm: 10),\n"
                        "or the sensitivity of the current probe.\nNegative to invert the current.")
            dpg.add_separator()
            with dpg.group(horizontal=True):
                # Three lines fit under the header in the height of the control area: three columns,
                # of fixed width through the padding of the texts (the font has a fixed width).
                with dpg.group():
                    dpg.add_text("P:  ---", tag="power_p", color=(255, 200, 80))
                    dpg.add_text("S:  ---", tag="power_s", color=(200, 200, 200))
                    dpg.add_text("Q:  ---", tag="power_q", color=(200, 200, 200))
                with dpg.group():
                    dpg.add_text("PF: ---", tag="power_pf", color=(255, 200, 80))
                    dpg.add_text("Vrms: ---", tag="power_vrms", color=(200, 200, 200))
                    dpg.add_text("Irms: ---", tag="power_irms", color=(200, 200, 200))
                with dpg.group():
                    dpg.add_text("E:  ---", tag="power_energy", color=(200, 200, 200))
                    dpg.add_text("", tag="power_window", color=(150, 150, 150))
                    dpg.add_text("", tag="power_note", color=(220, 120, 80))

    # Callbacks.

    def _on_enable(self, sender, value):
        self.enabled = bool(value)
        self._last   = float("-inf")

    def _on_channel(self, sender=None, value=None):
        self.v_channel = CHANNELS.index(dpg.get_value("power_v_channel"))
        self.i_channel = CHANNELS.index(dpg.get_value("power_i_channel"))
        self._last     = float("-inf")

    def _on_scale(self, sender, value):
        self.scale = float(value)
        self._last = float("-inf")

    # Interface.

    def update(self, waveform):
        """Analyzes the waveform, at most 10 times per second (about 0.5ms for 10k samples)."""
        if not self.enabled or waveform is None:
            return
        try:
            now = self.clock()
            if 0 <= now - self._last < UPDATE_INTERVAL:
                return
            self._last  = now
            self.result = r = analyze_waveform(waveform, self.v_channel, self.i_channel, self.scale)
            self._show(r)
        except Exception as e:
            dpg.set_value("power_note", f"Error: {e}")

    def _show(self, r):
        if not r.valid:
            for tag, label in (("power_p", "P: "), ("power_s", "S: "), ("power_q", "Q: "), ("power_pf", "PF:"),
                ("power_vrms", "Vrms:"), ("power_irms", "Irms:"), ("power_energy", "E: ")):
                dpg.set_value(tag, f"{label} ---")
            dpg.set_value("power_window", "")
            dpg.set_value("power_note", r.note)
            return
        phase = "" if r.phase_deg is None else f" ({r.phase_deg:+.1f} deg)"
        dpg.set_value("power_p",      f"P:  {format_value(r.p_avg_w, 'W', 4)}".ljust(COLUMN_1))
        dpg.set_value("power_s",      f"S:  {format_value(r.s_va, 'VA', 4)}".ljust(COLUMN_1))
        dpg.set_value("power_q",      f"Q:  {format_value(r.q_var, 'var', 4)}".ljust(COLUMN_1))
        dpg.set_value("power_pf",     f"PF: {r.power_factor:.3f}{phase}".ljust(COLUMN_2))
        dpg.set_value("power_vrms",   f"Vrms: {format_value(r.v_rms, 'V', 4)}".ljust(COLUMN_2))
        dpg.set_value("power_irms",   f"Irms: {format_value(r.i_rms, 'A', 4)}".ljust(COLUMN_2))
        dpg.set_value("power_energy", f"E:  {format_value(r.energy_j, 'J', 4)} in {format_value(r.duration_s, 's', 3)}")
        # What the values are computed over, then the warnings (clipping).
        dpg.set_value("power_window", f"{r.periods} periods at {format_value(r.frequency_hz, 'Hz', 4)}" if r.periodic
            else "not periodic: whole capture")
        dpg.set_value("power_note", "; ".join(s for s in r.note.split("; ") if s and not s.startswith("not periodic")))

    # State (presets/session).

    def get_state(self):
        return {"enabled": self.enabled, "v_channel": self.v_channel, "i_channel": self.i_channel, "scale": self.scale}

    def set_state(self, state):
        self.enabled   = bool(state.get("enabled", self.enabled))
        self.v_channel = min(max(int(state.get("v_channel", self.v_channel)), 0), 3)
        self.i_channel = min(max(int(state.get("i_channel", self.i_channel)), 0), 3)
        self.scale     = float(state.get("scale", self.scale))
        self._last     = float("-inf")
        dpg.set_value("power_enable",    self.enabled)
        dpg.set_value("power_v_channel", CHANNELS[self.v_channel])
        dpg.set_value("power_i_channel", CHANNELS[self.i_channel])
        dpg.set_value("power_scale",     self.scale)
