#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

from scopetools.core.device import TriggerConfig

# Trigger Panel ------------------------------------------------------------------------------------

MODES  = {"Auto": "auto", "Normal": "normal"}
SLOPES = {"Rising": "rising", "Falling": "falling", "Both": "both"}

class TriggerPanel:
    """Trigger settings (edge trigger of the device): mode, source, slope, level, position."""
    def __init__(self, on_changed_callback=None):
        self.on_changed = on_changed_callback if on_changed_callback else (lambda: None)
        self.trigger    = TriggerConfig(source=0, type="rising", level=0.0, mode="auto", position=0.5)

    def create(self, width=220, height=160):
        with dpg.child_window(width=width, height=height):
            dpg.add_text("Trigger", color=(100, 180, 255))
            dpg.add_separator()
            with dpg.group(horizontal=True):
                c = dpg.add_combo(list(MODES), default_value="Auto", tag="trig_type", callback=self._on_mode, width=70)
                with dpg.tooltip(c):
                    dpg.add_text("Auto: captures without trigger after 100ms\nNormal: waits for the trigger")
                dpg.add_combo(["CH1", "CH2", "CH3", "CH4"], default_value="CH1", tag="trig_source",
                    callback=self._on_source, width=55)
                dpg.add_combo(list(SLOPES), default_value="Rising", tag="trig_slope", callback=self._on_slope, width=70)
            dpg.add_input_float(label="Level (V)", default_value=0.0, tag="trig_level", callback=self._on_level,
                width=100, step=0.05, format="%.3f")
            p = dpg.add_slider_int(label="Pos (%)", default_value=50, min_value=0, max_value=100, tag="trig_position",
                callback=self._on_position, width=100)
            with dpg.tooltip(p):
                dpg.add_text("Part of the screen before the trigger")

    def _on_mode(self, sender, value):
        self.trigger.mode = MODES.get(value, "auto")
        self.on_changed()

    def _on_source(self, sender, value):
        self.trigger.source = int(value[2]) - 1
        self.on_changed()

    def _on_level(self, sender, value):
        self.trigger.level = value
        self.on_changed()

    def _on_slope(self, sender, value):
        self.trigger.type = SLOPES.get(value, "rising")
        self.on_changed()

    def _on_position(self, sender, value):
        self.trigger.position = value/100.0
        self.on_changed()

    # State (presets/session, autosetup).

    def get_state(self):
        t = self.trigger
        return {"mode": t.mode, "source": t.source, "slope": t.type, "level": t.level, "position": t.position}

    def set_state(self, state):
        t = self.trigger
        t.mode     = state.get("mode", t.mode) if state.get("mode", t.mode) in MODES.values() else "auto"
        t.source   = min(max(int(state.get("source", t.source)), 0), 3)
        t.type     = state.get("slope", t.type) if state.get("slope", t.type) in SLOPES.values() else "rising"
        t.level    = float(state.get("level", t.level))
        t.position = min(max(float(state.get("position", t.position)), 0.0), 1.0)
        dpg.set_value("trig_type",     {v: k for k, v in MODES.items()}[t.mode])
        dpg.set_value("trig_source",   f"CH{t.source + 1}")
        dpg.set_value("trig_slope",    {v: k for k, v in SLOPES.items()}[t.type])
        dpg.set_value("trig_level",    t.level)
        dpg.set_value("trig_position", int(round(t.position*100)))
