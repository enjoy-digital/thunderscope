#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

from scopetools.core.scope_tables import VDIV_STEPS, AFE_DIVS_PER_SCREEN

# Channel Panel ------------------------------------------------------------------------------------

RANGE_OPTIONS = [label for label, _ in VDIV_STEPS]
RANGE_VALUES = {label: val * AFE_DIVS_PER_SCREEN for label, val in VDIV_STEPS}

PROBE_OPTIONS = ["1x", "10x", "100x"]
PROBE_VALUES  = {"1x": 1.0, "10x": 10.0, "100x": 100.0}

class ChannelPanel:
    """Per-channel control panel matching real scope layout."""
    def __init__(self, ch, color, on_changed_callback, all_panels=None, bandwidths=(0,), max_range=None):
        self.ch = ch
        self.color = color
        self.on_changed = on_changed_callback
        self.all_panels = all_panels  # Ref to dict of all 4 panels (for Solo).
        self.bandwidths = [b for b in bandwidths if b]  # MHz (limits; full bandwidth always available).
        self.max_range = max_range  # Largest full-scale of the device (V, probe 1X), None: unknown.
        self.enabled = (ch == 0)
        self._vdiv_index = 6   # Default: 500 mV/div.
        self.coupling = "dc"
        self.bwl = "full"
        self.offset = 0.0
        self.probe = 1.0
        self._solo = False
        self._saved_states = None  # Saved enable states before solo.

    @property
    def v_div(self):
        return VDIV_STEPS[self._vdiv_index][1]

    @property
    def v_div_label(self):
        return VDIV_STEPS[self._vdiv_index][0]

    @property
    def range_v(self):
        """Full screen (8 divisions), in volts at the probe tip like everything shown."""
        return self.v_div * 8.0

    def _vdiv_allowed(self, index):
        """A V/div above the largest range of the device would only shrink the trace."""
        if self.max_range is None or index <= 0:
            return True
        return VDIV_STEPS[index - 1][1] * 8.0 < self.max_range * self.probe

    def create(self, width=195, height=160):
        with dpg.child_window(width=width, height=height, tag=f"ch_panel_{self.ch}"):
            # Row 1: Channel name + On/Off + Solo + Coupling.
            with dpg.group(horizontal=True):
                dpg.add_text(f"CH{self.ch + 1}", color=self.color)
                dpg.add_spacer(width=2)
                dpg.add_checkbox(
                    label="", default_value=self.enabled,
                    tag=f"ch{self.ch}_enable", callback=self._on_enable)
                b = dpg.add_button(label="S", callback=self._on_solo, width=18)
                with dpg.tooltip(b): dpg.add_text("Solo: show only this channel")
                dpg.add_spacer(width=3)
                c = dpg.add_combo(
                    ["DC", "AC"], default_value="DC", label="",
                    tag=f"ch{self.ch}_coupling", callback=self._on_coupling, width=40)
                with dpg.tooltip(c):
                    dpg.add_text("Input coupling")
                dpg.add_spacer(width=3)
                p = dpg.add_combo(
                    PROBE_OPTIONS, default_value="1x", label="",
                    tag=f"ch{self.ch}_probe", callback=self._on_probe, width=38)
                with dpg.tooltip(p):
                    dpg.add_text("Probe attenuation")

            dpg.add_separator()

            # Row 2: V/div with [-] value [+].
            with dpg.group(horizontal=True):
                dpg.add_button(label="-", callback=self._on_vdiv_down, width=25,
                               tag=f"ch{self.ch}_vdiv_down")
                dpg.add_spacer(width=4)
                dpg.add_text(f"{self.v_div_label}/div",
                             tag=f"ch{self.ch}_vdiv_display",
                             color=self.color)
                dpg.add_spacer(width=4)
                dpg.add_button(label="+", callback=self._on_vdiv_up, width=25,
                               tag=f"ch{self.ch}_vdiv_up")

            dpg.add_spacer(height=2)

            # Row 3: Bandwidth limit + offset label.
            with dpg.group(horizontal=True):
                b = dpg.add_combo(
                    ["Full BW"] + [f"{m} MHz" for m in self.bandwidths], default_value="Full BW", label="",
                    tag=f"ch{self.ch}_bwl", callback=self._on_bwl, width=75)
                with dpg.tooltip(b):
                    dpg.add_text("Bandwidth limit")
                dpg.add_spacer(width=3)
                dpg.add_text("Offset:", color=(100, 100, 100))

            o = dpg.add_input_float(
                label="", default_value=0.0, step=0.1,
                tag=f"ch{self.ch}_offset", callback=self._on_offset, width=-1,
                format="%.3f V", on_enter=False)
            with dpg.tooltip(o):
                dpg.add_text("Voltage at the center of the screen")

        # Set initial visual state.
        self._update_visual_state()

    def _on_solo(self):
        """Solo toggle: isolate this channel, press again to restore."""
        if not self.all_panels:
            return

        if self._solo:
            # Un-solo: restore previous states.
            if self._saved_states:
                for ch_idx, panel in self.all_panels.items():
                    panel.enabled = self._saved_states.get(ch_idx, False)
                    dpg.set_value(f"ch{ch_idx}_enable", panel.enabled)
                    panel._update_visual_state()
            self._solo = False
            self._saved_states = None
        else:
            # Solo: save states, then enable only this channel.
            self._saved_states = {ch_idx: p.enabled for ch_idx, p in self.all_panels.items()}
            for ch_idx, panel in self.all_panels.items():
                panel.enabled = (ch_idx == self.ch)
                panel._solo = False  # Clear solo flag on other channels.
                dpg.set_value(f"ch{ch_idx}_enable", panel.enabled)
                panel._update_visual_state()
            self._solo = True
        self.on_changed()

    def _on_enable(self, sender, value):
        self.enabled = value
        self._update_visual_state()
        self.on_changed()

    def _update_visual_state(self):
        """Dim the panel when disabled, brighten when enabled."""
        tag = f"ch_panel_{self.ch}"
        try:
            if self.enabled:
                with dpg.theme() as t:
                    with dpg.theme_component(dpg.mvChildWindow):
                        dpg.add_theme_color(dpg.mvThemeCol_Border,
                            self.color[:3] + (120,), category=dpg.mvThemeCat_Core)
                        dpg.add_theme_style(dpg.mvStyleVar_ChildBorderSize, 1,
                                            category=dpg.mvThemeCat_Core)
                dpg.bind_item_theme(tag, t)
            else:
                with dpg.theme() as t:
                    with dpg.theme_component(dpg.mvChildWindow):
                        dpg.add_theme_color(dpg.mvThemeCol_Border,
                            (30, 30, 35), category=dpg.mvThemeCat_Core)
                        dpg.add_theme_style(dpg.mvStyleVar_ChildBorderSize, 1,
                                            category=dpg.mvThemeCat_Core)
                dpg.bind_item_theme(tag, t)
        except Exception:
            pass

    def _on_vdiv_up(self):
        if self._vdiv_index < len(VDIV_STEPS) - 1 and self._vdiv_allowed(self._vdiv_index + 1):
            self._vdiv_index += 1
            self._update_vdiv()

    def _on_vdiv_down(self):
        if self._vdiv_index > 0:
            self._vdiv_index -= 1
            self._update_vdiv()

    def _update_vdiv(self):
        dpg.set_value(f"ch{self.ch}_vdiv_display", f"{self.v_div_label}/div")
        self.on_changed()

    def _on_probe(self, sender, value):
        self.probe = PROBE_VALUES.get(value, 1.0)
        self.on_changed()

    def _on_coupling(self, sender, value):
        self.coupling = value.lower()
        self.on_changed()

    def _on_bwl(self, sender, value):
        self.bwl = "full" if value == "Full BW" else value.replace(" MHz", "mhz")
        self.on_changed()

    def _on_offset(self, sender, value):
        self.offset = value
        self.on_changed()

    # State (presets/session, autosetup).

    def get_state(self):
        return {"enabled": self.enabled, "vdiv_index": self._vdiv_index, "coupling": self.coupling,
            "bwl": self.bwl, "probe": self.probe, "offset": self.offset}

    def set_state(self, state):
        """Applies a state (missing keys are kept) to the panel and its widgets, without callback."""
        self.enabled     = bool(state.get("enabled", self.enabled))
        self._vdiv_index = min(max(int(state.get("vdiv_index", self._vdiv_index)), 0), len(VDIV_STEPS) - 1)
        self.coupling    = str(state.get("coupling", self.coupling)).lower()
        probe = float(state.get("probe", self.probe))
        self.probe       = probe if probe in PROBE_VALUES.values() else 1.0
        self.offset      = float(state.get("offset", self.offset))
        bwl = str(state.get("bwl", self.bwl))
        self.bwl = bwl if bwl == "full" or int(bwl.replace("mhz", "") or 0) in self.bandwidths else "full"
        dpg.set_value(f"ch{self.ch}_enable", self.enabled)
        dpg.set_value(f"ch{self.ch}_vdiv_display", f"{self.v_div_label}/div")
        dpg.set_value(f"ch{self.ch}_coupling", self.coupling.upper())
        dpg.set_value(f"ch{self.ch}_probe", f"{int(self.probe)}x")
        dpg.set_value(f"ch{self.ch}_offset", self.offset)
        dpg.set_value(f"ch{self.ch}_bwl", "Full BW" if self.bwl == "full" else self.bwl.replace("mhz", " MHz"))
        self._update_visual_state()
