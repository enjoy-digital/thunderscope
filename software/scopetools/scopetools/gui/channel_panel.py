#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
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
    def __init__(self, ch, color, on_changed_callback, all_panels=None, scope=None):
        self.ch = ch
        self.color = color
        self.on_changed = on_changed_callback
        self.all_panels = all_panels  # Ref to dict of all 4 panels (for Solo).
        self.scope = scope            # Ref to ScopeDriver, for Advanced RF panel.
        self.enabled = (ch == 0)
        self._vdiv_index = 6   # Default: 500 mV/div.
        self.coupling = "dc"
        self.bwl = "full"
        self.offset = 0.0
        self.probe = 1.0
        self._solo = False
        self._saved_states = None  # Saved enable states before solo.
        self._rf_panel = None

    @property
    def v_div(self):
        return VDIV_STEPS[self._vdiv_index][1]

    @property
    def v_div_label(self):
        return VDIV_STEPS[self._vdiv_index][0]

    @property
    def range_v(self):
        return self.v_div * 8.0

    @property
    def effective_range(self):
        return self.range_v * self.probe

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

            # Row 3: BWL + Advanced RF + Pos label.
            with dpg.group(horizontal=True):
                b = dpg.add_combo(
                    ["Full BW", "20 MHz"], default_value="Full BW", label="",
                    tag=f"ch{self.ch}_bwl", callback=self._on_bwl, width=65)
                with dpg.tooltip(b):
                    dpg.add_text("Bandwidth limit")
                dpg.add_spacer(width=3)
                rf = dpg.add_button(label="RF", callback=self._on_open_rf, width=26,
                                    tag=f"ch{self.ch}_rf_btn")
                with dpg.tooltip(rf):
                    dpg.add_text("Advanced RF front-end overrides\n"
                                 "(VGA code, ADC gain stage, raw frontend byte)")
                dpg.add_spacer(width=3)
                dpg.add_text("Pos:", color=(100, 100, 100))

            dpg.add_slider_float(
                label="", default_value=0.0, min_value=-5.0, max_value=5.0,
                tag=f"ch{self.ch}_offset", callback=self._on_offset, width=-1,
                format="%.2f V")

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
        if self._vdiv_index < len(VDIV_STEPS) - 1:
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
        self.bwl = "full" if value == "Full BW" else "20mhz"
        self.on_changed()

    def _on_offset(self, sender, value):
        self.offset = value
        self.on_changed()

    def _on_open_rf(self):
        if self.scope is None:
            return
        from scopetools.gui.advanced_rf_panel import AdvancedRFPanel
        if self._rf_panel is None:
            self._rf_panel = AdvancedRFPanel(self.scope, self.ch)
        self._rf_panel.open()
