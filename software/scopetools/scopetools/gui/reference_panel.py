#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

# Reference Panel ----------------------------------------------------------------------------------

class ReferencePanel:
    """Reference waveform manager - store and display reference traces."""
    def __init__(self, get_waveform_fn):
        self.get_waveform = get_waveform_fn
        self.refs = {1: None, 2: None}       # Stored reference waveforms.
        self.show = {1: False, 2: False}      # Display on/off.

    def create(self, width=180, height=160):
        with dpg.child_window(width=width, height=height):
            dpg.add_text("Reference", color=(100, 180, 255))
            dpg.add_separator()

            with dpg.group(horizontal=True):
                dpg.add_button(label="Store R1", callback=lambda: self._store(1), width=70)
                dpg.add_checkbox(label="Show", tag="ref1_show",
                                 callback=lambda s, v: self._toggle(1, v))

            with dpg.group(horizontal=True):
                dpg.add_button(label="Store R2", callback=lambda: self._store(2), width=70)
                dpg.add_checkbox(label="Show", tag="ref2_show",
                                 callback=lambda s, v: self._toggle(2, v))

            dpg.add_text("", tag="ref_status", color=(150, 150, 150))

    def _store(self, ref_num):
        waveform = self.get_waveform()
        if waveform is not None:
            self.refs[ref_num] = waveform
            dpg.set_value("ref_status", f"R{ref_num} stored")
        else:
            dpg.set_value("ref_status", "No data!")

    def _toggle(self, ref_num, value):
        self.show[ref_num] = value

    def get_visible_refs(self):
        """Return dict of {ref_num: Waveform} for visible references."""
        return {k: v for k, v in self.refs.items() if v is not None and self.show[k]}
