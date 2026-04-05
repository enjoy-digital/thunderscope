#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import time
import dearpygui.dearpygui as dpg

from scopetools.core.notebook import LabNotebook

# Lab Notebook Panel -------------------------------------------------------------------------------

class NotebookPanel:
    """Lab notebook: annotated capture log with timestamps and notes."""
    def __init__(self, get_waveform_fn):
        self.get_waveform = get_waveform_fn
        self.notebook = LabNotebook()

    def create(self, width=400, height=155):
        with dpg.child_window(width=width, height=height):
            dpg.add_text("Lab Notebook", color=(100, 180, 255))
            dpg.add_separator()

            with dpg.group(horizontal=True):
                dpg.add_input_text(tag="notebook_note", hint="Add note...", width=200)
                b = dpg.add_button(label="Capture", callback=self._on_capture, width=60)
                with dpg.tooltip(b): dpg.add_text("Save current waveform + note to notebook")

            with dpg.group(horizontal=True):
                dpg.add_button(label="Save All", callback=self._on_save, width=60)
                dpg.add_button(label="Load", callback=self._on_load, width=45)
                dpg.add_text("", tag="notebook_count", color=(150, 150, 150))

            dpg.add_text("", tag="notebook_last_entry", color=(180, 180, 180))

    def _on_capture(self):
        waveform = self.get_waveform()
        if waveform is None:
            dpg.set_value("notebook_count", "No waveform!")
            return

        note = dpg.get_value("notebook_note")
        # Get current measurements.
        measurements = {}
        if waveform.channel_list:
            ch = waveform.channel_list[0]
            measurements = waveform.measure(ch)

        entry = self.notebook.add_entry(waveform, note, measurements)
        dpg.set_value("notebook_count", f"Entries: {self.notebook.count}")
        t = time.strftime("%H:%M:%S", time.localtime(entry.timestamp))
        dpg.set_value("notebook_last_entry", f"Last: [{t}] {note[:40]}")
        dpg.set_value("notebook_note", "")

    def _on_save(self):
        if self.notebook.count == 0:
            return
        self.notebook.save("scope_notebook")
        dpg.set_value("notebook_count", f"Saved {self.notebook.count} entries")

    def _on_load(self):
        try:
            self.notebook.load("scope_notebook")
            dpg.set_value("notebook_count", f"Loaded {self.notebook.count} entries")
        except Exception as e:
            dpg.set_value("notebook_count", f"Load error: {e}")
