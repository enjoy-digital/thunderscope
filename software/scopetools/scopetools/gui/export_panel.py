#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

# Export Panel -------------------------------------------------------------------------------------

class ExportPanel:
    """Export buttons panel with file dialog."""
    def __init__(self, get_waveform_fn):
        self.get_waveform = get_waveform_fn

    def create(self):
        with dpg.child_window(width=180, height=120):
            dpg.add_text("Export", color=(100, 180, 255))
            dpg.add_separator()

            dpg.add_button(label="Save CSV",    callback=lambda: self._export("csv"),    width=-1)
            dpg.add_button(label="Save NumPy",  callback=lambda: self._export("npz"),    width=-1)
            dpg.add_button(label="Save VCD",    callback=lambda: self._export("vcd"),    width=-1)
            dpg.add_button(label="Save Sigrok", callback=lambda: self._export("sr"),     width=-1)

    def _export(self, fmt):
        """Export current waveform to file."""
        waveform = self.get_waveform()
        if waveform is None:
            return

        ext = fmt
        path = f"scope_capture.{ext}"

        try:
            from scopetools.export import export
            export(waveform, path)
            print(f"Exported to {path}")
        except Exception as e:
            print(f"Export error: {e}")
