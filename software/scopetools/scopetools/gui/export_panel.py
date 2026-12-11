#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

# Export Panel -------------------------------------------------------------------------------------

EXPORT_FORMATS = {
    "CSV (.csv)":    "csv",
    "NumPy (.npz)":  "npz",
    "VCD (.vcd)":    "vcd",
    "Sigrok (.sr)":  "sr",
    "WAV (.wav)":    "wav",
}

class ExportPanel:
    """Export/load buttons panel with file dialog."""
    def __init__(self, get_waveform_fn, load_waveform_fn=None):
        self.get_waveform = get_waveform_fn
        self.load_waveform = load_waveform_fn
        self._pending_format = None

    def create(self, width=195, height=160):
        self._width = width
        self._height = height
        # Save file dialog.
        with dpg.file_dialog(
            directory_selector=False,
            show=False,
            callback=self._on_save_file_selected,
            tag="save_file_dialog",
            width=500,
            height=400,
        ):
            dpg.add_file_extension(".csv",  color=(0, 255, 0, 255))
            dpg.add_file_extension(".npz",  color=(0, 200, 255, 255))
            dpg.add_file_extension(".vcd",  color=(255, 200, 0, 255))
            dpg.add_file_extension(".sr",   color=(255, 100, 0, 255))
            dpg.add_file_extension(".wav",  color=(200, 0, 255, 255))

        # Load file dialog.
        with dpg.file_dialog(
            directory_selector=False,
            show=False,
            callback=self._on_load_file_selected,
            tag="load_file_dialog",
            width=500,
            height=400,
        ):
            dpg.add_file_extension(".npz",  color=(0, 200, 255, 255))

        # Panel UI.
        with dpg.child_window(width=self._width, height=self._height):
            dpg.add_text("Export / Load", color=(100, 180, 255))
            dpg.add_separator()

            # Format selector + save button.
            dpg.add_combo(
                list(EXPORT_FORMATS.keys()),
                default_value="CSV (.csv)",
                tag="export_format",
                width=-1,
            )
            dpg.add_button(label="Save...",  callback=self._on_save,  width=-1)
            dpg.add_separator()
            dpg.add_button(label="Load .npz...", callback=self._on_load, width=-1)
            dpg.add_text("", tag="export_status", color=(150, 150, 150))

    def _on_save(self):
        waveform = self.get_waveform()
        if waveform is None:
            dpg.set_value("export_status", "No data!")
            return
        fmt_label = dpg.get_value("export_format")
        self._pending_format = EXPORT_FORMATS.get(fmt_label, "csv")
        dpg.show_item("save_file_dialog")

    def _on_save_file_selected(self, sender, app_data):
        selections = app_data.get("selections", {})
        if selections:
            path = list(selections.values())[0]
        else:
            path = app_data.get("file_path_name", "")
        if not path:
            return

        # Ensure correct extension.
        fmt = self._pending_format or "csv"
        if not path.endswith(f".{fmt}"):
            path = f"{path}.{fmt}"

        waveform = self.get_waveform()
        if waveform is None:
            return

        try:
            from scopetools.export import export
            export(waveform, path, format=fmt)
            dpg.set_value("export_status", f"Saved: {path.split('/')[-1]}")
        except Exception as e:
            dpg.set_value("export_status", f"Error: {e}")

    def _on_load(self):
        dpg.show_item("load_file_dialog")

    def _on_load_file_selected(self, sender, app_data):
        selections = app_data.get("selections", {})
        if selections:
            path = list(selections.values())[0]
        else:
            path = app_data.get("file_path_name", "")
        if not path:
            return

        try:
            from scopetools.export import load
            waveform = load(path)
            if self.load_waveform:
                self.load_waveform(waveform)
            dpg.set_value("export_status", f"Loaded: {path.split('/')[-1]}")
        except Exception as e:
            dpg.set_value("export_status", f"Error: {e}")
