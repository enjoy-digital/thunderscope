#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

from scopetools.core.signal_library import get_library_names, get_library_entry, apply_library_to_generator

# Signal Library Panel -----------------------------------------------------------------------------

class LibraryPanel:
    """Signal library: built-in demo signals for learning and testing."""
    def __init__(self, scope_driver):
        self.scope = scope_driver
        self._names = get_library_names()

    def create(self, width=350, height=155):
        with dpg.child_window(width=width, height=height):
            dpg.add_text("Signal Library", color=(100, 180, 255))
            dpg.add_separator()

            with dpg.group(horizontal=True):
                c = dpg.add_combo(self._names, default_value=self._names[0] if self._names else "",
                              tag="lib_select", width=200)
                with dpg.tooltip(c): dpg.add_text("Select a built-in signal preset")
                b = dpg.add_button(label="Load", callback=self._on_load, width=50)
                with dpg.tooltip(b): dpg.add_text("Apply selected signal preset to the emulator")

            dpg.add_text("", tag="lib_description", color=(170, 170, 170), wrap=width - 20)

    def _on_load(self):
        name = dpg.get_value("lib_select")
        entry = get_library_entry(name)
        if entry is None:
            return

        # Apply to signal generator (only works in demo mode).
        if hasattr(self.scope.bus, 'signal_gen'):
            apply_library_to_generator(name, self.scope.bus.signal_gen)
            dpg.set_value("lib_description", entry.get("description", ""))
        else:
            dpg.set_value("lib_description", "Signal library only works in demo mode")
