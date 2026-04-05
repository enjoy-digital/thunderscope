#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

# Welcome Overlay ----------------------------------------------------------------------------------

def show_welcome():
    """Show a first-run welcome overlay with quick-start instructions."""
    with dpg.window(label="Welcome to 360nosc0pe", tag="welcome_window",
                    modal=True, no_close=False, width=550, height=420,
                    pos=(685, 330)):

        dpg.add_text("360nosc0pe - Open-Source Oscilloscope",
                     color=(80, 160, 255))
        dpg.add_separator()
        dpg.add_spacer(height=5)

        dpg.add_text("Quick Start:", color=(255, 200, 80))
        dpg.add_spacer(height=3)

        lines = [
            ("Run / Stop",    "Click Run or press Space to start acquisition"),
            ("Single Shot",   "Press S for a single capture"),
            ("Auto-Setup",    "Press A to auto-detect signal and optimize settings"),
            ("Channels",      "Enable CH1-CH4, set range, coupling, and probe"),
            ("Views",         "Switch between Time, FFT, XY, Histogram, Eye, Spectrogram, Zoom"),
            ("Cursors",       "Drag cursor lines on the waveform for dT/dV measurements"),
            ("Measurements",  "Open Measure tab for statistics table (Current/Mean/Min/Max/StdDev)"),
            ("Export",        "File tab to save/load waveforms (CSV, NumPy, VCD, Sigrok, WAV)"),
            ("Presets",       "Save/Load presets to recall your favorite settings"),
            ("Screenshot",    "Click Screenshot to save the current view as PNG"),
        ]
        for key, desc in lines:
            with dpg.group(horizontal=True):
                dpg.add_text(f"  {key}:", color=(100, 220, 100))
                dpg.add_text(f" {desc}", color=(170, 170, 170))

        dpg.add_spacer(height=8)
        dpg.add_separator()

        dpg.add_text("Keyboard Shortcuts:", color=(255, 200, 80))
        dpg.add_spacer(height=3)
        shortcuts = [
            ("Space", "Run/Stop"),
            ("S",     "Single shot"),
            ("A",     "Auto-setup"),
            ("F",     "Toggle auto-fit"),
            ("P",     "Toggle persistence"),
        ]
        for key, desc in shortcuts:
            with dpg.group(horizontal=True):
                dpg.add_text(f"  [{key}]", color=(180, 180, 255))
                dpg.add_text(f" {desc}", color=(170, 170, 170))

        dpg.add_spacer(height=10)

        with dpg.group(horizontal=True):
            dpg.add_spacer(width=180)
            dpg.add_button(label="  Got it! Start using the scope  ",
                           callback=lambda: dpg.delete_item("welcome_window"),
                           width=250)
