#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

from scopetools.core.command import parse_command

# Command Input (Bloomberg-style) -----------------------------------------------------------------

class CommandInput:
    """Command input bar for power users.

    Type commands like: CH1 500MV, TB 1US, TRIG EDGE 0.5V, RUN, STOP, AUTO.
    """
    def __init__(self, execute_fn):
        self.execute = execute_fn  # Callback: execute(cmd_dict).
        self._history = []
        self._hist_idx = -1

    def create(self):
        with dpg.group(horizontal=True, tag="cmd_bar"):
            dpg.add_text(">", color=(80, 170, 255))
            e = dpg.add_input_text(
                tag="cmd_input", hint="Type command: CH1 500MV, TB 1US, RUN, AUTO...",
                on_enter=True, callback=self._on_enter, width=500)
            with dpg.tooltip(e):
                dpg.add_text(
                    "Commands: CH1 500MV | CH2 ON/OFF | CH1 DC/AC | TB 1US | TB 500NS\n"
                    "TRIG AUTO | TRIG EDGE 0.5V | RUN | STOP | SINGLE | AUTO\n"
                    "SCREENSHOT | LOG START/STOP | SAVE name | LOAD name")
            dpg.add_spacer(width=5)
            dpg.add_text("", tag="cmd_result", color=(100, 100, 100))

    def _on_enter(self, sender, value):
        if not value.strip():
            return
        cmd = parse_command(value)
        if cmd:
            self._history.append(value)
            self.execute(cmd)
            dpg.set_value("cmd_result", f"OK: {cmd['action']}")
        else:
            dpg.set_value("cmd_result", f"Unknown: {value}")
        dpg.set_value("cmd_input", "")
