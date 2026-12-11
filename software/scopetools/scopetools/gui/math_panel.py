#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

from scopetools.core.math_expr import evaluate_math_expr

# Math Panel ---------------------------------------------------------------------------------------

MATH_OPERATIONS = ["Off", "A+B", "A-B", "A*B", "Invert(A)", "Abs(A)", "Custom"]

class MathPanel:
    """Math channel with preset operations and custom expression support.

    Custom expressions use C1-C4 for channel voltages:
        C1 - C2, C1*2 + 0.5, sqrt(C1**2 + C2**2), abs(C1), etc.
    """
    def __init__(self, on_changed_callback):
        self.on_changed = on_changed_callback
        self.enabled = False
        self.operation = "Off"
        self.ch_a = 0
        self.ch_b = 1
        self.custom_expr = ""

    def create(self, width=195, height=160):
        with dpg.child_window(width=width, height=height):
            dpg.add_text("Math", color=(255, 255, 255))
            dpg.add_separator()

            dpg.add_combo(
                MATH_OPERATIONS, default_value="Off", label="Op",
                tag="math_op", callback=self._on_op, width=90)

            with dpg.group(horizontal=True):
                dpg.add_combo(
                    ["CH1","CH2","CH3","CH4"], default_value="CH1",
                    label="A", tag="math_ch_a", callback=self._on_ch_a, width=55)
                dpg.add_combo(
                    ["CH1","CH2","CH3","CH4"], default_value="CH2",
                    label="B", tag="math_ch_b", callback=self._on_ch_b, width=55)

            # Custom expression input.
            e = dpg.add_input_text(
                tag="math_expr", hint="C1 - C2*2 + 0.5",
                callback=self._on_expr, on_enter=True, width=-1)
            with dpg.tooltip(e):
                dpg.add_text("Custom math expression.\n"
                             "Variables: C1, C2, C3, C4\n"
                             "Functions: abs, sqrt, sin, cos, log\n"
                             "Examples: C1-C2, abs(C1), sqrt(C1**2+C2**2)")

    def _on_op(self, sender, value):
        self.operation = value
        self.enabled = (value != "Off")
        self.on_changed()

    def _on_ch_a(self, sender, value):
        self.ch_a = int(value[2]) - 1
        self.on_changed()

    def _on_ch_b(self, sender, value):
        self.ch_b = int(value[2]) - 1
        self.on_changed()

    def _on_expr(self, sender, value):
        self.custom_expr = value
        if value.strip():
            self.operation = "Custom"
            self.enabled = True
            dpg.set_value("math_op", "Custom")

    def compute(self, waveform):
        if not self.enabled or waveform is None:
            return None

        op = self.operation
        try:
            if op == "Custom" and self.custom_expr.strip():
                return evaluate_math_expr(waveform, self.custom_expr)
            elif op == "A+B":
                return waveform.math("a+b", self.ch_a, self.ch_b)
            elif op == "A-B":
                return waveform.math("a-b", self.ch_a, self.ch_b)
            elif op == "A*B":
                return waveform.math("a*b", self.ch_a, self.ch_b)
            elif op == "Invert(A)":
                return waveform.math("invert", self.ch_a)
            elif op == "Abs(A)":
                return waveform.math("abs", self.ch_a)
        except Exception:
            return None
        return None
