#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

# Math Panel ---------------------------------------------------------------------------------------

MATH_OPERATIONS = ["Off", "A+B", "A-B", "A*B", "Invert(A)", "Abs(A)"]

class MathPanel:
    """Math channel configuration panel."""
    def __init__(self, on_changed_callback):
        self.on_changed = on_changed_callback
        self.enabled = False
        self.operation = "Off"
        self.ch_a = 0
        self.ch_b = 1

    def create(self, width=195, height=160):
        with dpg.child_window(width=width, height=height):
            dpg.add_text("Math", color=(255, 255, 255))
            dpg.add_separator()

            dpg.add_combo(
                MATH_OPERATIONS,
                default_value="Off",
                label="Op",
                tag="math_op",
                callback=self._on_op,
                width=90,
            )

            with dpg.group(horizontal=True):
                dpg.add_combo(
                    ["CH1", "CH2", "CH3", "CH4"],
                    default_value="CH1",
                    label="A",
                    tag="math_ch_a",
                    callback=self._on_ch_a,
                    width=60,
                )
                dpg.add_combo(
                    ["CH1", "CH2", "CH3", "CH4"],
                    default_value="CH2",
                    label="B",
                    tag="math_ch_b",
                    callback=self._on_ch_b,
                    width=60,
                )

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

    def compute(self, waveform):
        """Compute math channel data from current settings.

        Returns:
            numpy array of math channel data, or None if disabled.
        """
        if not self.enabled or waveform is None:
            return None

        op = self.operation
        try:
            if op == "A+B":
                return waveform.math("a+b", self.ch_a, self.ch_b)
            elif op == "A-B":
                return waveform.math("a-b", self.ch_a, self.ch_b)
            elif op == "A*B":
                return waveform.math("a*b", self.ch_a, self.ch_b)
            elif op == "Invert(A)":
                return waveform.math("invert", self.ch_a)
            elif op == "Abs(A)":
                return waveform.math("abs", self.ch_a)
        except (KeyError, ValueError):
            return None
        return None
