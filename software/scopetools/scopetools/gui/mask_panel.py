#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

from scopetools.core.mask_test import MaskTester

# Mask Test Panel ----------------------------------------------------------------------------------

class MaskPanel:
    """Pass/fail mask testing panel."""
    def __init__(self, get_waveform_fn):
        self.get_waveform = get_waveform_fn
        self.tester = MaskTester()
        self.enabled = False
        self.tolerance = 10.0

    def create(self, width=195, height=160):
        with dpg.child_window(width=width, height=height):
            dpg.add_text("Mask Test", color=(100, 180, 255))
            dpg.add_separator()

            dpg.add_checkbox(label="Enable", tag="mask_enable",
                             callback=self._on_enable)

            dpg.add_slider_float(
                label="Tol %",
                default_value=10.0,
                min_value=1.0,
                max_value=50.0,
                tag="mask_tolerance",
                callback=self._on_tolerance,
                width=80,
            )

            dpg.add_button(label="Set Mask", callback=self._on_set_mask, width=-1)

            dpg.add_text("Pass: 0  Fail: 0", tag="mask_result", color=(150, 150, 150))
            dpg.add_text("", tag="mask_indicator")

    def _on_enable(self, sender, value):
        self.enabled = value
        if not value:
            self.tester.total_tests = 0
            self.tester.pass_count = 0
            self.tester.fail_count = 0

    def _on_tolerance(self, sender, value):
        self.tolerance = value

    def _on_set_mask(self):
        waveform = self.get_waveform()
        if waveform is None:
            return
        ch = waveform.channel_list[0] if waveform.channel_list else 0
        self.tester.create_mask_from_waveform(waveform, ch, self.tolerance)
        dpg.set_value("mask_result", "Mask set! Testing...")

    def test(self, waveform):
        """Run mask test and update display.

        Returns:
            MaskTestResult or None.
        """
        if not self.enabled or self.tester.mask is None or waveform is None:
            return None

        result = self.tester.test(waveform)

        dpg.set_value("mask_result",
                       f"Pass: {result.pass_count}  Fail: {result.fail_count}")

        if result.passed:
            dpg.set_value("mask_indicator", "PASS")
            dpg.configure_item("mask_indicator", color=(0, 255, 0))
        else:
            dpg.set_value("mask_indicator", f"FAIL ({result.violation_count} pts)")
            dpg.configure_item("mask_indicator", color=(255, 0, 0))

        return result

    def get_mask_bounds(self, waveform):
        """Get mask upper/lower bounds for display.

        Returns:
            (upper, lower) voltage arrays or (None, None).
        """
        if not self.enabled or self.tester.mask is None or waveform is None:
            return None, None
        n = min(waveform.n_samples, self.tester.mask.n_samples)
        return self.tester.mask.upper[:n], self.tester.mask.lower[:n]
