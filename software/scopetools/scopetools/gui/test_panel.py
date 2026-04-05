#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

from scopetools.core.test_sequence import TestSequence

# Automated Test Panel -----------------------------------------------------------------------------

class TestPanel:
    """Automated test sequence with pass/fail criteria and HTML report generation."""
    def __init__(self, get_waveform_fn):
        self.get_waveform = get_waveform_fn
        self.sequence = TestSequence("Quick Test")
        self._last_result = None
        # Add default test steps.
        self.sequence.add_step("Vpp in range",   channel=0, measurement="Vpp",  min_value=0.1, max_value=20.0, unit="V")
        self.sequence.add_step("Frequency > 0",  channel=0, measurement="Freq", min_value=1.0, unit="Hz")
        self.sequence.add_step("Duty 20-80%",    channel=0, measurement="Duty", min_value=20,  max_value=80, unit="%")

    def create(self, width=350, height=155):
        with dpg.child_window(width=width, height=height):
            dpg.add_text("Auto Test", color=(100, 180, 255))
            dpg.add_separator()

            with dpg.group(horizontal=True):
                b = dpg.add_button(label="Run Test", callback=self._on_run, width=70)
                with dpg.tooltip(b): dpg.add_text("Run test sequence on current waveform")
                b = dpg.add_button(label="Report", callback=self._on_report, width=55)
                with dpg.tooltip(b): dpg.add_text("Generate HTML test report")

            dpg.add_text("", tag="test_result", color=(200, 200, 200))
            dpg.add_text("", tag="test_detail", color=(150, 150, 150))
            dpg.add_text("", tag="test_status", color=(255, 200, 80))

    def _on_run(self):
        waveform = self.get_waveform()
        if waveform is None:
            dpg.set_value("test_result", "No waveform!")
            return

        result = self.sequence.run(waveform)
        self._last_result = result

        if result.all_passed:
            dpg.set_value("test_result", f"PASS ({result.passed}/{result.total})")
            dpg.configure_item("test_result", color=(80, 255, 80))
        else:
            dpg.set_value("test_result", f"FAIL ({result.passed}/{result.total})")
            dpg.configure_item("test_result", color=(255, 80, 80))

        # Show first failure.
        for step in result.steps:
            if not step.passed:
                dpg.set_value("test_detail", f"Failed: {step.name} - {step.error}")
                break
        else:
            dpg.set_value("test_detail", "All steps passed")

    def _on_report(self):
        if self._last_result is None:
            dpg.set_value("test_status", "Run test first!")
            return
        filename = self.sequence.generate_html_report(self._last_result)
        dpg.set_value("test_status", f"Report: {filename}")
