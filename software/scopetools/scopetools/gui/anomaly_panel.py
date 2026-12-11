#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

from scopetools.core.anomaly import AnomalyDetector

# Anomaly Detection Panel --------------------------------------------------------------------------

class AnomalyPanel:
    """Statistical anomaly detection: flags captures that deviate >N sigma from norm."""
    def __init__(self):
        self.detector = AnomalyDetector()

    def create(self, width=300, height=155):
        with dpg.child_window(width=width, height=height):
            with dpg.group(horizontal=True):
                dpg.add_text("Anomaly", color=(100, 180, 255))
                dpg.add_spacer(width=5)
                cb = dpg.add_checkbox(label="On", tag="anomaly_enable",
                                      callback=self._on_enable)
                with dpg.tooltip(cb): dpg.add_text("Enable statistical anomaly detection")

            dpg.add_separator()

            with dpg.group(horizontal=True):
                dpg.add_text("Threshold:")
                dpg.add_slider_float(default_value=3.0, min_value=1.5, max_value=6.0,
                                     tag="anomaly_sigma", callback=self._on_sigma, width=80)
                dpg.add_text("sigma")

            dpg.add_button(label="Reset", callback=self._on_reset, width=50)
            dpg.add_text("", tag="anomaly_status", color=(150, 150, 150))
            dpg.add_text("", tag="anomaly_alert")

    def _on_enable(self, sender, value):
        self.detector.enabled = value

    def _on_sigma(self, sender, value):
        self.detector.threshold = value

    def _on_reset(self):
        self.detector.reset()
        dpg.set_value("anomaly_status", "Reset")
        dpg.set_value("anomaly_alert", "")

    def update(self, waveform):
        result = self.detector.check(waveform, channel=0)

        dpg.set_value("anomaly_status",
            f"Total: {self.detector.total_count}  Anomalies: {self.detector.anomaly_count}")

        if result.is_anomaly:
            reason = result.reasons[0] if result.reasons else "Unknown"
            dpg.set_value("anomaly_alert", f"ANOMALY: {reason}")
            dpg.configure_item("anomaly_alert", color=(255, 60, 60))
        elif self.detector.enabled and self.detector._count >= self.detector.warmup:
            dpg.set_value("anomaly_alert", "Normal")
            dpg.configure_item("anomaly_alert", color=(80, 255, 80))
        else:
            dpg.set_value("anomaly_alert",
                f"Warming up... ({self.detector._count}/{self.detector.warmup})")
            dpg.configure_item("anomaly_alert", color=(255, 200, 80))
