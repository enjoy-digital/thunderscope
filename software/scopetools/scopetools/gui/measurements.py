#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
import dearpygui.dearpygui as dpg

# Measurements Panel -------------------------------------------------------------------------------

class MeasurementsPanel:
    """Auto-measurements display panel."""
    def __init__(self, channel_colors):
        self.channel_colors = channel_colors

    def create(self):
        with dpg.child_window(width=250, height=120, tag="meas_panel"):
            dpg.add_text("Measurements", color=(100, 180, 255))
            dpg.add_separator()
            for ch in range(4):
                dpg.add_text(
                    f"CH{ch + 1}: ---",
                    tag=f"meas_ch{ch}",
                    color=self.channel_colors[ch],
                )

    def update(self, waveform):
        """Compute and display measurements for each active channel."""
        if waveform is None:
            return

        for ch in range(4):
            tag = f"meas_ch{ch}"
            if ch not in waveform.raw_data:
                dpg.set_value(tag, f"CH{ch + 1}: ---")
                continue

            v = waveform.voltage(ch)
            vmin = float(np.min(v))
            vmax = float(np.max(v))
            vpp  = vmax - vmin
            vrms = float(np.sqrt(np.mean(v ** 2)))
            freq = self._estimate_frequency(v, waveform.sample_rate)

            freq_str = f"{freq / 1e3:.1f}kHz" if freq > 0 else "---"
            dpg.set_value(tag,
                f"CH{ch + 1}: Vpp={vpp:.3f}V  Vrms={vrms:.3f}V  f={freq_str}")

    @staticmethod
    def _estimate_frequency(voltage, sample_rate):
        """Estimate signal frequency via zero-crossing detection."""
        if len(voltage) < 4:
            return 0
        mean = np.mean(voltage)
        centered = voltage - mean
        crossings = np.where(np.diff(np.signbit(centered)))[0]
        if len(crossings) < 2:
            return 0
        avg_half_period = np.mean(np.diff(crossings)) / sample_rate
        if avg_half_period <= 0:
            return 0
        return 1.0 / (2 * avg_half_period)
