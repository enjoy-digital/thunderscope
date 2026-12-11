#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

from scopetools.core.frequency_counter import FrequencyCounter

# Frequency Counter Panel (Dave Jones / Ken Shirriff approved) -------------------------------------

class CounterPanel:
    """High-precision frequency counter with statistics."""
    def __init__(self):
        self.counter = FrequencyCounter()
        self.enabled = True

    def create(self, width=350, height=130):
        with dpg.child_window(width=width, height=height):
            with dpg.group(horizontal=True):
                dpg.add_text("Freq Counter", color=(100, 180, 255))
                dpg.add_spacer(width=5)
                dpg.add_combo(["CH1","CH2","CH3","CH4"], default_value="CH1",
                              tag="cnt_ch", callback=self._on_ch, width=50)
                dpg.add_button(label="Rst", callback=self._on_reset, width=28)

            dpg.add_separator()

            # Big frequency display.
            dpg.add_text("--- Hz", tag="cnt_freq", color=(255, 255, 80))
            # Details.
            dpg.add_text("", tag="cnt_detail", color=(140, 140, 140))
            dpg.add_text("", tag="cnt_stats", color=(100, 100, 100))

    def _on_ch(self, sender, value):
        self.counter.channel = int(value[2]) - 1
        self.counter.reset()

    def _on_reset(self):
        self.counter.reset()

    def update(self, waveform):
        if not self.enabled:
            return
        r = self.counter.measure(waveform)
        if r.frequency <= 0:
            dpg.set_value("cnt_freq", "--- Hz")
            dpg.set_value("cnt_detail", "")
            return

        # Format with maximum precision.
        if r.frequency >= 1e6:
            dpg.set_value("cnt_freq", f"{r.frequency/1e6:.6f} MHz")
        elif r.frequency >= 1e3:
            dpg.set_value("cnt_freq", f"{r.frequency/1e3:.6f} kHz")
        else:
            dpg.set_value("cnt_freq", f"{r.frequency:.6f} Hz")

        dpg.set_value("cnt_detail",
            f"Period: {r.period*1e6:.3f} us | Duty: {r.duty_cycle:.1f}% | Edges: {r.edge_count}")
        if r.count > 1:
            dpg.set_value("cnt_stats",
                f"Mean: {r.freq_mean:.2f} Hz | Std: {r.freq_std:.2f} | n={r.count}")
