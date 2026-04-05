#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

# Timebase Panel -----------------------------------------------------------------------------------

SAMPLE_PRESETS = [1000, 5000, 10000, 50000, 100000, 500000, 1000000]
DOWNSAMPLING_PRESETS = [1, 2, 4, 8, 16, 32, 64, 128, 256]

class TimebasePanel:
    """Timebase / horizontal controls."""
    def __init__(self, on_changed_callback):
        self.on_changed = on_changed_callback
        self.n_samples = 10000
        self.downsampling = 1

    def create(self, width=210, height=160):
        with dpg.child_window(width=width, height=height):
            dpg.add_text("Timebase", color=(100, 180, 255))
            dpg.add_separator()

            dpg.add_combo(
                [str(n) for n in SAMPLE_PRESETS],
                default_value="10000",
                label="Samples",
                tag="tb_samples",
                callback=self._on_samples,
                width=100,
            )

            dpg.add_combo(
                [str(d) for d in DOWNSAMPLING_PRESETS],
                default_value="1",
                label="Downsamp.",
                tag="tb_downsampling",
                callback=self._on_downsampling,
                width=100,
            )

            dpg.add_text("Rate: 1000.0 MSa/s", tag="tb_rate_text")

    def _on_samples(self, sender, value):
        self.n_samples = int(value)
        self.on_changed(self.n_samples, self.downsampling)

    def _on_downsampling(self, sender, value):
        self.downsampling = int(value)
        effective = 1000.0 / max(self.downsampling, 1)
        dpg.set_value("tb_rate_text", f"Rate: {effective:.1f} MSa/s")
        self.on_changed(self.n_samples, self.downsampling)
