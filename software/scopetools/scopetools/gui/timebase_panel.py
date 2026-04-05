#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

# Timebase Panel -----------------------------------------------------------------------------------

# Standard scope time/div settings (in seconds).
# 10 horizontal divisions on screen, so total time = time_div * 10.
TIME_DIV_OPTIONS = [
    ("1ns",    1e-9),
    ("2ns",    2e-9),
    ("5ns",    5e-9),
    ("10ns",   10e-9),
    ("20ns",   20e-9),
    ("50ns",   50e-9),
    ("100ns",  100e-9),
    ("200ns",  200e-9),
    ("500ns",  500e-9),
    ("1us",    1e-6),
    ("2us",    2e-6),
    ("5us",    5e-6),
    ("10us",   10e-6),
    ("20us",   20e-6),
    ("50us",   50e-6),
    ("100us",  100e-6),
    ("200us",  200e-6),
    ("500us",  500e-6),
    ("1ms",    1e-3),
    ("2ms",    2e-3),
    ("5ms",    5e-3),
    ("10ms",   10e-3),
    ("20ms",   20e-3),
    ("50ms",   50e-3),
    ("100ms",  100e-3),
    ("200ms",  200e-3),
    ("500ms",  500e-3),
    ("1s",     1.0),
]

N_DIVS = 10  # Horizontal divisions on screen.
BASE_SAMPLE_RATE = 1e9  # 1 GSa/s base rate.

# For legacy compatibility.
SAMPLE_PRESETS = [1000, 5000, 10000, 50000, 100000, 500000, 1000000]

class TimebasePanel:
    """Timebase / horizontal controls.

    Configured in time/div like a real scope. Internally computes
    the required samples and downsampling ratio.
    """
    def __init__(self, on_changed_callback):
        self.on_changed = on_changed_callback
        self.time_div = 1e-6   # Default: 1us/div.
        self.n_samples = 10000
        self.downsampling = 1
        self._labels = [label for label, _ in TIME_DIV_OPTIONS]
        self._values = {label: val for label, val in TIME_DIV_OPTIONS}
        self._recompute()

    def _recompute(self):
        """Compute samples and downsampling from time/div setting."""
        total_time = self.time_div * N_DIVS  # Total capture duration.
        # Target ~10000 display points for good resolution.
        # downsampling = max(1, round(BASE_SAMPLE_RATE * total_time / target_samples))
        target_samples = 10000
        raw_samples = BASE_SAMPLE_RATE * total_time
        self.downsampling = max(1, int(raw_samples / target_samples))
        effective_rate = BASE_SAMPLE_RATE / self.downsampling
        self.n_samples = max(1000, int(effective_rate * total_time))
        # Clamp.
        self.n_samples = min(self.n_samples, 1000000)

    def create(self, width=210, height=160):
        with dpg.child_window(width=width, height=height):
            dpg.add_text("Timebase", color=(100, 180, 255))
            dpg.add_separator()

            # Time/div selector (the main control, like a real scope).
            c = dpg.add_combo(
                self._labels,
                default_value="1us",
                label="Time/div",
                tag="tb_timediv",
                callback=self._on_timediv,
                width=100,
            )
            with dpg.tooltip(c):
                dpg.add_text("Time per division (10 divisions on screen)")

            dpg.add_spacer(height=3)

            # Computed info display.
            dpg.add_text("10.0 us total", tag="tb_total_text", color=(170, 170, 170))
            dpg.add_text("10000 pts @ 1000.0 MSa/s", tag="tb_detail_text", color=(120, 120, 120))

            dpg.add_spacer(height=3)

            # Fine-tune: manual sample count (for advanced users).
            with dpg.group(horizontal=True):
                dpg.add_text("Fine:", color=(80, 80, 80))
                s = dpg.add_combo(
                    [str(n) for n in SAMPLE_PRESETS],
                    default_value="10000",
                    tag="tb_samples",
                    callback=self._on_samples_manual,
                    width=80,
                )
                with dpg.tooltip(s):
                    dpg.add_text("Manual sample count override (advanced)")

    def _on_timediv(self, sender, value):
        self.time_div = self._values.get(value, 1e-6)
        self._recompute()
        self._update_display()
        self.on_changed(self.n_samples, self.downsampling)

    def _on_samples_manual(self, sender, value):
        """Manual override of sample count."""
        self.n_samples = int(value)
        self.on_changed(self.n_samples, self.downsampling)
        self._update_display()

    def _update_display(self):
        """Update the info text."""
        total_time = self.time_div * N_DIVS
        if total_time >= 1.0:
            total_str = f"{total_time:.1f} s total"
        elif total_time >= 1e-3:
            total_str = f"{total_time*1e3:.1f} ms total"
        elif total_time >= 1e-6:
            total_str = f"{total_time*1e6:.1f} us total"
        else:
            total_str = f"{total_time*1e9:.1f} ns total"

        effective_rate = BASE_SAMPLE_RATE / max(self.downsampling, 1)
        if effective_rate >= 1e9:
            rate_str = f"{effective_rate/1e9:.1f} GSa/s"
        elif effective_rate >= 1e6:
            rate_str = f"{effective_rate/1e6:.1f} MSa/s"
        elif effective_rate >= 1e3:
            rate_str = f"{effective_rate/1e3:.1f} kSa/s"
        else:
            rate_str = f"{effective_rate:.0f} Sa/s"

        dpg.set_value("tb_total_text", total_str)
        dpg.set_value("tb_detail_text", f"{self.n_samples} pts @ {rate_str}")
        dpg.set_value("tb_samples", str(self.n_samples))
