#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

# Timebase Panel -----------------------------------------------------------------------------------

# Standard 1-2-5 time/div sequence (seconds).
TIME_DIV_STEPS = [
    ("1ns",   1e-9),  ("2ns",   2e-9),  ("5ns",   5e-9),
    ("10ns",  10e-9), ("20ns",  20e-9), ("50ns",  50e-9),
    ("100ns", 100e-9),("200ns", 200e-9),("500ns", 500e-9),
    ("1us",   1e-6),  ("2us",   2e-6),  ("5us",   5e-6),
    ("10us",  10e-6), ("20us",  20e-6), ("50us",  50e-6),
    ("100us", 100e-6),("200us", 200e-6),("500us", 500e-6),
    ("1ms",   1e-3),  ("2ms",   2e-3),  ("5ms",   5e-3),
    ("10ms",  10e-3), ("20ms",  20e-3), ("50ms",  50e-3),
    ("100ms", 100e-3),("200ms", 200e-3),("500ms", 500e-3),
    ("1s",    1.0),
]

N_DIVS = 10
BASE_SAMPLE_RATE = 1e9

# For legacy compatibility.
SAMPLE_PRESETS = [1000, 5000, 10000, 50000, 100000, 500000, 1000000]

class TimebasePanel:
    """Timebase with +/- step buttons like a real scope knob."""
    def __init__(self, on_changed_callback):
        self.on_changed = on_changed_callback
        self._step_index = 15  # Default: 200us/div (shows ~2 periods of 1kHz).
        self.n_samples = 10000
        self.downsampling = 1
        self._recompute()

    @property
    def time_div(self):
        return TIME_DIV_STEPS[self._step_index][1]

    @property
    def time_div_label(self):
        return TIME_DIV_STEPS[self._step_index][0]

    def _recompute(self):
        total_time = self.time_div * N_DIVS
        target_samples = 10000
        raw_samples = BASE_SAMPLE_RATE * total_time
        self.downsampling = max(1, int(raw_samples / target_samples))
        effective_rate = BASE_SAMPLE_RATE / self.downsampling
        self.n_samples = max(1000, min(int(effective_rate * total_time), 1000000))

    def create(self, width=210, height=160):
        with dpg.child_window(width=width, height=height):
            dpg.add_text("Timebase", color=(100, 180, 255))
            dpg.add_separator()

            # Big time/div display with +/- buttons.
            with dpg.group(horizontal=True):
                b = dpg.add_button(label=" << ", callback=self._on_slower, tag="tb_slower")
                with dpg.tooltip(b):
                    dpg.add_text("Slower timebase (more time/div)")
                dpg.add_spacer(width=3)
                dpg.add_text(f" {self.time_div_label}/div ",
                             tag="tb_timediv_display",
                             color=(255, 255, 255))
                dpg.add_spacer(width=3)
                b = dpg.add_button(label=" >> ", callback=self._on_faster, tag="tb_faster")
                with dpg.tooltip(b):
                    dpg.add_text("Faster timebase (less time/div)")

            dpg.add_spacer(height=2)

            # Info.
            dpg.add_text("", tag="tb_total_text", color=(170, 170, 170))
            dpg.add_text("", tag="tb_detail_text", color=(120, 120, 120))
            self._update_display()

    def _on_faster(self):
        """Decrease time/div (zoom in on time axis)."""
        if self._step_index > 0:
            self._step_index -= 1
            self._apply()

    def _on_slower(self):
        """Increase time/div (zoom out on time axis)."""
        if self._step_index < len(TIME_DIV_STEPS) - 1:
            self._step_index += 1
            self._apply()

    def _apply(self):
        self._recompute()
        self._update_display()
        self.on_changed(self.n_samples, self.downsampling)

    def _update_display(self):
        dpg.set_value("tb_timediv_display", f" {self.time_div_label}/div ")

        total = self.time_div * N_DIVS
        if total >= 1.0:      t_str = f"{total:.1f} s"
        elif total >= 1e-3:   t_str = f"{total*1e3:.1f} ms"
        elif total >= 1e-6:   t_str = f"{total*1e6:.1f} us"
        else:                 t_str = f"{total*1e9:.1f} ns"

        rate = BASE_SAMPLE_RATE / max(self.downsampling, 1)
        if rate >= 1e9:       r_str = f"{rate/1e9:.1f} GSa/s"
        elif rate >= 1e6:     r_str = f"{rate/1e6:.1f} MSa/s"
        elif rate >= 1e3:     r_str = f"{rate/1e3:.1f} kSa/s"
        else:                 r_str = f"{rate:.0f} Sa/s"

        dpg.set_value("tb_total_text", f"Window: {t_str}")
        dpg.set_value("tb_detail_text", f"{self.n_samples} pts @ {r_str}")
