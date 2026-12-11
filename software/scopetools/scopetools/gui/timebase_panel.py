#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

from scopetools.core.scope_tables import (
    TIME_DIV_STEPS, N_TIME_DIVS as N_DIVS, BASE_SAMPLE_RATE,
)

# Timebase Panel -----------------------------------------------------------------------------------

TARGET_POINTS = 10000    # Points on the screen aimed at.
MAX_POINTS    = 1000000

class TimebasePanel:
    """Timebase panel with << / >> step buttons and scope-style display.

    The sample rate is chosen among the ones the device has for the enabled channels (get_rates):
    the slowest one giving TARGET_POINTS on the screen."""
    def __init__(self, on_changed_callback, get_rates=None):
        self.on_changed = on_changed_callback
        self.get_rates  = get_rates if get_rates else (lambda: [BASE_SAMPLE_RATE])
        self._step_index = 15  # Default: 100 us/div.
        self.n_samples = TARGET_POINTS
        self.samplerate = BASE_SAMPLE_RATE
        self._recompute()

    @property
    def time_div(self):
        return TIME_DIV_STEPS[self._step_index][1]

    @property
    def time_div_label(self):
        return TIME_DIV_STEPS[self._step_index][0]

    @property
    def window(self):
        return self.time_div * N_DIVS

    @property
    def downsampling(self):
        return max(1, int(round(BASE_SAMPLE_RATE / self.samplerate)))

    def _recompute(self):
        rates  = sorted(self.get_rates())
        enough = [r for r in rates if r * self.window >= TARGET_POINTS]
        self.samplerate = enough[0] if enough else rates[-1]
        self.n_samples  = max(100, min(int(round(self.samplerate * self.window)), MAX_POINTS))

    def refresh(self):
        """The available rates changed (channels, acquisition mode)."""
        self._recompute()
        self._update_display()

    def set_index(self, index):
        self._step_index = min(max(int(index), 0), len(TIME_DIV_STEPS) - 1)
        self.refresh()

    def create(self, width=210, height=160):
        with dpg.child_window(width=width, height=height):
            dpg.add_text("Horizontal", color=(100, 180, 255))
            dpg.add_separator()

            # Time/div display: [<<]  500 us/div  [>>]
            with dpg.group(horizontal=True):
                b = dpg.add_button(label="<<", callback=self._on_slower, width=28)
                with dpg.tooltip(b):
                    dpg.add_text("Zoom out (more time/div)")
                dpg.add_spacer(width=5)
                dpg.add_text(f"{self.time_div_label}/div",
                             tag="tb_timediv_display",
                             color=(255, 255, 255))
                dpg.add_spacer(width=5)
                b = dpg.add_button(label=">>", callback=self._on_faster, width=28)
                with dpg.tooltip(b):
                    dpg.add_text("Zoom in (less time/div)")

            dpg.add_spacer(height=3)

            # Window duration + sample info.
            dpg.add_text("", tag="tb_total_text", color=(170, 170, 170))
            dpg.add_text("", tag="tb_detail_text", color=(100, 100, 100))
            self._update_display()

    def _on_faster(self):
        if self._step_index > 0:
            self._step_index -= 1
            self._apply()

    def _on_slower(self):
        if self._step_index < len(TIME_DIV_STEPS) - 1:
            self._step_index += 1
            self._apply()

    def _apply(self):
        self._recompute()
        self._update_display()
        self.on_changed()

    def _update_display(self):
        dpg.set_value("tb_timediv_display", f"{self.time_div_label}/div")

        total = self.time_div * N_DIVS
        if total >= 1.0:      t_str = f"Window: {total:.1f} s"
        elif total >= 1e-3:   t_str = f"Window: {total*1e3:.1f} ms"
        elif total >= 1e-6:   t_str = f"Window: {total*1e6:.1f} us"
        else:                 t_str = f"Window: {total*1e9:.1f} ns"

        rate = self.samplerate
        if rate >= 1e9:       r_str = f"{rate/1e9:.1f} GSa/s"
        elif rate >= 1e6:     r_str = f"{rate/1e6:.1f} MSa/s"
        elif rate >= 1e3:     r_str = f"{rate/1e3:.1f} kSa/s"
        else:                 r_str = f"{rate:.0f} Sa/s"

        dpg.set_value("tb_total_text", t_str)
        dpg.set_value("tb_detail_text", f"{self.n_samples} pts @ {r_str}")
