#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
import dearpygui.dearpygui as dpg

from scopetools.core.harmonics import analyze_harmonics

# Harmonics Bar Chart (Ken Shirriff / Great Scott approved) ----------------------------------------

class HarmonicsPlot:
    """Bar chart showing amplitude of each harmonic individually."""
    def __init__(self):
        self.channel = 0
        self.n_harmonics = 10

    def create(self, height=520):
        with dpg.group():
            with dpg.group(horizontal=True):
                dpg.add_text("Channel:")
                dpg.add_combo(["CH1","CH2","CH3","CH4"], default_value="CH1",
                              tag="harm_ch", callback=self._on_ch, width=55)
                dpg.add_spacer(width=8)
                dpg.add_text("Harmonics:")
                dpg.add_combo(["5","10","15","20"], default_value="10",
                              tag="harm_n", callback=self._on_n, width=45)
                dpg.add_spacer(width=10)
                dpg.add_text("", tag="harm_info", color=(255, 200, 80))

            with dpg.theme() as theme:
                with dpg.theme_component(dpg.mvPlot):
                    dpg.add_theme_color(dpg.mvPlotCol_PlotBg, (8,8,12),
                                        category=dpg.mvThemeCat_Plots)

            with dpg.plot(label="", tag="harm_plot",
                          height=height - 30, width=-1, no_title=True):
                dpg.bind_item_theme("harm_plot", theme)
                self.x_axis = dpg.add_plot_axis(dpg.mvXAxis, label="Harmonic #",
                                                 tag="harm_x")
                hy = dpg.add_plot_axis(dpg.mvYAxis, label="Magnitude (dBc)",
                                        tag="harm_y")

                dpg.add_bar_series([], [], parent=hy, tag="harm_bars", weight=0.6)
                with dpg.theme() as t:
                    with dpg.theme_component(dpg.mvBarSeries):
                        dpg.add_theme_color(dpg.mvPlotCol_Fill, (80, 180, 255, 200),
                                            category=dpg.mvThemeCat_Plots)
                dpg.bind_item_theme("harm_bars", t)

    def _on_ch(self, sender, value):
        self.channel = int(value[2]) - 1

    def _on_n(self, sender, value):
        self.n_harmonics = int(value)

    def update(self, waveform):
        if waveform is None or self.channel not in waveform.raw_data:
            return

        result = analyze_harmonics(
            waveform.voltage(self.channel), waveform.sample_rate,
            n_harmonics=self.n_harmonics)

        if not result.harmonics:
            return

        x = [h.number for h in result.harmonics]
        y = [h.mag_db for h in result.harmonics]
        dpg.set_value("harm_bars", [x, y])
        dpg.fit_axis_data("harm_x")
        dpg.set_axis_limits("harm_y", -80, 5)

        f = result.fundamental_hz
        f_str = f"{f/1e3:.2f} kHz" if f >= 1e3 else f"{f:.1f} Hz"
        dpg.set_value("harm_info",
            f"Fund: {f_str} | THD: {result.thd_pct:.3f}% ({result.thd_db:.1f} dBc)")
