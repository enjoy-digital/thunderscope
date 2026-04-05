#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
import dearpygui.dearpygui as dpg

from scopetools.gui.measurements import ALL_MEASUREMENTS, _fmt

# Measurement Histogram (Tektronix DPO-style) -----------------------------------------------------

MAX_HISTORY = 5000
NUM_BINS = 100

class MeasHistogramPlot:
    """Measurement parameter histogram: shows distribution of a measurement
    value collected over many captures.

    E.g. histogram of frequency over 1000 captures shows jitter distribution.
    """
    def __init__(self):
        self.parameter = "Freq"
        self.channel = 0
        self.enabled = True
        self._values = []

    def create(self, height=520):
        with dpg.group():
            with dpg.group(horizontal=True):
                dpg.add_text("Parameter:")
                dpg.add_combo(ALL_MEASUREMENTS, default_value="Freq",
                              tag="mhist_param", callback=self._on_param, width=70)
                dpg.add_spacer(width=5)
                dpg.add_text("Channel:")
                dpg.add_combo(["CH1","CH2","CH3","CH4"], default_value="CH1",
                              tag="mhist_ch", callback=self._on_ch, width=55)
                dpg.add_spacer(width=8)
                dpg.add_button(label="Clear", callback=self._on_clear)
                dpg.add_spacer(width=10)
                dpg.add_text("", tag="mhist_stats", color=(255, 200, 80))

            with dpg.theme() as theme:
                with dpg.theme_component(dpg.mvPlot):
                    dpg.add_theme_color(dpg.mvPlotCol_PlotBg, (8, 8, 12),
                                        category=dpg.mvThemeCat_Plots)

            with dpg.plot(label="", tag="mhist_plot",
                          height=height - 30, width=-1, no_title=True):
                dpg.bind_item_theme("mhist_plot", theme)
                self.x_axis = dpg.add_plot_axis(dpg.mvXAxis, label="Value",
                                                 tag="mhist_x_axis")
                mh_y = dpg.add_plot_axis(dpg.mvYAxis, label="Count",
                                          tag="mhist_y_axis")

                dpg.add_bar_series([], [], parent=mh_y, tag="mhist_bars",
                                    weight=1.0)
                with dpg.theme() as t:
                    with dpg.theme_component(dpg.mvBarSeries):
                        dpg.add_theme_color(dpg.mvPlotCol_Fill, (80, 160, 255, 180),
                                            category=dpg.mvThemeCat_Plots)
                dpg.bind_item_theme("mhist_bars", t)

                # Gaussian fit overlay.
                dpg.add_line_series([], [], parent=mh_y, tag="mhist_gauss",
                                    label="Gaussian")
                with dpg.theme() as t:
                    with dpg.theme_component(dpg.mvLineSeries):
                        dpg.add_theme_color(dpg.mvPlotCol_Line, (255, 100, 80),
                                            category=dpg.mvThemeCat_Plots)
                dpg.bind_item_theme("mhist_gauss", t)

    def _on_param(self, sender, value):
        self.parameter = value
        self._on_clear()

    def _on_ch(self, sender, value):
        self.channel = int(value[2]) - 1
        self._on_clear()

    def _on_clear(self):
        self._values.clear()
        dpg.set_value("mhist_bars", [[], []])
        dpg.set_value("mhist_gauss", [[], []])
        dpg.set_value("mhist_stats", "")

    def update(self, waveform):
        if not self.enabled or waveform is None:
            return
        if self.channel not in waveform.raw_data:
            return

        # Measure and accumulate.
        measurements = waveform.measure(self.channel)
        value = measurements.get(self.parameter, 0)
        if value == 0 and self.parameter in ("Freq", "Period"):
            return  # Skip invalid measurements.
        self._values.append(value)
        if len(self._values) > MAX_HISTORY:
            self._values = self._values[-MAX_HISTORY:]

        if len(self._values) < 3:
            return

        # Histogram.
        arr = np.array(self._values)
        counts, bin_edges = np.histogram(arr, bins=NUM_BINS)
        bin_centers = ((bin_edges[:-1] + bin_edges[1:]) / 2).tolist()
        dpg.set_value("mhist_bars", [bin_centers, counts.tolist()])

        # Gaussian fit.
        mean = float(np.mean(arr))
        std = float(np.std(arr))
        if std > 0:
            x_fit = np.linspace(arr.min(), arr.max(), 200)
            gauss = float(np.max(counts)) * np.exp(-0.5 * ((x_fit - mean) / std) ** 2)
            dpg.set_value("mhist_gauss", [x_fit.tolist(), gauss.tolist()])

        dpg.fit_axis_data("mhist_x_axis")
        dpg.fit_axis_data("mhist_y_axis")

        # Stats.
        dpg.set_value("mhist_stats",
            f"n={len(arr)} | mean={_fmt(self.parameter, mean)} | "
            f"std={_fmt(self.parameter, std)} | "
            f"min={_fmt(self.parameter, float(arr.min()))} | "
            f"max={_fmt(self.parameter, float(arr.max()))}")
