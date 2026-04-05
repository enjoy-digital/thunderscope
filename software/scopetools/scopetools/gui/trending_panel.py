#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
import dearpygui.dearpygui as dpg

from scopetools.core.trending import ParameterTrend
from scopetools.gui.measurements import ALL_MEASUREMENTS, _fmt

# Parameter Trending Panel -------------------------------------------------------------------------

class TrendingPanel:
    """Parameter trending: plot measurement value over time across captures."""
    def __init__(self):
        self.trend = ParameterTrend()

    def create(self, height=490):
        with dpg.group():
            with dpg.group(horizontal=True):
                cb = dpg.add_checkbox(label="Enable Trending", tag="trend_enable",
                                      callback=self._on_enable)
                with dpg.tooltip(cb): dpg.add_text("Track a measurement over time")

                dpg.add_spacer(width=8)
                dpg.add_combo(ALL_MEASUREMENTS, default_value="Freq",
                              tag="trend_param", callback=self._on_param, width=70)
                dpg.add_combo(["CH1","CH2","CH3","CH4"], default_value="CH1",
                              tag="trend_ch", callback=self._on_ch, width=55)
                dpg.add_spacer(width=8)
                dpg.add_button(label="Clear", callback=self._on_clear)
                dpg.add_spacer(width=15)
                dpg.add_text("", tag="trend_summary", color=(180, 180, 180))

            with dpg.theme() as theme:
                with dpg.theme_component(dpg.mvPlot):
                    dpg.add_theme_color(dpg.mvPlotCol_PlotBg, (8, 8, 12),
                                        category=dpg.mvThemeCat_Plots)

            with dpg.plot(label="Parameter Trend", tag="trend_plot",
                          height=height - 30, width=-1, anti_aliased=True):
                dpg.bind_item_theme("trend_plot", theme)
                dpg.add_plot_axis(dpg.mvXAxis, label="Capture #", tag="trend_x")
                trend_y = dpg.add_plot_axis(dpg.mvYAxis, label="Value", tag="trend_y")

                dpg.add_line_series([], [], parent=trend_y, tag="trend_series",
                                    label="Trend")
                with dpg.theme() as t:
                    with dpg.theme_component(dpg.mvLineSeries):
                        dpg.add_theme_color(dpg.mvPlotCol_Line, (80, 200, 255),
                                            category=dpg.mvThemeCat_Plots)
                        dpg.add_theme_style(dpg.mvPlotStyleVar_LineWeight, 1.5,
                                            category=dpg.mvThemeCat_Plots)
                dpg.bind_item_theme("trend_series", t)

                # Mean line.
                dpg.add_line_series([], [], parent=trend_y, tag="trend_mean",
                                    label="Mean")
                with dpg.theme() as t:
                    with dpg.theme_component(dpg.mvLineSeries):
                        dpg.add_theme_color(dpg.mvPlotCol_Line, (255, 200, 80, 120),
                                            category=dpg.mvThemeCat_Plots)
                dpg.bind_item_theme("trend_mean", t)

    def _on_enable(self, sender, value):
        self.trend.enabled = value

    def _on_param(self, sender, value):
        self.trend.parameter = value
        self._on_clear()

    def _on_ch(self, sender, value):
        self.trend.channel = int(value[2]) - 1
        self._on_clear()

    def _on_clear(self):
        self.trend.reset()
        dpg.set_value("trend_series", [[], []])
        dpg.set_value("trend_mean", [[], []])
        dpg.set_value("trend_summary", "")

    def update(self, waveform):
        self.trend.record(waveform)

        if not self.trend.enabled or not self.trend.values:
            return

        x, y = self.trend.trend_data
        dpg.set_value("trend_series", [x.tolist(), y.tolist()])

        # Mean line.
        if len(y) > 1:
            mean_val = np.mean(y)
            dpg.set_value("trend_mean", [[float(x[0]), float(x[-1])], [mean_val, mean_val]])

        dpg.fit_axis_data("trend_x")
        dpg.fit_axis_data("trend_y")

        # Summary.
        s = self.trend.summary
        param = self.trend.parameter
        dpg.set_value("trend_summary",
            f"{param}: current={_fmt(param, s['current'])}  "
            f"mean={_fmt(param, s['mean'])}  "
            f"drift={_fmt(param, s['drift'])}  "
            f"n={s['count']}")
