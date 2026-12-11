#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
import dearpygui.dearpygui as dpg

# Histogram Plot -----------------------------------------------------------------------------------

NUM_BINS = 128

class HistogramPlot:
    """Vertical histogram showing amplitude distribution per channel."""
    def __init__(self, channel_colors):
        self.channel_colors = channel_colors
        self.series_tags = {}

    def create(self, height=520):
        with dpg.group():
            with dpg.plot(label="Histogram", tag="histogram_plot",
                          height=height, width=-1):

                # Custom theme.
                with dpg.theme() as theme:
                    with dpg.theme_component(dpg.mvPlot):
                        dpg.add_theme_color(dpg.mvPlotCol_PlotBg, (8, 8, 12),
                                            category=dpg.mvThemeCat_Plots)
                dpg.bind_item_theme("histogram_plot", theme)

                self.x_axis = dpg.add_plot_axis(dpg.mvXAxis, label="Count",
                                                 tag="hist_x_axis")
                self.y_axis = dpg.add_plot_axis(dpg.mvYAxis, label="Voltage (V)",
                                                 tag="hist_y_axis")

                for ch in range(4):
                    color = self.channel_colors[ch]
                    tag = f"hist_series_ch{ch}"
                    # Use bar series (horizontal bars = voltage bins vs count).
                    dpg.add_line_series([], [], label=f"CH{ch+1}",
                                        parent=self.y_axis, tag=tag)
                    with dpg.theme() as t:
                        with dpg.theme_component(dpg.mvLineSeries):
                            dpg.add_theme_color(dpg.mvPlotCol_Line, color,
                                                category=dpg.mvThemeCat_Plots)
                            dpg.add_theme_style(dpg.mvPlotStyleVar_LineWeight, 2.0,
                                                category=dpg.mvThemeCat_Plots)
                    dpg.bind_item_theme(tag, t)
                    self.series_tags[ch] = tag

    def update(self, waveform):
        """Update histogram from waveform data."""
        if waveform is None:
            return

        for ch in range(4):
            tag = self.series_tags[ch]
            if ch in waveform.raw_data:
                voltage = waveform.voltage(ch)
                counts, bin_edges = np.histogram(voltage, bins=NUM_BINS)
                bin_centers = ((bin_edges[:-1] + bin_edges[1:]) / 2).tolist()
                counts_list = counts.tolist()
                # Plot as: X=counts, Y=voltage (horizontal histogram).
                dpg.set_value(tag, [counts_list, bin_centers])
            else:
                dpg.set_value(tag, [[], []])

        dpg.fit_axis_data("hist_x_axis")
        dpg.fit_axis_data("hist_y_axis")
