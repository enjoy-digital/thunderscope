#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
import dearpygui.dearpygui as dpg

# Waveform Plot ------------------------------------------------------------------------------------

MAX_DISPLAY_POINTS = 2000  # Decimate to this many points for rendering performance.

class WaveformPlot:
    """DearPyGui waveform plot widget with multi-channel overlay."""
    def __init__(self, channel_colors):
        self.channel_colors = channel_colors
        self.series_tags = {}

    def create(self):
        """Create the plot widget."""
        with dpg.plot(label="Waveform", tag="waveform_plot",
                      height=400, width=-1, anti_aliased=True):
            self.x_axis = dpg.add_plot_axis(dpg.mvXAxis, label="Time (us)", tag="x_axis")
            self.y_axis = dpg.add_plot_axis(dpg.mvYAxis, label="Voltage (V)", tag="y_axis")

            # Pre-create series for all 4 channels.
            for ch in range(4):
                color = self.channel_colors[ch]
                tag = f"series_ch{ch}"
                dpg.add_line_series([], [], label=f"CH{ch}", parent=self.y_axis, tag=tag)
                # Apply channel color via theme.
                with dpg.theme() as theme:
                    with dpg.theme_component(dpg.mvLineSeries):
                        dpg.add_theme_color(dpg.mvPlotCol_Line, color, category=dpg.mvThemeCat_Plots)
                dpg.bind_item_theme(tag, theme)
                self.series_tags[ch] = tag

    def update(self, waveform):
        """Update plot data from a Waveform object."""
        if waveform is None:
            return

        time_us = waveform.time_axis * 1e6  # Convert to microseconds.

        # Decimate for display if needed.
        n = len(time_us)
        stride = max(1, n // MAX_DISPLAY_POINTS)

        for ch in range(4):
            tag = self.series_tags[ch]
            if ch in waveform.raw_data:
                t_display = time_us[::stride].tolist()
                v_display = waveform.voltage(ch)[::stride].tolist()
                dpg.set_value(tag, [t_display, v_display])
            else:
                dpg.set_value(tag, [[], []])

        # Auto-fit axes on first update.
        dpg.fit_axis_data("x_axis")
        dpg.fit_axis_data("y_axis")
