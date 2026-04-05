#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
import dearpygui.dearpygui as dpg

# Zoom Plot ----------------------------------------------------------------------------------------

MAX_DISPLAY_POINTS = 2000

class ZoomPlot:
    """Split-screen zoom: overview plot + detail plot."""
    def __init__(self, channel_colors):
        self.channel_colors = channel_colors
        self.zoom_start = 0.0   # Start of zoom region (us).
        self.zoom_end = 1.0     # End of zoom region (us).

    def create(self, overview_h=180, detail_h=320):
        """Create the zoom widget with overview + detail plots."""
        self._detail_h = detail_h
        with dpg.group():
            dpg.add_text("Drag the markers on the overview to select zoom region",
                         color=(120, 120, 120))

            # Overview plot (compact).
            with dpg.plot(label="Overview", tag="zoom_overview",
                          height=overview_h, width=-1, anti_aliased=True):
                self.ov_x = dpg.add_plot_axis(dpg.mvXAxis, label="Time (us)", tag="zoom_ov_x")
                self.ov_y = dpg.add_plot_axis(dpg.mvYAxis, label="V", tag="zoom_ov_y")

                for ch in range(4):
                    tag = f"zoom_ov_ch{ch}"
                    dpg.add_line_series([], [], parent=self.ov_y, tag=tag)
                    color = self.channel_colors[ch]
                    with dpg.theme() as theme:
                        with dpg.theme_component(dpg.mvLineSeries):
                            dpg.add_theme_color(dpg.mvPlotCol_Line,
                                (color[0], color[1], color[2], 150),
                                category=dpg.mvThemeCat_Plots)
                    dpg.bind_item_theme(tag, theme)

                # Zoom region markers.
                dpg.add_drag_line(label="Start", tag="zoom_start_line",
                                  color=(255, 200, 0, 180), default_value=0,
                                  callback=self._on_region_changed)
                dpg.add_drag_line(label="End", tag="zoom_end_line",
                                  color=(255, 200, 0, 180), default_value=1,
                                  callback=self._on_region_changed)

            # Detail plot (larger).
            with dpg.plot(label="Zoom Detail", tag="zoom_detail",
                          height=self._detail_h, width=-1, anti_aliased=True):
                self.det_x = dpg.add_plot_axis(dpg.mvXAxis, label="Time (us)", tag="zoom_det_x")
                self.det_y = dpg.add_plot_axis(dpg.mvYAxis, label="Voltage (V)", tag="zoom_det_y")

                for ch in range(4):
                    tag = f"zoom_det_ch{ch}"
                    dpg.add_line_series([], [], label=f"CH{ch + 1}", parent=self.det_y, tag=tag)
                    color = self.channel_colors[ch]
                    with dpg.theme() as theme:
                        with dpg.theme_component(dpg.mvLineSeries):
                            dpg.add_theme_color(dpg.mvPlotCol_Line, color,
                                                category=dpg.mvThemeCat_Plots)
                    dpg.bind_item_theme(tag, theme)

    def _on_region_changed(self, sender, value):
        self.zoom_start = min(dpg.get_value("zoom_start_line"), dpg.get_value("zoom_end_line"))
        self.zoom_end = max(dpg.get_value("zoom_start_line"), dpg.get_value("zoom_end_line"))

    def update(self, waveform):
        """Update both overview and detail plots."""
        if waveform is None:
            return

        time_us = waveform.time_axis * 1e6
        n = len(time_us)
        stride = max(1, n // MAX_DISPLAY_POINTS)

        # Overview.
        t_ov = time_us[::stride].tolist()
        for ch in range(4):
            tag = f"zoom_ov_ch{ch}"
            if ch in waveform.raw_data:
                v = waveform.voltage(ch)[::stride].tolist()
                dpg.set_value(tag, [t_ov, v])
            else:
                dpg.set_value(tag, [[], []])

        dpg.fit_axis_data("zoom_ov_x")
        dpg.fit_axis_data("zoom_ov_y")

        # Detail: extract zoomed region.
        if self.zoom_start >= self.zoom_end:
            return

        mask = (time_us >= self.zoom_start) & (time_us <= self.zoom_end)
        indices = np.where(mask)[0]

        if len(indices) == 0:
            return

        stride_det = max(1, len(indices) // MAX_DISPLAY_POINTS)
        t_det = time_us[indices[::stride_det]].tolist()

        for ch in range(4):
            tag = f"zoom_det_ch{ch}"
            if ch in waveform.raw_data:
                v = waveform.voltage(ch)[indices[::stride_det]].tolist()
                dpg.set_value(tag, [t_det, v])
            else:
                dpg.set_value(tag, [[], []])

        dpg.fit_axis_data("zoom_det_x")
        dpg.fit_axis_data("zoom_det_y")
