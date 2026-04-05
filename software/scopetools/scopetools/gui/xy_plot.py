#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
import dearpygui.dearpygui as dpg

# XY Plot ------------------------------------------------------------------------------------------

MAX_DISPLAY_POINTS = 4000
PERSISTENCE_DEPTH  = 8

class XYPlot:
    """XY (Lissajous) plot widget: plots one channel vs another."""
    def __init__(self):
        self.ch_x = 0
        self.ch_y = 1
        self.persistence = False
        self._history = []

    def create(self, height=520):
        """Create the XY plot widget."""
        self._height = height
        with dpg.group():
            with dpg.group(horizontal=True):
                dpg.add_text("X:")
                dpg.add_combo(
                    ["CH1", "CH2", "CH3", "CH4"],
                    default_value="CH1",
                    tag="xy_ch_x",
                    callback=self._on_ch_x,
                    width=60,
                )
                dpg.add_text("Y:")
                dpg.add_combo(
                    ["CH1", "CH2", "CH3", "CH4"],
                    default_value="CH2",
                    tag="xy_ch_y",
                    callback=self._on_ch_y,
                    width=60,
                )
                dpg.add_checkbox(
                    label="Persist",
                    default_value=False,
                    tag="xy_persist",
                    callback=self._on_persist,
                )

            with dpg.plot(label="XY", tag="xy_plot",
                          height=self._height - 25, width=-1, anti_aliased=True,
                          equal_aspects=True):
                self.x_axis = dpg.add_plot_axis(dpg.mvXAxis, label="X (V)", tag="xy_x_axis")
                self.y_axis = dpg.add_plot_axis(dpg.mvYAxis, label="Y (V)", tag="xy_y_axis")

                # Current trace (bright green).
                dpg.add_line_series([], [], label="XY",
                                    parent=self.y_axis, tag="xy_series_current")
                with dpg.theme() as theme:
                    with dpg.theme_component(dpg.mvLineSeries):
                        dpg.add_theme_color(dpg.mvPlotCol_Line,
                                            (0, 255, 100, 255), category=dpg.mvThemeCat_Plots)
                dpg.bind_item_theme("xy_series_current", theme)

                # Persistence traces (dimmer).
                for i in range(PERSISTENCE_DEPTH):
                    alpha = max(20, 200 - i * 25)
                    tag = f"xy_series_hist_{i}"
                    dpg.add_line_series([], [], parent=self.y_axis, tag=tag)
                    with dpg.theme() as theme:
                        with dpg.theme_component(dpg.mvLineSeries):
                            dpg.add_theme_color(dpg.mvPlotCol_Line,
                                                (0, 180, 80, alpha), category=dpg.mvThemeCat_Plots)
                    dpg.bind_item_theme(tag, theme)

    def _on_ch_x(self, sender, value):
        self.ch_x = int(value[2]) - 1
        self._history.clear()

    def _on_ch_y(self, sender, value):
        self.ch_y = int(value[2]) - 1
        self._history.clear()

    def _on_persist(self, sender, value):
        self.persistence = value
        if not value:
            self._history.clear()
            for i in range(PERSISTENCE_DEPTH):
                dpg.set_value(f"xy_series_hist_{i}", [[], []])

    def update(self, waveform):
        """Update XY plot from a Waveform."""
        if waveform is None:
            return
        if self.ch_x not in waveform.raw_data or self.ch_y not in waveform.raw_data:
            return

        vx = waveform.voltage(self.ch_x)
        vy = waveform.voltage(self.ch_y)
        n = min(len(vx), len(vy))

        # Decimate.
        stride = max(1, n // MAX_DISPLAY_POINTS)
        x_data = vx[:n:stride].tolist()
        y_data = vy[:n:stride].tolist()

        # Update persistence history.
        if self.persistence:
            self._history.insert(0, (x_data, y_data))
            if len(self._history) > PERSISTENCE_DEPTH:
                self._history = self._history[:PERSISTENCE_DEPTH]
            for i, (hx, hy) in enumerate(self._history):
                dpg.set_value(f"xy_series_hist_{i}", [hx, hy])
            for i in range(len(self._history), PERSISTENCE_DEPTH):
                dpg.set_value(f"xy_series_hist_{i}", [[], []])

        dpg.set_value("xy_series_current", [x_data, y_data])

        dpg.configure_item("xy_x_axis", label=f"CH{self.ch_x + 1} (V)")
        dpg.configure_item("xy_y_axis", label=f"CH{self.ch_y + 1} (V)")
        dpg.fit_axis_data("xy_x_axis")
        dpg.fit_axis_data("xy_y_axis")
