#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
import dearpygui.dearpygui as dpg

# Waveform Density / Intensity Display ------------------------------------------------------------
#
# Instead of line traces, renders a 2D histogram where brightness/color
# shows how often the waveform passes through each pixel. This is the
# technique used by Keysight intensity grading and Tektronix DPX display.
#
# Rare events (glitches) appear as dim traces, while the main signal
# path appears as a bright/hot core. Jitter shows as a widened bright area.

DENSITY_W = 400   # Horizontal pixels (time bins).
DENSITY_H = 200   # Vertical pixels (voltage bins).
DECAY = 0.92      # Per-frame decay factor for infinite persistence.

class DensityPlot:
    """Color-graded waveform density display (Keysight/Tektronix DPX style)."""
    def __init__(self, channel_colors):
        self.channel_colors = channel_colors
        self.channel = 0
        self._density = np.zeros((DENSITY_H, DENSITY_W), dtype=np.float64)
        self._v_min = -2.0
        self._v_max = 2.0

    def create(self, height=520):
        with dpg.group():
            with dpg.group(horizontal=True):
                dpg.add_text("Channel:")
                dpg.add_combo(["CH1", "CH2", "CH3", "CH4"], default_value="CH1",
                              tag="density_ch", callback=self._on_ch, width=60)
                dpg.add_spacer(width=8)
                b = dpg.add_button(label="Clear", callback=self._on_clear)
                with dpg.tooltip(b):
                    dpg.add_text("Clear density accumulation")
                dpg.add_spacer(width=10)
                dpg.add_text("", tag="density_info", color=(140, 140, 140))

            # Thermal colormap: black -> blue -> cyan -> green -> yellow -> red -> white.
            with dpg.colormap_registry():
                colors = [
                    [0,   0,   0,   255],   # Black (zero).
                    [0,   0,   80,  255],   # Dark blue.
                    [0,   60,  160, 255],   # Blue.
                    [0,   160, 160, 255],   # Cyan.
                    [0,   200, 60,  255],   # Green.
                    [200, 220, 0,   255],   # Yellow.
                    [255, 100, 0,   255],   # Orange.
                    [255, 30,  30,  255],   # Red.
                    [255, 255, 255, 255],   # White (most frequent).
                ]
                self._colormap = dpg.add_colormap(colors, qualitative=False,
                                                   tag="density_cmap")

            with dpg.theme() as theme:
                with dpg.theme_component(dpg.mvPlot):
                    dpg.add_theme_color(dpg.mvPlotCol_PlotBg, (0, 0, 0),
                                        category=dpg.mvThemeCat_Plots)

            with dpg.plot(label="", tag="density_plot",
                          height=height - 30, width=-1, no_title=True):
                dpg.bind_item_theme("density_plot", theme)

                self.x_axis = dpg.add_plot_axis(dpg.mvXAxis, label="Time (us)",
                                                 tag="density_x_axis")
                self.y_axis = dpg.add_plot_axis(dpg.mvYAxis, label="Voltage (V)",
                                                 tag="density_y_axis")

                dpg.add_heat_series(
                    self._density.flatten().tolist(),
                    rows=DENSITY_H, cols=DENSITY_W,
                    scale_min=0, scale_max=1.0,
                    label="Density",
                    parent=self.y_axis,
                    tag="density_heatmap",
                    bounds_min=(0, self._v_min),
                    bounds_max=(1, self._v_max),
                    format="",
                )
                dpg.bind_colormap("density_plot", self._colormap)

    def _on_ch(self, sender, value):
        self.channel = int(value[2]) - 1
        self._on_clear()

    def _on_clear(self):
        self._density = np.zeros((DENSITY_H, DENSITY_W), dtype=np.float64)

    def update(self, waveform):
        if waveform is None:
            return
        if self.channel not in waveform.raw_data:
            return

        voltage = waveform.voltage(self.channel)
        n = len(voltage)
        time_us = waveform.time_axis * 1e6

        # Update voltage range from data.
        v_margin = 0.1 * (voltage.max() - voltage.min() + 0.01)
        self._v_min = float(voltage.min() - v_margin)
        self._v_max = float(voltage.max() + v_margin)

        # Decay old density (infinite persistence with fade).
        self._density *= DECAY

        # Rasterize waveform into the density grid.
        # Map time -> x bin, voltage -> y bin.
        t_min, t_max = float(time_us[0]), float(time_us[-1])
        if t_max <= t_min:
            return

        x_bins = np.clip(
            ((time_us - t_min) / (t_max - t_min) * (DENSITY_W - 1)).astype(int),
            0, DENSITY_W - 1)
        y_bins = np.clip(
            ((voltage - self._v_min) / (self._v_max - self._v_min) * (DENSITY_H - 1)).astype(int),
            0, DENSITY_H - 1)

        # Increment density at each (x, y) pixel the waveform passes through.
        # Also fill between consecutive samples for continuous trace.
        for i in range(n - 1):
            x0, y0 = x_bins[i], y_bins[i]
            x1, y1 = x_bins[i + 1], y_bins[i + 1]
            # Bresenham-lite: just hit the two endpoints and midpoint.
            self._density[y0, x0] += 1.0
            if x0 != x1 or y0 != y1:
                mx, my = (x0 + x1) // 2, (y0 + y1) // 2
                self._density[my, mx] += 0.5
        self._density[y_bins[-1], x_bins[-1]] += 1.0

        # Normalize for display (0 to 1).
        d_max = self._density.max()
        if d_max > 0:
            display = self._density / d_max
        else:
            display = self._density

        # Apply gamma for better contrast (enhances dim traces).
        display = np.power(display, 0.4)

        # Update heatmap.
        try:
            dpg.configure_item("density_heatmap",
                bounds_min=(t_min, self._v_min),
                bounds_max=(t_max, self._v_max),
                rows=DENSITY_H, cols=DENSITY_W)
            dpg.set_value("density_heatmap",
                [display.flatten().tolist(),
                 DENSITY_H, DENSITY_W,
                 t_min, self._v_min,
                 t_max, self._v_max])
        except Exception:
            pass

        dpg.fit_axis_data("density_x_axis")
        dpg.fit_axis_data("density_y_axis")

        # Info.
        dpg.set_value("density_info",
            f"V: {self._v_min:.2f} to {self._v_max:.2f} V | "
            f"Grid: {DENSITY_W}x{DENSITY_H} | "
            f"Peak hits: {d_max:.0f}")
