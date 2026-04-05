#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
import dearpygui.dearpygui as dpg

# FFT Plot -----------------------------------------------------------------------------------------

MAX_DISPLAY_POINTS = 2000

class FFTPlot:
    """DearPyGui FFT spectrum plot widget."""
    def __init__(self, channel_colors):
        self.channel_colors = channel_colors
        self.series_tags = {}
        self.window = "hanning"

    def create(self, height=520):
        """Create the FFT plot widget."""
        with dpg.group():
            # Window selector.
            with dpg.group(horizontal=True):
                dpg.add_text("Window:")
                dpg.add_combo(
                    ["Hanning", "Blackman", "Rectangular"],
                    default_value="Hanning",
                    tag="fft_window",
                    callback=self._on_window,
                    width=120,
                )

            with dpg.plot(label="FFT Spectrum", tag="fft_plot",
                          height=height - 25, width=-1, anti_aliased=True):
                self.x_axis = dpg.add_plot_axis(dpg.mvXAxis, label="Frequency", tag="fft_x_axis")
                dpg.set_axis_limits_constraints("fft_x_axis", 0, float("inf"))
                self.y_axis = dpg.add_plot_axis(dpg.mvYAxis, label="Magnitude (dB)", tag="fft_y_axis")

                for ch in range(4):
                    color = self.channel_colors[ch]
                    tag = f"fft_series_ch{ch}"
                    dpg.add_line_series([], [], label=f"CH{ch}", parent=self.y_axis, tag=tag)
                    with dpg.theme() as theme:
                        with dpg.theme_component(dpg.mvLineSeries):
                            dpg.add_theme_color(dpg.mvPlotCol_Line, color, category=dpg.mvThemeCat_Plots)
                    dpg.bind_item_theme(tag, theme)
                    self.series_tags[ch] = tag

    def _on_window(self, sender, value):
        self.window = value.lower()

    def update(self, waveform):
        """Update FFT plot from a Waveform."""
        if waveform is None:
            return

        for ch in range(4):
            tag = self.series_tags[ch]
            if ch in waveform.raw_data:
                freqs, mag_db = waveform.fft(ch, window=self.window)

                # Choose frequency scale.
                max_freq = freqs[-1] if len(freqs) > 0 else 1
                if max_freq >= 1e6:
                    scale, unit = 1e-6, "MHz"
                elif max_freq >= 1e3:
                    scale, unit = 1e-3, "kHz"
                else:
                    scale, unit = 1.0, "Hz"

                dpg.configure_item("fft_x_axis", label=f"Frequency ({unit})")

                # Decimate for display.
                n = len(freqs)
                stride = max(1, n // MAX_DISPLAY_POINTS)
                f_display = (freqs[::stride] * scale).tolist()
                m_display = mag_db[::stride].tolist()
                dpg.set_value(tag, [f_display, m_display])
            else:
                dpg.set_value(tag, [[], []])

        dpg.fit_axis_data("fft_x_axis")
        dpg.fit_axis_data("fft_y_axis")
