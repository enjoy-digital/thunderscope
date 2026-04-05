#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
import dearpygui.dearpygui as dpg

# Spectrogram (Waterfall) Plot --------------------------------------------------------------------

WATERFALL_DEPTH = 100
FFT_SIZE_OPTIONS = [64, 128, 256, 512, 1024, 2048, 4096]
DEFAULT_FFT_SIZE = 512

class SpectrogramPlot:
    """Time-frequency spectrogram (waterfall) display with configurable FFT size.

    Shows FFT magnitude as a color-mapped 2D image where:
        X = frequency, Y = time (capture number), color = magnitude (dB).
    """
    def __init__(self):
        self.channel = 0
        self.window = "hanning"
        self.fft_bins = DEFAULT_FFT_SIZE
        self._frame_idx = 0
        self._freq_axis = None
        self._heatmap_data = np.full((WATERFALL_DEPTH, self.fft_bins), -120.0)

    def create(self, height=520):
        with dpg.group():
            with dpg.group(horizontal=True):
                dpg.add_text("Channel:")
                dpg.add_combo(["CH1", "CH2", "CH3", "CH4"], default_value="CH1",
                              tag="spectro_ch", callback=self._on_ch, width=60)
                dpg.add_spacer(width=8)
                dpg.add_text("Window:")
                dpg.add_combo(["Hanning", "Blackman", "Rectangular"], default_value="Hanning",
                              tag="spectro_window", callback=self._on_window, width=100)
                dpg.add_spacer(width=8)
                dpg.add_text("FFT Size:")
                c = dpg.add_combo(
                    [str(s) for s in FFT_SIZE_OPTIONS],
                    default_value=str(DEFAULT_FFT_SIZE),
                    tag="spectro_fft_size", callback=self._on_fft_size, width=70)
                with dpg.tooltip(c):
                    dpg.add_text("FFT size (more bins = finer frequency resolution, slower)")
                dpg.add_spacer(width=8)
                dpg.add_button(label="Clear", callback=self._on_clear)

            with dpg.colormap_registry():
                colors = [
                    [0, 0, 40, 255],
                    [0, 40, 120, 255],
                    [0, 140, 140, 255],
                    [0, 180, 60, 255],
                    [200, 200, 0, 255],
                    [255, 80, 0, 255],
                    [255, 0, 0, 255],
                ]
                self._colormap = dpg.add_colormap(colors, qualitative=False, tag="spectro_cmap")

            with dpg.plot(label="", tag="spectro_plot",
                          height=height - 30, width=-1, no_title=True):
                with dpg.theme() as theme:
                    with dpg.theme_component(dpg.mvPlot):
                        dpg.add_theme_color(dpg.mvPlotCol_PlotBg, (5, 5, 10),
                                            category=dpg.mvThemeCat_Plots)
                dpg.bind_item_theme("spectro_plot", theme)

                self.x_axis = dpg.add_plot_axis(dpg.mvXAxis, label="Frequency",
                                                 tag="spectro_x_axis")
                self.y_axis = dpg.add_plot_axis(dpg.mvYAxis, label="Time (frame #)",
                                                 tag="spectro_y_axis")

                dpg.add_heat_series(
                    self._heatmap_data.flatten().tolist(),
                    rows=WATERFALL_DEPTH,
                    cols=self.fft_bins,
                    scale_min=-100, scale_max=0,
                    label="Spectrogram",
                    parent=self.y_axis,
                    tag="spectro_heatmap",
                    bounds_min=(0, 0),
                    bounds_max=(1, WATERFALL_DEPTH),
                    format="",
                )
                dpg.bind_colormap("spectro_plot", self._colormap)

    def _on_ch(self, sender, value):
        self.channel = int(value[2]) - 1
        self._on_clear()

    def _on_window(self, sender, value):
        self.window = value.lower()

    def _on_fft_size(self, sender, value):
        new_size = int(value)
        if new_size != self.fft_bins:
            self.fft_bins = new_size
            self._on_clear()

    def _on_clear(self):
        self._frame_idx = 0
        self._heatmap_data = np.full((WATERFALL_DEPTH, self.fft_bins), -120.0)

    def update(self, waveform):
        if waveform is None:
            return
        if self.channel not in waveform.raw_data:
            return

        freqs, mag_db = waveform.fft(self.channel, window=self.window)

        # Resample to configured fft_bins.
        if len(mag_db) > self.fft_bins:
            indices = np.linspace(0, len(mag_db) - 1, self.fft_bins).astype(int)
            mag_row = mag_db[indices]
            freq_row = freqs[indices]
        else:
            mag_row = np.pad(mag_db, (0, max(0, self.fft_bins - len(mag_db))),
                             constant_values=-120)
            freq_row = np.pad(freqs, (0, max(0, self.fft_bins - len(freqs))),
                              constant_values=0)

        self._freq_axis = freq_row

        # Scroll waterfall.
        self._heatmap_data = np.roll(self._heatmap_data, 1, axis=0)
        self._heatmap_data[0, :] = mag_row
        self._frame_idx += 1

        # Frequency scale.
        max_freq = freq_row[-1] if len(freq_row) > 0 else 1
        if max_freq >= 1e6:
            scale, unit = 1e-6, "MHz"
        elif max_freq >= 1e3:
            scale, unit = 1e-3, "kHz"
        else:
            scale, unit = 1.0, "Hz"

        dpg.configure_item("spectro_x_axis", label=f"Frequency ({unit})")

        try:
            dpg.configure_item("spectro_heatmap",
                bounds_min=(0, 0),
                bounds_max=(max_freq * scale, WATERFALL_DEPTH))
            dpg.set_value("spectro_heatmap",
                [self._heatmap_data.flatten().tolist(),
                 WATERFALL_DEPTH, self.fft_bins,
                 0, 0,
                 max_freq * scale, WATERFALL_DEPTH])
        except Exception:
            pass

        dpg.fit_axis_data("spectro_x_axis")
        dpg.fit_axis_data("spectro_y_axis")
