#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
import dearpygui.dearpygui as dpg

# Spectrogram (Waterfall) Plot --------------------------------------------------------------------

WATERFALL_DEPTH    = 100
FFT_SIZE_OPTIONS   = [128, 256, 512, 1024, 2048, 4096, 8192]
DEFAULT_FFT_SIZE   = 1024

class SpectrogramPlot:
    """Time-frequency spectrogram (waterfall) display with configurable FFT size.

    Computes the FFT directly at the configured size (no resampling) to
    avoid interpolation artifacts. The FFT is applied to the last N samples
    of the capture, where N = FFT size.
    """
    def __init__(self):
        self.channel = 0
        self.window = "hanning"
        self.fft_size = DEFAULT_FFT_SIZE
        self._n_bins = DEFAULT_FFT_SIZE // 2 + 1  # rfft output size.
        self._frame_idx = 0
        self._heatmap_data = np.full((WATERFALL_DEPTH, self._n_bins), -120.0)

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
                    dpg.add_text("FFT window size in samples.\n"
                                 "Larger = finer frequency resolution, slower update.")
                dpg.add_spacer(width=8)
                dpg.add_button(label="Clear", callback=self._on_clear)
                dpg.add_spacer(width=10)
                dpg.add_text("", tag="spectro_info", color=(120, 120, 120))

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
                    cols=self._n_bins,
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
        if new_size != self.fft_size:
            self.fft_size = new_size
            self._n_bins = new_size // 2 + 1
            self._on_clear()

    def _on_clear(self):
        self._frame_idx = 0
        self._heatmap_data = np.full((WATERFALL_DEPTH, self._n_bins), -120.0)

    def update(self, waveform):
        if waveform is None:
            return
        if self.channel not in waveform.raw_data:
            return

        voltage = waveform.voltage(self.channel)
        n = len(voltage)
        fft_n = min(self.fft_size, n)

        if fft_n < 4:
            return

        # Take the last fft_n samples and compute FFT directly (no resampling).
        chunk = voltage[-fft_n:]

        # Apply window.
        if self.window == "hanning":
            w = np.hanning(fft_n)
        elif self.window == "blackman":
            w = np.blackman(fft_n)
        else:
            w = np.ones(fft_n)

        windowed = chunk * w
        fft_vals = np.fft.rfft(windowed)
        freqs = np.fft.rfftfreq(fft_n, d=1.0 / waveform.sample_rate)

        # Magnitude in dB.
        magnitude = np.abs(fft_vals) * 2.0 / fft_n
        magnitude[0] /= 2.0
        mag_db = 20 * np.log10(np.maximum(magnitude, 1e-12))

        # Ensure mag_db matches _n_bins (rfft output = fft_n//2 + 1).
        actual_bins = len(mag_db)
        if actual_bins != self._n_bins:
            # FFT size was smaller than configured - pad or truncate.
            if actual_bins < self._n_bins:
                mag_db = np.pad(mag_db, (0, self._n_bins - actual_bins), constant_values=-120)
                freqs = np.pad(freqs, (0, self._n_bins - actual_bins), constant_values=0)
            else:
                mag_db = mag_db[:self._n_bins]
                freqs = freqs[:self._n_bins]

        # Scroll waterfall.
        self._heatmap_data = np.roll(self._heatmap_data, 1, axis=0)
        self._heatmap_data[0, :] = mag_db
        self._frame_idx += 1

        # Frequency scale.
        max_freq = freqs[-1] if len(freqs) > 0 else 1
        if max_freq >= 1e6:
            scale, unit = 1e-6, "MHz"
        elif max_freq >= 1e3:
            scale, unit = 1e-3, "kHz"
        else:
            scale, unit = 1.0, "Hz"

        dpg.configure_item("spectro_x_axis", label=f"Frequency ({unit})")

        # Resolution info.
        freq_res = waveform.sample_rate / fft_n if fft_n > 0 else 0
        if freq_res >= 1e3:
            res_str = f"{freq_res/1e3:.1f} kHz"
        else:
            res_str = f"{freq_res:.0f} Hz"
        dpg.set_value("spectro_info", f"Resolution: {res_str}  |  Bins: {actual_bins}")

        # Update heatmap.
        try:
            dpg.configure_item("spectro_heatmap",
                bounds_min=(0, 0),
                bounds_max=(max_freq * scale, WATERFALL_DEPTH),
                cols=self._n_bins,
                rows=WATERFALL_DEPTH)
            dpg.set_value("spectro_heatmap",
                [self._heatmap_data.flatten().tolist(),
                 WATERFALL_DEPTH, self._n_bins,
                 0, 0,
                 max_freq * scale, WATERFALL_DEPTH])
        except Exception:
            pass

        dpg.fit_axis_data("spectro_x_axis")
        dpg.fit_axis_data("spectro_y_axis")
