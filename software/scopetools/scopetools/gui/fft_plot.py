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
MAX_PEAKS = 5

class FFTPlot:
    """Professional FFT spectrum plot with peak markers and averaging."""
    def __init__(self, channel_colors):
        self.channel_colors = channel_colors
        self.series_tags = {}
        self.window = "hanning"
        self.avg_mode = "none"   # "none", "rms", "peak_hold"
        self._avg_accum = {}     # {ch: accumulated magnitude array}
        self._avg_count = 0
        self._peak_hold = {}     # {ch: peak hold magnitude array}
        self._freq_scale = 1e-3
        self._freq_unit = "kHz"

    def create(self, height=520):
        with dpg.group():
            with dpg.group(horizontal=True):
                dpg.add_text("Window:")
                w = dpg.add_combo(
                    ["Hanning", "Blackman", "Rectangular"],
                    default_value="Hanning", tag="fft_window",
                    callback=self._on_window, width=100)
                with dpg.tooltip(w): dpg.add_text("FFT window function")

                dpg.add_spacer(width=10)
                dpg.add_text("Avg:")
                a = dpg.add_combo(
                    ["None", "RMS Avg", "Peak Hold"],
                    default_value="None", tag="fft_avg",
                    callback=self._on_avg, width=100)
                with dpg.tooltip(a): dpg.add_text("Spectral averaging mode")

                dpg.add_spacer(width=10)
                b = dpg.add_button(label="Clear", callback=self._on_clear, width=50)
                with dpg.tooltip(b): dpg.add_text("Clear averaging/peak hold buffer")

                dpg.add_spacer(width=15)
                # Peak markers readout.
                dpg.add_text("", tag="fft_peaks_text", color=(255, 200, 80))

            # Plot theme.
            with dpg.theme() as plot_theme:
                with dpg.theme_component(dpg.mvPlot):
                    dpg.add_theme_color(dpg.mvPlotCol_PlotBg, (8, 8, 12), category=dpg.mvThemeCat_Plots)

            with dpg.plot(label="", tag="fft_plot",
                          height=height - 30, width=-1, anti_aliased=True, no_title=True):
                dpg.bind_item_theme("fft_plot", plot_theme)
                self.x_axis = dpg.add_plot_axis(dpg.mvXAxis, label="Frequency", tag="fft_x_axis")
                dpg.set_axis_limits_constraints("fft_x_axis", 0, float("inf"))
                self.y_axis = dpg.add_plot_axis(dpg.mvYAxis, label="Magnitude (dB)", tag="fft_y_axis")

                for ch in range(4):
                    color = self.channel_colors[ch]
                    tag = f"fft_series_ch{ch}"
                    dpg.add_line_series([], [], label=f"CH{ch+1}", parent=self.y_axis, tag=tag)
                    with dpg.theme() as theme:
                        with dpg.theme_component(dpg.mvLineSeries):
                            dpg.add_theme_color(dpg.mvPlotCol_Line, color, category=dpg.mvThemeCat_Plots)
                    dpg.bind_item_theme(tag, theme)
                    self.series_tags[ch] = tag

                # Peak marker annotations.
                for i in range(MAX_PEAKS):
                    dpg.add_plot_annotation(
                        label="", tag=f"fft_peak_{i}",
                        default_value=(0, 0), offset=(0, -15),
                        color=(255, 200, 80), clamped=True)

    def _on_window(self, sender, value):
        self.window = value.lower()

    def _on_avg(self, sender, value):
        mode_map = {"None": "none", "RMS Avg": "rms", "Peak Hold": "peak_hold"}
        self.avg_mode = mode_map.get(value, "none")
        self._on_clear()

    def _on_clear(self):
        self._avg_accum.clear()
        self._avg_count = 0
        self._peak_hold.clear()

    def update(self, waveform):
        if waveform is None:
            return

        all_peaks = []

        for ch in range(4):
            tag = self.series_tags[ch]
            if ch in waveform.raw_data:
                freqs, mag_db = waveform.fft(ch, window=self.window)

                # Apply averaging.
                mag_display = self._apply_averaging(ch, mag_db)

                # Frequency scale.
                max_freq = freqs[-1] if len(freqs) > 0 else 1
                if max_freq >= 1e6:
                    self._freq_scale, self._freq_unit = 1e-6, "MHz"
                elif max_freq >= 1e3:
                    self._freq_scale, self._freq_unit = 1e-3, "kHz"
                else:
                    self._freq_scale, self._freq_unit = 1.0, "Hz"

                dpg.configure_item("fft_x_axis", label=f"Frequency ({self._freq_unit})")

                # Decimate for display.
                n = len(freqs)
                stride = max(1, n // MAX_DISPLAY_POINTS)
                f_disp = (freqs[::stride] * self._freq_scale).tolist()
                m_disp = mag_display[::stride].tolist()
                dpg.set_value(tag, [f_disp, m_disp])

                # Find peaks (on first active channel only for markers).
                if not all_peaks:
                    peaks = self._find_peaks(freqs, mag_display, n_peaks=MAX_PEAKS)
                    all_peaks = peaks
            else:
                dpg.set_value(tag, [[], []])

        # Update peak markers.
        self._update_peak_markers(all_peaks)

        dpg.fit_axis_data("fft_x_axis")
        dpg.fit_axis_data("fft_y_axis")

    def _apply_averaging(self, ch, mag_db):
        """Apply spectral averaging."""
        if self.avg_mode == "none":
            return mag_db

        # Convert from dB to linear for averaging.
        mag_lin = 10 ** (mag_db / 20.0)

        if self.avg_mode == "rms":
            if ch not in self._avg_accum or len(self._avg_accum[ch]) != len(mag_lin):
                self._avg_accum[ch] = mag_lin ** 2
                self._avg_count = 1
            else:
                self._avg_count += 1
                alpha = 1.0 / min(self._avg_count, 32)
                self._avg_accum[ch] = self._avg_accum[ch] * (1 - alpha) + (mag_lin ** 2) * alpha
            result = np.sqrt(self._avg_accum[ch])
            return 20 * np.log10(np.maximum(result, 1e-12))

        elif self.avg_mode == "peak_hold":
            if ch not in self._peak_hold or len(self._peak_hold[ch]) != len(mag_db):
                self._peak_hold[ch] = mag_db.copy()
            else:
                self._peak_hold[ch] = np.maximum(self._peak_hold[ch], mag_db)
            return self._peak_hold[ch]

        return mag_db

    def _find_peaks(self, freqs, mag_db, n_peaks=5):
        """Find top N spectral peaks."""
        if len(mag_db) < 5:
            return []

        # Simple peak detection: local maxima above neighbors.
        peaks = []
        for i in range(2, len(mag_db) - 2):
            if (mag_db[i] > mag_db[i-1] and mag_db[i] > mag_db[i+1] and
                mag_db[i] > mag_db[i-2] and mag_db[i] > mag_db[i+2]):
                peaks.append((freqs[i], float(mag_db[i])))

        # Sort by magnitude (highest first).
        peaks.sort(key=lambda p: p[1], reverse=True)
        return peaks[:n_peaks]

    def _update_peak_markers(self, peaks):
        """Update peak annotation markers on the plot."""
        for i in range(MAX_PEAKS):
            tag = f"fft_peak_{i}"
            if i < len(peaks):
                freq, mag = peaks[i]
                freq_scaled = freq * self._freq_scale
                label = f"P{i+1}: {freq_scaled:.1f}{self._freq_unit} ({mag:.1f}dB)"
                dpg.set_value(tag, (freq_scaled, mag))
                dpg.configure_item(tag, label=label)
            else:
                dpg.set_value(tag, (0, -200))
                dpg.configure_item(tag, label="")

        # Summary text.
        if peaks:
            parts = [f"P{i+1}:{p[0]*self._freq_scale:.1f}{self._freq_unit}"
                     for i, p in enumerate(peaks[:3])]
            dpg.set_value("fft_peaks_text", "Peaks: " + "  ".join(parts))
        else:
            dpg.set_value("fft_peaks_text", "")
