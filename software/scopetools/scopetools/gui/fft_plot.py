#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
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
        # Smoothed peak tracking.
        self._smooth_peaks = []
        self._peak_alpha = 0.15
        # Trace averaging.
        self._trace_accum = {}
        self._trace_depth = 16
        self._x_fitted = False
        self._spectrum_key = None  # (sample rate, points, window) of the accumulated spectra.
        self._bin_hz = 0.0
        # Span control: override capture settings for FFT.
        self.span_mode = "auto"
        self.span_ds = None
        self.span_n_samples = None
        self._auto_ds = None  # Auto-detected downsampling.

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

                dpg.add_spacer(width=10)
                dpg.add_text("Span:")
                s = dpg.add_combo(
                    ["Auto", "500 MHz", "100 MHz", "10 MHz", "1 MHz",
                     "100 kHz", "50 kHz", "10 kHz", "5 kHz"],
                    default_value="Auto", tag="fft_span",
                    callback=self._on_span, width=90)
                with dpg.tooltip(s):
                    dpg.add_text("Frequency span (max frequency displayed).\n"
                                 "Auto = follows timebase.\n"
                                 "Fixed span = captures at the required sample rate.")

                dpg.add_spacer(width=10)
                dpg.add_text("", tag="fft_span_info", color=(140, 140, 140))
                dpg.add_spacer(width=10)
                dpg.add_text("", tag="fft_peaks_text", color=(255, 200, 80))

            # Plot theme.
            with dpg.theme() as plot_theme:
                with dpg.theme_component(dpg.mvPlot):
                    dpg.add_theme_color(dpg.mvPlotCol_PlotBg, (8, 8, 12), category=dpg.mvThemeCat_Plots)

            with dpg.plot(label="", tag="fft_plot",
                          height=height - 30, width=-1, no_title=True):
                dpg.bind_item_theme("fft_plot", plot_theme)
                self.x_axis = dpg.add_plot_axis(dpg.mvXAxis, label="Frequency", tag="fft_x_axis")
                dpg.set_axis_limits_constraints("fft_x_axis", 0, float("inf"))
                self.y_axis = dpg.add_plot_axis(dpg.mvYAxis, label="Magnitude (dB re 1 V peak)", tag="fft_y_axis")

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
        self._on_clear()

    def _on_avg(self, sender, value):
        mode_map = {"None": "none", "RMS Avg": "rms", "Peak Hold": "peak_hold"}
        self.avg_mode = mode_map.get(value, "none")
        self._on_clear()

    SPAN_MAP = {
        "Auto":     0,
        "500 MHz":  500e6,
        "100 MHz":  100e6,
        "10 MHz":   10e6,
        "1 MHz":    1e6,
        "100 kHz":  100e3,
        "50 kHz":   50e3,
        "10 kHz":   10e3,
        "5 kHz":    5e3,
    }

    def _on_span(self, sender, value):
        span_hz = self.SPAN_MAP.get(value, 0)
        if span_hz == 0:
            self.span_mode = "auto"
            self.span_ds = None
            self.span_n_samples = None
        else:
            self.span_mode = "fixed"
            # Required sample rate = 2 * span (Nyquist).
            required_rate = span_hz * 2
            self.span_ds = max(1, int(1e9 / required_rate))
            # Use more samples for wider spans to keep resolution reasonable.
            # Target: at least 1000 frequency bins (resolution = span / 1000).
            self.span_n_samples = max(10000, min(100000, int(required_rate / span_hz * 2000)))
        self._on_clear()
        self._x_fitted = False

    def get_capture_override(self):
        """Return (downsampling, n_samples) override, or (None, None) for auto."""
        if self.span_mode == "fixed":
            return self.span_ds, self.span_n_samples
        if self._auto_ds is not None:
            return self._auto_ds, 10000
        return None, None

    def _on_clear(self):
        self._avg_accum.clear()
        self._avg_count = 0
        self._peak_hold.clear()
        self._smooth_peaks.clear()
        self._trace_accum.clear()
        self._x_fitted = False

    def update(self, waveform):
        if waveform is None:
            return

        all_peaks = []

        # The averages, the peak hold and the markers are spectra on one frequency axis: they
        # restart when it changes (sample rate, number of points) and with the window.
        key = (waveform.sample_rate, waveform.n_samples, waveform.mode, self.window)
        if key != self._spectrum_key:
            self._on_clear()
            self._spectrum_key = key

        for ch in range(4):
            tag = self.series_tags[ch]
            if ch in waveform.raw_data:
                freqs, mag_db = waveform.fft(ch, window=self.window)

                # Apply user-selected averaging (RMS / Peak Hold).
                mag_display = self._apply_averaging(ch, mag_db)

                # Apply trace smoothing (always on, reduces flicker).
                mag_display = self._smooth_trace(ch, mag_display)

                # Frequency scale.
                max_freq = freqs[-1] if len(freqs) > 0 else 1
                if max_freq >= 1e6:
                    self._freq_scale, self._freq_unit = 1e-6, "MHz"
                elif max_freq >= 1e3:
                    self._freq_scale, self._freq_unit = 1e-3, "kHz"
                else:
                    self._freq_scale, self._freq_unit = 1.0, "Hz"

                dpg.configure_item("fft_x_axis", label=f"Frequency ({self._freq_unit})")

                # Decimate for display: maximum of each group of bins (a line stays at its level).
                f_disp, m_disp = self._decimate(freqs, mag_display)
                self._bin_hz = float(freqs[1] - freqs[0]) if len(freqs) > 1 else 0.0
                dpg.set_value(tag, [(f_disp * self._freq_scale).tolist(), m_disp.tolist()])

                # Find peaks (on first active channel only for markers).
                if not all_peaks:
                    peaks = self._find_peaks(freqs, mag_display, n_peaks=MAX_PEAKS)
                    all_peaks = peaks
            else:
                dpg.set_value(tag, [[], []])

        # Update peak markers.
        self._update_peak_markers(all_peaks)

        # Lock Y axis to a fixed range.
        try:
            dpg.set_axis_limits("fft_y_axis", -100, 10)
        except Exception:
            pass

        # X axis: fit once then lock, unless span changed.
        if not self._x_fitted:
            dpg.fit_axis_data("fft_x_axis")
            self._x_fitted = True

        # Auto-span: detect fundamental and set span to ~20x fundamental.
        if self.span_mode == "auto" and waveform is not None and all_peaks:
            fund_freq = all_peaks[0][0]
            if fund_freq > 0:
                target_span = fund_freq * 20
                target_span = max(target_span, 5e3)  # At least 5kHz span.
                required_rate = target_span * 2
                auto_ds = max(1, int(1e9 / required_rate))
                if self._auto_ds != auto_ds:
                    self._auto_ds = auto_ds
                    self._x_fitted = False

        # Show span info.
        if waveform is not None:
            ch0 = next(iter(waveform.raw_data), None)
            rate, points = waveform.sample_rate, waveform.n_samples
            if ch0 is not None:  # Peak detect: spectrum of the pair means, at half the rate.
                view, rate = waveform.analysis_view(ch0)
                points = max(len(view), 1)
            nyquist = rate / 2
            if nyquist >= 1e6:
                span_str = f"Span: 0 - {nyquist/1e6:.1f} MHz"
            elif nyquist >= 1e3:
                span_str = f"Span: 0 - {nyquist/1e3:.1f} kHz"
            else:
                span_str = f"Span: 0 - {nyquist:.0f} Hz"
            res = rate / points
            if res >= 1e3:
                span_str += f"  (res: {res/1e3:.1f} kHz)"
            else:
                span_str += f"  (res: {res:.0f} Hz)"
            dpg.set_value("fft_span_info", span_str)

    @staticmethod
    def _decimate(freqs, mag_db, max_points=MAX_DISPLAY_POINTS):
        """Spectrum on at most ~max_points points: the maximum of each group of bins, at the
        frequency of this maximum."""
        n = len(freqs)
        stride = max(1, n // max_points)
        if stride == 1:
            return np.asarray(freqs), np.asarray(mag_db)
        groups = n // stride
        m = np.asarray(mag_db)[:groups*stride].reshape(groups, stride)
        f = np.asarray(freqs)[:groups*stride].reshape(groups, stride)
        k = np.argmax(m, axis=1)
        rows = np.arange(groups)
        return f[rows, k], m[rows, k]

    def _smooth_trace(self, ch, mag_db):
        """Average the last N FFT frames for a stable display.

        This is how real spectrum analyzers work: "video averaging"
        accumulates power over multiple sweeps to reduce noise variance.
        The signal peaks remain constant while noise averages down.
        """
        if ch not in self._trace_accum:
            self._trace_accum[ch] = []

        buf = self._trace_accum[ch]

        # Drop old frames if size changed.
        if buf and len(buf[0]) != len(mag_db):
            buf.clear()

        # Convert dB to linear power for averaging (averaging in dB is wrong).
        power = 10.0 ** (mag_db / 10.0)
        buf.append(power)
        if len(buf) > self._trace_depth:
            buf.pop(0)

        # Average power across frames, convert back to dB.
        avg_power = np.mean(buf, axis=0)
        return 10.0 * np.log10(np.maximum(avg_power, 1e-30))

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
        """Find top N spectral peaks with prominence filtering."""
        if len(mag_db) < 5:
            return []

        # Noise floor estimate: median of the spectrum.
        noise_floor = float(np.median(mag_db))
        min_prominence = 10.0  # Peak must be >10dB above noise floor.

        # Local maxima with prominence check.
        peaks = []
        for i in range(2, len(mag_db) - 2):
            if (mag_db[i] > mag_db[i-1] and mag_db[i] > mag_db[i+1] and
                mag_db[i] > mag_db[i-2] and mag_db[i] > mag_db[i+2]):
                prominence = mag_db[i] - noise_floor
                if prominence >= min_prominence:
                    peaks.append((freqs[i], float(mag_db[i])))

        peaks.sort(key=lambda p: p[1], reverse=True)
        return peaks[:n_peaks]

    def _update_peak_markers(self, peaks):
        """Update peak markers: the frequency is the one of the spectrum (never smoothed: a marker
        does not show a frequency that is not there), the level of a peak that stays on its bin
        is smoothed for a stable readout."""
        alpha = self._peak_alpha
        tolerance = 1.5 * self._bin_hz
        new_smooth = []
        for nf, nm in peaks[:MAX_PEAKS]:
            for sf, sm in self._smooth_peaks:
                if abs(nf - sf) <= tolerance:
                    nm = sm + alpha * (nm - sm)
                    break
            new_smooth.append((nf, nm))
        new_smooth.sort(key=lambda p: p[1], reverse=True)
        self._smooth_peaks = new_smooth

        # Render markers.
        for i in range(MAX_PEAKS):
            tag = f"fft_peak_{i}"
            if i < len(self._smooth_peaks):
                freq, mag = self._smooth_peaks[i]
                fs = freq * self._freq_scale
                label = f"P{i+1}: {fs:.2f} {self._freq_unit} ({mag:.1f} dB)"
                dpg.set_value(tag, (fs, mag))
                dpg.configure_item(tag, label=label)
            else:
                dpg.set_value(tag, (0, -200))
                dpg.configure_item(tag, label="")

        # Summary text.
        if self._smooth_peaks:
            parts = [f"P{i+1}: {p[0]*self._freq_scale:.2f} {self._freq_unit}"
                     for i, p in enumerate(self._smooth_peaks[:3])]
            dpg.set_value("fft_peaks_text", "Peaks: " + "  ".join(parts))
        else:
            dpg.set_value("fft_peaks_text", "")
