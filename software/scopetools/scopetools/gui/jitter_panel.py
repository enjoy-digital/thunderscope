#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
import dearpygui.dearpygui as dpg

from scopetools.core.jitter import analyze_jitter

# Jitter Analysis Panel (EZJIT-class) -------------------------------------------------------------

class JitterPanel:
    """Jitter analysis panel with histogram, bathtub curve, and RJ/DJ decomposition."""
    def __init__(self, channel_colors):
        self.channel_colors = channel_colors
        self.channel = 0
        self.enabled = False
        self._last_result = None

    def create(self, height=490):
        with dpg.group():
            with dpg.group(horizontal=True):
                dpg.add_checkbox(label="Enable Jitter Analysis", tag="jitter_enable",
                                 callback=self._on_enable)
                dpg.add_spacer(width=8)
                dpg.add_combo(["CH1","CH2","CH3","CH4"], default_value="CH1",
                              tag="jitter_ch", callback=self._on_ch, width=55)
                dpg.add_spacer(width=15)
                # Results summary.
                dpg.add_text("", tag="jitter_summary", color=(255, 200, 80))

            with dpg.group(horizontal=True):
                # Jitter histogram.
                with dpg.plot(label="Period Jitter Histogram", tag="jitter_hist_plot",
                              height=height // 2 - 20, width=-500, anti_aliased=True):
                    dpg.add_plot_axis(dpg.mvXAxis, label="Period (ns)", tag="jitter_hist_x")
                    jh_y = dpg.add_plot_axis(dpg.mvYAxis, label="Count", tag="jitter_hist_y")
                    dpg.add_bar_series([], [], parent=jh_y, tag="jitter_hist_bars", weight=1.0)
                    # Gaussian fit overlay.
                    dpg.add_line_series([], [], parent=jh_y, tag="jitter_hist_gauss",
                                        label="Gaussian fit")
                    with dpg.theme() as t:
                        with dpg.theme_component(dpg.mvLineSeries):
                            dpg.add_theme_color(dpg.mvPlotCol_Line, (255, 100, 80),
                                                category=dpg.mvThemeCat_Plots)
                    dpg.bind_item_theme("jitter_hist_gauss", t)

                dpg.add_spacer(width=5)

                # Results text panel.
                with dpg.child_window(width=490, height=height // 2 - 20):
                    dpg.add_text("Jitter Decomposition", color=(100, 180, 255))
                    dpg.add_separator()
                    for label in ["period_mean", "period_std", "tie_rms", "tie_pp",
                                  "rj", "dj", "tj"]:
                        dpg.add_text(f"{label}: ---", tag=f"jitter_{label}")

            # Bathtub curve.
            with dpg.plot(label="Bathtub Curve (BER vs UI)", tag="jitter_bathtub_plot",
                          height=height // 2 - 20, width=-1, anti_aliased=True):
                dpg.add_plot_axis(dpg.mvXAxis, label="UI", tag="bathtub_x")
                bt_y = dpg.add_plot_axis(dpg.mvYAxis, label="BER", tag="bathtub_y",
                                          log_scale=True)
                dpg.add_line_series([], [], parent=bt_y, tag="bathtub_series",
                                    label="BER")
                with dpg.theme() as t:
                    with dpg.theme_component(dpg.mvLineSeries):
                        dpg.add_theme_color(dpg.mvPlotCol_Line, (80, 200, 255),
                                            category=dpg.mvThemeCat_Plots)
                dpg.bind_item_theme("bathtub_series", t)

    def _on_enable(self, sender, value):
        self.enabled = value

    def _on_ch(self, sender, value):
        self.channel = int(value[2]) - 1

    def update(self, waveform):
        if not self.enabled or waveform is None:
            return
        if self.channel not in waveform.raw_data:
            return

        voltage = waveform.voltage(self.channel)
        result = analyze_jitter(voltage, waveform.sample_rate)
        self._last_result = result

        if len(result.periods) == 0:
            dpg.set_value("jitter_summary", "No edges detected")
            return

        # Update histogram.
        bins_ns = result.hist_bins * 1e9
        dpg.set_value("jitter_hist_bars", [bins_ns.tolist(), result.hist_counts.tolist()])

        # Gaussian fit overlay.
        if len(bins_ns) > 2 and result.period_std > 0:
            x_fit = np.linspace(bins_ns[0], bins_ns[-1], 200)
            mean_ns = result.period_mean * 1e9
            std_ns = result.period_std * 1e9
            gauss = np.max(result.hist_counts) * np.exp(-0.5 * ((x_fit - mean_ns) / std_ns) ** 2)
            dpg.set_value("jitter_hist_gauss", [x_fit.tolist(), gauss.tolist()])

        dpg.fit_axis_data("jitter_hist_x")
        dpg.fit_axis_data("jitter_hist_y")

        # Bathtub curve.
        if len(result.bathtub_ui) > 0:
            dpg.set_value("bathtub_series",
                [result.bathtub_ui.tolist(), result.bathtub_ber.tolist()])
            dpg.fit_axis_data("bathtub_x")
            dpg.fit_axis_data("bathtub_y")

        # Results text.
        def fmt_time(v):
            if abs(v) >= 1e-6: return f"{v*1e6:.3f} us"
            if abs(v) >= 1e-9: return f"{v*1e9:.3f} ns"
            return f"{v*1e12:.1f} ps"

        dpg.set_value("jitter_period_mean", f"Period Mean:  {fmt_time(result.period_mean)}")
        dpg.set_value("jitter_period_std",  f"Period Jitter (RMS): {fmt_time(result.period_std)}")
        dpg.set_value("jitter_tie_rms",     f"TIE RMS:     {fmt_time(result.tie_rms)}")
        dpg.set_value("jitter_tie_pp",      f"TIE Pk-Pk:   {fmt_time(result.tie_pp)}")
        dpg.set_value("jitter_rj",          f"RJ (Random):  {fmt_time(result.rj)}")
        dpg.set_value("jitter_dj",          f"DJ (Determ.): {fmt_time(result.dj)}")
        dpg.set_value("jitter_tj",          f"TJ @1e-12:    {fmt_time(result.tj)}")

        dpg.set_value("jitter_summary",
            f"TJ={fmt_time(result.tj)}  RJ={fmt_time(result.rj)}  DJ={fmt_time(result.dj)}")
