#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
import dearpygui.dearpygui as dpg

from scopetools.core.bode import compute_bode

# Bode Plot ----------------------------------------------------------------------------------------

class BodePlot:
    """Bode plot: frequency response (gain + phase) from input/output channels."""
    def __init__(self):
        self.ch_input = 0
        self.ch_output = 1

    def create(self, height=520):
        with dpg.group():
            with dpg.group(horizontal=True):
                dpg.add_text("Input:")
                dpg.add_combo(["CH1","CH2","CH3","CH4"], default_value="CH1",
                              tag="bode_in", callback=self._on_in, width=55)
                dpg.add_text("Output:")
                dpg.add_combo(["CH1","CH2","CH3","CH4"], default_value="CH2",
                              tag="bode_out", callback=self._on_out, width=55)
                dpg.add_spacer(width=10)
                dpg.add_text("", tag="bode_info", color=(140, 140, 140))

            # Gain plot.
            with dpg.plot(label="Gain", tag="bode_gain_plot",
                          height=(height - 30) // 2, width=-1, anti_aliased=True):
                with dpg.theme() as t:
                    with dpg.theme_component(dpg.mvPlot):
                        dpg.add_theme_color(dpg.mvPlotCol_PlotBg, (8,8,12), category=dpg.mvThemeCat_Plots)
                dpg.bind_item_theme("bode_gain_plot", t)
                dpg.add_plot_axis(dpg.mvXAxis, label="Frequency", tag="bode_gx",
                                   log_scale=True)
                gy = dpg.add_plot_axis(dpg.mvYAxis, label="Gain (dB)", tag="bode_gy")
                dpg.add_line_series([], [], parent=gy, tag="bode_gain_series", label="Gain")
                with dpg.theme() as t:
                    with dpg.theme_component(dpg.mvLineSeries):
                        dpg.add_theme_color(dpg.mvPlotCol_Line, (80, 200, 255),
                                            category=dpg.mvThemeCat_Plots)
                dpg.bind_item_theme("bode_gain_series", t)

            # Phase plot.
            with dpg.plot(label="Phase", tag="bode_phase_plot",
                          height=(height - 30) // 2, width=-1, anti_aliased=True):
                with dpg.theme() as t:
                    with dpg.theme_component(dpg.mvPlot):
                        dpg.add_theme_color(dpg.mvPlotCol_PlotBg, (8,8,12), category=dpg.mvThemeCat_Plots)
                dpg.bind_item_theme("bode_phase_plot", t)
                dpg.add_plot_axis(dpg.mvXAxis, label="Frequency", tag="bode_px",
                                   log_scale=True)
                py = dpg.add_plot_axis(dpg.mvYAxis, label="Phase (deg)", tag="bode_py")
                dpg.add_line_series([], [], parent=py, tag="bode_phase_series", label="Phase")
                with dpg.theme() as t:
                    with dpg.theme_component(dpg.mvLineSeries):
                        dpg.add_theme_color(dpg.mvPlotCol_Line, (255, 180, 80),
                                            category=dpg.mvThemeCat_Plots)
                dpg.bind_item_theme("bode_phase_series", t)

    def _on_in(self, sender, value):
        self.ch_input = int(value[2]) - 1

    def _on_out(self, sender, value):
        self.ch_output = int(value[2]) - 1

    def update(self, waveform):
        if waveform is None:
            return
        if self.ch_input not in waveform.raw_data or self.ch_output not in waveform.raw_data:
            dpg.set_value("bode_info", "Need both input and output channels enabled")
            return

        result = compute_bode(waveform, self.ch_input, self.ch_output)
        if len(result.frequencies) == 0:
            return

        f = result.frequencies.tolist()
        g = result.gain_db.tolist()
        p = result.phase_deg.tolist()

        dpg.set_value("bode_gain_series", [f, g])
        dpg.set_value("bode_phase_series", [f, p])
        dpg.fit_axis_data("bode_gx"); dpg.fit_axis_data("bode_gy")
        dpg.fit_axis_data("bode_px"); dpg.fit_axis_data("bode_py")

        # Info.
        if len(result.gain_db) > 0:
            dc_gain = result.gain_db[0]
            dpg.set_value("bode_info",
                f"DC gain: {dc_gain:.1f} dB | "
                f"CH{self.ch_input+1}->CH{self.ch_output+1}")
