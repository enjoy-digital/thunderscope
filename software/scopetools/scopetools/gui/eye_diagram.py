#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
import dearpygui.dearpygui as dpg

# Eye Diagram --------------------------------------------------------------------------------------

MAX_EYE_TRACES = 50
MAX_DISPLAY_PTS = 500

class EyeDiagram:
    """Eye diagram: overlays multiple bit periods of a serial signal.

    The user specifies a bit rate, and the waveform is sliced into
    segments of 2 UI (unit intervals) and overlaid on the same plot.
    """
    def __init__(self, channel_colors):
        self.channel_colors = channel_colors
        self.channel = 0
        self.bit_rate = 1e6  # Default 1 Mbit/s.
        self._traces = []

    def create(self, height=520):
        with dpg.group():
            with dpg.group(horizontal=True):
                dpg.add_text("Channel:")
                dpg.add_combo(["CH1","CH2","CH3","CH4"], default_value="CH1",
                              tag="eye_ch", callback=self._on_ch, width=60)
                dpg.add_spacer(width=8)
                dpg.add_text("Bit Rate:")
                br = dpg.add_input_float(default_value=1.0, tag="eye_bitrate",
                                         callback=self._on_bitrate, width=80,
                                         step=0.1, min_value=0.001)
                with dpg.tooltip(br): dpg.add_text("Bit rate in Mbit/s")
                dpg.add_text("Mbit/s")
                dpg.add_spacer(width=8)
                dpg.add_button(label="Clear", callback=self._on_clear)
                dpg.add_spacer(width=10)
                dpg.add_text("", tag="eye_info", color=(140, 140, 140))

            with dpg.theme() as theme:
                with dpg.theme_component(dpg.mvPlot):
                    dpg.add_theme_color(dpg.mvPlotCol_PlotBg, (5, 5, 8),
                                        category=dpg.mvThemeCat_Plots)

            with dpg.plot(label="", tag="eye_plot",
                          height=height - 30, width=-1, anti_aliased=True, no_title=True):
                dpg.bind_item_theme("eye_plot", theme)
                self.x_axis = dpg.add_plot_axis(dpg.mvXAxis, label="Time (UI)",
                                                 tag="eye_x_axis")
                self.y_axis = dpg.add_plot_axis(dpg.mvYAxis, label="Voltage (V)",
                                                 tag="eye_y_axis")

                # Pre-allocate trace series with decreasing alpha.
                for i in range(MAX_EYE_TRACES):
                    alpha = max(8, 180 - i * 3)
                    tag = f"eye_trace_{i}"
                    dpg.add_line_series([], [], parent=self.y_axis, tag=tag)
                    with dpg.theme() as t:
                        with dpg.theme_component(dpg.mvLineSeries):
                            dpg.add_theme_color(dpg.mvPlotCol_Line,
                                (0, 255, 100, alpha), category=dpg.mvThemeCat_Plots)
                            dpg.add_theme_style(dpg.mvPlotStyleVar_LineWeight, 1.0,
                                                category=dpg.mvThemeCat_Plots)
                    dpg.bind_item_theme(tag, t)

    def get_capture_override(self):
        """Return (downsampling, n_samples) for eye diagram capture.

        The eye needs at least 20 samples/bit and ~500 bit periods.
        """
        # Required rate = bit_rate * 20 (20 samples per UI).
        required_rate = self.bit_rate * 20
        ds = max(1, int(1e9 / required_rate))
        effective_rate = 1e9 / ds
        # Capture ~500 bit periods.
        n_bits = 500
        duration = n_bits / self.bit_rate
        n_samples = max(10000, min(100000, int(effective_rate * duration)))
        return ds, n_samples

    def _on_ch(self, sender, value):
        self.channel = int(value[2]) - 1
        self._on_clear()

    def _on_bitrate(self, sender, value):
        self.bit_rate = value * 1e6

    def _on_clear(self):
        self._traces.clear()
        for i in range(MAX_EYE_TRACES):
            dpg.set_value(f"eye_trace_{i}", [[], []])

    def update(self, waveform):
        if waveform is None:
            return
        if self.channel not in waveform.raw_data:
            return

        voltage = waveform.voltage(self.channel)
        sample_rate = waveform.sample_rate

        # Samples per UI (unit interval = 1 bit).
        samples_per_ui = sample_rate / self.bit_rate
        if samples_per_ui < 2:
            dpg.set_value("eye_info",
                f"Need faster rate! {sample_rate/1e6:.0f}MSa/s < {self.bit_rate*2/1e6:.0f}MSa/s required")
            return

        dpg.set_value("eye_info",
            f"{samples_per_ui:.0f} sa/UI | {len(self._traces)} traces")

        # We display 2 UI per eye.
        segment_len = int(samples_per_ui * 2)
        if segment_len < 4 or segment_len > len(voltage):
            return

        # Slice waveform into 2-UI segments, centered on ALL crossings
        # (both rising and falling edges). This gives the full symmetric eye.
        # Offset by -0.5 UI so transitions appear at 0.5 UI and 1.5 UI.
        mid_v = (np.max(voltage) + np.min(voltage)) / 2.0
        half_ui = int(samples_per_ui * 0.5)

        # Find ALL crossings (rising AND falling).
        crossings = []
        for i in range(len(voltage) - 1):
            if ((voltage[i] < mid_v and voltage[i+1] >= mid_v) or
                (voltage[i] >= mid_v and voltage[i+1] < mid_v)):
                crossings.append(i)

        # Extract segments (offset by -half_ui so crossing is at 0.5 UI).
        new_traces = []
        for crossing in crossings:
            start = crossing - half_ui
            end = start + segment_len
            if start < 0 or end > len(voltage):
                continue
            seg = voltage[start:end]
            new_traces.append(seg)
            if len(new_traces) >= 40:  # More traces per frame for faster buildup.
                break

        # Accumulate.
        self._traces = (new_traces + self._traces)[:MAX_EYE_TRACES]

        # Render.
        x_ui = np.linspace(0, 2.0, segment_len)
        stride = max(1, segment_len // MAX_DISPLAY_PTS)
        x_disp = x_ui[::stride].tolist()

        for i in range(MAX_EYE_TRACES):
            tag = f"eye_trace_{i}"
            if i < len(self._traces):
                y_disp = self._traces[i][::stride].tolist()
                dpg.set_value(tag, [x_disp, y_disp])
            else:
                dpg.set_value(tag, [[], []])

        dpg.fit_axis_data("eye_x_axis")
        dpg.fit_axis_data("eye_y_axis")
