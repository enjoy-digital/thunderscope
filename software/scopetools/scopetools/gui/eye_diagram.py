#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
import dearpygui.dearpygui as dpg

from scopetools.core.jitter import analyze_eye, EyeAccumulator
from scopetools.gui.jitter_panel import format_time, format_frequency, limit_samples, Throttle

# Eye Diagram --------------------------------------------------------------------------------------
#
# The samples are folded on 2 unit intervals with the bit clock recovered from the edges of each
# capture, and drawn as a density (how often the signal passes through each pixel), accumulated over
# the captures. The crossings are at 0.5 and 1.5 UI, a complete eye is centered on 1.0 UI.

EYE_COLS = 320  # Time bins (2 UI).
EYE_ROWS = 200  # Voltage bins (range of the channel).
GAMMA    = 0.4  # Display = (density/max)^GAMMA: keeps the rare paths visible.

# Thermal colors, from rare to frequent (0 hits: black).
COLOR_STOPS = [(0, 0, 90), (0, 60, 170), (0, 160, 160), (0, 200, 60), (200, 220, 0), (255, 100, 0), (255, 30, 30),
    (255, 255, 255)]

STATUS_TEXT = {
    "no channel":    "Channel not captured",
    "peak mode":     "Not available in peak-detect mode",
    "no signal":     "No signal (no edge found)",
    "too few edges": "Too few edges (at least 4 needed)",
    "no lock":       "Bit clock not recovered from the edges (set the bit rate?)",
}

def _color_table():
    """256 RGBA colors (float32, 0..1); index 0 is the background."""
    stops = np.array(COLOR_STOPS, dtype=np.float32)/255
    x     = np.linspace(0, len(stops) - 1, 255)
    table = np.ones((256, 4), dtype=np.float32)
    for c in range(3):
        table[1:, c] = np.interp(x, np.arange(len(stops)), stops[:, c])
    table[0, :3] = 0.0
    return table


class EyeDiagram:
    """Eye diagram of a channel (clock recovered from the data), with eye height/width."""
    def __init__(self, channel_colors, max_rate_hz=15.0):
        self.channel_colors = channel_colors
        self.channel   = 0
        self.bit_rate  = 0.0   # bits/s; 0: estimated from the edges.
        self.persist   = True  # Accumulate over the captures (else: last capture only).
        self.result    = None  # Last EyeResult.
        self.eye       = EyeAccumulator(cols=EYE_COLS, rows=EYE_ROWS)
        self._colors   = _color_table()
        self._window   = None  # Voltage window drawn (v_min, v_max).
        self._throttle = Throttle(max_rate_hz)

    def create(self, height=560):
        with dpg.texture_registry():
            dpg.add_dynamic_texture(EYE_COLS, EYE_ROWS, self._image(), tag="eye_texture")
        with dpg.group():
            with dpg.group(horizontal=True):
                dpg.add_text("Channel:")
                dpg.add_combo(["CH1", "CH2", "CH3", "CH4"], default_value="CH1", tag="eye_ch", callback=self._on_ch,
                    width=60)
                dpg.add_spacer(width=8)
                dpg.add_text("Bit rate:")
                r = dpg.add_input_float(default_value=0.0, tag="eye_bitrate", callback=self._on_bitrate, width=110,
                    step=0, min_value=0.0, min_clamped=True, format="%.6g", on_enter=True)
                with dpg.tooltip(r):
                    dpg.add_text("Mbit/s. 0: estimated from the spacing of the edges\n"
                                 "(set it for data without single-bit runs)")
                dpg.add_text("Mbit/s")
                dpg.add_spacer(width=8)
                c = dpg.add_checkbox(label="Persist", default_value=True, tag="eye_persist", callback=self._on_persist)
                with dpg.tooltip(c):
                    dpg.add_text("Accumulate the captures (restarts when the range or the bit rate changes)")
                dpg.add_button(label="Clear", tag="eye_clear", callback=self._on_clear)
                dpg.add_spacer(width=10)
                dpg.add_text("", tag="eye_info", color=(140, 140, 140))
            dpg.add_text("Eye: ---", tag="eye_measurements", color=(255, 200, 80))

            with dpg.theme() as theme:
                with dpg.theme_component(dpg.mvPlot):
                    dpg.add_theme_color(dpg.mvPlotCol_PlotBg, (0, 0, 0), category=dpg.mvThemeCat_Plots)
            with dpg.plot(tag="eye_plot", height=height - 55, width=-1, no_title=True):
                dpg.bind_item_theme("eye_plot", theme)
                dpg.add_plot_axis(dpg.mvXAxis, label="Time (UI)", tag="eye_x_axis")
                y = dpg.add_plot_axis(dpg.mvYAxis, label="Voltage (V)", tag="eye_y_axis")
                dpg.add_image_series("eye_texture", bounds_min=(0.0, -1.0), bounds_max=(2.0, 1.0), parent=y,
                    tag="eye_image")
                # Measured opening of the eye, as a cross: its height at the center of the eye
                # (1.0 UI), its width at the threshold. (Not a box: the corners are not measured.)
                dpg.add_line_series([], [], parent=y, tag="eye_height_marker")
                dpg.add_line_series([], [], parent=y, tag="eye_width_marker")
            with dpg.theme() as theme:
                with dpg.theme_component(dpg.mvLineSeries):
                    dpg.add_theme_color(dpg.mvPlotCol_Line, (255, 255, 255, 200), category=dpg.mvThemeCat_Plots)
            dpg.bind_item_theme("eye_height_marker", theme)
            dpg.bind_item_theme("eye_width_marker",  theme)

    # Callbacks.

    def _on_ch(self, sender, value):
        self.channel = int(value[2]) - 1
        self.reset()

    def _on_bitrate(self, sender, value):
        self.bit_rate = max(float(value), 0.0)*1e6
        self.reset()

    def _on_persist(self, sender, value):
        self.persist = bool(value)

    def _on_clear(self, sender=None, value=None):
        self.reset()

    def reset(self):
        """Restarts the accumulation."""
        self.eye.clear()
        self._throttle.reset()
        self._draw()

    # State (presets/session).

    def get_state(self):
        return {"channel": self.channel, "bit_rate": self.bit_rate, "persist": self.persist}

    def set_state(self, state):
        self.channel  = min(max(int(state.get("channel", self.channel)), 0), 3)
        self.bit_rate = max(float(state.get("bit_rate", self.bit_rate)), 0.0)
        self.persist  = bool(state.get("persist", self.persist))
        dpg.set_value("eye_ch",      f"CH{self.channel + 1}")
        dpg.set_value("eye_bitrate", self.bit_rate/1e6)
        dpg.set_value("eye_persist", self.persist)
        self.reset()

    # Update.

    def update(self, waveform):
        if waveform is None:
            return
        if not self._throttle.ready():
            return
        waveform    = limit_samples(waveform, self.channel)
        self.result = r = analyze_eye(waveform, self.channel, bit_rate=self.bit_rate if self.bit_rate > 0 else None)
        if not r.ok:
            # The picture of the previous captures is kept: a capture without lock says nothing new.
            dpg.set_value("eye_info", STATUS_TEXT.get(r.status, r.status))
            self._throttle.done()
            return
        if not self.persist:
            self.eye.clear()
        # Voltage window: the range of the channel, so that the captures can be accumulated.
        info = waveform.channels[self.channel]
        self.eye.add(r, info.offset_v - info.range_v/2, info.offset_v + info.range_v/2)
        self._draw()
        samples_per_ui = r.unit_interval_s*waveform.sample_rate
        notes = [f"{format_frequency(r.bit_rate_hz).replace('Hz', 'bit/s')}", f"UI {format_time(r.unit_interval_s)}",
            f"{samples_per_ui:.1f} samples/UI", f"{self.eye.captures} captures"]
        if r.clock_edges == "rising":
            notes.append("clock (rising edges)")
        if waveform.clipped(self.channel):
            notes.append("clipped")
        dpg.set_value("eye_info", " | ".join(notes))
        self._throttle.done()

    def _image(self):
        """Texture data (RGBA float32) of the accumulated density."""
        counts = self.eye.counts[::-1] # Row 0 of a texture is its top.
        peak   = counts.max()
        if peak <= 0:
            index = np.zeros(counts.shape, dtype=np.int64)
        else:
            # 1..255 where there is at least one hit.
            index = np.where(counts > 0, 1 + np.rint(254*(counts/peak)**GAMMA).astype(np.int64), 0)
        return self._colors[index].reshape(-1)

    def _draw(self):
        eye = self.eye
        dpg.set_value("eye_texture", self._image())
        dpg.set_value("eye_height_marker", [[], []])
        dpg.set_value("eye_width_marker",  [[], []])
        if not eye.captures:
            dpg.set_value("eye_measurements", "Eye: ---")
            dpg.set_value("eye_info", "")
            return
        if (eye.v_min, eye.v_max) != self._window:
            # New voltage window: the axes are fitted once, then left to the user (zoom).
            self._window = (eye.v_min, eye.v_max)
            dpg.configure_item("eye_image", bounds_min=(0.0, eye.v_min), bounds_max=(2.0, eye.v_max))
            dpg.fit_axis_data("eye_x_axis")
            dpg.fit_axis_data("eye_y_axis")
        m, ui = eye.measurements, eye.unit_interval_s
        if np.isfinite(m.height_v) and m.height_v > 0:
            dpg.set_value("eye_height_marker", [[1.0, 1.0], [m.bottom_v, m.top_v]])
        if np.isfinite(m.width_ui) and m.width_ui > 0 and self.result is not None and np.isfinite(self.result.threshold_v):
            level = self.result.threshold_v
            dpg.set_value("eye_width_marker", [[1.0 - m.width_ui/2, 1.0 + m.width_ui/2], [level, level]])
        if np.isfinite(m.height_v):
            height = f"{m.height_v:.3f} V" if m.height_v > 0 else "closed"
            levels = f"Height {height} (one {m.one_v:.3f} V, zero {m.zero_v:.3f} V)"
        else:
            levels = "Height ---"
        if np.isfinite(m.width_s):
            width  = f"{format_time(m.width_s)} ({m.width_ui:.2f} UI)" if m.width_s > 0 else "closed"
            timing = f"Width {width}   Jitter {format_time(m.jitter_rms_s)} RMS, {format_time(m.jitter_pp_s)} pp"
        else:
            timing = "Width ---"
        dpg.set_value("eye_measurements", f"Eye: {levels}   {timing}   (3 sigma; UI {format_time(ui)})")
