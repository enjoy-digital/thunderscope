#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import time

import dearpygui.dearpygui as dpg

from scopetools.core.trending import MeasurementTrend, MEASUREMENTS, format_value

# Trend Plot ---------------------------------------------------------------------------------------

CHANNELS = ["CH1", "CH2", "CH3", "CH4"]
# Measurements per second: Waveform.measure() takes milliseconds, so not on every waveform by default.
RATES = {"Max": 0.0, "50/s": 0.02, "10/s": 0.1, "1/s": 1.0, "1/10s": 10.0}
DEFAULT_RATE   = "10/s"
DRAW_INTERVAL  = 0.1   # Seconds between redraws of the trend and of the statistics.
HIST_INTERVAL  = 0.5   # Seconds between redraws of the histogram (a sort of the ring).
MAX_POINTS     = 2000  # Points drawn.

class TrendPlot:
    """Trend of a measurement of a channel against time, with its histogram and statistics.

    update() must be called for every waveform, also when the view is hidden (the points are still
    recorded, only the drawing is skipped). Disabled by default: update() then returns at once.
    """
    def __init__(self, channel_colors, clock=time.time):
        self.channel_colors = channel_colors
        self.clock   = clock
        self.enabled = False
        self.trend   = MeasurementTrend(channel=0, key="Freq", min_interval=RATES[DEFAULT_RATE])
        self._t0         = None   # Time of the first point: origin of the time axis.
        self._last_draw  = float("-inf")
        self._last_hist  = float("-inf")

    def create(self, height=560):
        trend_h = int((height - 34)*0.6)
        hist_h  = height - 34 - trend_h
        with dpg.group():
            with dpg.group(horizontal=True):
                c = dpg.add_checkbox(label="Trend", tag="trend_enable", callback=self._on_enable)
                with dpg.tooltip(c):
                    dpg.add_text("Record a measurement over time\n(also when this view is hidden)")
                dpg.add_combo(CHANNELS, default_value="CH1", tag="trend_channel", callback=self._on_select, width=55)
                dpg.add_combo(MEASUREMENTS, default_value=self.trend.key, tag="trend_key", callback=self._on_select, width=90)
                c = dpg.add_combo(list(RATES), default_value=DEFAULT_RATE, tag="trend_rate", callback=self._on_rate, width=65)
                with dpg.tooltip(c):
                    dpg.add_text("Measurements per second (at most)")
                dpg.add_button(label="Reset", tag="trend_reset", callback=self._on_reset)
                dpg.add_spacer(width=10)
                dpg.add_text("", tag="trend_stats", color=(255, 200, 80))

            with dpg.theme() as plot_theme:
                with dpg.theme_component(dpg.mvPlot):
                    dpg.add_theme_color(dpg.mvPlotCol_PlotBg, (8, 8, 12), category=dpg.mvThemeCat_Plots)

            with dpg.plot(tag="trend_plot", height=trend_h, width=-1, no_title=True):
                dpg.add_plot_axis(dpg.mvXAxis, label="Time (s)", tag="trend_x_axis")
                with dpg.plot_axis(dpg.mvYAxis, label="Value", tag="trend_y_axis"):
                    dpg.add_line_series([], [], tag="trend_series")
                    dpg.add_line_series([], [], tag="trend_mean")
            dpg.bind_item_theme("trend_plot", plot_theme)
            with dpg.theme() as t:
                with dpg.theme_component(dpg.mvLineSeries):
                    dpg.add_theme_color(dpg.mvPlotCol_Line, (255, 200, 80, 140), category=dpg.mvThemeCat_Plots)
            dpg.bind_item_theme("trend_mean", t)

            with dpg.plot(tag="trend_hist_plot", height=hist_h, width=-1, no_title=True):
                dpg.add_plot_axis(dpg.mvXAxis, label="Value", tag="trend_hist_x_axis")
                with dpg.plot_axis(dpg.mvYAxis, label="Count", tag="trend_hist_y_axis"):
                    dpg.add_bar_series([], [], tag="trend_hist_bars", weight=1.0)
            dpg.bind_item_theme("trend_hist_plot", plot_theme)

            self._series_themes = {}
            for ch in range(4):
                color = tuple(self.channel_colors[ch])
                with dpg.theme() as line:
                    with dpg.theme_component(dpg.mvLineSeries):
                        dpg.add_theme_color(dpg.mvPlotCol_Line, color, category=dpg.mvThemeCat_Plots)
                with dpg.theme() as bars:
                    with dpg.theme_component(dpg.mvBarSeries):
                        dpg.add_theme_color(dpg.mvPlotCol_Fill, color[:3] + (160,), category=dpg.mvThemeCat_Plots)
                self._series_themes[ch] = (line, bars)
        self._apply_selection()

    # Callbacks.

    def _on_enable(self, sender, value):
        self.enabled = bool(value)

    def _on_select(self, sender=None, value=None):
        self.trend.select(CHANNELS.index(dpg.get_value("trend_channel")), dpg.get_value("trend_key"))
        self._apply_selection()

    def _on_rate(self, sender, value):
        self.trend.min_interval = RATES.get(value, RATES[DEFAULT_RATE])

    def _on_reset(self, sender=None, value=None):
        self.reset()

    def _apply_selection(self):
        """Labels/colors of the selection; clears the drawing when the trend was reset by it."""
        line, bars = self._series_themes[self.trend.channel]
        dpg.bind_item_theme("trend_series", line)
        dpg.bind_item_theme("trend_hist_bars", bars)
        label = f"CH{self.trend.channel + 1} {self.trend.key} ({self.trend.unit})"
        dpg.configure_item("trend_y_axis", label=label)
        dpg.configure_item("trend_hist_x_axis", label=label)
        if not len(self.trend):
            self._clear_drawing()

    def _clear_drawing(self):
        self._t0 = None
        self._last_draw = self._last_hist = float("-inf")
        dpg.set_value("trend_series", [[], []])
        dpg.set_value("trend_mean", [[], []])
        dpg.set_value("trend_hist_bars", [[], []])
        dpg.set_value("trend_stats", "")

    # Interface.

    def reset(self):
        """Clears the points and the statistics."""
        self.trend.reset()
        self._clear_drawing()

    def update(self, waveform, measurements=None):
        """Records the measurement of the waveform; redraws at most 10 times per second when visible.

        measurements: result of waveform.measure(channel of the trend) when the caller already has it
        (saves the measurement, which is the cost of this function).
        """
        if not self.enabled or waveform is None:
            return
        try:
            now = self.clock()
            self.trend.update(waveform, now, measurements)
            if not len(self.trend) or 0 <= now - self._last_draw < DRAW_INTERVAL:
                return
            self._last_draw = now
            if dpg.is_item_visible("trend_plot"):
                self._draw(now)
        except Exception as e:   # A view never stops the display loop.
            dpg.set_value("trend_stats", f"Error: {e}")

    def _draw(self, now):
        t, v = self.trend.decimated(MAX_POINTS)
        if self._t0 is None or t[0] < self._t0:
            self._t0 = float(t[0])
        t = t - self._t0
        s, unit = self.trend.stats, self.trend.unit
        dpg.set_value("trend_series", [t.tolist(), v.tolist()])
        dpg.set_value("trend_mean", [[float(t[0]), float(t[-1])], [s.mean, s.mean]])
        dpg.fit_axis_data("trend_x_axis")
        dpg.fit_axis_data("trend_y_axis")
        dpg.set_value("trend_stats",
            f"{format_value(s.last, unit, 7)} | mean {format_value(s.mean, unit, 7)} | sigma {format_value(s.sigma, unit, 4)}"
            f" | min {format_value(s.min, unit, 7)} | max {format_value(s.max, unit, 7)} | n {s.count}"
            + (f" | no value {s.invalid}" if s.invalid else ""))

        if not 0 <= now - self._last_hist < HIST_INTERVAL:
            self._last_hist = now
            edges, counts = self.trend.histogram()
            centers = (edges[:-1] + edges[1:])/2
            dpg.configure_item("trend_hist_bars", weight=float(edges[1] - edges[0]))
            dpg.set_value("trend_hist_bars", [centers.tolist(), counts.tolist()])
            dpg.fit_axis_data("trend_hist_x_axis")
            dpg.fit_axis_data("trend_hist_y_axis")

    # State (presets/session).

    def get_state(self):
        rate = {v: k for k, v in RATES.items()}.get(self.trend.min_interval, DEFAULT_RATE)
        return {"enabled": self.enabled, "channel": self.trend.channel, "key": self.trend.key, "rate": rate}

    def set_state(self, state):
        channel = min(max(int(state.get("channel", self.trend.channel)), 0), 3)
        key     = state.get("key", self.trend.key)
        rate    = state.get("rate", DEFAULT_RATE)
        key     = key if key in MEASUREMENTS else self.trend.key
        rate    = rate if rate in RATES else DEFAULT_RATE
        self.enabled = bool(state.get("enabled", self.enabled))
        self.trend.min_interval = RATES[rate]
        self.trend.select(channel, key)
        dpg.set_value("trend_enable",  self.enabled)
        dpg.set_value("trend_channel", CHANNELS[channel])
        dpg.set_value("trend_key",     key)
        dpg.set_value("trend_rate",    rate)
        self._apply_selection()
