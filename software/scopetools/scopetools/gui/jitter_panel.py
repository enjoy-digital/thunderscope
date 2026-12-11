#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import time

import numpy as np
import dearpygui.dearpygui as dpg

from scopetools.core.jitter import analyze_jitter

# Jitter Panel -------------------------------------------------------------------------------------

EDGES      = {"Rise": "rising", "Fall": "falling", "Data": "data"}
PLOTS      = ["TIE hist", "TIE trend"]
HIST_BINS   = 48
MAX_POINTS  = 2000    # Points drawn in the trend.
MAX_SAMPLES = 250000  # Samples analyzed (the start of longer captures): keeps an update below ~30 ms.

LABELS = {"freq": "Freq:   ", "tie": "TIE:    ", "period": "Period: ", "c2c": "Cyc-Cyc:"}

STATUS_TEXT = {
    "no channel":    "Channel not captured",
    "peak mode":     "Not available in peak-detect mode",
    "no signal":     "No signal (no edge found)",
    "too few edges": "Too few edges (at least 4 needed)",
    "no lock":       "Bit clock not recovered from the edges",
}

def format_time(seconds):
    """Time with a unit suited to jitter values (ps to s)."""
    if seconds is None or not np.isfinite(seconds):
        return "---"
    a = abs(seconds)
    if a < 1e-9: return f"{seconds*1e12:.1f} ps"
    if a < 1e-6: return f"{seconds*1e9:.3f} ns"
    if a < 1e-3: return f"{seconds*1e6:.3f} us"
    if a < 1:    return f"{seconds*1e3:.3f} ms"
    return f"{seconds:.3f} s"


def format_frequency(hz):
    if hz is None or not np.isfinite(hz):
        return "---"
    if hz >= 1e6: return f"{hz/1e6:.5f} MHz"
    if hz >= 1e3: return f"{hz/1e3:.5f} kHz"
    return f"{hz:.4f} Hz"


def time_unit(seconds):
    """(scale, unit) to draw values of this magnitude."""
    for scale, unit in ((1e12, "ps"), (1e9, "ns"), (1e6, "us"), (1e3, "ms")):
        if seconds*scale < 1000:
            return scale, unit
    return 1.0, "s"


class Throttle:
    """Limits an analysis to max_rate_hz runs per second, and to about a fifth of the time of the
    GUI thread when it is slow (long captures). max_rate_hz=None: no limit (tests)."""
    def __init__(self, max_rate_hz):
        self.period = 1/max_rate_hz if max_rate_hz else None
        self._start = 0.0
        self._next  = 0.0

    def reset(self):
        self._next = 0.0

    def ready(self):
        self._start = time.monotonic()
        return self.period is None or self._start >= self._next

    def done(self):
        if self.period is not None:
            self._next = self._start + max(self.period, 5*(time.monotonic() - self._start))


def limit_samples(waveform, ch, max_samples=MAX_SAMPLES):
    """The waveform, cut to its first max_samples samples of ch when it is longer."""
    raw = waveform.raw_data.get(ch)
    if raw is None or len(raw) <= max_samples:
        return waveform
    return waveform.replace(raw_data={ch: raw[:max_samples]}, channels={ch: waveform.channels[ch]})


class JitterPanel:
    """Jitter of a clock (period, cycle-to-cycle, TIE) or of NRZ data (TIE), with the histogram or
    the trend of the TIE. The numbers are those of the last capture analyzed."""
    def __init__(self, channel_colors, max_rate_hz=10.0):
        self.channel_colors = channel_colors
        self.channel  = 0
        self.edge     = "rising"
        self.plot     = PLOTS[0]
        self.enabled  = False
        self.result   = None            # Last JitterResult (None before the first one).
        self._throttle = Throttle(max_rate_hz)

    def create(self, width=660, height=130):
        with dpg.child_window(width=width, height=height, no_scrollbar=True):
            with dpg.group(horizontal=True):
                dpg.add_text("Jitter", color=(100, 180, 255))
                dpg.add_checkbox(label="On", tag="jitter_enable", callback=self._on_enable)
                dpg.add_combo(["CH1", "CH2", "CH3", "CH4"], default_value="CH1", tag="jitter_ch",
                    callback=self._on_ch, width=55)
                c = dpg.add_combo(list(EDGES), default_value="Rise", tag="jitter_edge", callback=self._on_edge, width=55)
                with dpg.tooltip(c):
                    dpg.add_text("Rise/Fall: clock, one edge per period\n"
                                 "Data: NRZ data, both edges, bit clock recovered from them")
                dpg.add_combo(PLOTS, default_value=self.plot, tag="jitter_plot_kind", callback=self._on_plot, width=90)
                t = dpg.add_text("", tag="jitter_status", color=(140, 140, 140))
                with dpg.tooltip(t):
                    dpg.add_text("Floor: what a jitter-free signal would read with these edges\n"
                                 "(quantization of the samples; edges faster than the sample\n"
                                 "period: one sample/sqrt(12)).\n"
                                 "A jitter close to it is the scope, not the signal.")
            dpg.add_separator()
            with dpg.group(horizontal=True):
                with dpg.group(width=300):
                    dpg.add_text("Freq:    ---", tag="jitter_freq",   color=(255, 255, 80))
                    dpg.add_text("TIE:     ---", tag="jitter_tie",    color=(255, 200, 80))
                    dpg.add_text("Period:  ---", tag="jitter_period", color=(200, 200, 200))
                    dpg.add_text("Cyc-Cyc: ---", tag="jitter_c2c",    color=(200, 200, 200))
                with dpg.plot(tag="jitter_plot", height=max(height - 48, 40), width=-1, no_title=True, no_menus=True,
                    no_mouse_pos=True):
                    dpg.add_plot_axis(dpg.mvXAxis, label="TIE", tag="jitter_x_axis")
                    y = dpg.add_plot_axis(dpg.mvYAxis, tag="jitter_y_axis", no_tick_labels=True)
                    dpg.add_line_series([], [], parent=y, tag="jitter_series")
            with dpg.theme() as theme:
                with dpg.theme_component(dpg.mvLineSeries):
                    dpg.add_theme_color(dpg.mvPlotCol_Line, tuple(self.channel_colors[0]), tag="jitter_series_color",
                        category=dpg.mvThemeCat_Plots)
            dpg.bind_item_theme("jitter_series", theme)
            # Small plot: less padding than the default, for the data.
            with dpg.theme() as theme:
                with dpg.theme_component(dpg.mvPlot):
                    dpg.add_theme_style(dpg.mvPlotStyleVar_PlotPadding,  4, 3, category=dpg.mvThemeCat_Plots)
                    dpg.add_theme_style(dpg.mvPlotStyleVar_LabelPadding, 3, 1, category=dpg.mvThemeCat_Plots)
            dpg.bind_item_theme("jitter_plot", theme)

    # Callbacks.

    def _on_enable(self, sender, value):
        self.enabled = bool(value)
        self._throttle.reset()

    def _on_ch(self, sender, value):
        self.channel = int(value[2]) - 1
        self._throttle.reset()
        dpg.set_value("jitter_series_color", tuple(self.channel_colors[self.channel]))

    def _on_edge(self, sender, value):
        self.edge  = EDGES.get(value, "rising")
        self._throttle.reset()

    def _on_plot(self, sender, value):
        self.plot = value if value in PLOTS else PLOTS[0]
        if self.result is not None:
            self._draw(self.result)

    # State (presets/session).

    def get_state(self):
        return {"enabled": self.enabled, "channel": self.channel, "edge": self.edge, "plot": self.plot}

    def set_state(self, state):
        self.enabled = bool(state.get("enabled", self.enabled))
        self.channel = min(max(int(state.get("channel", self.channel)), 0), 3)
        self.edge    = state.get("edge", self.edge) if state.get("edge", self.edge) in EDGES.values() else "rising"
        self.plot    = state.get("plot", self.plot) if state.get("plot", self.plot) in PLOTS else PLOTS[0]
        self._throttle.reset()
        dpg.set_value("jitter_enable",    self.enabled)
        dpg.set_value("jitter_ch",        f"CH{self.channel + 1}")
        dpg.set_value("jitter_edge",      {v: k for k, v in EDGES.items()}[self.edge])
        dpg.set_value("jitter_plot_kind", self.plot)
        dpg.set_value("jitter_series_color", tuple(self.channel_colors[self.channel]))

    # Update.

    def update(self, waveform):
        if not self.enabled or waveform is None:
            return
        if not self._throttle.ready():
            return
        waveform    = limit_samples(waveform, self.channel)
        self.result = analyze_jitter(waveform, self.channel, edge=self.edge)
        self._show(self.result, waveform)
        self._draw(self.result)
        self._throttle.done()

    def _show(self, r, waveform):
        if not r.ok:
            dpg.set_value("jitter_status", STATUS_TEXT.get(r.status, r.status))
            for name, label in LABELS.items():
                dpg.set_value(f"jitter_{name}", f"{label} ---")
            return
        notes = [f"{r.n_edges} edges"]
        if np.isfinite(r.floor_rms_s):
            notes.append(f"floor ~{format_time(r.floor_rms_s)} RMS" + ("" if r.edges_resolved else " (fast edges)"))
        if r.edge != "data" and not r.steady:
            notes.append("not a clock?")
        if waveform.clipped(self.channel):
            notes.append("clipped")
        dpg.set_value("jitter_status", " | ".join(notes))
        if r.edge == "data":
            rate = format_frequency(r.frequency_hz).replace("Hz", "bit/s")
            dpg.set_value("jitter_freq",   f"Rate:    {rate}  UI {format_time(r.period_s)}")
            dpg.set_value("jitter_period", "Period:  --- (clock only)")
            dpg.set_value("jitter_c2c",    "Cyc-Cyc: --- (clock only)")
        else:
            duty = f"{r.duty_percent:.1f}%" if np.isfinite(r.duty_percent) else "---"
            dpg.set_value("jitter_freq",   f"Freq:    {format_frequency(r.frequency_hz)}  Duty {duty}")
            dpg.set_value("jitter_period", f"Period:  {format_time(r.period_rms_s)} RMS  {format_time(r.period_pp_s)} pp")
            dpg.set_value("jitter_c2c",    f"Cyc-Cyc: {format_time(r.c2c_rms_s)} RMS  {format_time(r.c2c_pp_s)} pp")
        dpg.set_value("jitter_tie",   f"TIE:     {format_time(r.tie_rms_s)} RMS  {format_time(r.tie_pp_s)} pp")

    def _draw(self, r):
        if not r.ok or not len(r.tie):
            dpg.set_value("jitter_series", [[], []])
            return
        scale, unit = time_unit(max(float(np.max(np.abs(r.tie))), 1e-15))
        tie = r.tie*scale
        if self.plot == "TIE trend":
            # Decimated by min/max pairs: the extremes are what matters in a trend.
            t = r.edge_times
            if len(tie) > MAX_POINTS:
                n   = -(-len(tie)//(MAX_POINTS//2)) # Edges per pair (rounded up).
                m   = len(tie)//n*n
                blk = tie[:m].reshape(-1, n)
                tie = np.stack([blk.min(axis=1), blk.max(axis=1)], axis=1).reshape(-1)
                t   = np.repeat(t[:m].reshape(-1, n)[:, 0], 2)
            t_scale, t_unit = time_unit(max(float(t[-1]), 1e-15))
            x, y = t*t_scale, tie
            dpg.configure_item("jitter_x_axis", label=f"TIE ({unit}) vs time ({t_unit})")
            dpg.configure_item("jitter_y_axis", no_tick_labels=False)
        else:
            lo, hi = float(tie.min()), float(tie.max())
            if not hi > lo: # All the edges on the ideal clock (synthetic signal).
                lo, hi = lo - 0.5, hi + 0.5
            counts, bins = np.histogram(tie, bins=HIST_BINS, range=(lo, hi))
            # Drawn as steps: two points per bin.
            x, y = np.repeat(bins, 2)[1:-1], np.repeat(counts, 2)
            dpg.configure_item("jitter_x_axis", label=f"TIE ({unit})")
            dpg.configure_item("jitter_y_axis", no_tick_labels=True) # Counts: only the shape matters.
        dpg.set_value("jitter_series", [x.tolist(), y.tolist()])
        dpg.fit_axis_data("jitter_x_axis")
        dpg.fit_axis_data("jitter_y_axis")
