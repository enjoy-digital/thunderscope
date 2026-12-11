#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import warnings

import numpy as np
import dearpygui.dearpygui as dpg

# Waveform Plot ------------------------------------------------------------------------------------

MAX_DISPLAY_POINTS = 2000
PERSISTENCE_DEPTH  = 8

def _format_si(value, unit, steps):
    """Value with the largest prefix of steps ((scale, prefix), decreasing) giving at least 1."""
    if abs(value) < steps[-1][0]*1e-6:
        return "0"
    for scale, prefix in steps:
        if abs(value) >= scale*(1 - 1e-9):
            break
    return f"{round(value/scale, 6):.4g} {prefix}{unit}"

def _format_time(t_s):
    """Format a time value with proper SI units for axis ticks."""
    return _format_si(t_s, "s", ((1.0, ""), (1e-3, "m"), (1e-6, "u"), (1e-9, "n")))

def _format_voltage(v):
    """Format a voltage value with proper SI units for axis ticks."""
    return _format_si(v, "V", ((1.0, ""), (1e-3, "m"), (1e-6, "u")))

class WaveformPlot:
    """Professional-grade waveform plot with scope graticule, cursors,
    trigger level indicator and persistence."""
    def __init__(self, channel_colors):
        self.channel_colors = channel_colors
        self.series_tags = {}
        self.auto_fit = False
        self.on_trigger_level = None  # Callback(level in volts): the trigger line was dragged.
        self.persistence = False
        self._first_update = True
        self._history = {ch: [] for ch in range(4)}
        self._trigger_level = 0.0

    def create(self, height=520):
        """Create the plot widget with scope-style appearance."""

        # Custom plot theme: dark background, subtle grid.
        with dpg.theme() as plot_theme:
            with dpg.theme_component(dpg.mvPlot):
                dpg.add_theme_color(dpg.mvPlotCol_PlotBg,     (8, 8, 12),      category=dpg.mvThemeCat_Plots)
                dpg.add_theme_color(dpg.mvPlotCol_PlotBorder, (50, 50, 70),    category=dpg.mvThemeCat_Plots)
                dpg.add_theme_color(dpg.mvPlotCol_FrameBg,    (8, 8, 12),      category=dpg.mvThemeCat_Plots)
                dpg.add_theme_color(dpg.mvPlotCol_LegendBg,   (20, 20, 30, 200), category=dpg.mvThemeCat_Plots)
                dpg.add_theme_color(dpg.mvPlotCol_LegendText, (180, 180, 180), category=dpg.mvThemeCat_Plots)

        with dpg.plot(label="", tag="waveform_plot",
                      height=height, width=-1, no_title=True):
            dpg.bind_item_theme("waveform_plot", plot_theme)

            self.x_axis = dpg.add_plot_axis(dpg.mvXAxis, label="", tag="x_axis")
            self.y_axis = dpg.add_plot_axis(dpg.mvYAxis, label="", tag="y_axis")

            # --- Persistence series (behind everything) ---
            for ch in range(4):
                color = self.channel_colors[ch]
                for p in range(PERSISTENCE_DEPTH):
                    alpha = max(12, 120 - p * 14)
                    tag = f"persist_ch{ch}_{p}"
                    dpg.add_line_series([], [], parent=self.y_axis, tag=tag)
                    with dpg.theme() as theme:
                        with dpg.theme_component(dpg.mvLineSeries):
                            dpg.add_theme_color(dpg.mvPlotCol_Line,
                                (color[0], color[1], color[2], alpha),
                                category=dpg.mvThemeCat_Plots)
                    dpg.bind_item_theme(tag, theme)

            # --- Reference waveform series ---
            for ref_n in (1, 2):
                tag = f"series_ref{ref_n}"
                dpg.add_line_series([], [], label=f"Ref{ref_n}", parent=self.y_axis, tag=tag)
                with dpg.theme() as theme:
                    with dpg.theme_component(dpg.mvLineSeries):
                        dpg.add_theme_color(dpg.mvPlotCol_Line,
                            (160, 160, 160, 80), category=dpg.mvThemeCat_Plots)
                dpg.bind_item_theme(tag, theme)

            # --- Marks of the events found by the search ---
            dpg.add_inf_line_series([], parent=self.y_axis, tag="series_marks")
            with dpg.theme() as theme:
                with dpg.theme_component(dpg.mvInfLineSeries):
                    dpg.add_theme_color(dpg.mvPlotCol_Line, (255, 255, 255, 70), category=dpg.mvThemeCat_Plots)
            dpg.bind_item_theme("series_marks", theme)

            # --- Mask bounds ---
            for bound in ("upper", "lower"):
                tag = f"series_mask_{bound}"
                dpg.add_line_series([], [], parent=self.y_axis, tag=tag)
                color = (255, 60, 60, 50) if bound == "upper" else (60, 60, 255, 50)
                with dpg.theme() as theme:
                    with dpg.theme_component(dpg.mvLineSeries):
                        dpg.add_theme_color(dpg.mvPlotCol_Line, color, category=dpg.mvThemeCat_Plots)
                dpg.bind_item_theme(tag, theme)

            # --- Current channel series (main waveforms) ---
            for ch in range(4):
                color = self.channel_colors[ch]
                tag = f"series_ch{ch}"
                dpg.add_line_series([], [], label=f"CH{ch + 1}", parent=self.y_axis, tag=tag)
                with dpg.theme() as theme:
                    with dpg.theme_component(dpg.mvLineSeries):
                        dpg.add_theme_color(dpg.mvPlotCol_Line, color, category=dpg.mvThemeCat_Plots)
                        dpg.add_theme_style(dpg.mvPlotStyleVar_LineWeight, 1.5, category=dpg.mvThemeCat_Plots)
                dpg.bind_item_theme(tag, theme)
                self.series_tags[ch] = tag

            # --- Math channel series ---
            dpg.add_line_series([], [], label="Math", parent=self.y_axis, tag="series_math")
            with dpg.theme() as theme:
                with dpg.theme_component(dpg.mvLineSeries):
                    dpg.add_theme_color(dpg.mvPlotCol_Line,
                        (255, 255, 255, 180), category=dpg.mvThemeCat_Plots)
            dpg.bind_item_theme("series_math", theme)

            # --- Trigger level indicator (horizontal drag line) ---
            dpg.add_drag_line(label="Trig", tag="trigger_level_line",
                              color=(255, 60, 60, 120), default_value=0,
                              vertical=False, callback=self._on_trigger_dragged)

            # --- Vertical cursors ---
            dpg.add_drag_line(label="T1", tag="cursor_a",
                              color=(255, 130, 80, 160), default_value=0,
                              callback=self._on_cursor_moved)
            dpg.add_drag_line(label="T2", tag="cursor_b",
                              color=(80, 130, 255, 160), default_value=0,
                              callback=self._on_cursor_moved)

            # --- Horizontal cursors ---
            dpg.add_drag_line(label="V1", tag="hcursor_a",
                              color=(255, 130, 80, 100), default_value=0,
                              vertical=False, callback=self._on_cursor_moved)
            dpg.add_drag_line(label="V2", tag="hcursor_b",
                              color=(80, 130, 255, 100), default_value=0,
                              vertical=False, callback=self._on_cursor_moved)

        # --- Info bar below plot ---
        with dpg.group(horizontal=True, tag="info_bar"):
            for ch in range(4):
                dpg.add_text(f"CH{ch+1}: ---", tag=f"info_ch{ch}",
                             color=self.channel_colors[ch])
                dpg.add_text("  ", color=(40, 40, 40))
            dpg.add_text("|", color=(50, 50, 60))
            dpg.add_text(" Time: ---", tag="info_timebase", color=(160, 160, 160))
            dpg.add_text("  ", color=(40, 40, 40))
            dpg.add_text("Trig: ---", tag="info_trigger", color=(255, 130, 80))

        # --- Cursor readout + Clipping warning + Measurement annotation ---
        with dpg.group(horizontal=True):
            dpg.add_text("Cursors: dT=---  dV=---", tag="cursor_readout", color=(140, 140, 140))
            dpg.add_spacer(width=20)
            dpg.add_text("", tag="clipping_warning", color=(255, 40, 40))
            dpg.add_spacer(width=20)
            dpg.add_text("", tag="meas_annotation", color=(200, 200, 200))

    def set_trigger_level(self, level_v):
        """Update the trigger level indicator on the plot."""
        self._trigger_level = level_v
        try:
            dpg.set_value("trigger_level_line", level_v)
        except Exception:
            pass

    def update_info_bar(self, channel_panels, timebase_str, trigger_str):
        """Update the info bar below the plot with current settings."""
        for ch in range(4):
            panel = channel_panels.get(ch)
            if panel and panel.enabled:
                coupling = panel.coupling.upper()
                probe = f" {int(panel.probe)}x" if panel.probe > 1 else ""
                dpg.set_value(f"info_ch{ch}",
                    f"CH{ch+1}: {panel.v_div_label}/div {coupling}{probe}")
            else:
                dpg.set_value(f"info_ch{ch}", f"CH{ch+1}: OFF")

        dpg.set_value("info_timebase", f" Time: {timebase_str}")
        dpg.set_value("info_trigger", f"Trig: {trigger_str}")

    def _on_cursor_moved(self, sender, value):
        try:
            a = dpg.get_value("cursor_a")
            b = dpg.get_value("cursor_b")
            ha = dpg.get_value("hcursor_a")
            hb = dpg.get_value("hcursor_b")
            dt = abs(b - a)
            dv = abs(hb - ha)
            freq_str = f"  1/dT={1.0/(dt*1e-6):.1f}Hz" if dt > 0 else ""
            dpg.set_value("cursor_readout",
                f"Cursors:  dT={dt:.3f}us{freq_str}   |   dV={dv:.4f}V")
        except Exception:
            pass

    def set_auto_fit(self, enabled):
        """Fit: the axes follow the data instead of the channel/timebase settings (the application
        sets the limits again when it is switched off)."""
        self.auto_fit = enabled
        if enabled:
            dpg.set_axis_limits_auto("x_axis")
            dpg.set_axis_limits_auto("y_axis")
            dpg.reset_axis_ticks("x_axis")
            dpg.reset_axis_ticks("y_axis")

    def _on_trigger_dragged(self, sender):
        if self.on_trigger_level is not None:
            self.on_trigger_level(dpg.get_value(sender))

    def set_persistence(self, enabled):
        self.persistence = enabled
        if not enabled:
            self._clear_persistence()

    def _clear_persistence(self):
        for ch in range(4):
            self._history[ch].clear()
            for p in range(PERSISTENCE_DEPTH):
                dpg.set_value(f"persist_ch{ch}_{p}", [[], []])

    @staticmethod
    def _decimate(t, v):
        """Points to draw: at most 2*MAX_DISPLAY_POINTS, keeping the minimum and maximum of each group
        of samples so that narrow pulses stay visible (also right for peak-detect captures, which are
        min/max pairs)."""
        n = min(len(t), len(v))
        stride = -(-n // MAX_DISPLAY_POINTS)
        if stride <= 1:
            return t[:n].tolist(), np.asarray(v[:n], dtype=np.float64).tolist()
        m = n // stride
        groups = np.asarray(v[:m*stride], dtype=np.float64).reshape(m, stride)
        out = np.empty(2*m)
        out[0::2] = groups.min(axis=1)
        out[1::2] = groups.max(axis=1)
        return np.repeat(t[:m*stride:stride], 2).tolist(), out.tolist()

    def update(self, waveform, math_data=None, t0=0.0):
        """t0: time of the origin of the time axis (the trigger) from the first sample (s)."""
        if waveform is None:
            return

        time_us = (waveform.time_axis - t0) * 1e6

        for ch in range(4):
            tag = self.series_tags[ch]
            if ch in waveform.raw_data:
                t_display, v_display = self._decimate(time_us, waveform.voltage(ch))
                dpg.set_value(tag, [t_display, v_display])

                if self.persistence:
                    self._history[ch].insert(0, (t_display, v_display))
                    if len(self._history[ch]) > PERSISTENCE_DEPTH:
                        self._history[ch] = self._history[ch][:PERSISTENCE_DEPTH]
                    for p, (hist_t, hist_v) in enumerate(self._history[ch]):
                        dpg.set_value(f"persist_ch{ch}_{p}", [hist_t, hist_v])
            else:
                dpg.set_value(tag, [[], []])

        if math_data is not None:
            dpg.set_value("series_math", list(self._decimate(time_us, math_data)))
        else:
            dpg.set_value("series_math", [[], []])

        if self.auto_fit:
            dpg.fit_axis_data("x_axis")
            dpg.fit_axis_data("y_axis")

        # --- Clipping detection ---
        clipping_chs = []
        for ch in waveform.channel_list:
            if waveform.clipped(ch):
                clipping_chs.append(f"CH{ch+1}")
        if clipping_chs:
            dpg.set_value("clipping_warning", f"CLIPPING: {', '.join(clipping_chs)}")
        else:
            dpg.set_value("clipping_warning", "")

        # --- On-plot measurement annotation ---
        if waveform.channel_list:
            ch = waveform.channel_list[0]
            m = waveform.measure(ch)
            freq = m.get("Freq", 0)
            vpp = m.get("Vpp", 0)
            f_str = f"{freq/1e3:.2f}kHz" if freq >= 1e3 else f"{freq:.0f}Hz"
            v_str = f"{vpp:.3f}V" if vpp >= 0.1 else f"{vpp*1e3:.1f}mV"
            dpg.set_value("meas_annotation",
                f"CH{ch+1}: Vpp={v_str}  f={f_str}")

    def set_axis_limits(self, x_max_us=None, y_range_v=None,
                        time_div_s=None, v_div=None, x_min_us=0.0, y_center_v=0.0):
        """Set axis limits and division ticks like a real scope graticule.

        Args:
            x_max_us:   End of the X range in microseconds (x_min_us: start, the trigger is at 0).
            y_range_v:  Total Y range in volts (around y_center_v).
            time_div_s: Time per division in seconds (for tick labels).
            v_div:      Voltage per division (for tick labels).
        """
        if self.auto_fit:
            return
        try:
            if x_max_us is not None:
                self._x_min_us = x_min_us
                dpg.set_axis_limits("x_axis", x_min_us, x_max_us)
            if y_range_v is not None:
                self._y_center_v = y_center_v
                dpg.set_axis_limits("y_axis", y_center_v - y_range_v / 2, y_center_v + y_range_v / 2)

            # Set X axis ticks at division boundaries (10 divisions).
            if time_div_s is not None:
                x_ticks = []
                x0 = getattr(self, "_x_min_us", 0.0) * 1e-6
                for i in range(11):  # 0 to 10 divisions.
                    t_s = x0 + time_div_s * i
                    t_us = t_s * 1e6
                    label = _format_time(t_s)
                    x_ticks.append((label, t_us))
                dpg.set_axis_ticks("x_axis", tuple(x_ticks))

            # Set Y axis ticks at division boundaries (8 divisions, symmetric).
            if v_div is not None:
                y_ticks = []
                yc = getattr(self, "_y_center_v", 0.0)
                for i in range(-4, 5):  # -4 to +4 divisions.
                    v = yc + v_div * i
                    label = _format_voltage(v)
                    y_ticks.append((label, v))
                dpg.set_axis_ticks("y_axis", tuple(y_ticks))

        except Exception:
            pass

    def update_references(self, refs, t0=0.0):
        for ref_n in (1, 2):
            tag = f"series_ref{ref_n}"
            wf  = refs.get(ref_n)
            ch  = wf.channel_list[0] if wf is not None and wf.channel_list else None
            if ch is not None:
                # A reference keeps its own trigger position.
                origin = wf.trigger_time if wf.trigger_time is not None else t0
                dpg.set_value(tag, list(self._decimate((wf.time_axis - origin) * 1e6, wf.voltage(ch))))
            else:
                dpg.set_value(tag, [[], []])

    def update_mask(self, waveform, upper, lower, t0=0.0):
        """Mask envelope (volts per sample of the waveform, NaN where not tested)."""
        if upper is None or lower is None or waveform is None:
            dpg.set_value("series_mask_upper", [[], []])
            dpg.set_value("series_mask_lower", [[], []])
            return
        time_us = (waveform.time_axis - t0) * 1e6
        n = min(len(time_us), len(upper), len(lower))
        stride = max(1, n // MAX_DISPLAY_POINTS)
        t = time_us[:n:stride]
        # The envelope keeps its extremes when decimated; points not tested are not drawn.
        m = len(t)
        def reduce(values, function):
            v = np.asarray(values[:n], dtype=np.float64)
            pad = np.full(m*stride - n, np.nan) if m*stride > n else np.empty(0)
            with warnings.catch_warnings():
                warnings.simplefilter("ignore", RuntimeWarning) # Groups of NaN only.
                return function(np.concatenate((v, pad)).reshape(m, stride), axis=1)
        up, lo = reduce(upper, np.nanmax), reduce(lower, np.nanmin)
        keep = np.isfinite(up) & np.isfinite(lo)
        dpg.set_value("series_mask_upper", [t[keep].tolist(), up[keep].tolist()])
        dpg.set_value("series_mask_lower", [t[keep].tolist(), lo[keep].tolist()])

    def update_marks(self, times_us):
        """Vertical marks (events found by the search)."""
        dpg.set_value("series_marks", [list(times_us)])

    def set_cursor(self, time_us):
        """Moves the first time cursor (to a selected event)."""
        dpg.set_value("cursor_a", time_us)
        self._on_cursor_moved(None, None)

    def update_decode_overlay(self, annotations):
        """Show decoded protocol bytes/frames as annotations on the waveform.

        Args:
            annotations: List of (time_us, voltage, label, color) tuples.
                         Empty list clears the overlay.
        """
        MAX_ANNOTATIONS = 20
        # Create/update annotations. We pre-create a fixed pool.
        for i in range(MAX_ANNOTATIONS):
            tag = f"decode_annot_{i}"
            if not dpg.does_item_exist(tag):
                try:
                    dpg.add_plot_annotation(
                        label="", tag=tag, parent="waveform_plot",
                        default_value=(0, 0), offset=(0, -20),
                        color=(255, 180, 50), clamped=True)
                except Exception:
                    break

            if i < len(annotations):
                t_us, v, label, color = annotations[i]
                dpg.set_value(tag, (t_us, v))
                dpg.configure_item(tag, label=label, color=color)
            else:
                dpg.set_value(tag, (0, -999))
                dpg.configure_item(tag, label="")
