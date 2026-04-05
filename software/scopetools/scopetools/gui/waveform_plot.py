#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
import dearpygui.dearpygui as dpg

# Waveform Plot ------------------------------------------------------------------------------------

MAX_DISPLAY_POINTS = 2000
PERSISTENCE_DEPTH  = 8

class WaveformPlot:
    """DearPyGui waveform plot widget with multi-channel overlay,
    math channel, cursors, and persistence support."""
    def __init__(self, channel_colors):
        self.channel_colors = channel_colors
        self.series_tags = {}
        self.auto_fit = True
        self.persistence = False
        self._first_update = True
        self._history = {ch: [] for ch in range(4)}

    def create(self, height=520):
        """Create the plot widget."""
        with dpg.plot(label="Waveform", tag="waveform_plot",
                      height=height, width=-1, anti_aliased=True):
            self.x_axis = dpg.add_plot_axis(dpg.mvXAxis, label="Time (us)", tag="x_axis")
            self.y_axis = dpg.add_plot_axis(dpg.mvYAxis, label="Voltage (V)", tag="y_axis")

            # Persistence series (rendered behind current traces).
            for ch in range(4):
                color = self.channel_colors[ch]
                for p in range(PERSISTENCE_DEPTH):
                    alpha = max(15, 150 - p * 18)
                    tag = f"persist_ch{ch}_{p}"
                    dpg.add_line_series([], [], parent=self.y_axis, tag=tag)
                    with dpg.theme() as theme:
                        with dpg.theme_component(dpg.mvLineSeries):
                            dpg.add_theme_color(dpg.mvPlotCol_Line,
                                (color[0], color[1], color[2], alpha),
                                category=dpg.mvThemeCat_Plots)
                    dpg.bind_item_theme(tag, theme)

            # Current channel series.
            for ch in range(4):
                color = self.channel_colors[ch]
                tag = f"series_ch{ch}"
                dpg.add_line_series([], [], label=f"CH{ch + 1}", parent=self.y_axis, tag=tag)
                with dpg.theme() as theme:
                    with dpg.theme_component(dpg.mvLineSeries):
                        dpg.add_theme_color(dpg.mvPlotCol_Line, color, category=dpg.mvThemeCat_Plots)
                dpg.bind_item_theme(tag, theme)
                self.series_tags[ch] = tag

            # Math channel series (white, dashed via thicker line).
            dpg.add_line_series([], [], label="Math", parent=self.y_axis, tag="series_math")
            with dpg.theme() as theme:
                with dpg.theme_component(dpg.mvLineSeries):
                    dpg.add_theme_color(dpg.mvPlotCol_Line,
                        (255, 255, 255, 200), category=dpg.mvThemeCat_Plots)
            dpg.bind_item_theme("series_math", theme)

            # Reference waveform series (2 refs, dashed-style dimmer).
            for ref_n in (1, 2):
                tag = f"series_ref{ref_n}"
                dpg.add_line_series([], [], label=f"Ref{ref_n}", parent=self.y_axis, tag=tag)
                with dpg.theme() as theme:
                    with dpg.theme_component(dpg.mvLineSeries):
                        dpg.add_theme_color(dpg.mvPlotCol_Line,
                            (180, 180, 180, 100), category=dpg.mvThemeCat_Plots)
                dpg.bind_item_theme(tag, theme)

            # Mask bounds (upper/lower shaded area via line series).
            for bound in ("upper", "lower"):
                tag = f"series_mask_{bound}"
                dpg.add_line_series([], [], label=f"Mask {bound}", parent=self.y_axis, tag=tag)
                color = (255, 80, 80, 60) if bound == "upper" else (80, 80, 255, 60)
                with dpg.theme() as theme:
                    with dpg.theme_component(dpg.mvLineSeries):
                        dpg.add_theme_color(dpg.mvPlotCol_Line, color, category=dpg.mvThemeCat_Plots)
                dpg.bind_item_theme(tag, theme)

            # Vertical cursors.
            dpg.add_drag_line(label="Cursor A", tag="cursor_a",
                              color=(255, 100, 100, 180), default_value=0,
                              callback=self._on_cursor_moved)
            dpg.add_drag_line(label="Cursor B", tag="cursor_b",
                              color=(100, 100, 255, 180), default_value=0,
                              callback=self._on_cursor_moved)

            # Horizontal cursors.
            dpg.add_drag_line(label="H-Cursor A", tag="hcursor_a",
                              color=(255, 100, 100, 120), default_value=0,
                              vertical=False,
                              callback=self._on_cursor_moved)
            dpg.add_drag_line(label="H-Cursor B", tag="hcursor_b",
                              color=(100, 100, 255, 120), default_value=0,
                              vertical=False,
                              callback=self._on_cursor_moved)

        # Cursor readout below the plot.
        dpg.add_text("Cursors: dT=---  dV=---", tag="cursor_readout", color=(180, 180, 180))

    def _on_cursor_moved(self, sender, value):
        """Update cursor readout when any cursor is dragged."""
        try:
            a = dpg.get_value("cursor_a")
            b = dpg.get_value("cursor_b")
            ha = dpg.get_value("hcursor_a")
            hb = dpg.get_value("hcursor_b")
            dt = abs(b - a)
            dv = abs(hb - ha)
            freq_str = f"  f={1.0/(dt*1e-6):.1f}Hz" if dt > 0 else ""
            dpg.set_value("cursor_readout",
                          f"Cursors: dT={dt:.3f}us{freq_str}  |  dV={dv:.4f}V")
        except Exception:
            pass

    def set_auto_fit(self, enabled):
        self.auto_fit = enabled

    def set_persistence(self, enabled):
        self.persistence = enabled
        if not enabled:
            self._clear_persistence()

    def _clear_persistence(self):
        for ch in range(4):
            self._history[ch].clear()
            for p in range(PERSISTENCE_DEPTH):
                dpg.set_value(f"persist_ch{ch}_{p}", [[], []])

    def update(self, waveform, math_data=None):
        """Update plot data from a Waveform object."""
        if waveform is None:
            return

        time_us = waveform.time_axis * 1e6

        # Decimate for display.
        n = len(time_us)
        stride = max(1, n // MAX_DISPLAY_POINTS)
        t_display = time_us[::stride].tolist()

        for ch in range(4):
            tag = self.series_tags[ch]
            if ch in waveform.raw_data:
                v_display = waveform.voltage(ch)[::stride].tolist()
                dpg.set_value(tag, [t_display, v_display])

                # Persistence.
                if self.persistence:
                    self._history[ch].insert(0, v_display)
                    if len(self._history[ch]) > PERSISTENCE_DEPTH:
                        self._history[ch] = self._history[ch][:PERSISTENCE_DEPTH]
                    for p, hist_v in enumerate(self._history[ch]):
                        dpg.set_value(f"persist_ch{ch}_{p}", [t_display, hist_v])
            else:
                dpg.set_value(tag, [[], []])

        # Math channel.
        if math_data is not None:
            m_display = math_data[::stride].tolist()
            dpg.set_value("series_math", [t_display[:len(m_display)], m_display])
        else:
            dpg.set_value("series_math", [[], []])

        # Auto-fit axes.
        if self.auto_fit or self._first_update:
            dpg.fit_axis_data("x_axis")
            dpg.fit_axis_data("y_axis")
            self._first_update = False

    def update_references(self, refs):
        """Update reference waveform overlay.

        Args:
            refs: Dict {ref_num: Waveform} from ReferencePanel.get_visible_refs().
        """
        for ref_n in (1, 2):
            tag = f"series_ref{ref_n}"
            if ref_n in refs:
                wf = refs[ref_n]
                time_us = wf.time_axis * 1e6
                stride = max(1, len(time_us) // MAX_DISPLAY_POINTS)
                # Show first channel.
                ch = wf.channel_list[0] if wf.channel_list else 0
                if ch in wf.raw_data:
                    t = time_us[::stride].tolist()
                    v = wf.voltage(ch)[::stride].tolist()
                    dpg.set_value(tag, [t, v])
                else:
                    dpg.set_value(tag, [[], []])
            else:
                dpg.set_value(tag, [[], []])

    def update_mask(self, waveform, upper, lower):
        """Update mask bounds display.

        Args:
            waveform: Current waveform (for time axis).
            upper:    Upper bound voltage array, or None.
            lower:    Lower bound voltage array, or None.
        """
        if upper is None or lower is None or waveform is None:
            dpg.set_value("series_mask_upper", [[], []])
            dpg.set_value("series_mask_lower", [[], []])
            return

        time_us = waveform.time_axis * 1e6
        n = min(len(time_us), len(upper))
        stride = max(1, n // MAX_DISPLAY_POINTS)
        t = time_us[:n:stride].tolist()
        dpg.set_value("series_mask_upper", [t, upper[:n:stride].tolist()])
        dpg.set_value("series_mask_lower", [t, lower[:n:stride].tolist()])
