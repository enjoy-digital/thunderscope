#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import time

import dearpygui.dearpygui as dpg

from scopetools.core.harmonics import analyze_waveform, HarmonicsResult

# Harmonics Plot -----------------------------------------------------------------------------------

MAX_HARMONICS = 20
FLOOR_DBC     = -100.0  # Bottom of the bars.
WINDOWS       = {"Blackman-Harris": "blackmanharris", "Blackman": "blackman", "Hann": "hann",
                 "Rectangular": "rectangular"}
COUNTS        = ["5", "10", "15", "20"]

COLOR_ALIASED = (255, 170, 60)
COLOR_WEAK    = (110, 110, 120)

def _frequency(f):
    for scale, unit in ((1e9, "GHz"), (1e6, "MHz"), (1e3, "kHz")):
        if abs(f) >= scale:
            return f"{f/scale:.5g} {unit}"
    return f"{f:.5g} Hz"


def _volts(v):
    for scale, unit in ((1.0, "V"), (1e-3, "mV")):
        if abs(v) >= scale:
            return f"{v/scale:.4g} {unit}"
    return f"{v*1e6:.4g} uV"


def _db(value, unit="dB"):
    """Ratio for the display (the infinities are those of a noiseless/distortionless signal)."""
    if value == float("inf"):
        return f">200 {unit}"
    if value == float("-inf"):
        return f"<-200 {unit}"
    return f"{value:.1f} {unit}"


class Throttle:
    """Rate of a computation done in the GUI thread: at most `rate` per second, and at most `duty` of
    the time (a computation of 100ms is done every 500ms with a duty of 0.2)."""
    def __init__(self, rate=10.0, duty=0.2):
        self.rate, self.duty = rate, duty
        self._next = 0.0

    def ready(self):
        return time.monotonic() >= self._next

    def done(self, start):
        now = time.monotonic()
        self._next = now + max(1.0/self.rate, (now - start)*(1.0/self.duty - 1.0))

    def reset(self):
        self._next = 0.0


class HarmonicsPlot:
    """Harmonics of a channel: bars in dBc, table (frequency, level, amplitude, phase) and THD,
    THD+N, SNR, SINAD, SFDR."""
    def __init__(self, channel_colors):
        self.channel_colors = channel_colors
        self.channel     = 0
        self.n_harmonics = 10
        self.window      = "blackmanharris"
        self.result      = HarmonicsResult()
        self.throttle    = Throttle()
        self._waveform   = None

    def create(self, height=560):
        with dpg.group():
            with dpg.group(horizontal=True):
                dpg.add_text("Channel:")
                dpg.add_combo(["CH1", "CH2", "CH3", "CH4"], default_value="CH1", tag="harmonics_channel",
                    callback=self._on_channel, width=60)
                dpg.add_spacer(width=8)
                dpg.add_text("Harmonics:")
                dpg.add_combo(COUNTS, default_value="10", tag="harmonics_count", callback=self._on_count, width=50)
                dpg.add_spacer(width=8)
                dpg.add_text("Window:")
                c = dpg.add_combo(list(WINDOWS), default_value="Blackman-Harris", tag="harmonics_window",
                    callback=self._on_window, width=130)
                with dpg.tooltip(c):
                    dpg.add_text("Blackman-Harris: 9 periods at least in the record (best choice).\n"
                                 "Blackman: 7, Hann: 5 periods; under 10 periods the harmonics\n"
                                 "under -45dBc are hidden by the side lobes of the fundamental.\n"
                                 "Rectangular: only when the record holds a whole number of periods.")
                dpg.add_spacer(width=10)
                dpg.add_text("", tag="harmonics_info", color=(255, 200, 80))
            dpg.add_text("", tag="harmonics_ratios", color=(200, 200, 200))

            with dpg.theme() as plot_theme:
                with dpg.theme_component(dpg.mvPlot):
                    dpg.add_theme_color(dpg.mvPlotCol_PlotBg, (8, 8, 12), category=dpg.mvThemeCat_Plots)

            with dpg.group(horizontal=True):
                with dpg.plot(tag="harmonics_plot", height=height - 55, width=-470, no_title=True):
                    dpg.bind_item_theme("harmonics_plot", plot_theme)
                    dpg.add_plot_legend()
                    dpg.add_plot_axis(dpg.mvXAxis, label="Harmonic", tag="harmonics_x_axis")
                    dpg.add_plot_axis(dpg.mvYAxis, label="Level (dBc)", tag="harmonics_y_axis")
                    # The bars rise from FLOOR_DBC: the series hold level - FLOOR_DBC and the ticks
                    # of the axis are labelled in dBc.
                    dpg.set_axis_limits("harmonics_y_axis", 0.0, 5.0 - FLOOR_DBC)
                    dpg.set_axis_ticks("harmonics_y_axis",
                        tuple((f"{int(FLOOR_DBC) + d}", float(d)) for d in range(0, int(-FLOOR_DBC) + 1, 10)))
                    for name, label, color in (
                        ("direct",  "Harmonic",                 self.channel_colors[self.channel]),
                        ("aliased", "Folded (above Nyquist)",   COLOR_ALIASED),
                        ("weak",    "Under the noise",          COLOR_WEAK)):
                        tag = f"harmonics_bars_{name}"
                        dpg.add_bar_series([], [], label=label, parent="harmonics_y_axis", tag=tag, weight=0.6)
                        with dpg.theme(tag=f"harmonics_theme_{name}"):
                            with dpg.theme_component(dpg.mvBarSeries):
                                dpg.add_theme_color(dpg.mvPlotCol_Fill, color, category=dpg.mvThemeCat_Plots,
                                    tag=f"harmonics_color_{name}")
                        dpg.bind_item_theme(tag, f"harmonics_theme_{name}")
                self._set_x_ticks()

                with dpg.child_window(width=460, height=height - 55):
                    with dpg.table(tag="harmonics_table", header_row=True, borders_innerH=True,
                        policy=dpg.mvTable_SizingStretchProp):
                        for label in ("H", "Frequency", "dBc", "RMS", "Phase (deg)", "Note"):
                            dpg.add_table_column(label=label)
                        for row in range(MAX_HARMONICS):
                            with dpg.table_row(tag=f"harmonics_row_{row}", show=False):
                                for column in range(6):
                                    dpg.add_text("", tag=f"harmonics_cell_{row}_{column}")

    # Callbacks.

    def _on_channel(self, sender, value):
        self.channel = int(value[2]) - 1
        dpg.set_value("harmonics_color_direct", self.channel_colors[self.channel])
        self._refresh()

    def _on_count(self, sender, value):
        self.n_harmonics = int(value)
        self._set_x_ticks()
        self._refresh()

    def _on_window(self, sender, value):
        self.window = WINDOWS.get(value, "blackmanharris")
        self._refresh()

    def _set_x_ticks(self):
        dpg.set_axis_limits("harmonics_x_axis", 0.3, self.n_harmonics + 0.7)
        dpg.set_axis_ticks("harmonics_x_axis", tuple((str(i), float(i)) for i in range(1, self.n_harmonics + 1)))

    def _refresh(self):
        """Settings changed: analyze the last waveform again (the acquisition can be stopped)."""
        if self._waveform is not None:
            self.update(self._waveform, force=True)

    # Display.

    def update(self, waveform, force=False):
        """Analyze and display (at most 10 times per second unless force)."""
        if waveform is None:
            return
        self._waveform = waveform
        if not (force or self.throttle.ready()):
            return
        start = time.monotonic()
        try:
            self.result = analyze_waveform(waveform, self.channel, self.n_harmonics, self.window)
            self._show(self.result)
        except Exception as e:  # (Never to the application: a display error there stops nothing.)
            self.result = HarmonicsResult(reason=str(e))
            dpg.set_value("harmonics_info", f"CH{self.channel + 1}: {e}")
        self.throttle.done(start)

    def _show(self, r):
        if not r.valid:
            dpg.set_value("harmonics_info", f"CH{self.channel + 1}: {r.reason}")
            dpg.set_value("harmonics_ratios", "")
            for name in ("direct", "aliased", "weak"):
                dpg.set_value(f"harmonics_bars_{name}", [[], []])
            for row in range(MAX_HARMONICS):
                dpg.configure_item(f"harmonics_row_{row}", show=False)
            return

        bars = {"direct": ([], []), "aliased": ([], []), "weak": ([], [])}
        for row in range(MAX_HARMONICS):
            if row >= len(r.harmonics):
                dpg.configure_item(f"harmonics_row_{row}", show=False)
                continue
            h = r.harmonics[row]
            if h.hidden:
                cells = (str(h.number), _frequency(h.frequency_hz), "---", "---", "---",
                    f"hidden at {_frequency(h.alias_hz)}")
            else:
                name = "weak" if not h.detected else ("aliased" if h.aliased else "direct")
                bars[name][0].append(float(h.number))
                bars[name][1].append(max(h.level_dbc, FLOOR_DBC + 0.5) - FLOOR_DBC)
                cells = (str(h.number), _frequency(h.frequency_hz),
                    f"{h.level_dbc:.1f}" if h.vrms > 0 else "---", _volts(h.vrms) if h.vrms > 0 else "---",
                    f"{h.phase_deg:.0f}" if h.detected and h.number > 1 else "",
                    (f"at {_frequency(h.alias_hz)}" if h.aliased else "") + ("" if h.detected else " noise"))
            for column, text in enumerate(cells):
                dpg.set_value(f"harmonics_cell_{row}_{column}", text)
            dpg.configure_item(f"harmonics_row_{row}", show=True)
        for name, (x, y) in bars.items():
            dpg.set_value(f"harmonics_bars_{name}", [x, y])

        dpg.set_value("harmonics_info",
            f"Fund: {_frequency(r.fundamental_hz)}  {_volts(r.fundamental_vrms)} RMS  ({r.periods:.1f} periods)"
            + ("  CLIPPED" if r.reason == "clipped" else ""))
        dpg.set_value("harmonics_ratios",
            f"THD: {_db(r.thd_db, 'dBc')} ({r.thd_pct:.3f} %)   THD+N: {_db(r.thdn_db, 'dBc')}   SNR: {_db(r.snr_db)}   "
            f"SINAD: {_db(r.sinad_db)}   SFDR: {_db(r.sfdr_db, 'dBc')} (spur at {_frequency(r.spur_hz)})")

    # State (presets/session).

    def get_state(self):
        return {"channel": self.channel, "n_harmonics": self.n_harmonics, "window": self.window}

    def set_state(self, state):
        channel = state.get("channel", self.channel)
        self.channel = int(channel) if channel in (0, 1, 2, 3) else 0
        count = state.get("n_harmonics", self.n_harmonics)
        self.n_harmonics = int(count) if str(count) in COUNTS else 10
        window = state.get("window", self.window)
        self.window = window if window in WINDOWS.values() else "blackmanharris"
        dpg.set_value("harmonics_channel", f"CH{self.channel + 1}")
        dpg.set_value("harmonics_count",   str(self.n_harmonics))
        dpg.set_value("harmonics_window",  {v: k for k, v in WINDOWS.items()}[self.window])
        dpg.set_value("harmonics_color_direct", self.channel_colors[self.channel])
        self._set_x_ticks()
        self.throttle.reset()
