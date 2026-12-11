#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import time

import numpy as np
import dearpygui.dearpygui as dpg

from scopetools.core.anomaly import MIN_LEARN, AnomalyDetector

# Anomaly Detection Panel --------------------------------------------------------------------------

# A check takes about 0.1 ms per 1000 points. Records long enough for it to take more than
# SLOW_CHECK_S are checked for at most MAX_LOAD of the time (some waveforms are then not checked).
SLOW_CHECK_S = 20e-3
MAX_LOAD     = 0.2

def _fmt_time(t):
    a = abs(t)
    if a >= 1.0:  return f"{t:.4g}s"
    if a >= 1e-3: return f"{t*1e3:.4g}ms"
    if a >= 1e-6: return f"{t*1e6:.4g}us"
    return f"{t*1e9:.4g}ns"

def _fmt_volt(v):
    return f"{v:+.3f}V" if abs(v) >= 1.0 else f"{v*1e3:+.1f}mV"


class AnomalyPanel:
    """Learns the normal waveform (mean/sigma per point) then flags and keeps the abnormal ones.

    Needs every waveform: the application must call update() whatever the visible tab (a waveform
    that is not given is not checked). The anomalous waveforms kept are browsed with < and >;
    selected_waveform() gives the selected one to the application (on_select(waveform) is called
    when the selection changes) so that it can be displayed, e.g. as a reference trace."""
    def __init__(self, channel_colors, on_select=None):
        self.channel_colors = channel_colors
        self.on_select = on_select
        self.detector  = AnomalyDetector()
        self.enabled   = False
        self.index     = -1   # Selected anomaly in detector.anomalies (-1: the last one).
        self._next     = 0.0  # No check before this time (load limit).

    def create(self, width=440, height=130):
        with dpg.child_window(width=width, height=height):
            with dpg.group(horizontal=True):
                dpg.add_text("Anomaly", color=(100, 180, 255))
                dpg.add_checkbox(label="On", tag="anomaly_enable", callback=self._on_enable)
                dpg.add_combo(["CH1", "CH2", "CH3", "CH4"], default_value="CH1", tag="anomaly_ch",
                    callback=self._on_ch, width=55)
                b = dpg.add_button(label="Learn", tag="anomaly_learn", callback=self._on_learn, width=50)
                with dpg.tooltip(b):
                    dpg.add_text("Forgets the reference and learns it again from the next waveforms\n"
                        "(to do after a change of range, timebase or trigger)")
                c = dpg.add_checkbox(label="Adapt", tag="anomaly_adapt", callback=self._on_setting)
                with dpg.tooltip(c):
                    dpg.add_text("Keeps learning from the normal waveforms (follows slow drifts)")
            dpg.add_separator()
            with dpg.group(horizontal=True):
                dpg.add_text("Learn")
                i = dpg.add_input_int(default_value=self.detector.n_learn, tag="anomaly_n", callback=self._on_setting,
                    on_enter=True, width=50, step=0, min_value=MIN_LEARN, min_clamped=True, max_value=1024, max_clamped=True)
                with dpg.tooltip(i):
                    dpg.add_text("Waveforms used to learn the reference")
                dpg.add_text("Thr")
                i = dpg.add_input_float(default_value=self.detector.threshold, tag="anomaly_threshold",
                    callback=self._on_setting, on_enter=True, width=50, step=0, format="%.1f",
                    min_value=3.0, min_clamped=True, max_value=20.0, max_clamped=True)
                with dpg.tooltip(i):
                    dpg.add_text("Deviation of a point flagged as abnormal (sigma).\n"
                        "6: less than one false alarm in 50000 records of 10k points\nof gaussian noise")
                dpg.add_text("Pts")
                i = dpg.add_input_int(default_value=self.detector.min_points, tag="anomaly_points",
                    callback=self._on_setting, on_enter=True, width=40, step=0, min_value=1, min_clamped=True,
                    max_value=1000, max_clamped=True)
                with dpg.tooltip(i):
                    dpg.add_text("Consecutive points beyond the threshold to flag a waveform")
            with dpg.group(horizontal=True):
                dpg.add_text("----", tag="anomaly_verdict", color=(150, 150, 150))
                dpg.add_text("", tag="anomaly_counts", color=(200, 200, 200))
            with dpg.group(horizontal=True):
                dpg.add_button(label="<", tag="anomaly_prev", callback=self._on_prev, width=25)
                dpg.add_button(label=">", tag="anomaly_next", callback=self._on_next, width=25)
                dpg.add_text("", tag="anomaly_detail", color=(255, 200, 80))

    # Callbacks.

    def _on_enable(self, sender, value):
        self.enabled = bool(value)
        self._show()

    def _on_ch(self, sender, value):
        self.detector.channel = int(value[2]) - 1
        self.reset()

    def _on_learn(self):
        self.reset()

    def _on_setting(self):
        d = self.detector
        n_learn = max(int(dpg.get_value("anomaly_n")), MIN_LEARN)
        d.threshold  = float(dpg.get_value("anomaly_threshold"))
        d.min_points = max(int(dpg.get_value("anomaly_points")), 1)
        d.adapt      = bool(dpg.get_value("anomaly_adapt"))
        if n_learn != d.n_learn:
            d.n_learn = n_learn
            self.reset()

    def _on_prev(self):
        self.select(self._selected() - 1)

    def _on_next(self):
        self.select(self._selected() + 1)

    # Interface.

    def reset(self):
        """Forgets the reference: the next waveforms are learned."""
        self.detector.reset()
        self.index = -1
        self._show()

    def _selected(self):
        n = len(self.detector.anomalies)
        return n - 1 if self.index < 0 or self.index >= n else self.index

    def select(self, index):
        """Selects one of the anomalies kept (0: the oldest)."""
        n = len(self.detector.anomalies)
        if not n:
            return
        self.index = min(max(int(index), 0), n - 1)
        self._show()
        if self.on_select is not None:
            self.on_select(self.selected_waveform())

    def selected_waveform(self):
        """Anomalous waveform selected (the last one by default), None when there is none."""
        if not len(self.detector.anomalies):
            return None
        return self.detector.anomalies[self._selected()].waveform

    def reference(self):
        """Reference learned, for an overlay: (time_s from the trigger, mean_v, sigma_v) or None."""
        d = self.detector
        if not self.enabled or not d.learned or d.sigma is None:
            return None
        return (np.arange(len(d.mean)) - (d.trigger_index or 0))/d.sample_rate, d.mean, d.sigma

    def update(self, waveform):
        if not self.enabled or waveform is None:
            return
        start = time.monotonic()
        if start < self._next:
            return
        full   = len(self.detector.anomalies) == self.detector.anomalies.maxlen
        result = self.detector.check(waveform)
        spent  = time.monotonic() - start
        # A long record takes a while: leave most of the time to the display.
        self._next = start + spent/MAX_LOAD if spent > SLOW_CHECK_S else 0.0
        if result.is_anomaly and full and self.index >= 0:
            # The oldest record was dropped: keep the selection on the same one.
            self.index = max(self.index - 1, 0)
        self._show()

    def _show(self):
        d, r = self.detector, self.detector.last_result
        counts = ""
        if not self.enabled:
            verdict, color = "----", (150, 150, 150)
        elif not d.learned:
            verdict, color = "LEARN", (255, 200, 80)
            counts = f"{d.n_learned}/{d.n_learn}" + (f"  ({r.reason})" if r is not None and r.reason else "")
        else:
            if r is None or r.status == "learning":
                verdict, color = "READY", (150, 150, 150)
                # Typical sigma learned: large against the noise of the signal means a reference
                # learned on an unstable trigger.
                counts = f"sigma {_fmt_volt(float(np.median(d.sigma)))[1:]}"
            elif r.status == "skipped":
                verdict, color = "SKIP", (255, 200, 80)
            elif r.is_anomaly:
                verdict, color = "ANOMALY", (255, 60, 60)
            else:
                verdict, color = "NORMAL", (80, 255, 80)
            if r is not None and r.status != "learning":
                counts = f"{d.n_anomalies} of {d.total}"
            if r is not None and r.status == "skipped":
                counts += f"  ({r.reason})"
            elif r is not None and r.status in ("ok", "anomaly"):
                counts += f"  max {r.score:.1f} sigma"
        dpg.set_value("anomaly_verdict", verdict)
        dpg.configure_item("anomaly_verdict", color=color)
        dpg.set_value("anomaly_counts", counts)
        detail = ""
        if len(d.anomalies):
            i = self._selected()
            a = d.anomalies[i]
            detail = (f"{i + 1}/{len(d.anomalies)}  #{a.number}  {a.result.score:.1f} sigma at "
                f"{_fmt_time(a.result.time_s)}  {_fmt_volt(a.result.deviation_v)}  {a.result.n_points} pts")
        dpg.set_value("anomaly_detail", detail)

    # State (presets/session): the settings, not the reference.

    def get_state(self):
        d = self.detector
        return {"channel": d.channel, "n_learn": d.n_learn, "threshold": d.threshold, "min_points": d.min_points,
            "adapt": d.adapt}

    def set_state(self, state):
        d = self.detector
        d.channel = min(max(int(state.get("channel", d.channel)), 0), 3)
        dpg.set_value("anomaly_ch",        f"CH{d.channel + 1}")
        dpg.set_value("anomaly_n",         min(max(int(state.get("n_learn", d.n_learn)), MIN_LEARN), 1024))
        dpg.set_value("anomaly_threshold", min(max(float(state.get("threshold", d.threshold)), 3.0), 20.0))
        dpg.set_value("anomaly_points",    min(max(int(state.get("min_points", d.min_points)), 1), 1000))
        dpg.set_value("anomaly_adapt",     bool(state.get("adapt", d.adapt)))
        self._on_setting()
        self.reset()
