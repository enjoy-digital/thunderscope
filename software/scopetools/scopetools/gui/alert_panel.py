#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import time

import dearpygui.dearpygui as dpg

from scopetools.core.alerts import CONDITIONS, AlertMonitor

# Alert Panel --------------------------------------------------------------------------------------

PARAMETERS = ["Vmax", "Vmin", "Vpp", "Vtop", "Vbase", "Vamp", "Vmean", "Vrms", "Overshoot", "Preshoot",
    "Freq", "Period", "Rise", "Fall", "+Width", "-Width", "Duty"]  # Keys of Waveform.measure().
MAX_RULES = 6
MAX_LOAD  = 0.2  # Part of the time the measurements may take (waveforms are skipped beyond).

def _fmt(parameter, value):
    """Value with the unit of the measurement."""
    if value is None:
        return "---"
    if parameter == "Freq":
        if abs(value) >= 1e6: return f"{value/1e6:.5g}MHz"
        if abs(value) >= 1e3: return f"{value/1e3:.5g}kHz"
        return f"{value:.5g}Hz"
    if parameter in ("Period", "Rise", "Fall", "+Width", "-Width"):
        if abs(value) >= 1.0:  return f"{value:.4g}s"
        if abs(value) >= 1e-3: return f"{value*1e3:.4g}ms"
        if abs(value) >= 1e-6: return f"{value*1e6:.4g}us"
        return f"{value*1e9:.4g}ns"
    if parameter in ("Duty", "Overshoot", "Preshoot"):
        return f"{value:.1f}%"
    return f"{value:.3f}V" if abs(value) >= 1.0 else f"{value*1e3:.1f}mV"


class AlertPanel:
    """Limit tests on the measurements (Vpp > x, Freq outside a window...), with hysteresis and hold.

    Visual only (state, count and time of the last activation of each alert). The measurements are
    made on the waveforms given to update(): the application must call it whatever the visible tab;
    when they take more than MAX_LOAD of the time, some waveforms are not evaluated."""
    def __init__(self, channel_colors):
        self.channel_colors = channel_colors
        self.monitor = AlertMonitor()
        self.enabled = False
        self._next   = 0.0  # No evaluation before this time (load limit).

    def create(self, width=560, height=130):
        with dpg.child_window(width=width, height=height):
            with dpg.group(horizontal=True):
                dpg.add_text("Alerts", color=(100, 180, 255))
                dpg.add_checkbox(label="On", tag="alert_enable", callback=self._on_enable)
                dpg.add_combo(["CH1", "CH2", "CH3", "CH4"], default_value="CH1", tag="alert_ch", width=55)
                dpg.add_combo(PARAMETERS, default_value="Vpp", tag="alert_parameter", width=85)
                dpg.add_combo(CONDITIONS, default_value=">", tag="alert_condition", width=70)
                i = dpg.add_input_float(default_value=1.0, tag="alert_limit", width=70, step=0, format="%.6g")
                with dpg.tooltip(i):
                    dpg.add_text("Limit (V, Hz, s or %); low limit for outside/inside")
                i = dpg.add_input_float(default_value=2.0, tag="alert_limit_high", width=70, step=0, format="%.6g")
                with dpg.tooltip(i):
                    dpg.add_text("High limit for outside/inside")
                b = dpg.add_button(label="+", tag="alert_add", callback=self._on_add, width=22)
                with dpg.tooltip(b):
                    dpg.add_text("Adds the alert")
            with dpg.group(horizontal=True):
                dpg.add_text("Hyst")
                i = dpg.add_input_float(default_value=2.0, tag="alert_hyst", width=50, step=0, format="%.3g",
                    min_value=0.0, min_clamped=True, max_value=50.0, max_clamped=True)
                with dpg.tooltip(i):
                    dpg.add_text("Hysteresis in % of the limit (of the width of the window for\n"
                        "outside/inside): how far back the value must come to end the alert")
                dpg.add_text("%  Hold")
                i = dpg.add_input_int(default_value=3, tag="alert_hold", width=40, step=0, min_value=1, min_clamped=True,
                    max_value=1000, max_clamped=True)
                with dpg.tooltip(i):
                    dpg.add_text("Consecutive evaluations beyond the limit to start the alert\n(and back inside to end it)")
                b = dpg.add_button(label="Reset", tag="alert_reset", callback=self._on_reset, width=45)
                with dpg.tooltip(b):
                    dpg.add_text("Clears the states and counts")
                b = dpg.add_button(label="Clear", tag="alert_clear", callback=self._on_clear, width=45)
                with dpg.tooltip(b):
                    dpg.add_text("Removes all the alerts")
                dpg.add_text("", tag="alert_status", color=(150, 150, 150))
            dpg.add_separator()
            for i in range(MAX_RULES):
                dpg.add_text("", tag=f"alert_rule_{i}", color=(150, 150, 150), show=False)
        self._show()

    # Callbacks.

    def _on_enable(self, sender, value):
        self.enabled = bool(value)
        self._show()

    def _on_add(self):
        self.add_rule(
            channel   = int(dpg.get_value("alert_ch")[2]) - 1,
            parameter = dpg.get_value("alert_parameter"),
            condition = dpg.get_value("alert_condition"),
            limit     = dpg.get_value("alert_limit"),
            limit_high = dpg.get_value("alert_limit_high"),
            hyst_pct  = dpg.get_value("alert_hyst"),
            hold      = dpg.get_value("alert_hold"),
        )

    def _on_reset(self):
        self.reset()

    def _on_clear(self):
        self.monitor.clear()
        self._show()

    # Interface.

    def add_rule(self, channel=0, parameter="Vpp", condition=">", limit=0.0, limit_high=0.0, hyst_pct=2.0, hold=3):
        """Adds an alert: limit (and limit_high for outside/inside) in the unit of the measurement,
        hysteresis in % of the limit (of the width of the window for outside/inside).
        Returns the rule, None when the list is full or the condition unknown."""
        if len(self.monitor.rules) >= MAX_RULES or condition not in CONDITIONS or parameter not in PARAMETERS:
            return None
        window = condition in ("outside", "inside")
        span   = abs(limit_high - limit) if window else abs(limit)
        rule   = self.monitor.add(channel=channel, parameter=parameter, condition=condition,
            low=limit, high=limit_high if window else limit, hysteresis=span*abs(hyst_pct)/100.0, hold=hold)
        self._show()
        return rule

    def reset(self):
        """Clears the states, counts and events (the alerts are kept)."""
        self.monitor.reset()
        self._show()

    @property
    def active(self):
        """Alerts currently active (list of AlertRule), empty when disabled."""
        return self.monitor.active if self.enabled else []

    def update(self, waveform):
        if not self.enabled or waveform is None or not self.monitor.rules:
            return
        start = time.monotonic()
        if start < self._next:
            return
        self.monitor.check(waveform)
        spent = time.monotonic() - start
        self._next = start + spent/MAX_LOAD
        self._show()

    def _show(self):
        m = self.monitor
        if not m.rules:
            status = "No alert: set one and press +"
        elif not self.enabled:
            status = f"{len(m.rules)} alerts (off)"
        else:
            status = f"{len(m.active)} active, {m.total_count} triggered"
        dpg.set_value("alert_status", status)
        for i in range(MAX_RULES):
            tag = f"alert_rule_{i}"
            if i >= len(m.rules):
                dpg.configure_item(tag, show=False)
                continue
            rule  = m.rules[i]
            last  = time.strftime("%H:%M:%S", time.localtime(rule.last_trigger_time)) if rule.last_trigger_time else "never"
            state = "ALERT" if rule.active else "ok   "
            color = (255, 60, 60) if rule.active else ((80, 255, 80) if self.enabled else (150, 150, 150))
            dpg.set_value(tag, f"{state} {rule.name}: {_fmt(rule.parameter, rule.last_value)}  count {rule.count}  last {last}")
            dpg.configure_item(tag, color=color, show=True)

    # State (presets/session): the rules, not their counts.

    def get_state(self):
        return {"enabled": self.enabled, "rules": [{"channel": r.channel, "parameter": r.parameter,
            "condition": r.condition, "low": r.low, "high": r.high, "hysteresis": r.hysteresis, "hold": r.hold}
            for r in self.monitor.rules]}

    def set_state(self, state):
        self.monitor.clear()
        for r in list(state.get("rules", []))[:MAX_RULES]:
            if r.get("condition") in CONDITIONS and r.get("parameter") in PARAMETERS:
                self.monitor.add(channel=min(max(int(r.get("channel", 0)), 0), 3), parameter=r["parameter"],
                    condition=r["condition"], low=float(r.get("low", 0.0)), high=float(r.get("high", 0.0)),
                    hysteresis=float(r.get("hysteresis", 0.0)), hold=int(r.get("hold", 1)))
        self.enabled = bool(state.get("enabled", False))
        dpg.set_value("alert_enable", self.enabled)
        self._show()
