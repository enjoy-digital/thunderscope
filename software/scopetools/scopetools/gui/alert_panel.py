#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

from scopetools.core.alerts import AlertManager
from scopetools.gui.measurements import ALL_MEASUREMENTS

# Alert Panel (Grafana-style) ---------------------------------------------------------------------

class AlertPanel:
    """Measurement alerts: notify when a measurement crosses a threshold."""
    def __init__(self):
        self.manager = AlertManager()

    def create(self, width=350, height=130):
        with dpg.child_window(width=width, height=height):
            with dpg.group(horizontal=True):
                dpg.add_text("Alerts", color=(100, 180, 255))
                dpg.add_spacer(width=5)
                dpg.add_checkbox(label="On", tag="alert_enable",
                                 callback=lambda s,v: setattr(self.manager, 'enabled', v))

            dpg.add_separator()

            with dpg.group(horizontal=True):
                dpg.add_combo(["CH1","CH2","CH3","CH4"], default_value="CH1",
                              tag="alert_ch", width=50)
                dpg.add_combo(ALL_MEASUREMENTS, default_value="Vpp",
                              tag="alert_param", width=60)
                dpg.add_combo(["<", ">"], default_value="<",
                              tag="alert_cond", width=30)
                dpg.add_input_float(default_value=1.0, tag="alert_thresh", width=60, step=0)
                b = dpg.add_button(label="+", callback=self._on_add, width=22)
                with dpg.tooltip(b): dpg.add_text("Add alert")
                dpg.add_button(label="Clr", callback=self._on_clear, width=28)

            dpg.add_text("", tag="alert_status", color=(150, 150, 150))
            dpg.add_text("", tag="alert_message", color=(255, 80, 80))

    def _on_add(self):
        ch = int(dpg.get_value("alert_ch")[2]) - 1
        param = dpg.get_value("alert_param")
        cond = dpg.get_value("alert_cond")
        thresh = dpg.get_value("alert_thresh")
        name = f"CH{ch+1} {param} {cond} {thresh}"
        self.manager.add_alert(name, channel=ch, parameter=param,
                                condition=cond, threshold=thresh)
        dpg.set_value("alert_status", f"Alert: {name}")

    def _on_clear(self):
        self.manager.clear_alerts()
        dpg.set_value("alert_status", "Cleared")
        dpg.set_value("alert_message", "")

    def update(self, waveform):
        fired = self.manager.check(waveform)
        if fired:
            dpg.set_value("alert_message", " | ".join(fired))
            dpg.configure_item("alert_message", color=(255, 60, 60))
        else:
            recent = self.manager.recent_alerts
            if recent:
                dpg.set_value("alert_message", recent[-1])
                dpg.configure_item("alert_message", color=(255, 150, 80))
            elif self.manager.enabled:
                dpg.set_value("alert_message", "Monitoring...")
                dpg.configure_item("alert_message", color=(80, 200, 80))

        n_alerts = len(self.manager.alerts)
        total_triggers = sum(a.trigger_count for a in self.manager.alerts)
        if n_alerts > 0:
            dpg.set_value("alert_status", f"{n_alerts} alerts, {total_triggers} triggers")
