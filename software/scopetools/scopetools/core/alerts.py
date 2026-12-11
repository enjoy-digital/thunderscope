#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import time
from dataclasses import dataclass

# Measurement Alerts -------------------------------------------------------------------------------

@dataclass
class Alert:
    """A measurement alert condition."""
    name:        str
    channel:     int    = 0
    parameter:   str    = "Vpp"
    condition:   str    = "<"      # "<", ">", "outside"
    threshold:   float  = 1.0
    threshold_hi: float = 0.0     # For "outside" condition.
    triggered:   bool   = False
    last_value:  float  = 0.0
    trigger_count: int  = 0
    last_trigger_time: float = 0.0


class AlertManager:
    """Monitors measurements and fires alerts when conditions are met."""
    def __init__(self):
        self.alerts = []
        self.enabled = False
        self._history = []  # Recent alert messages.

    def add_alert(self, name, channel=0, parameter="Vpp",
                  condition="<", threshold=1.0, threshold_hi=0.0):
        self.alerts.append(Alert(
            name=name, channel=channel, parameter=parameter,
            condition=condition, threshold=threshold, threshold_hi=threshold_hi))

    def clear_alerts(self):
        self.alerts.clear()
        self._history.clear()

    def check(self, waveform):
        """Check all alerts against current waveform. Returns list of triggered alert names."""
        if not self.enabled or waveform is None:
            return []
        fired = []
        for alert in self.alerts:
            if alert.channel not in waveform.raw_data:
                continue
            m = waveform.measure(alert.channel)
            val = m.get(alert.parameter, 0)
            alert.last_value = val

            triggered = False
            if alert.condition == "<" and val < alert.threshold:
                triggered = True
            elif alert.condition == ">" and val > alert.threshold:
                triggered = True
            elif alert.condition == "outside":
                triggered = val < alert.threshold or val > alert.threshold_hi

            if triggered and not alert.triggered:
                alert.trigger_count += 1
                alert.last_trigger_time = time.time()
                msg = f"ALERT: {alert.name} - CH{alert.channel} {alert.parameter}={val:.4g} {alert.condition} {alert.threshold}"
                self._history.append(msg)
                if len(self._history) > 50:
                    self._history.pop(0)
                fired.append(alert.name)
            alert.triggered = triggered
        return fired

    @property
    def recent_alerts(self):
        return list(self._history[-5:])
