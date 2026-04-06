#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import re

# Command Parser (Bloomberg-style) ----------------------------------------------------------------

# Parse scope commands like:
#   CH1 500MV       -> set CH1 to 500mV/div
#   CH2 ON          -> enable CH2
#   CH3 OFF         -> disable CH3
#   CH1 DC/AC       -> set coupling
#   TB 1US          -> set timebase to 1us/div
#   TB 500NS        -> set timebase to 500ns/div
#   TRIG EDGE 0.5V  -> set edge trigger at 0.5V
#   TRIG AUTO       -> set auto trigger
#   RUN / STOP / SINGLE / AUTO
#   SAVE filename   -> save preset
#   LOAD filename   -> load preset
#   LOG START/STOP  -> data logging
#   SCREENSHOT      -> take screenshot

def parse_command(text):
    """Parse a scope command string.

    Returns:
        dict with 'action' key and parameters, or None if not recognized.
    """
    text = text.strip().upper()
    if not text:
        return None

    # Simple commands.
    if text in ("RUN", "START"):
        return {"action": "run"}
    if text in ("STOP",):
        return {"action": "stop"}
    if text in ("SINGLE",):
        return {"action": "single"}
    if text in ("AUTO",):
        return {"action": "auto_setup"}
    if text in ("SCREENSHOT", "SNAP"):
        return {"action": "screenshot"}
    if text in ("DEFAULT", "RESET"):
        return {"action": "default"}

    # Channel commands: CH1 500MV, CH2 ON, CH1 DC, CH3 10X.
    m = re.match(r'CH(\d)\s+(.+)', text)
    if m:
        ch = int(m.group(1)) - 1
        arg = m.group(2).strip()
        if arg == "ON":
            return {"action": "ch_enable", "ch": ch, "enabled": True}
        if arg == "OFF":
            return {"action": "ch_enable", "ch": ch, "enabled": False}
        if arg in ("DC", "AC"):
            return {"action": "ch_coupling", "ch": ch, "coupling": arg.lower()}
        if arg in ("1X", "10X", "100X"):
            return {"action": "ch_probe", "ch": ch, "probe": arg}
        # V/div: 500MV, 1V, 5MV, 200MV, etc.
        vm = re.match(r'(\d+(?:\.\d+)?)\s*(MV|V)', arg)
        if vm:
            val = float(vm.group(1))
            unit = vm.group(2)
            if unit == "MV":
                val /= 1000
            return {"action": "ch_vdiv", "ch": ch, "vdiv": val}
        return None

    # Timebase: TB 1US, TB 500NS, TB 2MS.
    m = re.match(r'TB\s+(\d+(?:\.\d+)?)\s*(NS|US|MS|S)', text)
    if m:
        val = float(m.group(1))
        unit = m.group(2)
        multiplier = {"NS": 1e-9, "US": 1e-6, "MS": 1e-3, "S": 1.0}[unit]
        return {"action": "timebase", "time_div": val * multiplier}

    # Trigger: TRIG AUTO, TRIG EDGE 0.5V, TRIG EDGE CH1 RISING 0.5V.
    m = re.match(r'TRIG\s+(.+)', text)
    if m:
        arg = m.group(1).strip()
        if arg == "AUTO":
            return {"action": "trig_mode", "mode": "auto"}
        # TRIG EDGE 0.5V
        em = re.match(r'EDGE\s+(-?\d+(?:\.\d+)?)\s*V?', arg)
        if em:
            return {"action": "trig_edge", "level": float(em.group(1))}
        return None

    # Log: LOG START, LOG STOP.
    m = re.match(r'LOG\s+(START|STOP)', text)
    if m:
        return {"action": "log", "state": m.group(1).lower()}

    # Save/Load: SAVE name, LOAD name.
    m = re.match(r'(SAVE|LOAD)\s+(.+)', text)
    if m:
        return {"action": m.group(1).lower() + "_preset", "name": m.group(2).strip().lower()}

    return None
