#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import json
import os

# Session Presets & Persistence --------------------------------------------------------------------

DEFAULT_SESSION = {
    "channels": {
        "0": {"enabled": True,  "range": "10V", "coupling": "DC", "bwl": "Full", "probe": "1x", "offset": 0.0},
        "1": {"enabled": False, "range": "10V", "coupling": "DC", "bwl": "Full", "probe": "1x", "offset": 0.0},
        "2": {"enabled": False, "range": "10V", "coupling": "DC", "bwl": "Full", "probe": "1x", "offset": 0.0},
        "3": {"enabled": False, "range": "10V", "coupling": "DC", "bwl": "Full", "probe": "1x", "offset": 0.0},
    },
    "timebase": {"samples": 10000, "downsampling": 1},
    "trigger":  {"type": "Auto", "source": "CH1", "level": 0.0, "slope": "Rising"},
    "acquire":  {"mode": "Normal", "avg_count": 16},
}

SESSION_DIR = os.path.expanduser("~/.scopetools")
SESSION_FILE = os.path.join(SESSION_DIR, "last_session.json")
PRESETS_DIR = os.path.join(SESSION_DIR, "presets")


def _ensure_dirs():
    os.makedirs(SESSION_DIR, exist_ok=True)
    os.makedirs(PRESETS_DIR, exist_ok=True)


def save_session(state, path=None):
    """Save session state to JSON file."""
    _ensure_dirs()
    path = path or SESSION_FILE
    with open(path, "w") as f:
        json.dump(state, f, indent=2)


def load_session(path=None):
    """Load session state from JSON file. Returns DEFAULT_SESSION if not found."""
    path = path or SESSION_FILE
    try:
        with open(path) as f:
            return json.load(f)
    except (FileNotFoundError, json.JSONDecodeError):
        return dict(DEFAULT_SESSION)


def save_preset(name, state):
    """Save a named preset."""
    _ensure_dirs()
    path = os.path.join(PRESETS_DIR, f"{name}.json")
    with open(path, "w") as f:
        json.dump(state, f, indent=2)
    return path


def load_preset(name):
    """Load a named preset."""
    path = os.path.join(PRESETS_DIR, f"{name}.json")
    with open(path) as f:
        return json.load(f)


def list_presets():
    """List available preset names."""
    _ensure_dirs()
    presets = []
    for f in sorted(os.listdir(PRESETS_DIR)):
        if f.endswith(".json"):
            presets.append(f[:-5])
    return presets


def delete_preset(name):
    """Delete a named preset."""
    path = os.path.join(PRESETS_DIR, f"{name}.json")
    if os.path.exists(path):
        os.remove(path)


def get_state_from_gui(app):
    """Extract current GUI state into a serializable dict."""
    state = {"channels": {}, "timebase": {}, "trigger": {}, "acquire": {}}

    for ch in range(4):
        panel = app.channel_panels.get(ch)
        if panel:
            state["channels"][str(ch)] = {
                "enabled":  panel.enabled,
                "range":    dpg_get_safe(f"ch{ch}_range", "10V"),
                "coupling": dpg_get_safe(f"ch{ch}_coupling", "DC"),
                "bwl":      dpg_get_safe(f"ch{ch}_bwl", "Full"),
                "probe":    dpg_get_safe(f"ch{ch}_probe", "1x"),
                "offset":   panel.offset,
            }

    state["timebase"] = {
        "samples":      app.n_samples,
        "downsampling": app.downsampling,
    }

    trig = app.trigger_panel.trigger
    state["trigger"] = {
        "type":   dpg_get_safe("trig_type", "Auto"),
        "source": dpg_get_safe("trig_source", "CH1"),
        "level":  trig.level,
        "slope":  dpg_get_safe("trig_slope", "Rising"),
    }

    state["acquire"] = {
        "mode":      dpg_get_safe("acq_mode", "Normal"),
        "avg_count": dpg_get_safe("acq_avg_count", "16"),
    }

    return state


def apply_state_to_gui(app, state):
    """Apply a state dict to the GUI controls."""
    import dearpygui.dearpygui as dpg

    for ch_str, ch_state in state.get("channels", {}).items():
        ch = int(ch_str)
        panel = app.channel_panels.get(ch)
        if not panel:
            continue
        panel.enabled = ch_state.get("enabled", False)
        dpg_set_safe(f"ch{ch}_enable",   panel.enabled)
        dpg_set_safe(f"ch{ch}_range",    ch_state.get("range", "10V"))
        dpg_set_safe(f"ch{ch}_coupling", ch_state.get("coupling", "DC"))
        dpg_set_safe(f"ch{ch}_bwl",      ch_state.get("bwl", "Full"))
        dpg_set_safe(f"ch{ch}_probe",    ch_state.get("probe", "1x"))
        dpg_set_safe(f"ch{ch}_offset",   ch_state.get("offset", 0.0))
        panel.offset = ch_state.get("offset", 0.0)

        from scopetools.gui.channel_panel import RANGE_VALUES, PROBE_VALUES
        panel.range_v = RANGE_VALUES.get(ch_state.get("range", "10V"), 10.0)
        panel.probe = PROBE_VALUES.get(ch_state.get("probe", "1x"), 1.0)
        panel.coupling = ch_state.get("coupling", "DC").lower()
        panel.bwl = "full" if ch_state.get("bwl", "Full") == "Full" else "20mhz"

    tb = state.get("timebase", {})
    app.n_samples = tb.get("samples", 10000)
    app.downsampling = tb.get("downsampling", 1)
    dpg_set_safe("tb_samples", str(app.n_samples))
    dpg_set_safe("tb_downsampling", str(app.downsampling))

    trig = state.get("trigger", {})
    dpg_set_safe("trig_type",   trig.get("type", "Auto"))
    dpg_set_safe("trig_source", trig.get("source", "CH1"))
    dpg_set_safe("trig_level",  trig.get("level", 0.0))
    dpg_set_safe("trig_slope",  trig.get("slope", "Rising"))

    acq = state.get("acquire", {})
    dpg_set_safe("acq_mode",      acq.get("mode", "Normal"))
    dpg_set_safe("acq_avg_count", acq.get("avg_count", "16"))

    app._on_channel_changed()


def dpg_get_safe(tag, default=""):
    """Get DPG value safely."""
    import dearpygui.dearpygui as dpg
    try:
        return dpg.get_value(tag)
    except Exception:
        return default


def dpg_set_safe(tag, value):
    """Set DPG value safely."""
    import dearpygui.dearpygui as dpg
    try:
        dpg.set_value(tag, value)
    except Exception:
        pass
