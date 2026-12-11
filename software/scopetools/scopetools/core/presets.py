#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import json
import os

# Session Presets & Persistence --------------------------------------------------------------------

_CHANNEL = {"vdiv_index": 6, "coupling": "dc", "bwl": "full", "probe": 1.0, "offset": 0.0}

DEFAULT_SESSION = {
    "channels": {str(ch): {"enabled": ch == 0, **_CHANNEL} for ch in range(4)},
    "timebase": {"index": 15},
    "trigger":  {"mode": "auto", "source": 0, "slope": "rising", "level": 0.0, "position": 0.5},
    "acquire":  {"mode": "normal", "avg_count": 16},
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
    return {
        "channels": {str(ch): panel.get_state() for ch, panel in app.channel_panels.items()},
        "timebase": {"index": app.timebase_panel._step_index},
        "trigger":  app.trigger_panel.get_state(),
        "acquire":  app.acquire_panel.get_state(),
        "panels":   {name: panel.get_state() for name, panel in app.state_panels.items()},
    }


def apply_state_to_gui(app, state):
    """Apply a state dict to the GUI controls (unknown/missing values are ignored)."""
    for ch_str, ch_state in state.get("channels", {}).items():
        panel = app.channel_panels.get(int(ch_str))
        if panel and isinstance(ch_state, dict):
            panel.set_state(ch_state)
    app.trigger_panel.set_state(state.get("trigger", {}))
    app.acquire_panel.set_state(state.get("acquire", {}))
    for name, panel_state in state.get("panels", {}).items():
        if name in app.state_panels and isinstance(panel_state, dict):
            app.state_panels[name].set_state(panel_state)
    app._on_channel_changed()
    if "index" in state.get("timebase", {}):
        app.timebase_panel.set_index(state["timebase"]["index"])
    app._on_timebase_changed()
