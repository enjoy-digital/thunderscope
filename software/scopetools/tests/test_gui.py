#!/usr/bin/env python3

# GUI smoke test: the application runs on a device, and every view/panel is exercised without
# error. Needs a display (xvfb-run python3 -m pytest tests/test_gui.py) and dearpygui: skipped otherwise.

import os
import time

import pytest

dpg = pytest.importorskip("dearpygui.dearpygui")

from scopetools.core.device import open_device

pytestmark = pytest.mark.skipif(not os.environ.get("DISPLAY"), reason="no display")


@pytest.fixture(params=["demo", "sim"])
def app(request):
    from scopetools.gui.app import ScopeApp
    try:
        scope = open_device(request.param)
    except (ImportError, OSError) as e:
        pytest.skip(f"device not available: {e}")
    app = ScopeApp(scope, session=False)
    app.setup(1600, 1000)
    yield app
    app.shutdown()
    scope.close()


def _run(app, duration=0.3, until=None):
    """Runs the GUI; returns the status texts seen."""
    seen, t0 = set(), time.time()
    while time.time() - t0 < duration:
        app.frame()
        seen.add(dpg.get_value("status_text"))
        if until is not None and until():
            break
    errors = [s for s in seen if "error" in s.lower() or "failed" in s.lower()]
    assert not errors, errors
    return seen


def _captures(app, n=3, timeout=5.0):
    """Runs until n more waveforms were displayed."""
    start = app.displayed
    _run(app, timeout, until=lambda: app.displayed >= start + n)
    assert app.displayed >= start + n, f"no capture ({app.capture.state}, {app.capture.error})"


def test_autosetup_and_run(app):
    app._on_auto_setup()
    _run(app, 10.0, until=lambda: app._task is None and app.displayed > 3)
    assert app.running and app.current_waveform is not None
    w = app.current_waveform
    assert w.trigger_index is not None                 # Triggered by the device...
    assert abs(w.trigger_index - w.n_samples//2) <= 2  # ... at the center of the screen.


def test_views(app):
    app._on_run()
    for tab in dpg.get_item_children("plot_tabs", 1):
        dpg.set_value("plot_tabs", tab)
        _captures(app)
    for tab in dpg.get_item_children("ctrl_tabs", 1):
        dpg.set_value("ctrl_tabs", tab)
        _captures(app)


def test_channels_timebase_trigger(app):
    app._on_run()
    app.channel_panels[1].set_state({"enabled": True, "vdiv_index": 5, "offset": 0.1})
    app._on_channel_changed()
    _captures(app)
    assert app.current_waveform.channel_list == [0, 1]
    for index in (4, 10, 20):
        app.timebase_panel.set_index(index)
        app._on_timebase_changed()
        # (The captures in progress during the change still have the previous settings.)
        window = app.timebase_panel.window
        _run(app, 15.0, until=lambda: abs(app.current_waveform.duration - window) <= 0.05*window)
        assert abs(app.current_waveform.duration - window) <= 0.05*window
    app.timebase_panel.set_index(12)
    app.trigger_panel.set_state({"source": 1, "slope": "falling", "level": 0.05, "position": 0.2, "mode": "normal"})
    app._on_trigger_changed()
    _captures(app)
    # Normal mode with a level outside of the signal: waits, the display keeps the last waveform.
    app.trigger_panel.set_state({"level": 100.0})
    app._on_trigger_changed()
    seen = _run(app, 1.0)
    assert "Waiting for trigger" in seen
    app._on_force()
    _captures(app, 1)
    assert app.current_waveform.trigger_index is None


def test_vertical_axis_covers_all_channels(app):
    # CH1 at 50mV/div, CH2 at 1V/div with an offset: the (shared, in volts) axis shows both entirely.
    app.channel_panels[0].set_state({"enabled": True, "vdiv_index": 3, "offset": 0.0})
    app.channel_panels[1].set_state({"enabled": True, "vdiv_index": 7, "offset": 1.0})
    app._on_channel_changed()
    _run(app, 0.2)
    lo, hi = dpg.get_axis_limits("y_axis")
    for panel in (app.channel_panels[0], app.channel_panels[1]):
        assert lo <= panel.offset - panel.range_v/2 + 1e-9 and hi >= panel.offset + panel.range_v/2 - 1e-9
    assert (lo, hi) == pytest.approx((1.0 - app.channel_panels[1].range_v/2, 1.0 + app.channel_panels[1].range_v/2))


def test_acquisition_modes_and_tools(app):
    app._on_run()
    for mode in ("average", "peak", "hires", "normal"):
        app.acquire_panel.set_state({"mode": mode})
        app._on_acquire_changed()
        _captures(app)
    for tag, value in (("ref1_show", True), ("ref2_show", True)):
        app.reference_panel._store(int(tag[3]))
        dpg.set_value(tag, True)
    _captures(app)
    app._on_single()
    _run(app, 5.0, until=lambda: not app.running)
    assert not app.running


def test_presets(app, tmp_path, monkeypatch):
    import scopetools.core.presets as presets
    monkeypatch.setattr(presets, "SESSION_DIR", str(tmp_path))
    monkeypatch.setattr(presets, "PRESETS_DIR", str(tmp_path / "presets"))
    app.channel_panels[2].set_state({"enabled": True, "coupling": "ac", "probe": 10.0})
    app.trigger_panel.set_state({"level": 0.123, "slope": "both"})
    app.timebase_panel.set_index(9)
    app._on_save_preset()
    state = presets.get_state_from_gui(app)
    app._on_default_setup()
    assert presets.get_state_from_gui(app) == presets.DEFAULT_SESSION
    app._on_load_preset()
    assert presets.get_state_from_gui(app) == state
    app._on_run()
    _captures(app)
