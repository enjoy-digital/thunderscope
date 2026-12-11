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


def _run(app, duration=0.3, until=None, expected=()):
    """Runs the GUI; returns the status texts seen."""
    seen, t0 = set(), time.time()
    while time.time() - t0 < duration:
        app.frame()
        seen.add(dpg.get_value("status_text"))
        seen.add(dpg.get_value("message_text"))
        if until is not None and until():
            break
    errors = [s for s in seen if ("error" in s.lower() or "failed" in s.lower()) and not s.startswith(tuple(expected) or "\0")]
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
    default = presets.get_state_from_gui(app)
    assert {k: default[k] for k in presets.DEFAULT_SESSION} == presets.DEFAULT_SESSION
    app._on_load_preset()
    assert presets.get_state_from_gui(app) == state
    app._on_run()
    _captures(app)


def test_trigger_source_follows_enabled_channels(app):
    app.trigger_panel.set_state({"source": 1})
    app._on_trigger_changed()                      # CH2 is off.
    assert app.trigger_panel.trigger.source == 0
    app.channel_panels[1].set_state({"enabled": True})
    app._on_channel_changed()
    app.trigger_panel.set_state({"source": 1})
    app._on_trigger_changed()
    assert app.trigger_panel.trigger.source == 1
    app.channel_panels[1].set_state({"enabled": False})
    app._on_channel_changed()
    assert app.trigger_panel.trigger.source == 0
    assert app.capture.request[2]["trigger"].source == 0


def test_fit(app):
    app.channel_panels[0].set_state({"vdiv_index": 9})      # Much larger than the signal.
    app._on_channel_changed()
    app._on_run()
    _captures(app)
    lo, hi = dpg.get_axis_limits("y_axis")
    assert hi - lo == pytest.approx(app.channel_panels[0].range_v)
    app._set_fit(True)
    _captures(app, 5)
    lo, hi = dpg.get_axis_limits("y_axis")
    v = app.current_waveform.voltage(0)
    assert hi - lo < 3*(v.max() - v.min())
    app._set_fit(False)
    _run(app, 0.1)
    lo, hi = dpg.get_axis_limits("y_axis")
    assert hi - lo == pytest.approx(app.channel_panels[0].range_v)


def test_trigger_line_drag(app):
    app._on_trigger_dragged(0.123)
    assert app.trigger_panel.trigger.level == pytest.approx(0.123)
    assert app.capture.request[2]["trigger"].level == pytest.approx(0.123)


def test_offset_limited_by_device(app):
    if app.scope.name != "thunderscope":
        pytest.skip("the emulator has no offset limit")
    app.channel_panels[0].set_state({"vdiv_index": 6, "offset": 500.0})
    app._on_channel_changed()
    app._on_run()
    _run(app, 5.0, until=lambda: app.channel_panels[0].offset < 100.0)
    assert app.channel_panels[0].offset < 100.0
    assert "offset limited" in dpg.get_value("message_text")
    _captures(app)


def test_corrupted_preset(app, tmp_path, monkeypatch):
    import scopetools.core.presets as presets
    monkeypatch.setattr(presets, "SESSION_DIR", str(tmp_path))
    monkeypatch.setattr(presets, "PRESETS_DIR", str(tmp_path / "presets"))
    os.makedirs(presets.PRESETS_DIR)
    before = presets.get_state_from_gui(app)
    for content in ("{not json", '{"channels": {"0": {"vdiv_index": "x"}}}', '{"trigger": {"source": "CH1"}}', "[1, 2]"):
        with open(os.path.join(presets.PRESETS_DIR, "bad.json"), "w") as f:
            f.write(content)
        app._on_load_preset()
        assert "failed" in dpg.get_value("message_text"), content
        assert presets.get_state_from_gui(app) == before


def test_vdiv_limited_to_device_ranges(app):
    panel = app.channel_panels[0]
    for _ in range(40):
        panel._on_vdiv_up()
    assert panel.range_v/8 <= max(app.scope.ranges())      # Not several steps above the largest range.
    assert panel.range_v >= max(app.scope.ranges())/2.5


def test_display_keeps_glitches():
    import numpy as np
    from scopetools.gui.waveform_plot import WaveformPlot, MAX_DISPLAY_POINTS
    n = 50*MAX_DISPLAY_POINTS
    v = np.zeros(n); v[12345] = 1.0; v[23456] = -2.0
    t, d = WaveformPlot._decimate(np.arange(n, dtype=float), v)
    assert len(t) == len(d) <= 2*MAX_DISPLAY_POINTS + 2 and max(d) == 1.0 and min(d) == -2.0
    assert t[d.index(1.0)] == pytest.approx(12345, abs=50)
    # Peak-detect captures (min, max pairs): both envelopes are kept.
    peak = np.tile([-0.5, 0.7], n//2)
    t, d = WaveformPlot._decimate(np.arange(n, dtype=float), peak)
    assert min(d) == -0.5 and max(d) == 0.7
    # Short waveforms are not touched.
    t, d = WaveformPlot._decimate(np.arange(10.0), np.arange(10.0))
    assert d == list(np.arange(10.0))


def test_stop_during_slow_capture():
    """A capture waiting for a trigger over a long window is interrupted by Stop and by quitting."""
    from scopetools.gui.app import ScopeApp
    try:
        scope = open_device("sim:signal=square,freq=50,realtime=1")
    except (ImportError, OSError) as e:
        pytest.skip(f"device not available: {e}")
    app = ScopeApp(scope, session=False)
    app.setup(1600, 1000)
    try:
        app.timebase_panel.set_index(24)   # 100 ms/div: 1 s window.
        app._on_timebase_changed()
        assert app.timebase_panel.window >= 1.0
        app.trigger_panel.set_state({"mode": "normal", "level": 100.0})
        app._on_trigger_changed()
        app._on_run()
        _run(app, 1.0)
        longest, t0 = 0.0, time.time()
        while time.time() - t0 < 1.0:                   # The GUI keeps running at its frame rate.
            t = time.time(); app.frame(); longest = max(longest, time.time() - t)
        assert longest < 0.2
        app._on_stop()
        _run(app, 2.0, until=lambda: app.capture.state == "stopped")
        assert app.capture.state == "stopped"
        app._on_run()
        _run(app, 0.5)
    finally:
        t0 = time.time()
        app.shutdown()
        scope.close()
        assert time.time() - t0 < 3.0


def test_trend_history_logger_power(app, tmp_path):
    app.channel_panels[1].set_state({"enabled": True})
    app._on_channel_changed()
    app.trend_plot.set_state({"enabled": True, "channel": 0, "key": "Vpp", "rate": "Max"})
    app.power_panel.set_state({"enabled": True, "v_channel": 0, "i_channel": 1, "scale": 1.0})
    app.recorder_panel.set_recording(True)
    path = str(tmp_path / "log.csv")
    app.logger_panel.set_state({"path": path, "interval": 0.0, "channels": [0], "keys": ["Vpp", "Freq"]})
    assert app.logger_panel.start()
    app._on_run()
    for tab in dpg.get_item_children("plot_tabs", 1):          # The trend runs whatever the view.
        dpg.set_value("plot_tabs", tab)
        _captures(app, 4)
    assert len(app.trend_plot.trend) >= 20
    assert app.power_panel.result is not None
    app.jitter_panel.set_state({"enabled": True, "channel": 0})
    _run(app, 0.5)
    assert app.jitter_panel.result is not None
    assert app.eye_diagram.result is not None                  # Its tab was visited above.
    app.logger_panel.stop()
    lines = open(path).read().splitlines()
    assert lines[0].startswith("time_iso,elapsed_s,CH1_Vpp_V,CH1_Freq_Hz") and len(lines) > 10

    # History: browsing shows recorded waveforms and pauses the live display.
    recorded = len(app.recorder_panel.history)
    assert recorded >= 20
    app.recorder_panel._on_prev()
    app.recorder_panel._on_prev()
    assert app.recorder_panel.browsing
    shown, displayed = app.current_waveform, app.displayed
    _run(app, 0.3)
    assert app.current_waveform is shown and app.displayed == displayed
    assert len(app.recorder_panel.history) == recorded
    app.recorder_panel.live()
    _captures(app)
    assert not app.recorder_panel.browsing and app.current_waveform is not shown


def test_filter_harmonics_spectrogram_correlation(app):
    app.channel_panels[1].set_state({"enabled": True})
    app._on_channel_changed()
    app.correlation_panel.set_state({**app.correlation_panel.get_state(), "enabled": True})
    app._on_run()
    tabs = {dpg.get_item_label(t): t for t in dpg.get_item_children("plot_tabs", 1)}
    for name in ("Harmonics", "Spectrogram", "Time"):
        dpg.set_value("plot_tabs", tabs[name])
        _captures(app, 5)
    # Digital filter: a high-pass far above the signal removes it; the waveform keeps its size.
    before = app.current_waveform
    state  = app.filter_panel.get_state()
    app.filter_panel.set_state({**state, "enabled": True, "kind": "highpass",
        "cutoff_hz": min(20*before.measure(0)["Freq"], before.sample_rate/4)})
    _captures(app, 3)
    after = app.current_waveform
    assert after.n_samples == before.n_samples and after.channel_list == before.channel_list
    v0, v1 = before.voltage(0), after.voltage(0)
    assert (v1.max() - v1.min()) < 0.5*(v0.max() - v0.min())
    # Stopped: changing the filter redisplays the same capture.
    app._on_stop()
    _run(app, 0.5, until=lambda: app.capture.state == "stopped")
    _run(app, 0.2)
    app.filter_panel.set_state({**state, "enabled": False})
    app._on_filter_changed()
    v2 = app.current_waveform.voltage(0)
    assert (v2.max() - v2.min()) > 0.8*(v0.max() - v0.min())


def test_mask_search_anomaly_alerts(app):
    if app.scope.name != "thunderscope":
        pytest.skip("needs a noise-free repeatable signal (simulated device)")
    app._on_run()
    _captures(app, 3)

    # Mask from the current waveform: the same signal passes; with a filter changing it, it fails
    # and "stop on fail" stops the acquisition.
    app.mask_panel._on_enable(None, True)
    assert app.mask_panel.set_reference(app.current_waveform)
    _captures(app, 10)
    tester = app.mask_panel.tester
    assert tester.passed >= 10 and tester.failed == 0
    assert len(dpg.get_value("series_mask_upper")[0]) > 100      # Drawn on the time view.
    app.mask_panel._on_stop(None, True)
    w = app.current_waveform
    app.filter_panel.set_state({**app.filter_panel.get_state(), "enabled": True, "kind": "highpass",
        "cutoff_hz": min(20*w.measure(0)["Freq"], w.sample_rate/4)})
    _run(app, 3.0, until=lambda: not app.running, expected=["Mask test failed"])
    assert not app.running and tester.failed >= 1
    assert "Mask test failed" in dpg.get_value("message_text")
    app.filter_panel.set_state({**app.filter_panel.get_state(), "enabled": False})
    app.mask_panel._on_enable(None, False)
    app._notify("")

    # Search: rising edges of the waveform, marked on the time view; selecting one moves the cursor.
    app.search_panel.set_state({**app.search_panel.get_state(), "enabled": True, "kind": "rising", "auto": True})
    app._on_run()
    _captures(app, 5)
    w = app.current_waveform
    expected = w.measure(0)["Freq"]*w.duration
    assert abs(len(app.search_panel.result) - expected) <= 1
    assert len(dpg.get_value("series_marks")[0]) == min(len(app.search_panel.result), 500)   # Marks are limited.
    app._on_stop()
    _run(app, 0.3)
    app.search_panel._on_next()
    assert dpg.get_value("cursor_a") == pytest.approx((app.search_panel.selected_time() - app._t0)*1e6)

    # Anomaly detection: learns, then no alarm on the same signal.
    app.anomaly_panel._on_enable(None, True)
    app._on_run()
    _captures(app, app.anomaly_panel.detector.n_learn + 30, timeout=20.0)
    assert app.anomaly_panel.detector.n_anomalies == 0

    # Alert on a limit that the signal exceeds.
    app.alert_panel.set_state({"enabled": True, "rules": []})
    app.alert_panel.add_rule(channel=0, parameter="Vpp", condition=">", limit=0.01, hold=2)
    _captures(app, 6)
    assert app.alert_panel.active
