#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import os
import queue
import threading
import time

import numpy as np
import dearpygui.dearpygui as dpg

from scopetools.core.device import TriggerConfig
from scopetools.core.presets import (DEFAULT_SESSION, get_state_from_gui, apply_state_to_gui, save_session,
    load_session, save_preset, load_preset, list_presets)
from scopetools.gui.waveform_plot import WaveformPlot
from scopetools.gui.fft_plot import FFTPlot
from scopetools.gui.xy_plot import XYPlot
from scopetools.gui.zoom_plot import ZoomPlot
from scopetools.gui.histogram_plot import HistogramPlot
from scopetools.gui.density_plot import DensityPlot
from scopetools.gui.channel_panel import ChannelPanel
from scopetools.gui.timebase_panel import TimebasePanel
from scopetools.gui.trigger_panel import TriggerPanel
from scopetools.gui.acquire_panel import AcquirePanel
from scopetools.gui.measurements import MeasurementsPanel
from scopetools.gui.math_panel import MathPanel
from scopetools.gui.reference_panel import ReferencePanel
from scopetools.gui.export_panel import ExportPanel
from scopetools.gui.spectral_panel import SpectralPanel
from scopetools.gui.siggen_panel import SigGenPanel
from scopetools.gui.decode_panel import DecodePanel
from scopetools.gui.counter_panel import CounterPanel
from scopetools.gui.trend_plot import TrendPlot
from scopetools.gui.recorder_panel import RecorderPanel
from scopetools.gui.logger_panel import LoggerPanel
from scopetools.gui.power_panel import PowerPanel
from scopetools.gui.jitter_panel import JitterPanel
from scopetools.gui.eye_diagram import EyeDiagram
from scopetools.gui.filter_panel import FilterPanel
from scopetools.gui.harmonics_plot import HarmonicsPlot
from scopetools.gui.spectrogram_plot import SpectrogramPlot
from scopetools.gui.correlation_panel import CorrelationPanel
from scopetools.gui.mask_panel import MaskPanel
from scopetools.gui.search_panel import SearchPanel
from scopetools.gui.anomaly_panel import AnomalyPanel
from scopetools.gui.alert_panel import AlertPanel

# Scope GUI Application ---------------------------------------------------------------------------

CHANNEL_COLORS = {
    0: (255, 255, 0,   255),  # CH1 Yellow
    1: (0,   255, 255, 255),  # CH2 Cyan
    2: (255, 0,   255, 255),  # CH3 Magenta
    3: (0,   255, 0,   255),  # CH4 Green
}

PLOT_H   = 560   # Waveform plot.
CTRL_H   = 130   # Control panels.

# Capture Thread -----------------------------------------------------------------------------------

class CaptureThread(threading.Thread):
    """Everything that talks to the device while running, so that the GUI never waits for it.

    The GUI gives it a request (an id, the settings of the channels and the arguments of the capture)
    and reads the latest waveform with the id of its request; waveforms not displayed in time are
    dropped. The channels are configured here (a relay change takes time) and the device information
    (temperature) is read here."""
    INFO_PERIOD = 2.0

    def __init__(self, scope):
        threading.Thread.__init__(self, daemon=True)
        self.scope    = scope
        self.request  = None            # (id, {ch: configure_channel() arguments}, capture() arguments).
        self.running  = False           # Captures while True.
        self.single   = False           # Stops after one waveform.
        self.paused   = threading.Event()  # Set: the device is left to someone else (autosetup...).
        self.idle     = threading.Event()  # Set while the device is not used here.
        self.idle.set()
        self.waveforms = queue.Queue(maxsize=1)
        self.state    = "stopped"       # "stopped", "running", "waiting" (for a trigger), "error".
        self.error    = None
        self.count    = 0               # Captured waveforms.
        self.info     = {}              # Last ScopeDevice.info().
        self.channels = {}              # {ch: actual ChannelInfo} of the last request applied.
        self._info_time = 0.0
        self._quit    = False

    def start_capture(self, single=False):
        self.scope.clear_abort()
        self.single  = single
        self.error   = None
        self.state   = "running"
        self.running = True

    def stop_capture(self):
        """Also interrupts the capture in progress (which can wait long for a trigger)."""
        self.running = False
        self.scope.abort()

    def stop(self):
        self._quit = True
        self.stop_capture()

    def pause(self):
        """Leaves the device: the capture in progress is interrupted (wait for `idle` from the
        thread that needs the device, not from the GUI)."""
        self.paused.set()
        self.scope.abort()

    def resume(self):
        self.paused.clear()

    def _read_info(self):
        now = time.time()
        if now - self._info_time >= self.INFO_PERIOD:
            self._info_time = now
            try:
                self.info = self.scope.info()
            except Exception:
                pass

    def run(self):
        while not self._quit:
            if self.paused.is_set():
                time.sleep(0.01)
                continue
            self.idle.clear()
            try:
                self._read_info()
                request = self.request
                if not self.running or request is None:
                    if self.state != "error":
                        self.state = "stopped"
                    self.idle.set()
                    time.sleep(0.01)
                    continue
                request_id, settings, capture = request
                try:
                    self.channels = {ch: self.scope.configure_channel(ch, **kwargs) for ch, kwargs in settings.items()}
                    waveform = self.scope.capture(timeout=0.25, **capture)
                except Exception as e:
                    self.error, self.state, self.running = e, "error", False
                    continue
                if waveform is None:
                    if self.running and not self.paused.is_set():
                        self.state = "waiting"
                    continue
                self.state  = "running"
                self.count += 1
                if self.single:
                    self.running = False
                try:
                    self.waveforms.get_nowait() # Drop the one the GUI did not take.
                except queue.Empty:
                    pass
                self.waveforms.put((request_id, waveform))
            finally:
                self.idle.set()

# Scope App ----------------------------------------------------------------------------------------

class ScopeApp:
    """Oscilloscope GUI.

    Keyboard: Space=Run/Stop  S=Single  A=Auto  F=Fit  P=Persist
    """
    def __init__(self, scope, showcase=False, showcase_dump=False, session=True):
        self.scope = scope
        self.capture = CaptureThread(scope)
        self.current_waveform = None
        self.active_channels = [0]
        self.channel_panels = {}
        self._is_demo = hasattr(scope, "signal_gen")
        self._session = session
        self._screenshot_counter = 0
        self.displayed = 0          # Waveforms displayed.
        self._fps_time = time.time()
        self._fps_count = 0
        self._last_count = 0
        self._info_time = 0.0
        self._task = None           # Background task on the device (autosetup, calibration).
        self._task_result = None
        self._task_done = None
        self._request_id = 0
        self._unfiltered = None     # Last live waveform before the digital filter.
        self._tab = "Time"
        self._t0 = 0.0              # Time origin (trigger) of the waveform on the screen (s from its start).
        # Registries filled by _setup_gui():
        self.views  = {}            # {plot tab label: view}: update(waveform) when visible.
        self.panels = []            # Panels: update(waveform) for each displayed waveform.
        self.live   = []            # update(waveform) for each live waveform (statistics, logging).
        self.state_panels = {}      # {name: panel with get_state()/set_state()} kept in the session.
        self._message = ("", 0.0)   # Message (error, note) held in the toolbar, and until when.

    @property
    def running(self):
        return self.capture.running

    # ---- Theme ----

    def _setup_theme(self):
        with dpg.theme() as self.global_theme:
            with dpg.theme_component(dpg.mvAll):
                dpg.add_theme_color(dpg.mvThemeCol_WindowBg,      (10, 10, 12),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_ChildBg,       (18, 18, 22),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_FrameBg,       (28, 28, 34),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_Button,        (35, 35, 60),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_ButtonHovered, (48, 48, 85),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_ButtonActive,  (60, 60, 110),   category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_Tab,           (22, 22, 38),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_TabActive,     (40, 40, 75),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_TabHovered,    (55, 55, 100),   category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_Separator,     (30, 30, 42),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_CheckMark,     (80, 170, 255),  category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_SliderGrab,    (60, 130, 220),  category=dpg.mvThemeCat_Core)
                dpg.add_theme_style(dpg.mvStyleVar_FrameRounding,   2,   category=dpg.mvThemeCat_Core)
                dpg.add_theme_style(dpg.mvStyleVar_WindowPadding,   4, 2, category=dpg.mvThemeCat_Core)
                dpg.add_theme_style(dpg.mvStyleVar_ItemSpacing,     4, 2, category=dpg.mvThemeCat_Core)
                dpg.add_theme_style(dpg.mvStyleVar_FramePadding,    3, 1, category=dpg.mvThemeCat_Core)
                dpg.add_theme_style(dpg.mvStyleVar_TabRounding,     2,   category=dpg.mvThemeCat_Core)
        dpg.bind_theme(self.global_theme)

        # Colored action buttons.
        self._btn_themes = {}
        for name, clr in [("run",(25,75,25)), ("stop",(75,25,25)), ("auto",(75,55,15))]:
            with dpg.theme() as t:
                with dpg.theme_component(dpg.mvButton):
                    dpg.add_theme_color(dpg.mvThemeCol_Button,        clr, category=dpg.mvThemeCat_Core)
                    dpg.add_theme_color(dpg.mvThemeCol_ButtonHovered,
                        tuple(min(c+30,255) for c in clr), category=dpg.mvThemeCat_Core)
                    dpg.add_theme_color(dpg.mvThemeCol_ButtonActive,
                        tuple(min(c+55,255) for c in clr), category=dpg.mvThemeCat_Core)
            self._btn_themes[name] = t

    # ---- GUI Layout ----

    def _setup_gui(self):
        with dpg.window(tag="main_window"):

            # Toolbar.
            with dpg.group(horizontal=True):
                b = dpg.add_button(label=" Run ", callback=self._on_run, tag="btn_run")
                dpg.bind_item_theme(b, self._btn_themes["run"])
                b = dpg.add_button(label=" Stop ", callback=self._on_stop)
                dpg.bind_item_theme(b, self._btn_themes["stop"])
                dpg.add_button(label=" Single ", callback=self._on_single)
                b = dpg.add_button(label=" Auto ", callback=self._on_auto_setup)
                dpg.bind_item_theme(b, self._btn_themes["auto"])
                b = dpg.add_button(label=" Force ", callback=self._on_force)
                with dpg.tooltip(b):
                    dpg.add_text("One capture without waiting for the trigger")

                dpg.add_text(" | ", color=(30, 30, 40))
                dpg.add_checkbox(label="Fit", default_value=False, tag="cb_autofit",
                                 callback=lambda s, v: self._set_fit(v))
                dpg.add_checkbox(label="Persist", default_value=False, tag="cb_persist",
                                 callback=lambda s, v: self.waveform_plot.set_persistence(v))

                dpg.add_text(" | ", color=(30, 30, 40))
                dpg.add_button(label="Snap", callback=self._on_screenshot)
                dpg.add_button(label="Save", callback=self._on_save_preset)
                dpg.add_button(label="Load", callback=self._on_load_preset)
                dpg.add_button(label="Dflt", callback=self._on_default_setup)
                b = dpg.add_button(label="Cal", callback=self._on_calibrate)
                with dpg.tooltip(b):
                    dpg.add_text("Offset self-calibration (inputs open or grounded;\na few minutes on the board)")

                dpg.add_text(" | ", color=(30, 30, 40))
                dpg.add_text("STOP", tag="run_state", color=(200, 70, 70))
                dpg.add_spacer(width=8)
                dpg.add_text("", tag="status_text", color=(110, 110, 110))
                dpg.add_spacer(width=8)
                dpg.add_text("", tag="message_text", color=(255, 150, 60))

            # Plots.
            with dpg.tab_bar(tag="plot_tabs"):
                with dpg.tab(label="Time"):
                    self.waveform_plot = WaveformPlot(CHANNEL_COLORS)
                    self.waveform_plot.on_trigger_level = self._on_trigger_dragged
                    self.waveform_plot.create(height=PLOT_H)
                with dpg.tab(label="FFT"):
                    self.fft_plot = FFTPlot(CHANNEL_COLORS)
                    self.fft_plot.create(height=PLOT_H)
                with dpg.tab(label="Zoom"):
                    self.zoom_plot = ZoomPlot(CHANNEL_COLORS)
                    self.zoom_plot.create(overview_h=180, detail_h=PLOT_H - 200)
                with dpg.tab(label="XY"):
                    self.xy_plot = XYPlot()
                    self.xy_plot.create(height=PLOT_H)
                with dpg.tab(label="Hist"):
                    self.histogram_plot = HistogramPlot(CHANNEL_COLORS)
                    self.histogram_plot.create(height=PLOT_H)
                with dpg.tab(label="Density"):
                    self.density_plot = DensityPlot(CHANNEL_COLORS)
                    self.density_plot.create(height=PLOT_H)
                with dpg.tab(label="Trend"):
                    self.trend_plot = TrendPlot(CHANNEL_COLORS)
                    self.trend_plot.create(height=PLOT_H)
                with dpg.tab(label="Eye"):
                    self.eye_diagram = EyeDiagram(CHANNEL_COLORS)
                    self.eye_diagram.create(height=PLOT_H)
                with dpg.tab(label="Harmonics"):
                    self.harmonics_plot = HarmonicsPlot(CHANNEL_COLORS)
                    self.harmonics_plot.create(height=PLOT_H)
                with dpg.tab(label="Spectrogram"):
                    self.spectrogram_plot = SpectrogramPlot(CHANNEL_COLORS)
                    self.spectrogram_plot.create(height=PLOT_H)
            self.views.update({"Eye": self.eye_diagram, "Harmonics": self.harmonics_plot})
            self.state_panels.update(eye=self.eye_diagram, harmonics=self.harmonics_plot,
                spectrogram=self.spectrogram_plot)
            self.views.update({"FFT": self.fft_plot, "Zoom": self.zoom_plot, "XY": self.xy_plot,
                "Hist": self.histogram_plot, "Density": self.density_plot})
            self.live.append(self.trend_plot)      # Statistics over every waveform, visible or not.
            self.state_panels["trend"] = self.trend_plot

            # Signal generator (emulator only).
            if self._is_demo:
                self.siggen_panel = SigGenPanel(self.scope)
                self.siggen_panel.create()

            # Instrument controls.
            with dpg.group(horizontal=True):
                for ch in range(4):
                    self.channel_panels[ch] = ChannelPanel(
                        ch, CHANNEL_COLORS[ch], self._on_channel_changed,
                        all_panels=self.channel_panels, bandwidths=self.scope.bandwidths,
                        max_range=self._max_range())
                    self.channel_panels[ch].create(width=210, height=CTRL_H)
                    dpg.add_spacer(width=2)
                dpg.add_spacer(width=4)
                self.timebase_panel = TimebasePanel(self._on_timebase_changed, self._get_rates)
                self.timebase_panel.create(width=200, height=CTRL_H)
                dpg.add_spacer(width=2)
                self.trigger_panel = TriggerPanel(self._on_trigger_changed)
                self.trigger_panel.create(width=260, height=CTRL_H)

            # Feature tabs.
            with dpg.tab_bar(tag="ctrl_tabs"):
                with dpg.tab(label="Acquire"):
                    with dpg.group(horizontal=True):
                        self.acquire_panel = AcquirePanel(self._on_acquire_changed)
                        self.acquire_panel.create(width=200, height=CTRL_H)
                        dpg.add_spacer(width=3)
                        self.filter_panel = FilterPanel(CHANNEL_COLORS, on_changed_callback=self._on_filter_changed)
                        self.filter_panel.create(width=300, height=CTRL_H)
                        dpg.add_spacer(width=3)
                        self.math_panel = MathPanel(lambda: None)
                        self.math_panel.create(width=220, height=CTRL_H)
                        dpg.add_spacer(width=3)
                        self.reference_panel = ReferencePanel(self._get_waveform)
                        self.reference_panel.create(width=180, height=CTRL_H)
                        dpg.add_spacer(width=3)
                        self.decode_panel = DecodePanel()
                        self.decode_panel.create(width=290, height=CTRL_H)
                with dpg.tab(label="Measure"):
                    with dpg.group(horizontal=True):
                        self.measurements_panel = MeasurementsPanel(CHANNEL_COLORS)
                        self.measurements_panel.create(width=550, height=CTRL_H)
                        dpg.add_spacer(width=3)
                        self.spectral_panel = SpectralPanel(CHANNEL_COLORS)
                        self.spectral_panel.create(width=300, height=CTRL_H)
                        dpg.add_spacer(width=3)
                        self.counter_panel = CounterPanel()
                        self.counter_panel.create(width=340, height=CTRL_H)
                with dpg.tab(label="Search"):
                    with dpg.group(horizontal=True):
                        self.search_panel = SearchPanel(CHANNEL_COLORS, on_select=self._on_search_select)
                        self.search_panel.create(width=560, height=CTRL_H)
                with dpg.tab(label="Pass/Fail"):
                    with dpg.group(horizontal=True):
                        self.mask_panel = MaskPanel(CHANNEL_COLORS)
                        self.mask_panel.create(width=440, height=CTRL_H)
                        dpg.add_spacer(width=3)
                        self.anomaly_panel = AnomalyPanel(CHANNEL_COLORS, on_select=self._on_anomaly_select)
                        self.anomaly_panel.create(width=440, height=CTRL_H)
                        dpg.add_spacer(width=3)
                        self.alert_panel = AlertPanel(CHANNEL_COLORS)
                        self.alert_panel.create(width=560, height=CTRL_H)
                with dpg.tab(label="Analysis"):
                    with dpg.group(horizontal=True, tag="analysis_group"):
                        self.jitter_panel = JitterPanel(CHANNEL_COLORS)
                        self.jitter_panel.create(width=660, height=CTRL_H)
                        dpg.add_spacer(width=3)
                        self.power_panel = PowerPanel(CHANNEL_COLORS)
                        self.power_panel.create(width=480, height=CTRL_H)
                        dpg.add_spacer(width=3)
                        self.correlation_panel = CorrelationPanel(CHANNEL_COLORS)
                        self.correlation_panel.create(width=300, height=CTRL_H)
                with dpg.tab(label="History"):
                    with dpg.group(horizontal=True):
                        self.recorder_panel = RecorderPanel(CHANNEL_COLORS, show_waveform=self._show_history)
                        self.recorder_panel.create(width=420, height=CTRL_H)
                        dpg.add_spacer(width=3)
                        self.logger_panel = LoggerPanel(CHANNEL_COLORS)
                        self.logger_panel.create(width=420, height=CTRL_H)
                with dpg.tab(label="File"):
                    with dpg.group(horizontal=True):
                        self.export_panel = ExportPanel(self._get_waveform, self._load_waveform)
                        self.export_panel.create(width=260, height=CTRL_H)
            self.panels += [self.measurements_panel, self.spectral_panel, self.counter_panel, self.power_panel,
                self.jitter_panel, self.correlation_panel, self.search_panel, self.alert_panel]
            # (The mask and the anomaly detection count the live waveforms only: see _update().)
            self.live   += [self.logger_panel]
            self.state_panels.update(mask=self.mask_panel, search=self.search_panel, anomaly=self.anomaly_panel,
                alerts=self.alert_panel, filter=self.filter_panel, correlation=self.correlation_panel, jitter=self.jitter_panel, power=self.power_panel, recorder=self.recorder_panel, logger=self.logger_panel)

            # Status bar.
            with dpg.group(horizontal=True):
                m = "DEMO" if self._is_demo else ("SIM" if self.scope.is_emulated else "HW")
                c = (220, 180, 60) if m == "HW" else (60, 200, 100)
                dpg.add_text(f"[{m}]", tag="statusbar_mode", color=c)
                dpg.add_text("|", color=(25, 25, 35))
                dpg.add_text("", tag="statusbar_device", color=(70, 70, 70))
                dpg.add_text("|", color=(25, 25, 35))
                dpg.add_text("Cap: 0", tag="statusbar_captures", color=(70, 70, 70))
                dpg.add_text("|", color=(25, 25, 35))
                dpg.add_text("Wfm/s: --", tag="statusbar_fps", color=(70, 70, 70))
                dpg.add_text("|", color=(25, 25, 35))
                dpg.add_text("", tag="statusbar_duration", color=(70, 70, 70))
                dpg.add_spacer(width=20)
                dpg.add_text("[Space] Run/Stop  [S] Single  [A] Auto  [F] Fit  [P] Persist", color=(40, 40, 50))

    # ---- Keyboard ----

    def _setup_keyboard(self):
        with dpg.handler_registry():
            dpg.add_key_press_handler(dpg.mvKey_Spacebar, callback=self._on_key(lambda: self._on_stop() if self.running else self._on_run()))
            dpg.add_key_press_handler(dpg.mvKey_S, callback=self._on_key(self._on_single))
            dpg.add_key_press_handler(dpg.mvKey_A, callback=self._on_key(self._on_auto_setup))
            dpg.add_key_press_handler(dpg.mvKey_F, callback=self._on_key(self._on_key_f))
            dpg.add_key_press_handler(dpg.mvKey_P, callback=self._on_key(self._on_key_p))

    @staticmethod
    def _on_key(action):
        def handler():
            # Not while typing in a field.
            if dpg.is_any_item_active():
                return
            action()
        return handler

    def _on_key_f(self):
        v = not self.waveform_plot.auto_fit
        dpg.set_value("cb_autofit", v)
        self._set_fit(v)

    def _on_key_p(self):
        v = not self.waveform_plot.persistence
        self.waveform_plot.set_persistence(v)
        dpg.set_value("cb_persist", v)

    # ---- Run control ----

    def _on_run(self):
        self._update_request()
        self.capture.start_capture()

    def _on_stop(self):
        self.capture.stop_capture()

    def _on_single(self):
        self._update_request()
        self.capture.start_capture(single=True)

    def _on_force(self):
        self._update_request(force=True)
        self.capture.start_capture(single=True)

    def _set_fit(self, enabled):
        self.waveform_plot.set_auto_fit(enabled)
        if not enabled:
            self._update_axes()

    def _notify(self, text, duration=6.0):
        """Message that stays in the toolbar (the status line changes with each waveform)."""
        self._message = (text, time.time() + duration)
        dpg.set_value("message_text", text)

    def _max_range(self):
        try:
            return max(self.scope.ranges())
        except Exception:
            return None

    # ---- Background tasks on the device (autosetup, calibration) ----

    def _start_task(self, name, function, done):
        if self._task is not None:
            return
        was_running = self.running
        self.capture.pause()
        self._task_result = None
        self._notify(f"{name}...", duration=3600)

        def worker():
            try:
                self.capture.idle.wait(15.0)
                self.scope.clear_abort()
                self._task_result = (function(), None)
            except Exception as e:
                self._task_result = (None, e)

        def finish(result, error):
            self.capture.resume()
            if error is not None:
                self._notify(f"{name} failed: {error}", duration=15)
            else:
                self._notify("")
                done(result)
            if was_running or (error is None and name == "Auto"):
                self._on_run()

        self._task_done = finish
        self._task = threading.Thread(target=worker, daemon=True)
        self._task.start()

    def _on_auto_setup(self):
        channels = [ch for ch in range(4) if self.channel_panels[ch].enabled]
        if not channels:
            channels = [0]
        self._start_task("Auto", lambda: self.scope.autosetup(channels=channels), self._apply_autosetup_result)

    def _apply_autosetup_result(self, result):
        for ch, idx in result.vdiv_index.items():
            self.channel_panels[ch].set_state({"enabled": True, "vdiv_index": idx,
                "coupling": result.coupling.get(ch, "dc"), "bwl": result.bwl.get(ch, "full"), "offset": 0.0})
        self.trigger_panel.set_state({"source": result.trigger_source, "level": result.trigger_level_v,
            "slope": "rising", "mode": "auto"})
        self._on_channel_changed()
        self.timebase_panel.set_index(result.timebase_index)
        self._on_timebase_changed()
        self._notify(result.summary())

    def _on_calibrate(self):
        self._start_task("Calibration", self.scope.calibrate,
            lambda result: (self._on_channel_changed(), self._notify("Calibrated")))

    # ---- Settings ----

    def _on_default_setup(self):
        apply_state_to_gui(self, DEFAULT_SESSION)
        self._notify("Default settings")

    def _on_save_preset(self):
        name = f"preset_{int(time.time())}"
        try:
            self._notify(f"Saved: {save_preset(name, get_state_from_gui(self))}")
        except OSError as e:
            self._notify(f"Save failed: {e}")

    def _on_load_preset(self):
        presets = list_presets()
        if not presets:
            self._notify("No preset saved")
            return
        previous = get_state_from_gui(self)
        try:
            apply_state_to_gui(self, load_preset(presets[-1]))
            self._notify(f"Loaded: {presets[-1]}")
        except Exception as e: # Corrupted file, or of another version.
            apply_state_to_gui(self, previous)
            self._notify(f"Load of {presets[-1]} failed: {e}")

    def _on_screenshot(self):
        fn = os.path.abspath(time.strftime("scope_%Y%m%d_%H%M%S.png"))
        try:
            dpg.output_frame_buffer(fn)
            self._notify(f"Screenshot: {fn}")
        except Exception:
            try:
                self._screenshot_mpl(fn)
                self._notify(f"Screenshot: {fn}")
            except Exception as e:
                self._notify(f"Screenshot failed: {e}")

    def _screenshot_mpl(self, fn):
        import matplotlib; matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        wf = self.current_waveform
        if wf is None: return
        fig, ax = plt.subplots(figsize=(16,6), facecolor="black")
        ax.set_facecolor("#080810"); ax.grid(True, color="#1a1a2a", linewidth=0.5)
        ax.tick_params(colors="gray"); ax.spines[:].set_color("#333")
        for ch in wf.channel_list:
            c = {0:"#ff0",1:"#0ff",2:"#f0f",3:"#0f0"}.get(ch,"#fff")
            ax.plot(wf.time_axis*1e6, wf.voltage(ch), color=c, linewidth=1, label=f"CH{ch+1}")
        ax.set_xlabel("Time (us)",color="gray"); ax.set_ylabel("V",color="gray")
        ax.legend(facecolor="#111",edgecolor="#333",labelcolor="white")
        fig.savefig(fn,dpi=150,bbox_inches="tight",facecolor="black"); plt.close(fig)

    def _get_rates(self):
        mode = self.acquire_panel.processor.device_mode if hasattr(self, "acquire_panel") else "sample"
        return self.scope.samplerates(max(len(self.active_channels), 1), mode)

    LONG_VIEWS = {"Harmonics": 50000, "Spectrogram": 50000, "Eye": 50000}  # Minimum samples.

    def _update_request(self, force=False):
        """Request for the capture thread, from the current settings."""
        tb   = self.timebase_panel
        mode = self.acquire_panel.processor.device_mode
        n, rate = tb.n_samples, tb.samplerate
        # The FFT view can ask for its own span.
        if self._get_active_plot_tab() == "FFT":
            ds, ns = self.fft_plot.get_capture_override()
            if ds is not None:
                rate = self.scope.pick_samplerate(1e9/ds, len(self.active_channels), mode)
            if ns is not None:
                n = ns
        elif self._get_active_plot_tab() in self.LONG_VIEWS:
            # These analyses need many periods/bits: a longer record than the screen of the time view
            # (same rate).
            n = min(max(n, self.LONG_VIEWS[self._get_active_plot_tab()]), self.scope.max_samples)
        settings = {}
        for ch in self.active_channels:
            p = self.channel_panels[ch]
            settings[ch] = dict(range_v=p.range_v, coupling=p.coupling, bwl=p.bwl, offset_v=p.offset, probe=p.probe)
        trigger = None if force else TriggerConfig(**self.trigger_panel.trigger.__dict__)
        self._request_id += 1
        self.capture.request = (self._request_id, settings, dict(channels=list(self.active_channels), n_samples=n,
            samplerate=rate, mode=mode, trigger=trigger))

    def _on_channel_changed(self):
        self.active_channels = [ch for ch in range(4) if self.channel_panels[ch].enabled]
        if not self.active_channels:
            self.active_channels = [0]
            self.channel_panels[0].set_state({"enabled": True})
        # The trigger needs an enabled channel.
        if self.trigger_panel.trigger.source not in self.active_channels:
            self.trigger_panel.set_state({"source": self.active_channels[0]})
            self._notify(f"Trigger source: CH{self.active_channels[0] + 1}")
        self.acquire_panel.processor.reset()
        self.timebase_panel.refresh() # The rates depend on the number of channels.
        self._on_timebase_changed()

    def _check_actual_settings(self):
        """Offsets limited by the device come back to the panels (the screen would show nothing)."""
        for ch, info in list(self.capture.channels.items()):
            p = self.channel_panels[ch]
            if p.enabled and abs(info.offset_v - p.offset) > 0.05*max(p.range_v, info.range_v):
                p.set_state({"offset": float(info.offset_v)})
                self._notify(f"CH{ch + 1} offset limited to {info.offset_v:.3g} V")
                self._on_timebase_changed()

    def _update_axes(self):
        td  = self.timebase_panel.time_div
        pre = self.trigger_panel.trigger.position*self.timebase_panel.window
        # The vertical axis is in volts and shared: it covers the range of every enabled channel
        # (with the scale of the first one only, the others were cut by the screen).
        panels = [self.channel_panels[ch] for ch in self.active_channels]
        lo = min(p.offset - p.range_v/2 for p in panels)
        hi = max(p.offset + p.range_v/2 for p in panels)
        self.waveform_plot.set_axis_limits(x_min_us=-pre*1e6, x_max_us=(self.timebase_panel.window - pre)*1e6,
            y_range_v=hi - lo, y_center_v=(hi + lo)/2, time_div_s=td, v_div=(hi - lo)/8)
        self.waveform_plot.set_trigger_level(self.trigger_panel.trigger.level)

    def _on_timebase_changed(self, *args):
        self._update_axes()
        self._update_request()

    def _on_trigger_changed(self):
        if self.trigger_panel.trigger.source not in self.active_channels:
            self.trigger_panel.set_state({"source": self.active_channels[0]})
            self._notify(f"Trigger source: CH{self.active_channels[0] + 1} (the other channel is off)")
        self._update_axes()
        self._update_request()

    def _on_trigger_dragged(self, level):
        self.trigger_panel.set_state({"level": float(level)})
        self._update_request()

    def _on_acquire_changed(self):
        self.timebase_panel.refresh()
        self._update_request()

    def _get_waveform(self):
        return self.current_waveform

    def _load_waveform(self, waveform):
        self._on_stop()
        self.current_waveform = waveform
        self._display_waveform(waveform)
        self._notify(f"Loaded: {waveform}")

    # ---- Info bar ----

    def _get_timebase_str(self):
        return f"{self.timebase_panel.time_div_label}/div"

    def _get_trigger_str(self):
        t = self.trigger_panel.trigger
        return f"CH{t.source + 1} {t.type.capitalize()} {t.level:.3f}V ({t.mode.capitalize()})"

    # ---- Display ----

    def _get_active_plot_tab(self):
        """Return the label of the currently selected plot tab."""
        try:
            active = dpg.get_value("plot_tabs")
            return dpg.get_item_label(active) if active else "Time"
        except Exception:
            return "Time"

    def _display_waveform(self, waveform):
        math_data = self.math_panel.compute(waveform)
        tab = self._get_active_plot_tab()

        # Time axis from the trigger (its nominal position when the capture was not triggered).
        t0 = waveform.trigger_time
        if t0 is None:
            t0 = self.trigger_panel.trigger.position*waveform.duration
        self.waveform_plot.update(waveform, math_data, t0=t0)
        self.waveform_plot.update_info_bar(
            self.channel_panels, self._get_timebase_str(), self._get_trigger_str())
        self.waveform_plot.update_references(self.reference_panel.get_visible_refs(), t0=t0)

        # Only the visible plot is updated.
        if tab in self.views:
            self.views[tab].update(waveform)
        elif tab == "Spectrogram":
            self.spectrogram_plot.update(waveform, t0=t0) # Same time origin as the time view.
        for panel in self.panels:
            panel.update(waveform)
        self.waveform_plot.update_mask(waveform, *self.mask_panel.bounds(waveform), t0=t0)
        self.waveform_plot.update_marks((np.asarray(self.search_panel.marks()) - t0)*1e6)
        self._t0 = t0
        self.waveform_plot.update_decode_overlay(self.decode_panel.decode(waveform, t0=t0))

    def _on_search_select(self, time_s):
        """Event selected in the search panel: the first cursor goes on it."""
        if time_s is not None:
            self.waveform_plot.set_cursor((time_s - self._t0)*1e6)

    def _on_anomaly_select(self, waveform):
        """Anomalous waveform selected: shown instead of the live ones."""
        if waveform is not None:
            self._on_stop()
            self._show_history(waveform)

    def _on_filter_changed(self, *args):
        """Stopped: the waveform on the screen is filtered again with the new settings."""
        if not self.running and self._unfiltered is not None and not self.recorder_panel.browsing:
            self._show_history(self.filter_panel.apply(self._unfiltered))

    def _show_history(self, waveform):
        """A waveform of the history (the live display is paused while browsing it)."""
        self.current_waveform = waveform
        try:
            self._display_waveform(waveform)
        except Exception as e:
            self._notify(f"Display error: {e}")

    # ---- Update Loop ----

    STATES = {"stopped": ("STOP", (200, 70, 70)), "running": ("RUN", (70, 200, 90)),
        "waiting": ("WAIT", (220, 180, 60)), "error": ("ERROR", (255, 60, 60))}

    def _update_status(self):
        c = self.capture
        now = time.time()
        if c.state == "error" and c.error is not None:
            self._notify(f"Error: {c.error}", duration=30)
            c.error = None
        label, color = self.STATES["running" if self._task is not None else c.state]
        if dpg.get_value("run_state") != label:
            dpg.set_value("run_state", label)
            dpg.configure_item("run_state", color=color)
        button = " RUN " if c.running else " Run "
        if dpg.get_item_label("btn_run") != button:
            dpg.configure_item("btn_run", label=button)
        if c.state == "waiting":
            dpg.set_value("status_text", "Waiting for trigger")
        if self._message[0] and now >= self._message[1]:
            self._notify("")
        if now - self._fps_time >= 1.0:
            rate = (c.count - self._last_count)/(now - self._fps_time)
            self._last_count, self._fps_time = c.count, now
            dpg.set_value("statusbar_fps", f"Wfm/s: {rate:.0f}")
            dpg.set_value("statusbar_captures", f"Cap: {c.count}")
            text = str(c.info.get("ident", ""))
            if "temperature" in c.info:
                text += f" | {c.info['temperature']:.0f} C"
            dpg.set_value("statusbar_device", text)

    def _update(self):
        # Background task finished?
        if self._task is not None and not self._task.is_alive():
            self._task = None
            self._task_done(*self._task_result)
        self._update_status()
        tab = self._get_active_plot_tab()
        if tab != self._tab:
            # The record length depends on the view.
            self._tab = tab
            if self.capture.request is not None and self.capture.request[2]["trigger"] is not None:
                self._update_request()
        self.recorder_panel.tick()
        try:
            request_id, waveform = self.capture.waveforms.get_nowait()
        except queue.Empty:
            return
        # Captured with previous settings (the axes already show the new ones).
        if request_id != self._request_id:
            return
        try:
            self._check_actual_settings()
            trigger  = self.capture.request[2]["trigger"]
            waveform = self.acquire_panel.process(waveform)
            self._unfiltered = waveform
            waveform = self.filter_panel.apply(waveform)
            for consumer in self.live:
                consumer.update(waveform)
            if self.recorder_panel.browsing:
                return # Looking at the history: the live waveforms are not shown (nor recorded).
            self.recorder_panel.update(waveform)
            self.mask_panel.update(waveform)
            self.anomaly_panel.update(waveform)
            self.current_waveform = waveform
            self._display_waveform(waveform)
            self.displayed += 1
            if self.mask_panel.stop_requested and self.running:
                self._on_stop()
                self._notify("Mask test failed: stopped")
            r = waveform.sample_rate/1e6
            dpg.set_value("status_text", f"{r:g} MSa/s | {waveform.n_samples} pts | "
                + ("Trig'd" if waveform.trigger_index is not None else ("Forced" if trigger is None else "Auto")))
            d = waveform.duration
            dpg.set_value("statusbar_duration", f"Dur: {d*1e3:.2f}ms" if d >= 1e-3 else f"Dur: {d*1e6:.2f}us")
        except Exception as e:
            self._notify(f"Display error: {e}")

    # ---- Session ----

    def _save_session(self):
        if self._session:
            try:
                save_session(get_state_from_gui(self))
            except Exception:
                pass

    def _load_session(self):
        try:
            apply_state_to_gui(self, load_session() if self._session else DEFAULT_SESSION)
        except Exception:
            apply_state_to_gui(self, DEFAULT_SESSION)

    # ---- Main ----

    def setup(self, width=1920, height=1080):
        dpg.create_context()
        dpg.create_viewport(title="Thunderscope", width=width, height=height, resizable=True)
        self._setup_theme()
        self._setup_gui()
        self._setup_keyboard()
        dpg.setup_dearpygui()
        dpg.show_viewport()
        dpg.set_primary_window("main_window", True)
        self._load_session()
        self.capture.start()

    def frame(self):
        self._update()
        dpg.render_dearpygui_frame()

    def shutdown(self):
        self.logger_panel.stop()
        self.capture.stop()
        self.capture.join(3.0)
        self._save_session()
        dpg.destroy_context()

    def run(self, autosetup=True):
        self.setup()
        if autosetup:
            self._on_auto_setup()
        else:
            self._on_run()
        while dpg.is_dearpygui_running():
            self.frame()
        self.shutdown()
