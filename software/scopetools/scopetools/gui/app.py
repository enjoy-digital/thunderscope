#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import queue
import threading
import time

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
    """Captures in the background so that the GUI never waits for the device.

    The GUI gives it a request (channels, samples, rate, mode, trigger) and reads the latest
    waveform; older ones not displayed in time are dropped."""
    def __init__(self, scope):
        threading.Thread.__init__(self, daemon=True)
        self.scope    = scope
        self.request  = None            # dict of ScopeDevice.capture() arguments, replaced by the GUI.
        self.running  = False           # Captures while True.
        self.single   = False           # Stops after one waveform.
        self.paused   = threading.Event()  # Set: the device is left to someone else (autosetup...).
        self.idle     = threading.Event()  # Set while no capture is in progress.
        self.idle.set()
        self.waveforms = queue.Queue(maxsize=1)
        self.state    = "stopped"       # "stopped", "running", "waiting" (for a trigger), "error".
        self.error    = None
        self.count    = 0               # Captured waveforms.
        self._stop    = False

    def stop(self):
        self._stop = True

    def pause(self):
        """Stops capturing and waits for the capture in progress."""
        self.paused.set()
        self.idle.wait(5.0)

    def resume(self):
        self.paused.clear()

    def run(self):
        while not self._stop:
            request = self.request
            if not self.running or self.paused.is_set() or request is None:
                if self.state != "error":
                    self.state = "stopped" if not self.running else self.state
                time.sleep(0.01)
                continue
            self.idle.clear()
            try:
                waveform = self.scope.capture(timeout=0.25, **request)
            except Exception as e:
                self.error, self.state, self.running = e, "error", False
                self.idle.set()
                continue
            self.idle.set()
            if waveform is None:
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
            self.waveforms.put(waveform)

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
                                 callback=lambda s, v: self.waveform_plot.set_auto_fit(v))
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
                dpg.add_text("Thunderscope", color=(55, 120, 230))
                dpg.add_spacer(width=8)
                dpg.add_text("", tag="status_text", color=(110, 110, 110))

            # Plots.
            with dpg.tab_bar(tag="plot_tabs"):
                with dpg.tab(label="Time"):
                    self.waveform_plot = WaveformPlot(CHANNEL_COLORS)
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

            # Signal generator (emulator only).
            if self._is_demo:
                self.siggen_panel = SigGenPanel(self.scope)
                self.siggen_panel.create()

            # Instrument controls.
            with dpg.group(horizontal=True):
                for ch in range(4):
                    self.channel_panels[ch] = ChannelPanel(
                        ch, CHANNEL_COLORS[ch], self._on_channel_changed,
                        all_panels=self.channel_panels, bandwidths=self.scope.bandwidths)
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
                with dpg.tab(label="File"):
                    with dpg.group(horizontal=True):
                        self.export_panel = ExportPanel(self._get_waveform, self._load_waveform)
                        self.export_panel.create(width=260, height=CTRL_H)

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
        self.waveform_plot.set_auto_fit(v)
        dpg.set_value("cb_autofit", v)

    def _on_key_p(self):
        v = not self.waveform_plot.persistence
        self.waveform_plot.set_persistence(v)
        dpg.set_value("cb_persist", v)

    # ---- Run control ----

    def _on_run(self):
        self._update_request()
        self.capture.single  = False
        self.capture.state   = "running"
        self.capture.running = True
        dpg.configure_item("btn_run", label=" RUN ")

    def _on_stop(self):
        self.capture.running = False
        dpg.configure_item("btn_run", label=" Run ")

    def _on_single(self):
        self._update_request()
        self.capture.single  = True
        self.capture.state   = "running"
        self.capture.running = True

    def _on_force(self):
        self._update_request(force=True)
        self.capture.single  = True
        self.capture.state   = "running"
        self.capture.running = True

    # ---- Background tasks on the device (autosetup, calibration) ----

    def _start_task(self, name, function, done):
        if self._task is not None:
            return
        was_running = self.running
        self.capture.pause()
        self._task_result = None
        dpg.set_value("status_text", f"{name}...")

        def worker():
            try:
                self._task_result = (function(), None)
            except Exception as e:
                self._task_result = (None, e)

        def finish(result, error):
            if error is not None:
                dpg.set_value("status_text", f"{name} failed: {error}")
            else:
                done(result)
            self.capture.resume()
            if was_running:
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
        dpg.set_value("status_text", result.summary())
        self._on_run()

    def _on_calibrate(self):
        self._start_task("Calibration", self.scope.calibrate,
            lambda result: (self._on_channel_changed(), dpg.set_value("status_text", "Calibrated")))

    # ---- Settings ----

    def _on_default_setup(self):
        apply_state_to_gui(self, DEFAULT_SESSION)
        dpg.set_value("status_text", "Default")

    def _on_save_preset(self):
        name = f"preset_{int(time.time())}"
        save_preset(name, get_state_from_gui(self))
        dpg.set_value("status_text", f"Saved: {name}")

    def _on_load_preset(self):
        presets = list_presets()
        if not presets:
            dpg.set_value("status_text", "No presets")
            return
        apply_state_to_gui(self, load_preset(presets[-1]))
        dpg.set_value("status_text", f"Loaded: {presets[-1]}")

    def _on_screenshot(self):
        self._screenshot_counter += 1
        fn = f"scope_{self._screenshot_counter:03d}.png"
        try:
            dpg.output_frame_buffer(fn)
            dpg.set_value("status_text", f"Snap: {fn}")
        except Exception:
            try:
                self._screenshot_mpl(fn)
                dpg.set_value("status_text", f"Snap: {fn}")
            except Exception as e:
                dpg.set_value("status_text", f"Snap failed: {e}")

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

    def _update_request(self, force=False):
        """Capture request from the current settings."""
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
        trigger = None
        t = self.trigger_panel.trigger
        if not force and t.source in self.active_channels:
            trigger = TriggerConfig(**t.__dict__)
        self.capture.request = dict(channels=list(self.active_channels), n_samples=n, samplerate=rate, mode=mode,
            trigger=trigger)

    def _on_channel_changed(self):
        self.active_channels = [ch for ch in range(4) if self.channel_panels[ch].enabled]
        if not self.active_channels:
            self.active_channels = [0]
            self.channel_panels[0].set_state({"enabled": True})
        try:
            for ch in self.active_channels:
                p = self.channel_panels[ch]
                self.scope.configure_channel(ch, range_v=p.range_v*p.probe, coupling=p.coupling, bwl=p.bwl,
                    offset_v=p.offset, probe=p.probe)
        except Exception as e:
            dpg.set_value("status_text", f"Configure failed: {e}")
            return
        self.acquire_panel.processor.reset()
        self.timebase_panel.refresh() # The rates depend on the number of channels.
        self._on_timebase_changed()

    def _update_axes(self):
        td  = self.timebase_panel.time_div
        pre = self.trigger_panel.trigger.position*self.timebase_panel.window
        # The vertical axis is in volts and shared: it covers the range of every enabled channel
        # (with the scale of the first one only, the others were cut by the screen).
        panels = [self.channel_panels[ch] for ch in self.active_channels]
        lo = min(p.offset - p.range_v*p.probe/2 for p in panels)
        hi = max(p.offset + p.range_v*p.probe/2 for p in panels)
        self.waveform_plot.set_axis_limits(x_min_us=-pre*1e6, x_max_us=(self.timebase_panel.window - pre)*1e6,
            y_range_v=hi - lo, y_center_v=(hi + lo)/2, time_div_s=td, v_div=(hi - lo)/8)
        self.waveform_plot.set_trigger_level(self.trigger_panel.trigger.level)

    def _on_timebase_changed(self, *args):
        self._update_axes()
        self._update_request()

    def _on_trigger_changed(self):
        self._update_axes()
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
        dpg.set_value("status_text", f"Loaded: {waveform}")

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
        self.waveform_plot.update_references(self.reference_panel.get_visible_refs())

        # Only the visible plot is updated.
        if   tab == "FFT":     self.fft_plot.update(waveform)
        elif tab == "Density": self.density_plot.update(waveform)
        elif tab == "XY":      self.xy_plot.update(waveform)
        elif tab == "Hist":    self.histogram_plot.update(waveform)
        elif tab == "Zoom":    self.zoom_plot.update(waveform)

        self.measurements_panel.update(waveform)
        self.spectral_panel.update(waveform)
        self.counter_panel.update(waveform)
        self.waveform_plot.update_decode_overlay(self.decode_panel.decode(waveform))

    # ---- Update Loop ----

    def _update_status(self):
        c = self.capture
        if self._task is None:
            if c.state == "error":
                dpg.set_value("status_text", f"Error: {c.error}")
                dpg.configure_item("btn_run", label=" Run ")
            elif c.state == "waiting":
                dpg.set_value("status_text", "Waiting for trigger")
            elif not c.running and not dpg.get_value("status_text").startswith(("Auto", "Loaded", "Saved", "Snap",
                "Default", "Calibrat", "Configure", "No presets")):
                dpg.set_value("status_text", "Stopped")
                dpg.configure_item("btn_run", label=" Run ")
        now = time.time()
        if now - self._fps_time >= 1.0:
            rate = (c.count - self._last_count)/(now - self._fps_time)
            self._last_count, self._fps_time = c.count, now
            dpg.set_value("statusbar_fps", f"Wfm/s: {rate:.0f}")
            dpg.set_value("statusbar_captures", f"Cap: {c.count}")
        if now - self._info_time >= 2.0 and c.idle.is_set():
            self._info_time = now
            try:
                info = self.scope.info()
                text = str(info.get("ident", ""))
                if "temperature" in info:
                    text += f" | {info['temperature']:.0f} C"
                dpg.set_value("statusbar_device", text)
            except Exception:
                pass

    def _update(self):
        # Background task finished?
        if self._task is not None and not self._task.is_alive():
            self._task = None
            self._task_done(*self._task_result)
        self._update_status()
        try:
            waveform = self.capture.waveforms.get_nowait()
        except queue.Empty:
            return
        try:
            waveform = self.acquire_panel.process(waveform)
            self.current_waveform = waveform
            self._display_waveform(waveform)
            self.displayed += 1
            r = waveform.sample_rate/1e6
            dpg.set_value("status_text", f"{r:g} MSa/s | {waveform.n_samples} pts"
                + ("" if waveform.trigger_index is not None or self.capture.request["trigger"] is None else " | Auto (no trigger)"))
            d = waveform.duration
            dpg.set_value("statusbar_duration", f"Dur: {d*1e3:.2f}ms" if d >= 1e-3 else f"Dur: {d*1e6:.2f}us")
        except Exception as e:
            dpg.set_value("status_text", f"Display error: {e}")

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
        self.capture.running = False
        self.capture.stop()
        self.capture.idle.wait(2.0)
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
