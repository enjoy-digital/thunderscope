#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import time
import os
import numpy as np
import dearpygui.dearpygui as dpg

from scopetools.gui.waveform_plot import WaveformPlot
from scopetools.gui.fft_plot import FFTPlot
from scopetools.gui.xy_plot import XYPlot
from scopetools.gui.zoom_plot import ZoomPlot
from scopetools.gui.histogram_plot import HistogramPlot
from scopetools.gui.density_plot import DensityPlot
from scopetools.gui.meas_histogram import MeasHistogramPlot
from scopetools.gui.spectrogram_plot import SpectrogramPlot
from scopetools.gui.eye_diagram import EyeDiagram
from scopetools.gui.channel_panel import ChannelPanel
from scopetools.gui.timebase_panel import TimebasePanel
from scopetools.gui.trigger_panel import TriggerPanel
from scopetools.gui.acquire_panel import AcquirePanel
from scopetools.gui.measurements import MeasurementsPanel
from scopetools.gui.math_panel import MathPanel
from scopetools.gui.filter_panel import FilterPanel
from scopetools.gui.reference_panel import ReferencePanel
from scopetools.gui.mask_panel import MaskPanel
from scopetools.gui.recorder_panel import RecorderPanel
from scopetools.gui.export_panel import ExportPanel
from scopetools.gui.jitter_panel import JitterPanel
from scopetools.gui.trending_panel import TrendingPanel
from scopetools.gui.search_panel import SearchPanel
from scopetools.gui.notebook_panel import NotebookPanel
from scopetools.gui.spectral_panel import SpectralPanel
from scopetools.gui.test_panel import TestPanel
from scopetools.gui.anomaly_panel import AnomalyPanel
from scopetools.gui.library_panel import LibraryPanel
from scopetools.gui.siggen_panel import SigGenPanel
from scopetools.gui.command_input import CommandInput
from scopetools.gui.alert_panel import AlertPanel
from scopetools.gui.logger_panel import LoggerPanel
from scopetools.gui.bode_plot import BodePlot
from scopetools.gui.decode_panel import DecodePanel
from scopetools.gui.harmonics_plot import HarmonicsPlot
from scopetools.gui.counter_panel import CounterPanel
from scopetools.core.undo import UndoManager
from scopetools.gui.showcase import Showcase

# Scope GUI Application ---------------------------------------------------------------------------

CHANNEL_COLORS = {
    0: (255, 255, 0,   255),  # CH1 Yellow
    1: (0,   255, 255, 255),  # CH2 Cyan
    2: (255, 0,   255, 255),  # CH3 Magenta
    3: (0,   255, 0,   255),  # CH4 Green
}

# Design system: heights tuned so waveform dominates the screen.
PLOT_H  = 560   # Waveform plot: ~52% of 1080.
CTRL_H  = 130   # Control panels: compact.
SIGGEN_H = 80   # Signal gen bar: minimal.


class ScopeApp:
    """360nosc0pe oscilloscope GUI.

    Design philosophy (Ive/Tufte/Rams):
        - The waveform is 60% of the screen (the reason this tool exists).
        - Controls are compact and organized by workflow, not by feature count.
        - Active elements glow, inactive elements fade.
        - Every pixel shows data or helps read data.

    Keyboard: Space=Run/Stop  S=Single  A=Auto  F=Fit  P=Persist
    """
    def __init__(self, scope_driver, showcase=False, showcase_dump=False):
        self.scope = scope_driver
        self._showcase_mode = showcase
        self._showcase_dump = showcase_dump
        self.running = False
        self.single_shot = False
        self.current_waveform = None
        self.active_channels = [0]
        self.n_samples = 10000
        self.downsampling = 1
        self._capture_count = 0
        self._fps_time = time.time()
        self._fps_count = 0
        self._fps = 0.0
        self._is_demo = hasattr(scope_driver.bus, 'signal_gen')
        self._screenshot_counter = 0
        self._undo = UndoManager()
        # Autosetup on real hardware takes several seconds (multiple
        # configure_channel(center=True) sweeps) so we run it on a
        # background thread, poll for the result on the main thread, and
        # gate the capture loop while it's in flight to keep the UI
        # responsive and the bus unshared.
        self._autosetup_thread = None
        self._autosetup_result = None
        self._autosetup_error = None
        self._autosetup_running = False
        # Per-channel record of the last-applied AFE config so we know
        # whether a GUI change (coupling, range) needs an offset-DAC
        # recenter. Changing coupling without recentering parks the ADC
        # at the rails whenever the signal has any DC offset.
        self._last_afe = {}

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

            # ========== TOOLBAR (compact: action cluster | options | status) ==========
            with dpg.group(horizontal=True):
                # -- Action cluster --
                b = dpg.add_button(label=" Run ", callback=self._on_run, tag="btn_run")
                dpg.bind_item_theme(b, self._btn_themes["run"])
                b = dpg.add_button(label=" Stop ", callback=self._on_stop)
                dpg.bind_item_theme(b, self._btn_themes["stop"])
                dpg.add_button(label=" Single ", callback=self._on_single)
                b = dpg.add_button(label=" Auto ", callback=self._on_auto_setup)
                dpg.bind_item_theme(b, self._btn_themes["auto"])

                dpg.add_text(" | ", color=(30,30,40))

                # -- Options --
                dpg.add_checkbox(label="Fit", default_value=True, tag="cb_autofit",
                                 callback=lambda s,v: self.waveform_plot.set_auto_fit(v))
                dpg.add_checkbox(label="Persist", default_value=False,
                                 callback=lambda s,v: self.waveform_plot.set_persistence(v))

                dpg.add_text(" | ", color=(30,30,40))
                dpg.add_button(label="Snap", callback=self._on_screenshot)
                dpg.add_button(label="Save", callback=self._on_save_preset)
                dpg.add_button(label="Load", callback=self._on_load_preset)
                dpg.add_button(label="Dflt", callback=self._on_default_setup)

                dpg.add_text(" | ", color=(30,30,40))

                # -- Status (right-aligned feel) --
                dpg.add_text("360nosc0pe", color=(55, 120, 230))
                dpg.add_spacer(width=8)
                dpg.add_text("", tag="status_text", color=(110, 110, 110))

            # ========== COMMAND INPUT (Bloomberg-style) ==========
            self.command_input = CommandInput(self._execute_command)
            self.command_input.create()

            # ========== WAVEFORM DISPLAY (the star - 60% of screen) ==========
            with dpg.tab_bar(tag="plot_tabs"):
                # Primary views.
                with dpg.tab(label="Time"):
                    self.waveform_plot = WaveformPlot(CHANNEL_COLORS)
                    self.waveform_plot.create(height=PLOT_H)
                with dpg.tab(label="FFT"):
                    self.fft_plot = FFTPlot(CHANNEL_COLORS)
                    self.fft_plot.create(height=PLOT_H)
                with dpg.tab(label="Density"):
                    self.density_plot = DensityPlot(CHANNEL_COLORS)
                    self.density_plot.create(height=PLOT_H)
                # Analysis views.
                with dpg.tab(label="XY"):
                    self.xy_plot = XYPlot()
                    self.xy_plot.create(height=PLOT_H)
                with dpg.tab(label="Eye"):
                    self.eye_diagram = EyeDiagram(CHANNEL_COLORS)
                    self.eye_diagram.create(height=PLOT_H)
                with dpg.tab(label="Spectro"):
                    self.spectrogram_plot = SpectrogramPlot()
                    self.spectrogram_plot.create(height=PLOT_H)
                with dpg.tab(label="Jitter"):
                    self.jitter_panel = JitterPanel(CHANNEL_COLORS)
                    self.jitter_panel.create(height=PLOT_H)
                # Statistics views.
                with dpg.tab(label="Bode"):
                    self.bode_plot = BodePlot()
                    self.bode_plot.create(height=PLOT_H)
                with dpg.tab(label="Harmonics"):
                    self.harmonics_plot = HarmonicsPlot()
                    self.harmonics_plot.create(height=PLOT_H)
                with dpg.tab(label="Hist"):
                    self.histogram_plot = HistogramPlot(CHANNEL_COLORS)
                    self.histogram_plot.create(height=PLOT_H)
                with dpg.tab(label="M.Hist"):
                    self.meas_histogram = MeasHistogramPlot()
                    self.meas_histogram.create(height=PLOT_H)
                with dpg.tab(label="Trend"):
                    self.trending_panel = TrendingPanel()
                    self.trending_panel.create(height=PLOT_H)
                with dpg.tab(label="Zoom"):
                    self.zoom_plot = ZoomPlot(CHANNEL_COLORS)
                    self.zoom_plot.create(overview_h=180, detail_h=PLOT_H - 200)

            # ========== SIGNAL GENERATOR (demo mode, compact) ==========
            if self._is_demo:
                self.siggen_panel = SigGenPanel(self.scope)
                self.siggen_panel.create()

            # ========== INSTRUMENT CONTROLS (compact, one row) ==========
            with dpg.group(horizontal=True):
                # Channels (pass all_panels ref for Solo feature, scope for RF panel).
                for ch in range(4):
                    self.channel_panels[ch] = ChannelPanel(
                        ch, CHANNEL_COLORS[ch], self._on_channel_changed,
                        all_panels=self.channel_panels, scope=self.scope)
                    self.channel_panels[ch].create(width=210, height=CTRL_H)
                    dpg.add_spacer(width=2)

                dpg.add_spacer(width=4)

                # Horizontal + Trigger (always visible).
                self.timebase_panel = TimebasePanel(self._on_timebase_changed)
                self.timebase_panel.create(width=200, height=CTRL_H)
                dpg.add_spacer(width=2)
                self.trigger_panel = TriggerPanel()
                self.trigger_panel.create(width=210, height=CTRL_H)

            # ========== FEATURE TABS (only when needed) ==========
            with dpg.tab_bar(tag="ctrl_tabs"):
                with dpg.tab(label="Acquire"):
                    with dpg.group(horizontal=True):
                        self.acquire_panel = AcquirePanel()
                        self.acquire_panel.create(width=200, height=CTRL_H)
                        dpg.add_spacer(width=3)
                        self.math_panel = MathPanel(lambda: None)
                        self.math_panel.create(width=220, height=CTRL_H)
                        dpg.add_spacer(width=3)
                        self.filter_panel = FilterPanel()
                        self.filter_panel.create(width=230, height=CTRL_H)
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

                with dpg.tab(label="Analyze"):
                    with dpg.group(horizontal=True):
                        self.reference_panel = ReferencePanel(self._get_waveform)
                        self.reference_panel.create(width=180, height=CTRL_H)
                        dpg.add_spacer(width=3)
                        self.mask_panel = MaskPanel(self._get_waveform)
                        self.mask_panel.create(width=190, height=CTRL_H)
                        dpg.add_spacer(width=3)
                        self.search_panel = SearchPanel()
                        self.search_panel.create(width=320, height=CTRL_H)
                        dpg.add_spacer(width=3)
                        self.recorder_panel = RecorderPanel()
                        self.recorder_panel.create(width=220, height=CTRL_H)

                with dpg.tab(label="Test"):
                    with dpg.group(horizontal=True):
                        self.test_panel = TestPanel(self._get_waveform)
                        self.test_panel.create(width=280, height=CTRL_H)
                        dpg.add_spacer(width=3)
                        self.anomaly_panel = AnomalyPanel()
                        self.anomaly_panel.create(width=250, height=CTRL_H)
                        dpg.add_spacer(width=3)
                        self.alert_panel = AlertPanel()
                        self.alert_panel.create(width=330, height=CTRL_H)
                        dpg.add_spacer(width=3)
                        self.library_panel = LibraryPanel(self.scope)
                        self.library_panel.create(width=280, height=CTRL_H)

                with dpg.tab(label="File"):
                    with dpg.group(horizontal=True):
                        self.export_panel = ExportPanel(self._get_waveform, self._load_waveform)
                        self.export_panel.create(width=260, height=CTRL_H)
                        dpg.add_spacer(width=3)
                        self.notebook_panel = NotebookPanel(self._get_waveform)
                        self.notebook_panel.create(width=320, height=CTRL_H)
                        dpg.add_spacer(width=3)
                        self.logger_panel = LoggerPanel()
                        self.logger_panel.create(width=250, height=CTRL_H)

            # ========== STATUS BAR (minimal) ==========
            with dpg.group(horizontal=True):
                m = "DEMO" if self._is_demo else "HW"
                c = (60, 200, 100) if self._is_demo else (220, 180, 60)
                dpg.add_text(f"[{m}]", tag="statusbar_mode", color=c)
                dpg.add_text("|", color=(25,25,35))
                dpg.add_text("Cap: 0", tag="statusbar_captures", color=(70,70,70))
                dpg.add_text("|", color=(25,25,35))
                dpg.add_text("FPS: --", tag="statusbar_fps", color=(70,70,70))
                dpg.add_text("|", color=(25,25,35))
                dpg.add_text("Dur: --", tag="statusbar_duration", color=(70,70,70))
                dpg.add_spacer(width=20)
                dpg.add_text("[Space] Run/Stop  [S] Single  [A] Auto",
                             color=(40,40,50))

    # ---- Keyboard ----

    def _setup_keyboard(self):
        with dpg.handler_registry():
            dpg.add_key_press_handler(dpg.mvKey_Spacebar, callback=self._on_key_space)
            dpg.add_key_press_handler(dpg.mvKey_S, callback=self._on_key_s)
            dpg.add_key_press_handler(dpg.mvKey_A, callback=self._on_key_a)
            dpg.add_key_press_handler(dpg.mvKey_F, callback=self._on_key_f)
            dpg.add_key_press_handler(dpg.mvKey_P, callback=self._on_key_p)
            dpg.add_key_press_handler(dpg.mvKey_Z, callback=self._on_key_z)
            dpg.add_key_press_handler(dpg.mvKey_Y, callback=self._on_key_y)

    def _on_key_space(self):
        if self.running: self._on_stop()
        else: self._on_run()
    def _on_key_s(self): self._on_single()
    def _on_key_a(self): self._on_auto_setup()
    def _on_key_f(self):
        v = not self.waveform_plot.auto_fit
        self.waveform_plot.set_auto_fit(v)
        dpg.set_value("cb_autofit", v)
    def _on_key_p(self):
        v = not self.waveform_plot.persistence
        self.waveform_plot.set_persistence(v)
    def _on_key_z(self):
        self._do_undo()
    def _on_key_y(self):
        self._do_redo()

    def _save_undo_state(self):
        """Save current settings to undo stack."""
        try:
            from scopetools.core.presets import get_state_from_gui
            self._undo.save_state(get_state_from_gui(self))
        except Exception:
            pass

    def _do_undo(self):
        state = self._undo.undo()
        if state:
            from scopetools.core.presets import apply_state_to_gui
            apply_state_to_gui(self, state)
            dpg.set_value("status_text", "Undo")

    def _do_redo(self):
        state = self._undo.redo()
        if state:
            from scopetools.core.presets import apply_state_to_gui
            apply_state_to_gui(self, state)
            dpg.set_value("status_text", "Redo")

    # ---- Callbacks ----

    def _on_run(self):
        self.running = True
        self.single_shot = False
        dpg.set_value("status_text", "Running")
        # Visual feedback: Run button glows.
        dpg.configure_item("btn_run", label=" RUN ")

    def _on_stop(self):
        self.running = False
        self.single_shot = False
        dpg.set_value("status_text", "Stopped")
        dpg.configure_item("btn_run", label=" Run ")

    def _on_single(self):
        self.running = True
        self.single_shot = True
        dpg.set_value("status_text", "Single")

    def _on_auto_setup(self):
        # Kicks off scope.autosetup() on a background thread so the UI
        # stays responsive during the multi-second offset-DAC sweeps and
        # probe captures. The result is applied in _update() once the
        # worker signals completion.
        import threading
        if self._autosetup_running:
            return
        active_chs = [ch for ch in range(4) if self.channel_panels[ch].enabled]
        if not active_chs:
            active_chs = [0]
            self.channel_panels[0].enabled = True
            dpg.set_value("ch0_enable", True)

        self._autosetup_was_running = self.running
        self.running = False
        self._autosetup_result = None
        self._autosetup_error = None
        self._autosetup_running = True
        self._autosetup_channels = active_chs
        dpg.set_value("status_text", "Auto... (running in background)")

        def worker(chs):
            try:
                self._autosetup_result = self.scope.autosetup(channels=chs)
            except Exception as e:
                self._autosetup_error = e
            finally:
                self._autosetup_running = False

        self._autosetup_thread = threading.Thread(
            target=worker, args=(active_chs,), daemon=True)
        self._autosetup_thread.start()

    def _apply_autosetup_result(self):
        """Called from the main thread (via _update) once the worker is done."""
        from scopetools.core.scope_tables import VDIV_STEPS

        if self._autosetup_error is not None:
            dpg.set_value("status_text", f"Auto failed: {self._autosetup_error}")
            self._autosetup_error = None
            if self._autosetup_was_running:
                self._on_run()
            return

        result = self._autosetup_result
        self._autosetup_result = None
        active_chs = getattr(self, "_autosetup_channels", [0])

        for ch, idx in result.vdiv_index.items():
            self.channel_panels[ch]._vdiv_index = idx
            dpg.set_value(f"ch{ch}_vdiv_display", f"{VDIV_STEPS[idx][0]}/div")
        for ch, cpl in result.coupling.items():
            self.channel_panels[ch].coupling = cpl
            dpg.set_value(f"ch{ch}_coupling", cpl.upper())
        for ch, b in result.bwl.items():
            self.channel_panels[ch].bwl = b
            dpg.set_value(f"ch{ch}_bwl", "Full BW" if b == "full" else "20 MHz")
        # Autosetup already centered each channel it probed — record
        # that state so a subsequent GUI coupling/range change correctly
        # detects "this is different from what's loaded in hardware".
        for ch in result.vdiv_v:
            self._last_afe[ch] = {
                "coupling": result.coupling.get(ch),
                "range_v": result.vdiv_v[ch] * 8.0,
            }

        self.timebase_panel._step_index = result.timebase_index
        self.timebase_panel._recompute()
        self.timebase_panel._update_display()
        self.n_samples = self.timebase_panel.n_samples
        self.downsampling = self.timebase_panel.downsampling

        self.trigger_panel.trigger.source = result.trigger_source
        self.trigger_panel.trigger.level = result.trigger_level_v
        self.trigger_panel.trigger.mode = "auto"
        dpg.set_value("trig_level", result.trigger_level_v)
        dpg.set_value("trig_source", f"CH{result.trigger_source + 1}")
        self.waveform_plot.set_trigger_level(result.trigger_level_v)

        td = self.timebase_panel.time_div
        p0 = self.channel_panels[active_chs[0]]
        self.waveform_plot.set_axis_limits(
            x_max_us=td * 10 * 1e6, y_range_v=p0.range_v,
            time_div_s=td, v_div=p0.v_div)

        dpg.set_value("status_text", result.summary())
        if self._autosetup_was_running:
            self._on_run()
        else:
            # Default on startup: start capturing.
            self._on_run()

    def _on_default_setup(self):
        from scopetools.core.presets import DEFAULT_SESSION, apply_state_to_gui
        apply_state_to_gui(self, DEFAULT_SESSION)
        dpg.set_value("status_text", "Default")

    def _on_save_preset(self):
        from scopetools.core.presets import get_state_from_gui, save_preset
        state = get_state_from_gui(self)
        name = f"preset_{int(time.time())}"
        save_preset(name, state)
        dpg.set_value("status_text", f"Saved: {name}")

    def _on_load_preset(self):
        from scopetools.core.presets import list_presets, load_preset, apply_state_to_gui
        presets = list_presets()
        if not presets:
            dpg.set_value("status_text", "No presets")
            return
        state = load_preset(presets[-1])
        apply_state_to_gui(self, state)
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

    def _execute_command(self, cmd):
        """Execute a parsed command from the command input bar."""
        action = cmd.get("action")
        if action == "run": self._on_run()
        elif action == "stop": self._on_stop()
        elif action == "single": self._on_single()
        elif action == "auto_setup": self._on_auto_setup()
        elif action == "screenshot": self._on_screenshot()
        elif action == "default": self._on_default_setup()
        elif action == "ch_enable":
            ch = cmd["ch"]
            if 0 <= ch <= 3:
                self.channel_panels[ch].enabled = cmd["enabled"]
                dpg.set_value(f"ch{ch}_enable", cmd["enabled"])
                self.channel_panels[ch]._update_visual_state()
                self._on_channel_changed()
        elif action == "ch_coupling":
            ch = cmd["ch"]
            if 0 <= ch <= 3:
                self.channel_panels[ch].coupling = cmd["coupling"]
                dpg.set_value(f"ch{ch}_coupling", cmd["coupling"].upper())
                self._on_channel_changed()
        elif action == "ch_vdiv":
            ch = cmd["ch"]
            vdiv = cmd["vdiv"]
            if 0 <= ch <= 3:
                from scopetools.core.scope_tables import VDIV_STEPS
                for idx, (label, val) in enumerate(VDIV_STEPS):
                    if abs(val - vdiv) / max(val, 1e-9) < 0.3:
                        self.channel_panels[ch]._vdiv_index = idx
                        self.channel_panels[ch]._update_vdiv()
                        break
        elif action == "timebase":
            from scopetools.core.scope_tables import TIME_DIV_STEPS
            td = cmd["time_div"]
            for idx, (label, val) in enumerate(TIME_DIV_STEPS):
                if abs(val - td) / max(val, 1e-12) < 0.3:
                    self.timebase_panel._step_index = idx
                    self.timebase_panel._apply()
                    break
        elif action == "trig_mode":
            self.trigger_panel.trigger.mode = cmd["mode"]
            dpg.set_value("trig_type", cmd["mode"].capitalize())
        elif action == "trig_edge":
            self.trigger_panel.trigger.mode = "edge"
            self.trigger_panel.trigger.level = cmd["level"]
            dpg.set_value("trig_type", "Edge")
            dpg.set_value("trig_level", cmd["level"])
        elif action == "log":
            if cmd["state"] == "start": self.logger_panel._on_start()
            else: self.logger_panel._on_stop()

    def _on_channel_changed(self):
        self._save_undo_state()
        self.active_channels = [ch for ch in range(4) if self.channel_panels[ch].enabled]
        if not self.active_channels:
            self.active_channels = [0]
        # Serialized by the ScopeDriver lock so a GUI click during an
        # autosetup or capture waits instead of racing on the SPI bus.
        # Still catch bus-level exceptions here so a transient bridge
        # hiccup surfaces as a status message instead of terminating
        # the GUI.
        try:
            for ch in self.active_channels:
                p = self.channel_panels[ch]
                # Re-center the offset DAC when coupling or range changed —
                # otherwise the new AFE gain/baseline pair can park the ADC
                # at the rails. BWL-only or offset-only changes don't
                # need a center sweep.
                last = self._last_afe.get(ch, {})
                need_center = (
                    last.get("coupling") != p.coupling
                    or last.get("range_v") != p.range_v
                )
                if need_center:
                    dpg.set_value("status_text", f"Reconfiguring CH{ch+1}...")
                info = self.scope.configure_channel(
                    ch, range_v=p.range_v, coupling=p.coupling,
                    bwl=p.bwl, center=need_center)
                info.offset_v = p.offset
                self._last_afe[ch] = {
                    "coupling": p.coupling, "range_v": p.range_v}
        except Exception as e:
            dpg.set_value("status_text", f"configure failed: {e}")
            return
        if self.active_channels:
            p = self.channel_panels[self.active_channels[0]]
            self.waveform_plot.set_axis_limits(y_range_v=p.range_v, v_div=p.v_div)

    def _on_timebase_changed(self, n_samples, downsampling):
        self._save_undo_state()
        self.n_samples = n_samples
        self.downsampling = downsampling
        td = self.timebase_panel.time_div
        self.waveform_plot.set_axis_limits(x_max_us=td * 10 * 1e6, time_div_s=td)

    def _get_waveform(self):
        return self.current_waveform

    def _load_waveform(self, waveform):
        self.running = False
        self.current_waveform = waveform
        self._display_waveform(waveform)
        dpg.set_value("status_text", f"Loaded: {waveform}")

    # ---- Info bar ----

    def _get_timebase_str(self):
        td = self.timebase_panel.time_div
        dur = td * 10
        if dur >= 1.0:    return f"{dur:.1f}s/div"
        if dur >= 1e-3:   return f"{td*1e3:.1f}ms/div"
        if dur >= 1e-6:   return f"{td*1e6:.1f}us/div"
        return f"{td*1e9:.1f}ns/div"

    def _get_trigger_str(self):
        t = self.trigger_panel.trigger
        src = f"CH{t.source+1}"
        if t.mode == "auto":  return f"{src} Auto"
        if t.mode == "edge":  return f"{src} {t.slope.capitalize()} {t.level:.2f}V"
        if t.mode == "pulse": return f"{src} Pulse"
        return "---"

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

        # Always update the time-domain waveform (for info bar + refs + mask).
        self.waveform_plot.update(waveform, math_data)
        self.waveform_plot.update_info_bar(
            self.channel_panels, self._get_timebase_str(), self._get_trigger_str())
        self.waveform_plot.set_trigger_level(self.trigger_panel.trigger.level)
        refs = self.reference_panel.get_visible_refs()
        self.waveform_plot.update_references(refs)
        upper, lower = self.mask_panel.get_mask_bounds(waveform)
        self.waveform_plot.update_mask(waveform, upper, lower)
        self.mask_panel.test(waveform)

        # Only update the ACTIVE plot tab (huge perf win: 1 tab vs 11).
        if   tab == "FFT":     self.fft_plot.update(waveform)
        elif tab == "Density": self.density_plot.update(waveform)
        elif tab == "XY":      self.xy_plot.update(waveform)
        elif tab == "Eye":     self.eye_diagram.update(waveform)
        elif tab == "Spectro": self.spectrogram_plot.update(waveform)
        elif tab == "Jitter":  self.jitter_panel.update(waveform)
        elif tab == "Bode":      self.bode_plot.update(waveform)
        elif tab == "Harmonics": self.harmonics_plot.update(waveform)
        elif tab == "Hist":    self.histogram_plot.update(waveform)
        elif tab == "M.Hist":  self.meas_histogram.update(waveform)
        elif tab == "Trend":   self.trending_panel.update(waveform)
        elif tab == "Zoom":    self.zoom_plot.update(waveform)

        # Always update lightweight panels.
        self.measurements_panel.update(waveform)
        self.anomaly_panel.update(waveform)
        self.alert_panel.update(waveform)
        self.counter_panel.update(waveform)
        self.logger_panel.log(waveform)

        # Decode overlay on waveform.
        annotations = self.decode_panel.decode(waveform)
        self.waveform_plot.update_decode_overlay(annotations)

        if hasattr(self, 'search_panel'):
            self.search_panel._on_search_cb = lambda: self.search_panel.search_waveform(waveform)

    # ---- Update Loop ----

    def _update(self):
        # Harvest a completed background autosetup first.
        if (not self._autosetup_running and
                (self._autosetup_result is not None or self._autosetup_error is not None)):
            self._apply_autosetup_result()
        # Don't share the bus between the autosetup worker and capture loop.
        if self._autosetup_running:
            return
        if not self.running:
            playback = self.recorder_panel.update(None)
            if playback is not None:
                self.current_waveform = playback
                self._display_waveform(playback)
            return

        try:
            ds = self.downsampling
            ns = self.n_samples
            # Only apply capture overrides from the ACTIVE plot tab.
            try:
                active_tab = dpg.get_value("plot_tabs")
            except Exception:
                active_tab = None
            if active_tab is not None:
                tab_label = dpg.get_item_label(active_tab) if active_tab else ""
                if tab_label == "FFT":
                    fft_ds, fft_ns = self.fft_plot.get_capture_override()
                    if fft_ds is not None: ds = fft_ds
                    if fft_ns is not None: ns = fft_ns
                elif tab_label == "Eye":
                    eye_ds, eye_ns = self.eye_diagram.get_capture_override()
                    if eye_ds is not None: ds = eye_ds
                    if eye_ns is not None: ns = eye_ns

            waveform = self.scope.capture(self.active_channels, ns, ds)

            for ch in self.active_channels:
                if ch in waveform.channels:
                    p = self.channel_panels[ch]
                    waveform.channels[ch].offset_v = p.offset
                    waveform.channels[ch].resolution *= p.probe

            triggered = self.trigger_panel.apply(waveform)
            if triggered is None: return
            waveform = triggered

            waveform = self.acquire_panel.process(waveform)
            self.recorder_panel.update(waveform)
            self.current_waveform = waveform
            self._capture_count += 1

            self._display_waveform(waveform)

            r = waveform.sample_rate / 1e6
            dpg.set_value("status_text", f"{r:.1f} MSa/s | {waveform.n_samples} pts")
            dpg.set_value("statusbar_captures", f"Cap: {self._capture_count}")
            d = waveform.duration
            dpg.set_value("statusbar_duration",
                f"Dur: {d*1e3:.2f}ms" if d >= 1e-3 else f"Dur: {d*1e6:.2f}us")

            self._fps_count += 1
            now = time.time()
            if now - self._fps_time >= 1.0:
                self._fps = self._fps_count / (now - self._fps_time)
                self._fps_count = 0
                self._fps_time = now
                dpg.set_value("statusbar_fps", f"FPS: {self._fps:.0f}")

        except Exception as e:
            dpg.set_value("status_text", f"Error: {e}")
            self.running = False

        if self.single_shot:
            self.running = False
            dpg.set_value("status_text", "Single done")

    # ---- Session ----

    def _save_session(self):
        try:
            from scopetools.core.presets import get_state_from_gui, save_session
            save_session(get_state_from_gui(self))
        except Exception: pass

    def _load_session(self):
        try:
            from scopetools.core.presets import load_session, apply_state_to_gui
            state = load_session()
            if state: apply_state_to_gui(self, state)
        except Exception: pass

    # ---- Main ----

    def run(self):
        self.channel_panels = {}

        dpg.create_context()
        dpg.create_viewport(
            title="360nosc0pe", width=1920, height=1080, resizable=True)

        self._setup_theme()
        self._setup_gui()
        self._setup_keyboard()

        dpg.setup_dearpygui()
        dpg.show_viewport()
        dpg.set_primary_window("main_window", True)

        self._load_session()
        self._on_channel_changed()
        # Kick off autosetup asynchronously. It runs on a background
        # thread; when done, _apply_autosetup_result() applies the
        # values to the GUI state on the main thread and calls _on_run().
        # Doing this synchronously would block the DPG event loop for
        # several seconds on real hardware (center=True is ~1 s per
        # channel), making the window show up as "Not Responding".
        self._on_auto_setup()

        # Showcase or welcome.
        self._showcase = Showcase(self, dump=self._showcase_dump)
        if self._showcase_mode:
            self._showcase.start()
        else:
            from scopetools.core.presets import SESSION_FILE
            if not os.path.exists(SESSION_FILE):
                from scopetools.gui.welcome import show_welcome
                show_welcome()

        while dpg.is_dearpygui_running():
            self._update()
            self._showcase.update()
            dpg.render_dearpygui_frame()

        self._save_session()
        dpg.destroy_context()
