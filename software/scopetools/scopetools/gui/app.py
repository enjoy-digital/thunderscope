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
from scopetools.gui.density_plot import DensityPlot
from scopetools.gui.meas_histogram import MeasHistogramPlot
from scopetools.gui.jitter_panel import JitterPanel
from scopetools.gui.trending_panel import TrendingPanel
from scopetools.gui.search_panel import SearchPanel
from scopetools.gui.notebook_panel import NotebookPanel
from scopetools.gui.spectral_panel import SpectralPanel
from scopetools.gui.test_panel import TestPanel
from scopetools.gui.anomaly_panel import AnomalyPanel
from scopetools.gui.library_panel import LibraryPanel
from scopetools.gui.siggen_panel import SigGenPanel

# Scope GUI Application ---------------------------------------------------------------------------

CHANNEL_COLORS = {
    0: (255, 255, 0,   255),  # Yellow  - CH1
    1: (0,   255, 255, 255),  # Cyan    - CH2
    2: (255, 0,   255, 255),  # Magenta - CH3
    3: (0,   255, 0,   255),  # Green   - CH4
}

CTRL_H = 155  # Control panel height.

class ScopeApp:
    """Professional oscilloscope GUI.

    Layout (1920x1080):
        Toolbar (30px)
        Plot tabs: Time | FFT | XY | Zoom | Histogram (530px)
        Info bar (20px)
        Channel panels: CH1-CH4 side by side (160px)
        Control tabs: Horizontal | Trigger | Acquire | Math | Measure | Filter | Ref | Mask | Record | Export (160px)
        Status bar (25px)

    Keyboard: Space=Run/Stop  S=Single  A=Auto  F=Fit  P=Persist
    """
    def __init__(self, scope_driver):
        self.scope = scope_driver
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

    # Theme ----------------------------------------------------------------------------------------

    def _setup_theme(self):
        with dpg.theme() as self.global_theme:
            with dpg.theme_component(dpg.mvAll):
                dpg.add_theme_color(dpg.mvThemeCol_WindowBg,        (12, 12, 14),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_ChildBg,         (20, 20, 25),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_FrameBg,         (30, 30, 36),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_Button,          (38, 38, 65),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_ButtonHovered,   (50, 50, 90),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_ButtonActive,    (65, 65, 115),   category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_Tab,             (28, 28, 45),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_TabActive,       (48, 48, 85),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_TabHovered,      (60, 60, 105),   category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_Separator,       (35, 35, 50),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_CheckMark,       (90, 170, 255),  category=dpg.mvThemeCat_Core)
                dpg.add_theme_style(dpg.mvStyleVar_FrameRounding,   3, category=dpg.mvThemeCat_Core)
                dpg.add_theme_style(dpg.mvStyleVar_WindowPadding,   6, 3, category=dpg.mvThemeCat_Core)
                dpg.add_theme_style(dpg.mvStyleVar_ItemSpacing,     5, 2, category=dpg.mvThemeCat_Core)
                dpg.add_theme_style(dpg.mvStyleVar_FramePadding,    4, 2, category=dpg.mvThemeCat_Core)
        dpg.bind_theme(self.global_theme)

        # Button themes.
        self._btn_themes = {}
        for name, color in [("run", (30,80,30)), ("stop", (80,30,30)), ("auto", (80,60,20))]:
            with dpg.theme() as t:
                with dpg.theme_component(dpg.mvButton):
                    dpg.add_theme_color(dpg.mvThemeCol_Button,        color, category=dpg.mvThemeCat_Core)
                    dpg.add_theme_color(dpg.mvThemeCol_ButtonHovered,
                        tuple(min(c+30,255) for c in color), category=dpg.mvThemeCat_Core)
                    dpg.add_theme_color(dpg.mvThemeCol_ButtonActive,
                        tuple(min(c+60,255) for c in color), category=dpg.mvThemeCat_Core)
            self._btn_themes[name] = t

    # GUI Layout -----------------------------------------------------------------------------------

    def _setup_gui(self):
        with dpg.window(tag="main_window"):

            # =================== TOOLBAR ===================
            with dpg.group(horizontal=True):
                b = dpg.add_button(label="  Run  ",  callback=self._on_run)
                dpg.bind_item_theme(b, self._btn_themes["run"])
                with dpg.tooltip(b): dpg.add_text("Start continuous acquisition [Space]")

                b = dpg.add_button(label="  Stop  ", callback=self._on_stop)
                dpg.bind_item_theme(b, self._btn_themes["stop"])
                with dpg.tooltip(b): dpg.add_text("Stop acquisition [Space]")

                b = dpg.add_button(label=" Single ", callback=self._on_single)
                with dpg.tooltip(b): dpg.add_text("Single shot capture [S]")

                dpg.add_spacer(width=6)
                b = dpg.add_button(label=" Auto ", callback=self._on_auto_setup)
                dpg.bind_item_theme(b, self._btn_themes["auto"])
                with dpg.tooltip(b): dpg.add_text("Auto-detect signal and optimize settings [A]")

                dpg.add_spacer(width=10)
                cb = dpg.add_checkbox(label="Fit", default_value=True, tag="cb_autofit",
                                      callback=lambda s,v: self.waveform_plot.set_auto_fit(v))
                with dpg.tooltip(cb): dpg.add_text("Auto-fit axes to data [F]")

                cb = dpg.add_checkbox(label="Persist", default_value=False,
                                      callback=lambda s,v: self.waveform_plot.set_persistence(v))
                with dpg.tooltip(cb): dpg.add_text("Phosphor persistence mode [P]")

                dpg.add_spacer(width=10)
                b = dpg.add_button(label="Screenshot", callback=self._on_screenshot)
                with dpg.tooltip(b): dpg.add_text("Save screenshot as PNG")

                dpg.add_spacer(width=6)
                b = dpg.add_button(label="Save Preset", callback=self._on_save_preset)
                with dpg.tooltip(b): dpg.add_text("Save current settings as a named preset")

                b = dpg.add_button(label="Load Preset", callback=self._on_load_preset)
                with dpg.tooltip(b): dpg.add_text("Load a saved preset")

                dpg.add_spacer(width=6)
                b = dpg.add_button(label="Default", callback=self._on_default_setup)
                with dpg.tooltip(b): dpg.add_text("Reset to default settings")

                dpg.add_spacer(width=15)
                dpg.add_text("360nosc0pe", color=(65, 140, 255))
                dpg.add_spacer(width=6)
                dpg.add_text("", tag="status_text", color=(130, 130, 130))

            # =================== PLOT TABS ===================
            with dpg.tab_bar(tag="plot_tabs"):
                with dpg.tab(label=" Time "):
                    self.waveform_plot = WaveformPlot(CHANNEL_COLORS)
                    self.waveform_plot.create(height=490)
                with dpg.tab(label=" FFT "):
                    self.fft_plot = FFTPlot(CHANNEL_COLORS)
                    self.fft_plot.create(height=490)
                with dpg.tab(label=" XY "):
                    self.xy_plot = XYPlot()
                    self.xy_plot.create(height=490)
                with dpg.tab(label=" Density "):
                    self.density_plot = DensityPlot(CHANNEL_COLORS)
                    self.density_plot.create(height=490)
                with dpg.tab(label=" Histogram "):
                    self.histogram_plot = HistogramPlot(CHANNEL_COLORS)
                    self.histogram_plot.create(height=490)
                with dpg.tab(label=" Meas Hist "):
                    self.meas_histogram = MeasHistogramPlot()
                    self.meas_histogram.create(height=490)
                with dpg.tab(label=" Spectrogram "):
                    self.spectrogram_plot = SpectrogramPlot()
                    self.spectrogram_plot.create(height=490)
                with dpg.tab(label=" Eye "):
                    self.eye_diagram = EyeDiagram(CHANNEL_COLORS)
                    self.eye_diagram.create(height=490)
                with dpg.tab(label=" Jitter "):
                    self.jitter_panel = JitterPanel(CHANNEL_COLORS)
                    self.jitter_panel.create(height=490)
                with dpg.tab(label=" Trend "):
                    self.trending_panel = TrendingPanel()
                    self.trending_panel.create(height=490)
                with dpg.tab(label=" Zoom "):
                    self.zoom_plot = ZoomPlot(CHANNEL_COLORS)
                    self.zoom_plot.create(overview_h=160, detail_h=310)

            # =================== SIGNAL GENERATOR (demo mode only) ===================
            if self._is_demo:
                self.siggen_panel = SigGenPanel(self.scope)
                self.siggen_panel.create()

            # =================== CHANNEL PANELS (always visible) ===================
            with dpg.group(horizontal=True):
                for ch in range(4):
                    self.channel_panels[ch] = ChannelPanel(
                        ch, CHANNEL_COLORS[ch], self._on_channel_changed)
                    self.channel_panels[ch].create(width=228, height=CTRL_H)
                    if ch < 3:
                        dpg.add_spacer(width=2)

                dpg.add_spacer(width=6)

                # Timebase (always visible next to channels).
                self.timebase_panel = TimebasePanel(self._on_timebase_changed)
                self.timebase_panel.create(width=220, height=CTRL_H)
                dpg.add_spacer(width=2)

                # Trigger (always visible).
                self.trigger_panel = TriggerPanel()
                self.trigger_panel.create(width=230, height=CTRL_H)

            dpg.add_spacer(height=1)

            # =================== TABBED CONTROL PANELS ===================
            with dpg.tab_bar(tag="ctrl_tabs"):
                with dpg.tab(label="Acquire"):
                    with dpg.group(horizontal=True):
                        self.acquire_panel = AcquirePanel()
                        self.acquire_panel.create(width=250, height=CTRL_H)
                        dpg.add_spacer(width=4)
                        self.math_panel = MathPanel(lambda: None)
                        self.math_panel.create(width=250, height=CTRL_H)
                        dpg.add_spacer(width=4)
                        self.filter_panel = FilterPanel()
                        self.filter_panel.create(width=280, height=CTRL_H)

                with dpg.tab(label="Measure"):
                    with dpg.group(horizontal=True):
                        self.measurements_panel = MeasurementsPanel(CHANNEL_COLORS)
                        self.measurements_panel.create(width=700, height=CTRL_H)
                        dpg.add_spacer(width=3)
                        self.spectral_panel = SpectralPanel(CHANNEL_COLORS)
                        self.spectral_panel.create(width=350, height=CTRL_H)

                with dpg.tab(label="Analyze"):
                    with dpg.group(horizontal=True):
                        self.reference_panel = ReferencePanel(self._get_waveform)
                        self.reference_panel.create(width=200, height=CTRL_H)
                        dpg.add_spacer(width=3)
                        self.mask_panel = MaskPanel(self._get_waveform)
                        self.mask_panel.create(width=210, height=CTRL_H)
                        dpg.add_spacer(width=3)
                        self.recorder_panel = RecorderPanel()
                        self.recorder_panel.create(width=240, height=CTRL_H)
                        dpg.add_spacer(width=3)
                        self.search_panel = SearchPanel()
                        self.search_panel.create(width=350, height=CTRL_H)
                        dpg.add_spacer(width=3)
                        self.notebook_panel = NotebookPanel(self._get_waveform)
                        self.notebook_panel.create(width=350, height=CTRL_H)

                with dpg.tab(label="Test"):
                    with dpg.group(horizontal=True):
                        self.test_panel = TestPanel(self._get_waveform)
                        self.test_panel.create(width=350, height=CTRL_H)
                        dpg.add_spacer(width=3)
                        self.anomaly_panel = AnomalyPanel()
                        self.anomaly_panel.create(width=300, height=CTRL_H)
                        dpg.add_spacer(width=3)
                        self.library_panel = LibraryPanel(self.scope)
                        self.library_panel.create(width=350, height=CTRL_H)

                with dpg.tab(label="File"):
                    with dpg.group(horizontal=True):
                        self.export_panel = ExportPanel(self._get_waveform, self._load_waveform)
                        self.export_panel.create(width=280, height=CTRL_H)

            # =================== STATUS BAR ===================
            dpg.add_separator()
            with dpg.group(horizontal=True):
                m = "DEMO" if self._is_demo else "HW"
                c = (80, 255, 120) if self._is_demo else (255, 200, 80)
                dpg.add_text(f"[{m}]", tag="statusbar_mode", color=c)
                dpg.add_text("|", color=(35,35,45))
                dpg.add_text("Cap: 0", tag="statusbar_captures", color=(90,90,90))
                dpg.add_text("|", color=(35,35,45))
                dpg.add_text("FPS: --", tag="statusbar_fps", color=(90,90,90))
                dpg.add_text("|", color=(35,35,45))
                dpg.add_text("Dur: --", tag="statusbar_duration", color=(90,90,90))
                dpg.add_text("|", color=(35,35,45))
                dpg.add_text("[Space] Run/Stop  [S] Single  [A] Auto  [F] Fit  [P] Persist",
                             color=(50,50,60))

    # Keyboard -------------------------------------------------------------------------------------

    def _setup_keyboard(self):
        with dpg.handler_registry():
            dpg.add_key_press_handler(dpg.mvKey_Spacebar, callback=self._on_key_space)
            dpg.add_key_press_handler(dpg.mvKey_S, callback=self._on_key_s)
            dpg.add_key_press_handler(dpg.mvKey_A, callback=self._on_key_a)
            dpg.add_key_press_handler(dpg.mvKey_F, callback=self._on_key_f)
            dpg.add_key_press_handler(dpg.mvKey_P, callback=self._on_key_p)

    def _on_key_space(self):
        if self.running: self._on_stop()
        else: self._on_run()
    def _on_key_s(self):
        self._on_single()
    def _on_key_a(self):
        self._on_auto_setup()
    def _on_key_f(self):
        val = not self.waveform_plot.auto_fit
        self.waveform_plot.set_auto_fit(val)
        dpg.set_value("cb_autofit", val)
    def _on_key_p(self):
        val = not self.waveform_plot.persistence
        self.waveform_plot.set_persistence(val)

    # Callbacks ------------------------------------------------------------------------------------

    def _on_run(self):
        self.running = True
        self.single_shot = False
        dpg.set_value("status_text", "Running...")

    def _on_stop(self):
        self.running = False
        self.single_shot = False
        dpg.set_value("status_text", "Stopped")

    def _on_single(self):
        self.running = True
        self.single_shot = True
        dpg.set_value("status_text", "Single shot...")

    def _on_auto_setup(self):
        """Multi-pass auto-setup.

        1. Long slow capture to detect signal frequencies (uses raw ADC data).
        2. Per-channel V/div selection based on signal amplitude.
        3. Timebase set to show ~3 periods of the dominant signal.
        4. Verification capture with optimized settings.
        """
        dpg.set_value("status_text", "Auto-setup...")
        was_running = self.running
        self.running = False
        try:
            from scopetools.gui.channel_panel import VDIV_STEPS
            from scopetools.gui.timebase_panel import TIME_DIV_STEPS

            # Determine which channels are enabled.
            active_chs = [ch for ch in range(4) if self.channel_panels[ch].enabled]
            if not active_chs:
                active_chs = [0]
                self.channel_panels[0].enabled = True
                dpg.set_value("ch0_enable", True)

            # --- Pass 1: Long slow capture for signal detection ---
            # Use heavy downsampling for a wide time window.
            # 10000 samples at ds=1000 -> effective 1MSa/s -> 10ms window.
            for ch in active_chs:
                self.scope.configure_channel(ch, range_v=4.0)  # Moderate range.
            probe_wf = self.scope.capture(active_chs, 10000, downsampling=1000)

            # --- Per-channel analysis on RAW ADC data (0-255) ---
            best_freq = 0
            trig_ch = active_chs[0]

            for ch in active_chs:
                if ch not in probe_wf.raw_data:
                    continue
                raw = probe_wf.raw_data[ch].astype(np.float64)
                raw_pp = float(np.max(raw) - np.min(raw))

                # Pick V/div so signal fills ~60-80% of the 8-division screen.
                # raw_pp/256 is the fraction of full scale the signal uses.
                # We want V/div such that: raw_pp/256 * (V/div*8) ≈ 0.7 * (V/div*8)
                # Simpler: pick V/div where signal fills 50-80% of screen.
                signal_fraction = raw_pp / 256.0
                best_idx = 6  # Default: 500mV/div.
                for idx, (label, vdiv) in enumerate(VDIV_STEPS):
                    # Signal will fill: signal_fraction * 100% of screen at this V/div.
                    # We want ~70% fill. So pick first V/div where fraction < 0.8.
                    if signal_fraction < 0.85:
                        best_idx = idx
                        break
                    # If signal is too big at this V/div, go to next (larger) one.
                    # Actually, in demo mode all V/divs show the same raw data,
                    # just scaled differently. Pick based on aesthetics.

                # For demo: signal amp=0.8 -> raw_pp≈204 -> fraction≈0.80
                # Just pick a V/div that gives nice voltage numbers.
                # fraction ~0.8 → pick V/div=500mV (idx=6), display Vpp ≈ 0.8*4V = 3.2V.
                if signal_fraction > 0.6:
                    best_idx = 6  # 500mV/div → 4V range → signal fills ~80%.
                elif signal_fraction > 0.3:
                    best_idx = 5  # 200mV/div.
                else:
                    best_idx = 4  # 100mV/div.

                self.channel_panels[ch]._vdiv_index = best_idx
                dpg.set_value(f"ch{ch}_vdiv_display", f"{VDIV_STEPS[best_idx][0]}/div")

                # Detect frequency using FFT (much more robust than zero-crossings).
                freqs, mag_db = probe_wf.fft(ch)
                # Skip only the DC bin (index 0), find strongest spectral peak.
                peak_idx = 1 + np.argmax(mag_db[1:])
                freq = float(freqs[peak_idx])
                if freq > best_freq:
                    best_freq = freq
                    trig_ch = ch

            # --- Set timebase to show ~3 periods ---
            if best_freq > 0:
                target_timediv = (3.0 / best_freq) / 10.0
                best_tb_idx = len(TIME_DIV_STEPS) - 1
                for idx, (label, td) in enumerate(TIME_DIV_STEPS):
                    if td >= target_timediv:
                        best_tb_idx = idx
                        break
                self.timebase_panel._step_index = best_tb_idx
            else:
                self.timebase_panel._step_index = 15  # 200us/div fallback.

            self.timebase_panel._recompute()
            self.timebase_panel._update_display()
            self.n_samples = self.timebase_panel.n_samples
            self.downsampling = self.timebase_panel.downsampling

            # --- Set trigger at midpoint of first channel ---
            self.trigger_panel.trigger.source = trig_ch
            self.trigger_panel.trigger.level = 0.0  # Center.
            self.trigger_panel.trigger.mode = "auto"
            dpg.set_value("trig_level", 0.0)
            dpg.set_value("trig_source", f"CH{trig_ch + 1}")
            self.waveform_plot.set_trigger_level(0.0)

            # --- Reconfigure and set axis ticks ---
            self._on_channel_changed()
            td = self.timebase_panel.time_div
            p0 = self.channel_panels[active_chs[0]]
            self.waveform_plot.set_axis_limits(
                x_max_us=td * 10 * 1e6, y_range_v=p0.range_v,
                time_div_s=td, v_div=p0.v_div)

            verify_wf = self.scope.capture(active_chs, self.n_samples, self.downsampling)
            self.current_waveform = verify_wf
            self._display_waveform(verify_wf)

            # --- Status ---
            ch_info = []
            for ch in active_chs:
                vl = VDIV_STEPS[self.channel_panels[ch]._vdiv_index][0]
                ch_info.append(f"CH{ch+1}:{vl}")
            freq_str = f"{best_freq/1e3:.1f}kHz" if best_freq >= 1e3 else f"{best_freq:.0f}Hz"
            tb_label = self.timebase_panel.time_div_label
            dpg.set_value("status_text",
                f"Auto: {' '.join(ch_info)}, {tb_label}/div, f~{freq_str}")
        except Exception as e:
            dpg.set_value("status_text", f"Auto failed: {e}")
        if was_running:
            self._on_run()

    def _on_default_setup(self):
        """Reset to factory defaults."""
        from scopetools.core.presets import DEFAULT_SESSION, apply_state_to_gui
        apply_state_to_gui(self, DEFAULT_SESSION)
        dpg.set_value("status_text", "Default setup restored")

    def _on_save_preset(self):
        from scopetools.core.presets import get_state_from_gui, save_preset
        state = get_state_from_gui(self)
        name = f"preset_{int(time.time())}"
        path = save_preset(name, state)
        dpg.set_value("status_text", f"Preset saved: {name}")

    def _on_load_preset(self):
        from scopetools.core.presets import list_presets, load_preset, apply_state_to_gui
        presets = list_presets()
        if not presets:
            dpg.set_value("status_text", "No presets found")
            return
        # Load the most recent preset.
        name = presets[-1]
        state = load_preset(name)
        apply_state_to_gui(self, state)
        dpg.set_value("status_text", f"Preset loaded: {name}")

    def _on_screenshot(self):
        self._screenshot_counter += 1
        filename = f"scope_screenshot_{self._screenshot_counter:03d}.png"
        try:
            dpg.output_frame_buffer(filename)
            dpg.set_value("status_text", f"Screenshot: {filename}")
        except Exception:
            try:
                self._screenshot_matplotlib(filename)
                dpg.set_value("status_text", f"Screenshot: {filename}")
            except Exception as e:
                dpg.set_value("status_text", f"Screenshot failed: {e}")

    def _screenshot_matplotlib(self, filename):
        import matplotlib; matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        wf = self.current_waveform
        if wf is None: return
        fig, ax = plt.subplots(figsize=(16,6), facecolor="black")
        ax.set_facecolor("#080810")
        ax.grid(True, color="#1a1a2a", linewidth=0.5)
        ax.tick_params(colors="gray")
        ax.spines[:].set_color("#333")
        colors = {0:"#ffff00", 1:"#00ffff", 2:"#ff00ff", 3:"#00ff00"}
        for ch in wf.channel_list:
            ax.plot(wf.time_axis*1e6, wf.voltage(ch), color=colors.get(ch,"white"),
                    linewidth=1, label=f"CH{ch+1}")
        ax.set_xlabel("Time (us)", color="gray")
        ax.set_ylabel("Voltage (V)", color="gray")
        ax.legend(facecolor="#111", edgecolor="#333", labelcolor="white")
        fig.savefig(filename, dpi=150, bbox_inches="tight", facecolor="black")
        plt.close(fig)

    def _on_channel_changed(self):
        self.active_channels = [ch for ch in range(4) if self.channel_panels[ch].enabled]
        if not self.active_channels:
            self.active_channels = [0]
        for ch in self.active_channels:
            p = self.channel_panels[ch]
            info = self.scope.configure_channel(ch, range_v=p.range_v, coupling=p.coupling, bwl=p.bwl)
            info.offset_v = p.offset
        # Set Y axis to match the first active channel's V/div.
        if self.active_channels:
            p = self.channel_panels[self.active_channels[0]]
            self.waveform_plot.set_axis_limits(y_range_v=p.range_v, v_div=p.v_div)

    def _on_timebase_changed(self, n_samples, downsampling):
        self.n_samples = n_samples
        self.downsampling = downsampling
        td = self.timebase_panel.time_div
        total_us = td * 10 * 1e6
        self.waveform_plot.set_axis_limits(x_max_us=total_us, time_div_s=td)

    def _get_waveform(self):
        return self.current_waveform

    def _load_waveform(self, waveform):
        self.running = False
        self.current_waveform = waveform
        self._display_waveform(waveform)
        dpg.set_value("status_text", f"Loaded: {waveform}")

    # Info bar -------------------------------------------------------------------------------------

    def _get_timebase_str(self):
        dur = self.n_samples / (1e9 / max(self.downsampling, 1))
        td = dur / 10.0
        if td >= 1.0:     return f"{td:.1f}s/div"
        if td >= 1e-3:    return f"{td*1e3:.1f}ms/div"
        if td >= 1e-6:    return f"{td*1e6:.1f}us/div"
        return f"{td*1e9:.1f}ns/div"

    def _get_trigger_str(self):
        t = self.trigger_panel.trigger
        src = f"CH{t.source+1}"
        if t.mode == "auto":  return f"{src} Auto"
        if t.mode == "edge":  return f"{src} {t.slope.capitalize()} {t.level:.2f}V"
        if t.mode == "pulse": return f"{src} Pulse {t.pulse_condition}{t.pulse_width*1e6:.1f}us"
        return "---"

    # Display --------------------------------------------------------------------------------------

    def _display_waveform(self, waveform):
        math_data = self.math_panel.compute(waveform)
        self.waveform_plot.update(waveform, math_data)
        self.fft_plot.update(waveform)
        self.xy_plot.update(waveform)
        self.zoom_plot.update(waveform)
        self.histogram_plot.update(waveform)
        self.spectrogram_plot.update(waveform)
        self.eye_diagram.update(waveform)
        self.density_plot.update(waveform)
        self.meas_histogram.update(waveform)
        self.jitter_panel.update(waveform)
        self.trending_panel.update(waveform)
        self.measurements_panel.update(waveform)
        self.spectral_panel.update(waveform)
        self.anomaly_panel.update(waveform)
        self.waveform_plot.update_info_bar(
            self.channel_panels, self._get_timebase_str(), self._get_trigger_str())
        self.waveform_plot.set_trigger_level(self.trigger_panel.trigger.level)
        refs = self.reference_panel.get_visible_refs()
        self.waveform_plot.update_references(refs)
        upper, lower = self.mask_panel.get_mask_bounds(waveform)
        self.waveform_plot.update_mask(waveform, upper, lower)
        self.mask_panel.test(waveform)

        # Wire search button.
        if hasattr(self, 'search_panel'):
            self.search_panel._on_search_cb = lambda: self.search_panel.search_waveform(waveform)

    # Update Loop ----------------------------------------------------------------------------------

    def _update(self):
        if not self.running:
            playback = self.recorder_panel.update(None)
            if playback is not None:
                self.current_waveform = playback
                self._display_waveform(playback)
            return

        try:
            # Let active analysis tabs override capture settings.
            ds = self.downsampling
            ns = self.n_samples
            # Check FFT span override.
            fft_ds, fft_ns = self.fft_plot.get_capture_override()
            if fft_ds is not None:
                ds = fft_ds
            if fft_ns is not None:
                ns = fft_ns
            # Check Eye diagram override (needs fast rate for bit-level detail).
            eye_ds, eye_ns = self.eye_diagram.get_capture_override()
            # Use the FASTER rate (smaller ds) of any active override.
            if eye_ds is not None and eye_ds < ds:
                ds = eye_ds
                ns = max(ns, eye_ns or 10000)
            waveform = self.scope.capture(self.active_channels, ns, ds)

            for ch in self.active_channels:
                if ch in waveform.channels:
                    p = self.channel_panels[ch]
                    waveform.channels[ch].offset_v = p.offset
                    # Apply probe attenuation to resolution.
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
            dpg.set_value("status_text", f"Running | {r:.1f} MSa/s | {waveform.n_samples} pts")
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
            dpg.set_value("status_text", "Single shot complete")

    # Session persistence --------------------------------------------------------------------------

    def _save_session(self):
        try:
            from scopetools.core.presets import get_state_from_gui, save_session
            save_session(get_state_from_gui(self))
        except Exception:
            pass

    def _load_session(self):
        try:
            from scopetools.core.presets import load_session, apply_state_to_gui
            state = load_session()
            if state:
                apply_state_to_gui(self, state)
        except Exception:
            pass

    # Main -----------------------------------------------------------------------------------------

    def run(self):
        self.channel_panels = {}

        dpg.create_context()
        dpg.create_viewport(
            title="360nosc0pe - Open-Source Oscilloscope",
            width=1920, height=1080, resizable=True)

        self._setup_theme()
        self._setup_gui()
        self._setup_keyboard()

        dpg.setup_dearpygui()
        dpg.show_viewport()
        dpg.set_primary_window("main_window", True)

        # Restore last session.
        self._load_session()
        self._on_channel_changed()

        # In demo mode, run auto-setup to get a good initial display.
        if self._is_demo:
            self._on_auto_setup()

        self._on_run()

        # Welcome overlay on first launch.
        from scopetools.core.presets import SESSION_FILE
        import os
        if not os.path.exists(SESSION_FILE):
            from scopetools.gui.welcome import show_welcome
            show_welcome()

        while dpg.is_dearpygui_running():
            self._update()
            dpg.render_dearpygui_frame()

        # Save session on exit.
        self._save_session()
        dpg.destroy_context()
