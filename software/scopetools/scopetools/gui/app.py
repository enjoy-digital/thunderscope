#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import time
import dearpygui.dearpygui as dpg

from scopetools.gui.waveform_plot import WaveformPlot
from scopetools.gui.fft_plot import FFTPlot
from scopetools.gui.xy_plot import XYPlot
from scopetools.gui.zoom_plot import ZoomPlot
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

# Scope GUI Application ---------------------------------------------------------------------------

CHANNEL_COLORS = {
    0: (255, 255, 0,   255),  # Yellow.
    1: (0,   255, 255, 255),  # Cyan.
    2: (255, 0,   255, 255),  # Magenta.
    3: (0,   255, 0,   255),  # Green.
}

# Panel height for the two control rows (standardized).
PANEL_H = 160

class ScopeApp:
    """Main DearPyGui oscilloscope application with Siglent SDS1104X-E feature set.

    Layout optimized for 1920x1080:
        - Toolbar (30px)
        - Plot tabs (540px) - the main display area
        - Cursor readout (20px)
        - Control row 1: CH1-CH4 + Timebase + Trigger + Acquire + Math (160px)
        - Control row 2: Measurements + Filter + Reference + Mask + Recorder + Export (160px)
        - Status bar (25px)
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

    def _setup_theme(self):
        with dpg.theme() as self.global_theme:
            with dpg.theme_component(dpg.mvAll):
                dpg.add_theme_color(dpg.mvThemeCol_WindowBg,        (15, 15, 15),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_ChildBg,         (25, 25, 30),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_FrameBg,         (35, 35, 40),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_TitleBgActive,   (50, 50, 90),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_Button,          (45, 45, 75),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_ButtonHovered,   (65, 65, 105),   category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_ButtonActive,    (85, 85, 135),   category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_Tab,             (35, 35, 55),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_TabActive,       (55, 55, 95),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_TabHovered,      (75, 75, 125),   category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_Separator,       (50, 50, 70),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_style(dpg.mvStyleVar_FrameRounding,   3, category=dpg.mvThemeCat_Core)
                dpg.add_theme_style(dpg.mvStyleVar_WindowPadding,   6, 4, category=dpg.mvThemeCat_Core)
                dpg.add_theme_style(dpg.mvStyleVar_ItemSpacing,     6, 3, category=dpg.mvThemeCat_Core)
                dpg.add_theme_style(dpg.mvStyleVar_FramePadding,    4, 2, category=dpg.mvThemeCat_Core)
        dpg.bind_theme(self.global_theme)

    def _setup_gui(self):
        with dpg.window(tag="main_window"):

            # ===================== TOOLBAR =====================
            with dpg.group(horizontal=True):
                dpg.add_button(label=" Run ",    callback=self._on_run)
                dpg.add_button(label=" Stop ",   callback=self._on_stop)
                dpg.add_button(label=" Single ", callback=self._on_single)
                dpg.add_spacer(width=20)
                dpg.add_checkbox(label="Auto-fit",    default_value=True,
                                 callback=lambda s, v: self.waveform_plot.set_auto_fit(v))
                dpg.add_checkbox(label="Persistence", default_value=False,
                                 callback=lambda s, v: self.waveform_plot.set_persistence(v))
                dpg.add_spacer(width=30)
                dpg.add_text("360nosc0pe", color=(80, 160, 255))
                dpg.add_text(" | ", color=(50, 50, 50))
                dpg.add_text("", tag="status_text", color=(160, 160, 160))

            # ===================== PLOT TABS (main display) =====================
            with dpg.tab_bar(tag="plot_tabs"):
                with dpg.tab(label=" Time "):
                    self.waveform_plot = WaveformPlot(CHANNEL_COLORS)
                    self.waveform_plot.create(height=520)

                with dpg.tab(label=" FFT "):
                    self.fft_plot = FFTPlot(CHANNEL_COLORS)
                    self.fft_plot.create(height=520)

                with dpg.tab(label=" XY "):
                    self.xy_plot = XYPlot()
                    self.xy_plot.create(height=520)

                with dpg.tab(label=" Zoom "):
                    self.zoom_plot = ZoomPlot(CHANNEL_COLORS)
                    self.zoom_plot.create(overview_h=180, detail_h=320)

            dpg.add_spacer(height=2)

            # ===================== CONTROL ROW 1 =====================
            # CH1 | CH2 | CH3 | CH4 | Timebase | Trigger | Acquire | Math
            with dpg.group(horizontal=True):
                for ch in range(4):
                    self.channel_panels[ch] = ChannelPanel(
                        ch, CHANNEL_COLORS[ch], self._on_channel_changed)
                    self.channel_panels[ch].create(width=195, height=PANEL_H)
                    dpg.add_spacer(width=2)

                dpg.add_spacer(width=4)

                self.timebase_panel = TimebasePanel(self._on_timebase_changed)
                self.timebase_panel.create(width=210, height=PANEL_H)
                dpg.add_spacer(width=2)

                self.trigger_panel = TriggerPanel()
                self.trigger_panel.create(width=220, height=PANEL_H)
                dpg.add_spacer(width=2)

                self.acquire_panel = AcquirePanel()
                self.acquire_panel.create(width=175, height=PANEL_H)
                dpg.add_spacer(width=2)

                self.math_panel = MathPanel(lambda: None)
                self.math_panel.create(width=195, height=PANEL_H)

            dpg.add_spacer(height=2)

            # ===================== CONTROL ROW 2 =====================
            # Measurements | Filter | Reference | Mask | Recorder | Export
            with dpg.group(horizontal=True):
                self.measurements_panel = MeasurementsPanel(CHANNEL_COLORS)
                self.measurements_panel.create(width=400, height=PANEL_H)
                dpg.add_spacer(width=2)

                self.filter_panel = FilterPanel()
                self.filter_panel.create(width=220, height=PANEL_H)
                dpg.add_spacer(width=2)

                self.reference_panel = ReferencePanel(self._get_waveform)
                self.reference_panel.create(width=180, height=PANEL_H)
                dpg.add_spacer(width=2)

                self.mask_panel = MaskPanel(self._get_waveform)
                self.mask_panel.create(width=195, height=PANEL_H)
                dpg.add_spacer(width=2)

                self.recorder_panel = RecorderPanel()
                self.recorder_panel.create(width=230, height=PANEL_H)
                dpg.add_spacer(width=2)

                self.export_panel = ExportPanel(self._get_waveform, self._load_waveform)
                self.export_panel.create(width=195, height=PANEL_H)

            # ===================== STATUS BAR =====================
            dpg.add_separator()
            with dpg.group(horizontal=True):
                mode_str = "DEMO" if self._is_demo else "HARDWARE"
                mode_color = (80, 255, 120) if self._is_demo else (255, 200, 80)
                dpg.add_text(f" [{mode_str}] ", tag="statusbar_mode", color=mode_color)
                dpg.add_text("|", color=(50, 50, 50))
                dpg.add_text(" Captures: 0 ", tag="statusbar_captures", color=(110, 110, 110))
                dpg.add_text("|", color=(50, 50, 50))
                dpg.add_text(" FPS: -- ", tag="statusbar_fps", color=(110, 110, 110))
                dpg.add_text("|", color=(50, 50, 50))
                dpg.add_text(" Duration: -- ", tag="statusbar_duration", color=(110, 110, 110))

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

    def _on_channel_changed(self):
        self.active_channels = [
            ch for ch in range(4) if self.channel_panels[ch].enabled
        ]
        if not self.active_channels:
            self.active_channels = [0]

        for ch in self.active_channels:
            panel = self.channel_panels[ch]
            info = self.scope.configure_channel(
                ch,
                range_v=panel.range_v,
                coupling=panel.coupling,
                bwl=panel.bwl,
            )
            info.offset_v = panel.offset

    def _on_timebase_changed(self, n_samples, downsampling):
        self.n_samples = n_samples
        self.downsampling = downsampling

    def _get_waveform(self):
        return self.current_waveform

    def _load_waveform(self, waveform):
        self.running = False
        self.current_waveform = waveform
        self._display_waveform(waveform)
        dpg.set_value("status_text", f"Loaded: {waveform}")

    # Display --------------------------------------------------------------------------------------

    def _display_waveform(self, waveform):
        math_data = self.math_panel.compute(waveform)
        self.waveform_plot.update(waveform, math_data)
        self.fft_plot.update(waveform)
        self.xy_plot.update(waveform)
        self.zoom_plot.update(waveform)
        self.measurements_panel.update(waveform)

        refs = self.reference_panel.get_visible_refs()
        self.waveform_plot.update_references(refs)

        upper, lower = self.mask_panel.get_mask_bounds(waveform)
        self.waveform_plot.update_mask(waveform, upper, lower)
        self.mask_panel.test(waveform)

    # Update Loop ----------------------------------------------------------------------------------

    def _update(self):
        if not self.running:
            playback = self.recorder_panel.update(None)
            if playback is not None:
                self.current_waveform = playback
                self._display_waveform(playback)
            return

        try:
            waveform = self.scope.capture(
                self.active_channels,
                self.n_samples,
                self.downsampling,
            )

            for ch in self.active_channels:
                if ch in waveform.channels:
                    waveform.channels[ch].offset_v = self.channel_panels[ch].offset

            triggered = self.trigger_panel.apply(waveform)
            if triggered is None:
                return
            waveform = triggered

            waveform = self.acquire_panel.process(waveform)
            self.recorder_panel.update(waveform)

            self.current_waveform = waveform
            self._capture_count += 1

            self._display_waveform(waveform)

            rate_msa = waveform.sample_rate / 1e6
            dpg.set_value("status_text",
                f"Running | {rate_msa:.1f} MSa/s | {waveform.n_samples} pts")
            dpg.set_value("statusbar_captures", f" Captures: {self._capture_count} ")

            dur = waveform.duration
            if dur >= 1e-3:
                dpg.set_value("statusbar_duration", f" Duration: {dur*1e3:.2f}ms ")
            else:
                dpg.set_value("statusbar_duration", f" Duration: {dur*1e6:.2f}us ")

            self._fps_count += 1
            now = time.time()
            elapsed = now - self._fps_time
            if elapsed >= 1.0:
                self._fps = self._fps_count / elapsed
                self._fps_count = 0
                self._fps_time = now
                dpg.set_value("statusbar_fps", f" FPS: {self._fps:.0f} ")

        except Exception as e:
            dpg.set_value("status_text", f"Error: {e}")
            self.running = False

        if self.single_shot:
            self.running = False
            dpg.set_value("status_text", "Single shot complete")

    # Main -----------------------------------------------------------------------------------------

    def run(self):
        self.channel_panels = {}

        dpg.create_context()
        dpg.create_viewport(
            title="360nosc0pe - Open-Source Oscilloscope",
            width=1920,
            height=1080,
            resizable=True,
        )

        self._setup_theme()
        self._setup_gui()

        dpg.setup_dearpygui()
        dpg.show_viewport()
        dpg.set_primary_window("main_window", True)

        self._on_channel_changed()
        self._on_run()

        while dpg.is_dearpygui_running():
            self._update()
            dpg.render_dearpygui_frame()

        dpg.destroy_context()
