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
from scopetools.gui.channel_panel import ChannelPanel
from scopetools.gui.timebase_panel import TimebasePanel
from scopetools.gui.trigger_panel import TriggerPanel
from scopetools.gui.measurements import MeasurementsPanel
from scopetools.gui.math_panel import MathPanel
from scopetools.gui.export_panel import ExportPanel

# Scope GUI Application ---------------------------------------------------------------------------

# Standard oscilloscope channel colors.
CHANNEL_COLORS = {
    0: (255, 255, 0,   255),  # Yellow.
    1: (0,   255, 255, 255),  # Cyan.
    2: (255, 0,   255, 255),  # Magenta.
    3: (0,   255, 0,   255),  # Green.
}

class ScopeApp:
    """Main DearPyGui oscilloscope application."""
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
        """Configure dark oscilloscope-style theme."""
        with dpg.theme() as self.global_theme:
            with dpg.theme_component(dpg.mvAll):
                dpg.add_theme_color(dpg.mvThemeCol_WindowBg,        (20, 20, 20),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_ChildBg,         (30, 30, 30),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_FrameBg,         (40, 40, 40),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_TitleBgActive,   (60, 60, 100),   category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_Button,          (50, 50, 80),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_ButtonHovered,   (70, 70, 110),   category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_ButtonActive,    (90, 90, 140),   category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_Tab,             (40, 40, 60),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_TabActive,       (60, 60, 100),   category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_TabHovered,      (80, 80, 130),   category=dpg.mvThemeCat_Core)
                dpg.add_theme_style(dpg.mvStyleVar_FrameRounding,   4, category=dpg.mvThemeCat_Core)
                dpg.add_theme_style(dpg.mvStyleVar_WindowPadding,   8, 8, category=dpg.mvThemeCat_Core)
        dpg.bind_theme(self.global_theme)

    def _setup_gui(self):
        """Build the full GUI layout."""
        with dpg.window(tag="main_window"):
            # Top toolbar.
            with dpg.group(horizontal=True):
                dpg.add_button(label="Run",    callback=self._on_run,    tag="btn_run")
                dpg.add_button(label="Stop",   callback=self._on_stop,   tag="btn_stop")
                dpg.add_button(label="Single", callback=self._on_single, tag="btn_single")
                dpg.add_spacer(width=15)
                dpg.add_checkbox(label="Auto-fit",    default_value=True,  tag="cb_autofit",
                                 callback=self._on_autofit)
                dpg.add_checkbox(label="Persistence", default_value=False, tag="cb_persist",
                                 callback=self._on_persistence)
                dpg.add_spacer(width=15)
                dpg.add_text("360nosc0pe", color=(100, 180, 255))
                dpg.add_spacer(width=10)
                dpg.add_text("", tag="status_text", color=(150, 150, 150))

            dpg.add_spacer(height=5)

            # Plot area with tabs: Time / FFT / XY.
            with dpg.tab_bar(tag="plot_tabs"):
                with dpg.tab(label="Time"):
                    self.waveform_plot = WaveformPlot(CHANNEL_COLORS)
                    self.waveform_plot.create()

                with dpg.tab(label="FFT"):
                    self.fft_plot = FFTPlot(CHANNEL_COLORS)
                    self.fft_plot.create()

                with dpg.tab(label="XY"):
                    self.xy_plot = XYPlot()
                    self.xy_plot.create()

            dpg.add_spacer(height=5)

            # Channel panels row.
            with dpg.group(horizontal=True):
                for ch in range(4):
                    self.channel_panels[ch] = ChannelPanel(ch, CHANNEL_COLORS[ch], self._on_channel_changed)
                    self.channel_panels[ch].create()
                    dpg.add_spacer(width=5)

            dpg.add_spacer(height=5)

            # Bottom panels row.
            with dpg.group(horizontal=True):
                # Timebase.
                self.timebase_panel = TimebasePanel(self._on_timebase_changed)
                self.timebase_panel.create()
                dpg.add_spacer(width=8)

                # Trigger.
                self.trigger_panel = TriggerPanel()
                self.trigger_panel.create()
                dpg.add_spacer(width=8)

                # Math.
                self.math_panel = MathPanel(self._on_math_changed)
                self.math_panel.create()
                dpg.add_spacer(width=8)

                # Measurements.
                self.measurements_panel = MeasurementsPanel(CHANNEL_COLORS)
                self.measurements_panel.create()
                dpg.add_spacer(width=8)

                # Export/Load.
                self.export_panel = ExportPanel(self._get_waveform, self._load_waveform)
                self.export_panel.create()

            dpg.add_spacer(height=5)

            # Status bar.
            with dpg.group(horizontal=True):
                mode_str = "Demo" if self._is_demo else f"Hardware"
                dpg.add_text(f"[{mode_str}]", tag="statusbar_mode",
                             color=(100, 255, 100) if self._is_demo else (255, 200, 100))
                dpg.add_spacer(width=15)
                dpg.add_text("Captures: 0", tag="statusbar_captures", color=(120, 120, 120))
                dpg.add_spacer(width=15)
                dpg.add_text("FPS: --", tag="statusbar_fps", color=(120, 120, 120))
                dpg.add_spacer(width=15)
                dpg.add_text("Duration: --", tag="statusbar_duration", color=(120, 120, 120))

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

    def _on_autofit(self, sender, value):
        self.waveform_plot.set_auto_fit(value)

    def _on_persistence(self, sender, value):
        self.waveform_plot.set_persistence(value)

    def _on_channel_changed(self):
        """Update active channels from panel states."""
        self.active_channels = [
            ch for ch in range(4) if self.channel_panels[ch].enabled
        ]
        if not self.active_channels:
            self.active_channels = [0]

        for ch in self.active_channels:
            panel = self.channel_panels[ch]
            self.scope.configure_channel(
                ch,
                range_v=panel.range_v,
                coupling=panel.coupling,
                bwl=panel.bwl,
            )

    def _on_timebase_changed(self, n_samples, downsampling):
        self.n_samples = n_samples
        self.downsampling = downsampling

    def _on_math_changed(self):
        pass  # Math is computed each frame in _update.

    def _get_waveform(self):
        return self.current_waveform

    def _load_waveform(self, waveform):
        """Load an external waveform into the viewer."""
        self.running = False
        self.current_waveform = waveform
        math_data = self.math_panel.compute(waveform)
        self.waveform_plot.update(waveform, math_data)
        self.fft_plot.update(waveform)
        self.xy_plot.update(waveform)
        self.measurements_panel.update(waveform)
        dpg.set_value("status_text", f"Loaded waveform: {waveform}")

    # Update Loop ----------------------------------------------------------------------------------

    def _update(self):
        """Called each frame to capture and render."""
        if not self.running:
            return

        try:
            waveform = self.scope.capture(
                self.active_channels,
                self.n_samples,
                self.downsampling,
            )
            self.current_waveform = waveform
            self._capture_count += 1

            # Math channel.
            math_data = self.math_panel.compute(waveform)

            # Update all plots.
            self.waveform_plot.update(waveform, math_data)
            self.fft_plot.update(waveform)
            self.xy_plot.update(waveform)
            self.measurements_panel.update(waveform)

            # Status text.
            rate_msa = waveform.sample_rate / 1e6
            dpg.set_value("status_text",
                f"Running | {rate_msa:.1f} MSa/s | {waveform.n_samples} pts")

            # Status bar.
            dpg.set_value("statusbar_captures", f"Captures: {self._capture_count}")
            dur = waveform.duration
            if dur >= 1e-3:
                dpg.set_value("statusbar_duration", f"Duration: {dur*1e3:.2f}ms")
            else:
                dpg.set_value("statusbar_duration", f"Duration: {dur*1e6:.2f}us")

            # FPS counter.
            self._fps_count += 1
            now = time.time()
            elapsed = now - self._fps_time
            if elapsed >= 1.0:
                self._fps = self._fps_count / elapsed
                self._fps_count = 0
                self._fps_time = now
                dpg.set_value("statusbar_fps", f"FPS: {self._fps:.0f}")

        except Exception as e:
            dpg.set_value("status_text", f"Error: {e}")
            self.running = False

        if self.single_shot:
            self.running = False
            dpg.set_value("status_text", "Single shot complete")

    # Main -----------------------------------------------------------------------------------------

    def run(self):
        """Launch the GUI."""
        self.channel_panels = {}

        dpg.create_context()
        dpg.create_viewport(title="360nosc0pe - Open-Source Oscilloscope", width=1400, height=900)

        self._setup_theme()
        self._setup_gui()

        dpg.setup_dearpygui()
        dpg.show_viewport()
        dpg.set_primary_window("main_window", True)

        # Configure default channels.
        self._on_channel_changed()
        self._on_run()

        while dpg.is_dearpygui_running():
            self._update()
            dpg.render_dearpygui_frame()

        dpg.destroy_context()
