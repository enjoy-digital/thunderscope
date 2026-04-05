#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

from scopetools.gui.waveform_plot import WaveformPlot
from scopetools.gui.channel_panel import ChannelPanel
from scopetools.gui.timebase_panel import TimebasePanel
from scopetools.gui.trigger_panel import TriggerPanel
from scopetools.gui.measurements import MeasurementsPanel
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
                dpg.add_spacer(width=20)
                dpg.add_text("360nosc0pe", color=(100, 180, 255))
                dpg.add_spacer(width=10)
                dpg.add_text("", tag="status_text", color=(150, 150, 150))

            dpg.add_spacer(height=5)

            # Waveform plot.
            self.waveform_plot = WaveformPlot(CHANNEL_COLORS)
            self.waveform_plot.create()

            dpg.add_spacer(height=5)

            # Bottom panels.
            with dpg.group(horizontal=True):
                # Channel panels.
                for ch in range(4):
                    self.channel_panels[ch] = ChannelPanel(ch, CHANNEL_COLORS[ch], self._on_channel_changed)
                    self.channel_panels[ch].create()
                    dpg.add_spacer(width=5)

            dpg.add_spacer(height=5)

            with dpg.group(horizontal=True):
                # Timebase panel.
                self.timebase_panel = TimebasePanel(self._on_timebase_changed)
                self.timebase_panel.create()

                dpg.add_spacer(width=10)

                # Trigger panel.
                self.trigger_panel = TriggerPanel()
                self.trigger_panel.create()

                dpg.add_spacer(width=10)

                # Measurements panel.
                self.measurements_panel = MeasurementsPanel(CHANNEL_COLORS)
                self.measurements_panel.create()

                dpg.add_spacer(width=10)

                # Export panel.
                self.export_panel = ExportPanel(self._get_waveform)
                self.export_panel.create()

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
        """Update active channels from panel states."""
        self.active_channels = [
            ch for ch in range(4) if self.channel_panels[ch].enabled
        ]
        if not self.active_channels:
            self.active_channels = [0]

        # Reconfigure channels.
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

    def _get_waveform(self):
        return self.current_waveform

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
            self.waveform_plot.update(waveform)
            self.measurements_panel.update(waveform)

            rate_msa = waveform.sample_rate / 1e6
            dpg.set_value("status_text",
                f"Running | {rate_msa:.1f} MSa/s | {waveform.n_samples} pts")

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
        dpg.create_viewport(title="360nosc0pe - Open-Source Oscilloscope", width=1280, height=800)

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
