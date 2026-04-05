#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import time
import os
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

PANEL_H = 160

class ScopeApp:
    """Professional oscilloscope GUI with Siglent SDS1104X-E feature set.

    Keyboard shortcuts:
        Space  - Run/Stop toggle
        S      - Single shot
        A      - Auto-setup
        F      - Toggle auto-fit
        P      - Toggle persistence
        Ctrl+S - Screenshot (PNG)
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

    def _setup_theme(self):
        with dpg.theme() as self.global_theme:
            with dpg.theme_component(dpg.mvAll):
                dpg.add_theme_color(dpg.mvThemeCol_WindowBg,        (12, 12, 14),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_ChildBg,         (22, 22, 28),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_FrameBg,         (32, 32, 38),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_TitleBgActive,   (45, 45, 85),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_Button,          (40, 40, 70),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_ButtonHovered,   (55, 55, 95),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_ButtonActive,    (70, 70, 120),   category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_Tab,             (30, 30, 50),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_TabActive,       (50, 50, 90),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_TabHovered,      (65, 65, 115),   category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_Separator,       (40, 40, 55),    category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_CheckMark,       (100, 180, 255), category=dpg.mvThemeCat_Core)
                dpg.add_theme_style(dpg.mvStyleVar_FrameRounding,   3, category=dpg.mvThemeCat_Core)
                dpg.add_theme_style(dpg.mvStyleVar_WindowPadding,   6, 4, category=dpg.mvThemeCat_Core)
                dpg.add_theme_style(dpg.mvStyleVar_ItemSpacing,     6, 3, category=dpg.mvThemeCat_Core)
                dpg.add_theme_style(dpg.mvStyleVar_FramePadding,    4, 2, category=dpg.mvThemeCat_Core)
        dpg.bind_theme(self.global_theme)

        # Green Run button theme.
        with dpg.theme() as self._run_theme:
            with dpg.theme_component(dpg.mvButton):
                dpg.add_theme_color(dpg.mvThemeCol_Button,        (30, 80, 30),  category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_ButtonHovered, (40, 110, 40), category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_ButtonActive,  (50, 140, 50), category=dpg.mvThemeCat_Core)

        # Red Stop button theme.
        with dpg.theme() as self._stop_theme:
            with dpg.theme_component(dpg.mvButton):
                dpg.add_theme_color(dpg.mvThemeCol_Button,        (80, 30, 30),  category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_ButtonHovered, (110, 40, 40), category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_ButtonActive,  (140, 50, 50), category=dpg.mvThemeCat_Core)

        # Orange Auto button theme.
        with dpg.theme() as self._auto_theme:
            with dpg.theme_component(dpg.mvButton):
                dpg.add_theme_color(dpg.mvThemeCol_Button,        (80, 60, 20),  category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_ButtonHovered, (110, 80, 30), category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_ButtonActive,  (140, 100, 40),category=dpg.mvThemeCat_Core)

    def _setup_gui(self):
        with dpg.window(tag="main_window"):

            # ===================== TOOLBAR =====================
            with dpg.group(horizontal=True):
                run_btn = dpg.add_button(label="  Run  ",    callback=self._on_run,    tag="btn_run")
                dpg.bind_item_theme(run_btn, self._run_theme)
                stop_btn = dpg.add_button(label="  Stop  ",   callback=self._on_stop,   tag="btn_stop")
                dpg.bind_item_theme(stop_btn, self._stop_theme)
                dpg.add_button(label=" Single ", callback=self._on_single)
                dpg.add_spacer(width=8)
                auto_btn = dpg.add_button(label=" Auto ", callback=self._on_auto_setup)
                dpg.bind_item_theme(auto_btn, self._auto_theme)
                dpg.add_spacer(width=12)
                dpg.add_checkbox(label="Auto-fit",    default_value=True,  tag="cb_autofit",
                                 callback=lambda s, v: self.waveform_plot.set_auto_fit(v))
                dpg.add_checkbox(label="Persist",     default_value=False,
                                 callback=lambda s, v: self.waveform_plot.set_persistence(v))
                dpg.add_spacer(width=12)
                dpg.add_button(label=" Screenshot ", callback=self._on_screenshot)
                dpg.add_spacer(width=20)
                dpg.add_text("360nosc0pe", color=(70, 150, 255))
                dpg.add_spacer(width=8)
                dpg.add_text("", tag="status_text", color=(140, 140, 140))

            # ===================== PLOT TABS =====================
            with dpg.tab_bar(tag="plot_tabs"):
                with dpg.tab(label=" Time "):
                    self.waveform_plot = WaveformPlot(CHANNEL_COLORS)
                    self.waveform_plot.create(height=500)

                with dpg.tab(label=" FFT "):
                    self.fft_plot = FFTPlot(CHANNEL_COLORS)
                    self.fft_plot.create(height=500)

                with dpg.tab(label=" XY "):
                    self.xy_plot = XYPlot()
                    self.xy_plot.create(height=500)

                with dpg.tab(label=" Zoom "):
                    self.zoom_plot = ZoomPlot(CHANNEL_COLORS)
                    self.zoom_plot.create(overview_h=170, detail_h=310)

            # ===================== CONTROL ROW 1 =====================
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
                dpg.add_text("|", color=(40, 40, 50))
                dpg.add_text(" Captures: 0 ", tag="statusbar_captures", color=(100, 100, 100))
                dpg.add_text("|", color=(40, 40, 50))
                dpg.add_text(" FPS: -- ", tag="statusbar_fps", color=(100, 100, 100))
                dpg.add_text("|", color=(40, 40, 50))
                dpg.add_text(" Duration: -- ", tag="statusbar_duration", color=(100, 100, 100))
                dpg.add_text("|", color=(40, 40, 50))
                dpg.add_text(" [Space]=Run/Stop  [S]=Single  [A]=Auto  [P]=Persist ",
                             color=(60, 60, 70))

    def _setup_keyboard(self):
        """Register keyboard shortcuts."""
        with dpg.handler_registry():
            dpg.add_key_press_handler(dpg.mvKey_Spacebar, callback=self._on_key_space)
            dpg.add_key_press_handler(dpg.mvKey_S, callback=self._on_key_s)
            dpg.add_key_press_handler(dpg.mvKey_A, callback=self._on_key_a)
            dpg.add_key_press_handler(dpg.mvKey_F, callback=self._on_key_f)
            dpg.add_key_press_handler(dpg.mvKey_P, callback=self._on_key_p)

    def _on_key_space(self):
        if self.running:
            self._on_stop()
        else:
            self._on_run()

    def _on_key_s(self):
        # Don't trigger if typing in an input field.
        if dpg.is_item_focused("main_window"):
            self._on_single()

    def _on_key_a(self):
        if dpg.is_item_focused("main_window"):
            self._on_auto_setup()

    def _on_key_f(self):
        if dpg.is_item_focused("main_window"):
            val = not self.waveform_plot.auto_fit
            self.waveform_plot.set_auto_fit(val)
            dpg.set_value("cb_autofit", val)

    def _on_key_p(self):
        if dpg.is_item_focused("main_window"):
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
        """Auto-detect signal and configure optimal settings."""
        dpg.set_value("status_text", "Auto-setup...")

        # Quick capture on CH0 to analyze signal.
        was_running = self.running
        self.running = False

        try:
            self.scope.configure_channel(0, range_v=10.0)
            waveform = self.scope.capture([0], 10000, downsampling=1)
            v = waveform.voltage(0)
            vpp = float(v.max() - v.min())

            # Auto-range: pick the tightest range that fits the signal.
            from scopetools.gui.channel_panel import RANGE_VALUES
            best_range_label = "10V"
            best_range_v = 80.0
            for label, range_v in sorted(RANGE_VALUES.items(), key=lambda x: x[1]):
                if range_v / 8.0 * 8 > vpp * 1.2:  # 20% margin.
                    best_range_label = label
                    best_range_v = range_v
                    break

            # Auto-trigger level: midpoint of signal.
            trig_level = float((v.max() + v.min()) / 2)

            # Auto-timebase: try to show ~3 periods.
            import numpy as np
            centered = v - np.mean(v)
            crossings = np.where(np.diff(np.signbit(centered)))[0]
            rising = [c for c in crossings if c + 1 < len(centered) and centered[c] < 0]
            if len(rising) >= 2:
                period_samples = np.mean(np.diff(rising))
                target_samples = int(period_samples * 3)
                # Find best preset.
                from scopetools.gui.timebase_panel import SAMPLE_PRESETS
                best_samples = min(SAMPLE_PRESETS, key=lambda n: abs(n - target_samples))
                self.n_samples = best_samples
                dpg.set_value("tb_samples", str(best_samples))

            # Apply.
            self.channel_panels[0].enabled = True
            self.channel_panels[0].range_v = best_range_v
            dpg.set_value("ch0_enable", True)
            dpg.set_value("ch0_range", best_range_label)
            self.trigger_panel.trigger.level = trig_level
            dpg.set_value("trig_level", trig_level)
            self.waveform_plot.set_trigger_level(trig_level)

            self._on_channel_changed()
            dpg.set_value("status_text",
                f"Auto: {best_range_label}/div, trig={trig_level:.2f}V")

        except Exception as e:
            dpg.set_value("status_text", f"Auto-setup failed: {e}")

        if was_running:
            self._on_run()

    def _on_screenshot(self):
        """Save current viewport as PNG screenshot."""
        self._screenshot_counter += 1
        filename = f"scope_screenshot_{self._screenshot_counter:03d}.png"
        try:
            dpg.output_frame_buffer(filename)
            dpg.set_value("status_text", f"Screenshot: {filename}")
        except Exception:
            # Fallback: export waveform data as image via matplotlib.
            try:
                self._screenshot_matplotlib(filename)
                dpg.set_value("status_text", f"Screenshot: {filename}")
            except Exception as e:
                dpg.set_value("status_text", f"Screenshot failed: {e}")

    def _screenshot_matplotlib(self, filename):
        """Fallback screenshot using matplotlib."""
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        wf = self.current_waveform
        if wf is None:
            return

        fig, ax = plt.subplots(figsize=(16, 6), facecolor="black")
        ax.set_facecolor("#080810")
        ax.grid(True, color="#1a1a2a", linewidth=0.5)
        ax.tick_params(colors="gray")
        ax.spines[:].set_color("#333")

        time_us = wf.time_axis * 1e6
        ch_colors = {0: "#ffff00", 1: "#00ffff", 2: "#ff00ff", 3: "#00ff00"}
        for ch in wf.channel_list:
            ax.plot(time_us, wf.voltage(ch), color=ch_colors.get(ch, "white"),
                    linewidth=1, label=f"CH{ch+1}")

        ax.set_xlabel("Time (us)", color="gray")
        ax.set_ylabel("Voltage (V)", color="gray")
        ax.legend(facecolor="#111", edgecolor="#333", labelcolor="white")
        fig.savefig(filename, dpi=150, bbox_inches="tight", facecolor="black")
        plt.close(fig)

    def _on_channel_changed(self):
        self.active_channels = [
            ch for ch in range(4) if self.channel_panels[ch].enabled
        ]
        if not self.active_channels:
            self.active_channels = [0]

        for ch in self.active_channels:
            panel = self.channel_panels[ch]
            info = self.scope.configure_channel(
                ch, range_v=panel.range_v, coupling=panel.coupling, bwl=panel.bwl)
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

    # Info bar helpers -----------------------------------------------------------------------------

    def _get_timebase_str(self):
        """Format timebase as time/div string."""
        dur_s = self.n_samples / (1e9 / max(self.downsampling, 1))
        t_div = dur_s / 10.0  # 10 horizontal divisions.
        if t_div >= 1.0:      return f"{t_div:.1f}s/div"
        if t_div >= 1e-3:     return f"{t_div*1e3:.1f}ms/div"
        if t_div >= 1e-6:     return f"{t_div*1e6:.1f}us/div"
        return f"{t_div*1e9:.1f}ns/div"

    def _get_trigger_str(self):
        """Format trigger info string."""
        trig = self.trigger_panel.trigger
        src = f"CH{trig.source + 1}"
        if trig.mode == "auto":
            return f"{src} Auto"
        elif trig.mode == "edge":
            return f"{src} {trig.slope.capitalize()} {trig.level:.2f}V"
        elif trig.mode == "pulse":
            return f"{src} Pulse {trig.pulse_condition}{trig.pulse_width*1e6:.1f}us"
        return "---"

    # Display --------------------------------------------------------------------------------------

    def _display_waveform(self, waveform):
        math_data = self.math_panel.compute(waveform)
        self.waveform_plot.update(waveform, math_data)
        self.fft_plot.update(waveform)
        self.xy_plot.update(waveform)
        self.zoom_plot.update(waveform)
        self.measurements_panel.update(waveform)

        # Info bar.
        self.waveform_plot.update_info_bar(
            self.channel_panels,
            self._get_timebase_str(),
            self._get_trigger_str(),
        )

        # Trigger level on plot.
        self.waveform_plot.set_trigger_level(self.trigger_panel.trigger.level)

        # References.
        refs = self.reference_panel.get_visible_refs()
        self.waveform_plot.update_references(refs)

        # Mask.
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
                self.active_channels, self.n_samples, self.downsampling)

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
            width=1920, height=1080, resizable=True)

        self._setup_theme()
        self._setup_gui()
        self._setup_keyboard()

        dpg.setup_dearpygui()
        dpg.show_viewport()
        dpg.set_primary_window("main_window", True)

        self._on_channel_changed()
        self._on_run()

        while dpg.is_dearpygui_running():
            self._update()
            dpg.render_dearpygui_frame()

        dpg.destroy_context()
