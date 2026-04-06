#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import time
import dearpygui.dearpygui as dpg

from scopetools.core.signal_library import apply_library_to_generator

# Showcase / Demo Mode -----------------------------------------------------------------------------

# Each step: (duration_s, tab_name, signal_preset, banner_text, setup_fn_name)
SHOWCASE_STEPS = [
    (4, "Time", "Basic Waveforms",
     "TIME DOMAIN: Sine, Square, Triangle, Sawtooth on 4 channels",
     "setup_4ch"),

    (4, "Time", "Noisy Signal",
     "NOISY SIGNAL: Clean vs noisy sine - demonstrates averaging and filtering",
     "setup_2ch"),

    (4, "FFT", "Basic Waveforms",
     "FFT SPECTRUM: Frequency analysis with peak detection and averaging",
     "setup_1ch"),

    (4, "Harmonics", "Basic Waveforms",
     "HARMONICS: Individual harmonic amplitudes (dBc) with THD measurement",
     "setup_1ch"),

    (4, "Density", "Basic Waveforms",
     "DENSITY DISPLAY: Waveform intensity map - bright = frequent, dim = rare",
     "setup_1ch"),

    (4, "Eye", "PRBS-7 (Eye Diagram)",
     "EYE DIAGRAM: PRBS-7 at 1 Mbit/s - signal integrity analysis",
     "setup_eye"),

    (4, "Spectro", "FM Modulation",
     "SPECTROGRAM: FM modulated signal - time-frequency waterfall display",
     "setup_1ch"),

    (4, "XY", "Basic Waveforms",
     "XY MODE: CH1 vs CH2 - Lissajous figure (same frequency, different phase)",
     "setup_2ch"),

    (4, "Jitter", "Clock Jitter",
     "JITTER ANALYSIS: Period histogram, RJ/DJ decomposition, bathtub curve",
     "setup_1ch"),

    (4, "Bode", "Basic Waveforms",
     "BODE PLOT: Frequency response (gain + phase) from CH1 input to CH2 output",
     "setup_2ch"),

    (4, "Hist", "Noisy Signal",
     "HISTOGRAM: Amplitude distribution - compare clean vs noisy signals",
     "setup_2ch"),

    (4, "M.Hist", "Basic Waveforms",
     "MEASUREMENT HISTOGRAM: Frequency distribution over captures",
     "setup_1ch"),

    (4, "Trend", "Basic Waveforms",
     "PARAMETER TRENDING: Track measurement drift over time",
     "setup_1ch"),

    (4, "Time", "Serial NRZ (Eye Diagram)",
     "NRZ DATA: Random serial data with rise time - protocol decode ready",
     "setup_1ch"),

    (4, "Time", "Frequency Sweep (Chirp)",
     "CHIRP: Linear frequency sweep from 1 kHz to 50 kHz",
     "setup_1ch"),

    (4, "Time", "AM Modulation",
     "AM MODULATION: Carrier with amplitude modulation envelope",
     "setup_2ch"),

    (4, "Time", "Power Rail Ripple",
     "POWER RAIL: DC with switching ripple - power analysis ready",
     "setup_1ch"),

    (3, "Time", "Basic Waveforms",
     "360nosc0pe - Open-Source FPGA Oscilloscope - github.com/enjoy-digital/scope_test",
     "setup_4ch"),
]


class Showcase:
    """Automated showcase mode: cycles through features with banners.

    Usage: scope gui --demo --showcase
    """
    def __init__(self, app):
        self.app = app
        self.enabled = False
        self._step_idx = 0
        self._step_start = 0.0
        self._banner_tag = None

    def start(self):
        """Start the showcase."""
        self.enabled = True
        self._step_idx = 0
        self._step_start = time.time()
        self._create_banner()
        self._apply_step()

    def stop(self):
        self.enabled = False
        self._hide_banner()

    def _create_banner(self):
        """Create the banner overlay window."""
        if self._banner_tag and dpg.does_item_exist(self._banner_tag):
            return
        with dpg.window(tag="showcase_banner", no_title_bar=True, no_resize=True,
                        no_move=True, no_scrollbar=True, no_collapse=True,
                        width=1200, height=40, pos=(360, 5), no_background=False):
            with dpg.theme() as t:
                with dpg.theme_component(dpg.mvAll):
                    dpg.add_theme_color(dpg.mvThemeCol_WindowBg, (0, 0, 0, 200),
                                        category=dpg.mvThemeCat_Core)
                    dpg.add_theme_color(dpg.mvThemeCol_Border, (60, 130, 220, 150),
                                        category=dpg.mvThemeCat_Core)
                    dpg.add_theme_style(dpg.mvStyleVar_WindowRounding, 6,
                                        category=dpg.mvThemeCat_Core)
                    dpg.add_theme_style(dpg.mvStyleVar_WindowBorderSize, 1,
                                        category=dpg.mvThemeCat_Core)
            dpg.bind_item_theme("showcase_banner", t)
            dpg.add_text("", tag="showcase_text", color=(80, 200, 255))
        self._banner_tag = "showcase_banner"

    def _hide_banner(self):
        if self._banner_tag and dpg.does_item_exist(self._banner_tag):
            dpg.delete_item(self._banner_tag)
            self._banner_tag = None

    def _apply_step(self):
        """Apply the current showcase step."""
        if self._step_idx >= len(SHOWCASE_STEPS):
            self._step_idx = 0  # Loop.

        duration, tab, preset, banner, setup = SHOWCASE_STEPS[self._step_idx]

        # Load signal preset.
        if hasattr(self.app.scope.bus, 'signal_gen') and preset:
            apply_library_to_generator(preset, self.app.scope.bus.signal_gen)

        # Setup channels.
        setup_fn = getattr(self, f"_{setup}", None)
        if setup_fn:
            setup_fn()

        # Switch tab.
        self._switch_tab(tab)

        # Update banner.
        step_num = self._step_idx + 1
        total = len(SHOWCASE_STEPS)
        dpg.set_value("showcase_text", f"  [{step_num}/{total}] {banner}")

        # Run auto-setup for good display.
        self.app._on_auto_setup()
        self.app._on_run()

    def _switch_tab(self, tab_name):
        """Switch to the named plot tab."""
        try:
            for child in dpg.get_item_children("plot_tabs", 1):
                if dpg.get_item_label(child) == tab_name:
                    dpg.set_value("plot_tabs", child)
                    break
        except Exception:
            pass

    def _setup_1ch(self):
        for ch in range(4):
            self.app.channel_panels[ch].enabled = (ch == 0)
            dpg.set_value(f"ch{ch}_enable", ch == 0)
            self.app.channel_panels[ch]._update_visual_state()

    def _setup_2ch(self):
        for ch in range(4):
            self.app.channel_panels[ch].enabled = (ch < 2)
            dpg.set_value(f"ch{ch}_enable", ch < 2)
            self.app.channel_panels[ch]._update_visual_state()

    def _setup_4ch(self):
        for ch in range(4):
            self.app.channel_panels[ch].enabled = True
            dpg.set_value(f"ch{ch}_enable", True)
            self.app.channel_panels[ch]._update_visual_state()

    def _setup_eye(self):
        self._setup_2ch()
        # Set eye bit rate to 1 Mbit/s.
        try:
            dpg.set_value("eye_bitrate", 1.0)
            self.app.eye_diagram.bit_rate = 1e6
        except Exception:
            pass

    def update(self):
        """Called each frame. Advances to next step when duration expires."""
        if not self.enabled:
            return

        elapsed = time.time() - self._step_start
        duration = SHOWCASE_STEPS[self._step_idx][0]

        if elapsed >= duration:
            self._step_idx += 1
            self._step_start = time.time()
            self._apply_step()
