#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import os
import time
import numpy as np
import dearpygui.dearpygui as dpg

from scopetools.core.signal_library import apply_library_to_generator

# Showcase / Demo Mode -----------------------------------------------------------------------------

# Each step: (duration_s, tab_name, signal_preset, banner_text, setup_fn_name)
# (duration_s, tab, preset, banner, setup, skip_auto)
# skip_auto=True for tabs that need specific capture settings (Eye, Jitter).
# Longer duration for accumulative displays (Density, Eye, M.Hist, Trend).
SHOWCASE_STEPS = [
    (4, "Time", "Basic Waveforms",
     "TIME DOMAIN: Sine, Square, Triangle, Sawtooth on 4 channels",
     "setup_4ch", False),

    (4, "Time", "Noisy Signal",
     "NOISY SIGNAL: Clean vs noisy sine - demonstrates averaging and filtering",
     "setup_2ch", False),

    (4, "FFT", "Rich Harmonics (FFT Demo)",
     "FFT SPECTRUM: Square wave harmonics + multi-tone peaks with detection",
     "setup_2ch", False),

    (4, "Harmonics", "Rich Harmonics (FFT Demo)",
     "HARMONICS: Square wave odd harmonics (3rd, 5th, 7th...) with THD",
     "setup_1ch", False),

    (6, "Density", "Basic Waveforms",
     "DENSITY DISPLAY: Waveform intensity map - bright = frequent, dim = rare",
     "setup_1ch", False),

    (6, "Eye", "PRBS-7 (Eye Diagram)",
     "EYE DIAGRAM: PRBS-7 at 1 Mbit/s - signal integrity analysis",
     "setup_eye", True),

    (5, "Spectro", "FM Modulation",
     "SPECTROGRAM: FM modulated signal - time-frequency waterfall display",
     "setup_1ch", True),

    (4, "XY", "Lissajous (XY Demo)",
     "XY MODE: Two sines with 90-degree phase offset - Lissajous circle",
     "setup_2ch", False),

    (5, "Jitter", "Clock Jitter",
     "JITTER ANALYSIS: Period histogram, RJ/DJ decomposition, bathtub curve",
     "setup_jitter", True),

    (4, "Bode", "Rich Harmonics (FFT Demo)",
     "BODE PLOT: Frequency response CH1 (square, rich harmonics) to CH2 (multi-tone)",
     "setup_2ch", False),

    (4, "Hist", "Noisy Signal",
     "HISTOGRAM: Amplitude distribution - compare clean vs noisy signals",
     "setup_2ch", False),

    (6, "M.Hist", "Frequency Jitter (Trend Demo)",
     "MEASUREMENT HISTOGRAM: Frequency distribution with jitter spread",
     "setup_1ch", False),

    (6, "Trend", "Frequency Jitter (Trend Demo)",
     "PARAMETER TRENDING: Track frequency drift caused by noise",
     "setup_1ch", False),

    (5, "Time", "UART Data (Decode Demo)",
     "UART DECODE: 115200 baud 'Hello!' with byte annotations on waveform",
     "setup_uart_decode", True),

    (4, "Time", "PWM Signal (Decode Demo)",
     "PWM DECODE: 10kHz PWM at 75% duty with cycle annotations",
     "setup_pwm_decode", True),

    (4, "Time", "Frequency Sweep (Chirp)",
     "CHIRP: Linear frequency sweep from 1 kHz to 50 kHz",
     "setup_1ch", False),

    (4, "Time", "AM Modulation",
     "AM MODULATION: Carrier with amplitude modulation envelope",
     "setup_1ch_am", False),

    (4, "Time", "Power Rail Ripple",
     "POWER RAIL: DC with switching ripple - power analysis ready",
     "setup_1ch", False),

    (3, "Time", "Basic Waveforms",
     "360nosc0pe - Open-Source FPGA Oscilloscope - github.com/enjoy-digital/scope_test",
     "setup_4ch", False),
]


class Showcase:
    """Automated showcase mode: cycles through features with banners.

    Each loop is deterministic: signal generator phase and random seeds
    are reset at the start of each step for reproducible output.

    Usage:
        scope gui --demo --showcase             # Run showcase
        scope gui --demo --showcase --dump      # Run + save screenshots
    """
    def __init__(self, app, dump=False, dump_dir="showcase_dump"):
        self.app = app
        self.dump = dump
        self.dump_dir = dump_dir
        self.enabled = False
        self._step_idx = 0
        self._step_start = 0.0
        self._banner_tag = None
        self._loop_count = 0
        self._dumped_this_step = False

    def start(self):
        self.enabled = True
        self._step_idx = 0
        self._loop_count = 0
        self._step_start = time.time()
        if self.dump:
            os.makedirs(self.dump_dir, exist_ok=True)
            print(f"Showcase dump: saving to {self.dump_dir}/")
        self._create_banner()
        self._apply_step()

    def stop(self):
        self.enabled = False
        self._hide_banner()

    def _create_banner(self):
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

    def _reset_signal_generator(self):
        """Reset signal generator to deterministic state for reproducibility."""
        if hasattr(self.app.scope.bus, 'signal_gen'):
            sg = self.app.scope.bus.signal_gen
            # Reset time offset so waveforms start from t=0.
            sg._time_offset = {ch: 0.0 for ch in range(4)}
            # Reset numpy random state for reproducible noise.
            np.random.seed(42 + self._step_idx)

    def _apply_step(self):
        if self._step_idx >= len(SHOWCASE_STEPS):
            self._step_idx = 0
            self._loop_count += 1

        duration, tab, preset, banner, setup, skip_auto = SHOWCASE_STEPS[self._step_idx]

        # Reset generator for deterministic output.
        self._reset_signal_generator()

        # Load signal preset.
        if hasattr(self.app.scope.bus, 'signal_gen') and preset:
            apply_library_to_generator(preset, self.app.scope.bus.signal_gen)

        # Setup channels.
        setup_fn = getattr(self, f"_{setup}", None)
        if setup_fn:
            setup_fn()

        # Switch tab.
        self._switch_tab(tab)

        # Banner.
        step_num = self._step_idx + 1
        total = len(SHOWCASE_STEPS)
        loop_str = f" (loop {self._loop_count + 1})" if self._loop_count > 0 else ""
        dpg.set_value("showcase_text",
                      f"  [{step_num}/{total}]{loop_str} {banner}")

        # Auto-setup (skip for tabs with specific capture needs).
        if not skip_auto:
            self.app._on_auto_setup()
        self.app._on_channel_changed()
        self.app._on_run()

        # Force a few update+render cycles so the tab switch takes effect.
        for _ in range(3):
            self.app._update()
            dpg.render_dearpygui_frame()

        self._dumped_this_step = False

    def _dump_step(self):
        """Save screenshot and waveform data for this step."""
        if not self.dump or self._dumped_this_step:
            return

        step_num = self._step_idx + 1
        _, tab, preset, banner, _, _ = SHOWCASE_STEPS[self._step_idx]
        safe_name = f"step_{step_num:02d}_{tab.lower()}"

        # Screenshot.
        png_path = os.path.join(self.dump_dir, f"{safe_name}.png")
        try:
            dpg.output_frame_buffer(png_path)
        except Exception:
            # Fallback: matplotlib screenshot.
            try:
                self.app._screenshot_mpl(png_path)
            except Exception:
                pass

        # Waveform data.
        wf = self.app.current_waveform
        if wf is not None:
            npz_path = os.path.join(self.dump_dir, f"{safe_name}.npz")
            try:
                from scopetools.export import export
                export(wf, npz_path)
            except Exception:
                pass

        # Step info text file.
        info_path = os.path.join(self.dump_dir, f"{safe_name}.txt")
        try:
            with open(info_path, "w") as f:
                f.write(f"Step: {step_num}/{len(SHOWCASE_STEPS)}\n")
                f.write(f"Tab: {tab}\n")
                f.write(f"Preset: {preset}\n")
                f.write(f"Banner: {banner}\n")
                if wf is not None:
                    f.write(f"Waveform: {wf}\n")
                    f.write(f"Sample rate: {wf.sample_rate}\n")
                    f.write(f"Channels: {wf.channel_list}\n")
                    for ch in wf.channel_list:
                        v = wf.voltage(ch)
                        f.write(f"  CH{ch}: Vpp={v.max()-v.min():.4f}V "
                                f"min={v.min():.4f} max={v.max():.4f}\n")
        except Exception:
            pass

        self._dumped_this_step = True
        print(f"  Dumped step {step_num}: {safe_name}")

    def _switch_tab(self, tab_name):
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
        try:
            dpg.set_value("eye_bitrate", 1.0)
            self.app.eye_diagram.bit_rate = 1e6
            self.app.eye_diagram._on_clear()
            # Set timebase fast enough for the eye to work.
            self.app.timebase_panel._step_index = 5  # 50ns/div.
            self.app.timebase_panel._recompute()
            self.app.timebase_panel._update_display()
            self.app.n_samples = self.app.timebase_panel.n_samples
            self.app.downsampling = self.app.timebase_panel.downsampling
        except Exception:
            pass

    def _setup_jitter(self):
        self._setup_1ch()
        try:
            # 1MHz clock: need 1GHz rate, 100us = 100 periods.
            self.app.timebase_panel._step_index = 12  # 10us/div = 100us total.
            self.app.timebase_panel._recompute()
            self.app.timebase_panel._update_display()
            self.app.n_samples = self.app.timebase_panel.n_samples
            self.app.downsampling = self.app.timebase_panel.downsampling
            # Enable jitter analysis.
            self.app.jitter_panel.enabled = True
            try: dpg.set_value("jitter_enable", True)
            except: pass
        except Exception:
            pass

    def _setup_uart_decode(self):
        """UART decode: set up signal and enable decode overlay."""
        self._setup_1ch()
        try:
            # Set timebase for UART: 115200 baud, show ~10 bytes.
            # 10 bytes * 10 bits/byte / 115200 = ~0.87ms -> 100us/div.
            self.app.timebase_panel._step_index = 15  # 100us/div.
            self.app.timebase_panel._recompute()
            self.app.timebase_panel._update_display()
            self.app.n_samples = self.app.timebase_panel.n_samples
            self.app.downsampling = self.app.timebase_panel.downsampling
            # Enable UART decode.
            self.app.decode_panel.protocol = "UART"
            self.app.decode_panel.baud = 115200
            try:
                dpg.set_value("decode_proto", "UART")
                dpg.set_value("decode_baud", 115200)
            except Exception:
                pass
        except Exception:
            pass

    def _setup_pwm_decode(self):
        """PWM decode."""
        self._setup_1ch()
        try:
            # 10kHz PWM: need ~200us/div to see a few cycles.
            self.app.timebase_panel._step_index = 16  # 200us/div.
            self.app.timebase_panel._recompute()
            self.app.timebase_panel._update_display()
            self.app.n_samples = self.app.timebase_panel.n_samples
            self.app.downsampling = self.app.timebase_panel.downsampling
            self.app.decode_panel.protocol = "PWM"
            try:
                dpg.set_value("decode_proto", "PWM")
            except Exception:
                pass
        except Exception:
            pass

    def _setup_1ch_am(self):
        """AM modulation: show only CH0 (the modulated carrier)."""
        self._setup_1ch()

    def update(self):
        if not self.enabled:
            return

        elapsed = time.time() - self._step_start

        # Dump screenshot late in the step (after accumulative displays settle).
        duration = SHOWCASE_STEPS[self._step_idx][0]
        dump_time = max(2.0, duration - 1.5)  # 1.5s before step ends.
        if self.dump and elapsed >= dump_time and not self._dumped_this_step:
            self._dump_step()

        # Advance to next step.
        duration = SHOWCASE_STEPS[self._step_idx][0]
        if elapsed >= duration:
            self._step_idx += 1
            self._step_start = time.time()
            self._apply_step()
