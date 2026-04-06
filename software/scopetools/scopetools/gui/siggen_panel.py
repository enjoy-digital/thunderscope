#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

from scopetools.core.signal_library import get_library_names, get_library_entry, apply_library_to_generator

# Signal Generator Panel ---------------------------------------------------------------------------

SIGNAL_TYPES = ["sine", "square", "triangle", "sawtooth", "noise", "dc",
                "am", "fm", "chirp", "pulse", "multitone", "nrz", "prbs", "uart"]

CHANNEL_COLORS = {
    0: (255, 255, 0,   255),
    1: (0,   255, 255, 255),
    2: (255, 0,   255, 255),
    3: (0,   255, 0,   255),
}

class SigGenPanel:
    """Signal generator control panel for demo mode.

    Allows direct configuration of signal type, frequency, amplitude,
    and noise per channel, plus signal library preset loading.
    """
    def __init__(self, scope_driver):
        self.scope = scope_driver
        self._has_siggen = hasattr(scope_driver.bus, 'signal_gen')

    def create(self):
        """Create the signal generator panel (full-width bar above channel panels)."""
        if not self._has_siggen:
            return

        with dpg.child_window(height=95, tag="siggen_panel"):
            with dpg.group(horizontal=True):
                dpg.add_text("Signal Generator", color=(255, 180, 50))
                dpg.add_spacer(width=15)

                # Library preset selector.
                names = get_library_names()
                c = dpg.add_combo(names, default_value=names[0] if names else "",
                                  tag="siggen_library", width=180)
                with dpg.tooltip(c):
                    dpg.add_text("Select a built-in signal preset")
                b = dpg.add_button(label="Load Preset", callback=self._on_load_preset)
                with dpg.tooltip(b):
                    dpg.add_text("Apply preset to all channels")

                dpg.add_spacer(width=10)
                dpg.add_text("", tag="siggen_preset_desc", color=(140, 140, 140))

            dpg.add_spacer(height=2)

            # Per-channel signal configuration.
            with dpg.group(horizontal=True):
                for ch in range(4):
                    color = CHANNEL_COLORS[ch]
                    with dpg.group():
                        dpg.add_text(f"CH{ch+1}", color=color)
                        with dpg.group(horizontal=True):
                            t = dpg.add_combo(
                                SIGNAL_TYPES, default_value=self._get_current(ch, "type", "sine"),
                                tag=f"siggen_type_{ch}", callback=self._make_cb(ch), width=80)
                            with dpg.tooltip(t):
                                dpg.add_text("Signal type")

                            f = dpg.add_input_float(
                                default_value=self._get_current_float(ch, "freq", 1e3),
                                tag=f"siggen_freq_{ch}", callback=self._make_cb(ch),
                                width=80, step=0, format="%.0f")
                            with dpg.tooltip(f):
                                dpg.add_text("Frequency (Hz)")

                        with dpg.group(horizontal=True):
                            a = dpg.add_slider_float(
                                default_value=self._get_current_float(ch, "amp", 0.8),
                                min_value=0.0, max_value=1.0,
                                tag=f"siggen_amp_{ch}", callback=self._make_cb(ch), width=80,
                                format="%.2f")
                            with dpg.tooltip(a):
                                dpg.add_text("Amplitude (0-1)")

                            n = dpg.add_slider_float(
                                default_value=self._get_current_float(ch, "noise", 0.02),
                                min_value=0.0, max_value=0.5,
                                tag=f"siggen_noise_{ch}", callback=self._make_cb(ch), width=80,
                                format="%.3f")
                            with dpg.tooltip(n):
                                dpg.add_text("Noise level")

                    if ch < 3:
                        dpg.add_spacer(width=15)

    def _get_current(self, ch, key, default):
        """Get current signal config value."""
        if not self._has_siggen:
            return default
        config = self.scope.bus.signal_gen.signal_configs.get(ch, {})
        return config.get(key, default)

    def _get_current_float(self, ch, key, default):
        val = self._get_current(ch, key, default)
        return float(val)

    def _make_cb(self, ch):
        """Create a callback for channel ch that updates the signal generator."""
        def callback(sender=None, value=None):
            self._update_channel(ch)
        return callback

    def _update_channel(self, ch):
        """Read GUI values and update signal generator for this channel."""
        if not self._has_siggen:
            return
        sig_type = dpg.get_value(f"siggen_type_{ch}")
        freq = dpg.get_value(f"siggen_freq_{ch}")
        amp = dpg.get_value(f"siggen_amp_{ch}")
        noise = dpg.get_value(f"siggen_noise_{ch}")

        self.scope.bus.signal_gen.configure_channel(ch,
            type=sig_type, freq=freq, amp=amp, noise=noise)

    def _on_load_preset(self):
        """Load selected library preset."""
        if not self._has_siggen:
            return
        name = dpg.get_value("siggen_library")
        entry = get_library_entry(name)
        if entry is None:
            return

        apply_library_to_generator(name, self.scope.bus.signal_gen)
        dpg.set_value("siggen_preset_desc", entry.get("description", ""))

        # Update GUI controls to reflect new values.
        for ch in range(4):
            config = self.scope.bus.signal_gen.signal_configs.get(ch, {})
            dpg.set_value(f"siggen_type_{ch}", config.get("type", "sine"))
            dpg.set_value(f"siggen_freq_{ch}", float(config.get("freq", 1e3)))
            dpg.set_value(f"siggen_amp_{ch}", float(config.get("amp", 0.8)))
            dpg.set_value(f"siggen_noise_{ch}", float(config.get("noise", 0.02)))
