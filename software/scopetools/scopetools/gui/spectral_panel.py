#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

from scopetools.core.audio_measurements import measure_spectral

# Spectral Measurements Panel (THD/SNR/SINAD) -----------------------------------------------------

class SpectralPanel:
    """Audio/RF spectral measurements: THD, SNR, SINAD, ENOB, SFDR."""
    def __init__(self, channel_colors):
        self.channel_colors = channel_colors
        self.channel = 0
        self.enabled = False

    def create(self, width=350, height=155):
        with dpg.child_window(width=width, height=height):
            with dpg.group(horizontal=True):
                dpg.add_text("Spectral", color=(100, 180, 255))
                dpg.add_spacer(width=5)
                dpg.add_checkbox(label="On", tag="spectral_enable",
                                 callback=self._on_enable)
                dpg.add_combo(["CH1","CH2","CH3","CH4"], default_value="CH1",
                              tag="spectral_ch", callback=self._on_ch, width=55)
            dpg.add_separator()

            # Results in two columns.
            with dpg.group(horizontal=True):
                with dpg.group():
                    dpg.add_text("THD:   ---", tag="spectral_thd", color=(255, 200, 80))
                    dpg.add_text("SNR:   ---", tag="spectral_snr", color=(200, 200, 200))
                    dpg.add_text("SINAD: ---", tag="spectral_sinad", color=(200, 200, 200))
                dpg.add_spacer(width=15)
                with dpg.group():
                    dpg.add_text("ENOB:  ---", tag="spectral_enob", color=(200, 200, 200))
                    dpg.add_text("SFDR:  ---", tag="spectral_sfdr", color=(200, 200, 200))
                    dpg.add_text("Fund:  ---", tag="spectral_fund", color=(150, 150, 150))

    def _on_enable(self, sender, value):
        self.enabled = value

    def _on_ch(self, sender, value):
        self.channel = int(value[2]) - 1

    def update(self, waveform):
        if not self.enabled or waveform is None:
            return
        if self.channel not in waveform.raw_data:
            return

        voltage, sample_rate = waveform.analysis_view(self.channel)
        result = measure_spectral(voltage, sample_rate)

        if not result.valid:
            # Too few periods of the signal in the capture (or no signal): no figure.
            for tag, name in (("spectral_thd", "THD:  "), ("spectral_snr", "SNR:  "), ("spectral_sinad", "SINAD:"),
                ("spectral_enob", "ENOB: "), ("spectral_sfdr", "SFDR: ")):
                dpg.set_value(tag, f"{name} ---")
            dpg.set_value("spectral_fund", f"Fund:  --- ({result.reason})")
            return

        dpg.set_value("spectral_thd",   f"THD:   {result.thd:.4f}% ({result.thd_db:.1f}dB)")
        dpg.set_value("spectral_snr",   f"SNR:   {result.snr:.1f} dB")
        dpg.set_value("spectral_sinad", f"SINAD: {result.sinad:.1f} dB")
        dpg.set_value("spectral_enob",  f"ENOB:  {result.enob:.2f} bits")
        dpg.set_value("spectral_sfdr",  f"SFDR:  {result.sfdr:.1f} dB")

        freq = result.fundamental_hz
        if freq >= 1e6:   fstr = f"{freq/1e6:.2f}MHz"
        elif freq >= 1e3: fstr = f"{freq/1e3:.2f}kHz"
        else:             fstr = f"{freq:.1f}Hz"
        dpg.set_value("spectral_fund", f"Fund:  {fstr} ({result.fundamental_db:.1f}dB)")
