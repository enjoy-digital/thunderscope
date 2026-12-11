#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

# Decode Overlay Panel -----------------------------------------------------------------------------

PROTOCOLS = ["Off", "UART", "PWM"]

class DecodePanel:
    """Protocol decode with waveform overlay annotations."""
    def __init__(self):
        self.protocol = "Off"
        self.channel = 0
        self.baud = 115200

    def create(self, width=300, height=130):
        with dpg.child_window(width=width, height=height):
            dpg.add_text("Decode", color=(100, 180, 255))
            dpg.add_separator()

            with dpg.group(horizontal=True):
                dpg.add_combo(PROTOCOLS, default_value="Off",
                              tag="decode_proto", callback=self._on_proto, width=65)
                dpg.add_combo(["CH1","CH2","CH3","CH4"], default_value="CH1",
                              tag="decode_ch", callback=self._on_ch, width=50)
                b = dpg.add_input_int(default_value=115200, tag="decode_baud",
                                      callback=self._on_baud, width=80, step=0)
                with dpg.tooltip(b):
                    dpg.add_text("Baud rate (UART)")

            dpg.add_text("", tag="decode_result", color=(255, 200, 80))
            dpg.add_text("", tag="decode_detail", color=(140, 140, 140))

    def _on_proto(self, sender, value):
        self.protocol = value

    def _on_ch(self, sender, value):
        self.channel = int(value[2]) - 1

    def _on_baud(self, sender, value):
        self.baud = value

    def decode(self, waveform, t0=0.0):
        """Run decode on current waveform and return annotations for overlay.

        t0: time (seconds) from the first sample to the origin of the time axis of the plot (the
        trigger): the annotations are on this axis.

        Returns:
            List of (time_us, voltage, label, color) tuples for waveform_plot.
        """
        if self.protocol == "Off" or waveform is None:
            dpg.set_value("decode_result", "")
            dpg.set_value("decode_detail", "")
            return []

        if self.channel not in waveform.raw_data:
            return []

        # Peak detect waveforms: decoded on the mean of the min/max pairs.
        voltage, sr = waveform.analysis_view(self.channel)
        annotations = []

        if self.protocol == "UART":
            annotations = self._decode_uart(voltage, sr, waveform)
        elif self.protocol == "PWM":
            annotations = self._decode_pwm(voltage, sr, waveform)

        return [(t_us - t0*1e6, v, label, color) for t_us, v, label, color in annotations]

    def _decode_uart(self, voltage, sr, waveform):
        from scopetools.decode.uart import decode_uart
        frames = decode_uart(voltage, sr, self.baud)

        if not frames:
            dpg.set_value("decode_result", "No UART frames")
            dpg.set_value("decode_detail", "")
            return []

        text = "".join(f.char if f.framing_ok and f.parity_ok else "?" for f in frames)
        errors = sum(1 for f in frames if not (f.framing_ok and f.parity_ok))
        dpg.set_value("decode_result", f"UART: {len(frames)} bytes" + (f" ({errors} errors)" if errors else ""))
        dpg.set_value("decode_detail", f'"{text}"')

        # Build annotations: one per byte, placed at the byte's timestamp.
        annotations = []
        v_top = float(voltage.max())
        color = (255, 180, 50, 255)
        for f in frames[:20]:  # Max 20 annotations.
            t_us = f.timestamp * 1e6
            label = f"0x{f.byte_value:02X} '{f.char}'" + ("" if f.framing_ok and f.parity_ok else " ERR")
            annotations.append((t_us, v_top, label, color))

        return annotations

    def _decode_pwm(self, voltage, sr, waveform):
        from scopetools.decode.pwm import decode_pwm
        pulses = decode_pwm(voltage, sr)

        if not pulses:
            dpg.set_value("decode_result", "No PWM pulses")
            dpg.set_value("decode_detail", "")
            return []

        from scopetools.decode.pwm import pwm_summary
        avg_freq, avg_duty = pwm_summary(pulses)
        dpg.set_value("decode_result",
                       f"PWM: {len(pulses)} cycles")
        dpg.set_value("decode_detail",
                       f"f={avg_freq:.0f}Hz duty={avg_duty:.1f}%")

        annotations = []
        v_top = float(voltage.max())
        color = (80, 220, 255, 255)
        for p in pulses[:20]:
            t_us = p.timestamp * 1e6
            label = f"{p.duty_cycle:.0f}%"
            annotations.append((t_us, v_top, label, color))

        return annotations
