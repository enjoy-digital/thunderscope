#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import time

import dearpygui.dearpygui as dpg

from scopetools.core.correlation import correlate_waveform, CorrelationResult

# Correlation Panel --------------------------------------------------------------------------------

CHANNELS = ["CH1", "CH2", "CH3", "CH4"]

def _time(t):
    for scale, unit in ((1.0, "s"), (1e-3, "ms"), (1e-6, "us"), (1e-9, "ns")):
        if abs(t) >= scale:
            return f"{t/scale:.4g} {unit}"
    return f"{t*1e12:.4g} ps"


def _frequency(f):
    for scale, unit in ((1e9, "GHz"), (1e6, "MHz"), (1e3, "kHz")):
        if abs(f) >= scale:
            return f"{f/scale:.5g} {unit}"
    return f"{f:.5g} Hz"


class Throttle:
    """Rate of a computation done in the GUI thread: at most `rate` per second, and at most `duty` of
    the time."""
    def __init__(self, rate=10.0, duty=0.2):
        self.rate, self.duty = rate, duty
        self._next = 0.0

    def ready(self):
        return time.monotonic() >= self._next

    def done(self, start):
        now = time.monotonic()
        self._next = now + max(1.0/self.rate, (now - start)*(1.0/self.duty - 1.0))

    def reset(self):
        self._next = 0.0


class CorrelationPanel:
    """Delay and phase of a channel on another one (cross-correlation), correlation coefficient."""
    def __init__(self, channel_colors=None):
        self.channel_colors = channel_colors
        self.enabled   = False
        self.channel_a = 0
        self.channel_b = 1
        self.result    = CorrelationResult()
        self.throttle  = Throttle()
        self._waveform = None

    def create(self, width=300, height=130):
        with dpg.child_window(width=width, height=height):
            with dpg.group(horizontal=True):
                dpg.add_text("Correlation", color=(100, 180, 255))
                dpg.add_checkbox(label="On", tag="correlation_enable", callback=self._on_enable)
                dpg.add_combo(CHANNELS, default_value="CH1", tag="correlation_a", callback=self._on_channel, width=55)
                dpg.add_text(">")
                c = dpg.add_combo(CHANNELS, default_value="CH2", tag="correlation_b", callback=self._on_channel, width=55)
                with dpg.tooltip(c):
                    dpg.add_text("Delay and phase of this channel on the first one\n(positive when it is late).")
            dpg.add_separator()
            t = dpg.add_text("Delay: ---", tag="correlation_delay", color=(255, 255, 80))
            with dpg.tooltip(t):
                dpg.add_text("Maximum of the cross-correlation, to a fraction of a sample.\n"
                             "Periodic signals: the delay closest to zero (within half a period).")
            dpg.add_text("Phase: ---", tag="correlation_phase", color=(200, 200, 200))
            t = dpg.add_text("Corr:  ---", tag="correlation_coefficient", color=(140, 140, 140))
            with dpg.tooltip(t):
                dpg.add_text("Correlation coefficient of the two channels as captured (-1..1),\n"
                             "and once the delay is removed.")

    # Callbacks.

    def _on_enable(self, sender, value):
        self.enabled = bool(value)
        self._refresh()

    def _on_channel(self, sender=None, value=None):
        self.channel_a = int(dpg.get_value("correlation_a")[2]) - 1
        self.channel_b = int(dpg.get_value("correlation_b")[2]) - 1
        self._refresh()

    def _refresh(self):
        """Settings changed: measure the last waveform again (the acquisition can be stopped)."""
        if self._waveform is not None:
            self.update(self._waveform, force=True)

    # Display.

    def update(self, waveform, force=False):
        """Measure and display (at most 10 times per second unless force)."""
        if waveform is None:
            return
        self._waveform = waveform
        if not self.enabled or not (force or self.throttle.ready()):
            return
        start = time.monotonic()
        try:
            self.result = correlate_waveform(waveform, self.channel_a, self.channel_b)
        except Exception as e:  # (Never to the application.)
            self.result = CorrelationResult(reason=str(e))
        self._show(self.result, waveform.sample_rate)
        self.throttle.done(start)

    def _show(self, r, sample_rate):
        if not r.valid:
            dpg.set_value("correlation_delay", f"Delay: --- ({r.reason})")
            dpg.set_value("correlation_phase", "Phase: ---")
            dpg.set_value("correlation_coefficient",
                f"Corr:  {r.coefficient:+.3f}" if r.reason == "not correlated" else "Corr:  ---")
            return
        dpg.set_value("correlation_delay", f"Delay: {_time(r.delay_s)} ({r.delay_samples:+.2f} Sa)")
        dpg.set_value("correlation_phase",
            f"Phase: {r.phase_deg:+.1f} deg at {_frequency(r.frequency_hz)}" if r.frequency_hz > 0 else "Phase: ---")
        dpg.set_value("correlation_coefficient", f"Corr:  {r.coefficient:+.3f} ({r.peak:.3f} at the delay)")

    # State (presets/session).

    def get_state(self):
        return {"enabled": self.enabled, "a": self.channel_a, "b": self.channel_b}

    def set_state(self, state):
        self.enabled = bool(state.get("enabled", self.enabled))
        a, b = state.get("a", self.channel_a), state.get("b", self.channel_b)
        self.channel_a = int(a) if a in (0, 1, 2, 3) else 0
        self.channel_b = int(b) if b in (0, 1, 2, 3) else 1
        dpg.set_value("correlation_enable", self.enabled)
        dpg.set_value("correlation_a", f"CH{self.channel_a + 1}")
        dpg.set_value("correlation_b", f"CH{self.channel_b + 1}")
        self.throttle.reset()
