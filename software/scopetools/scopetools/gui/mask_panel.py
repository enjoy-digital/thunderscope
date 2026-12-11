#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

from scopetools.core.mask_test import MaskTester, mask_bounds

# Mask Test Panel ----------------------------------------------------------------------------------

X_UNITS = {"%": None, "ns": 1e-9, "us": 1e-6, "ms": 1e-3}  # "%": of the period of the reference.
Y_UNITS = {"%": None, "mV": 1e-3, "V": 1.0}                # "%": of its peak-to-peak amplitude.

def _fmt_time(t):
    a = abs(t)
    if a >= 1.0:  return f"{t:.4g}s"
    if a >= 1e-3: return f"{t*1e3:.4g}ms"
    if a >= 1e-6: return f"{t*1e6:.4g}us"
    return f"{t*1e9:.4g}ns"

def _fmt_volt(v):
    return f"{v:.3f}V" if abs(v) >= 1.0 else f"{v*1e3:.1f}mV"


class MaskPanel:
    """Pass/fail test against a mask built from a reference waveform, with X/Y tolerances.

    The counters are over the waveforms given to update(): the application must call it for every
    waveform, whatever the visible tab. The envelope is drawn by the application (envelope(),
    bounds()), which also reads stop_requested after update() to stop the acquisition."""
    def __init__(self, channel_colors):
        self.channel_colors = channel_colors
        self.tester  = MaskTester()
        self.enabled = False
        self.channel = 0
        self.x_tol, self.x_unit = 2.0, "%"
        self.y_tol, self.y_unit = 10.0, "%"
        self._last      = None  # Last waveform seen (the reference when "Set ref" is pressed).
        self._reference = None  # Reference of the mask (kept to rebuild it when a tolerance changes).

    def create(self, width=440, height=130):
        with dpg.child_window(width=width, height=height):
            with dpg.group(horizontal=True):
                dpg.add_text("Mask", color=(100, 180, 255))
                dpg.add_checkbox(label="On", tag="mask_enable", callback=self._on_enable)
                dpg.add_combo(["CH1", "CH2", "CH3", "CH4"], default_value="CH1", tag="mask_ch",
                    callback=self._on_ch, width=55)
                b = dpg.add_button(label="Set ref", tag="mask_set", callback=self._on_set, width=60)
                with dpg.tooltip(b):
                    dpg.add_text("Builds the mask from the current waveform (the golden one)\nand clears the counters")
                b = dpg.add_button(label="Reset", tag="mask_reset", callback=self._on_reset, width=45)
                with dpg.tooltip(b):
                    dpg.add_text("Clears the counters")
                c = dpg.add_checkbox(label="Stop on fail", tag="mask_stop", callback=self._on_stop)
                with dpg.tooltip(c):
                    dpg.add_text("Stops the acquisition on the first waveform outside the mask")
            dpg.add_separator()
            with dpg.group(horizontal=True):
                dpg.add_text("X +/-")
                i = dpg.add_input_float(default_value=self.x_tol, tag="mask_x_tol", callback=self._on_tolerance,
                    on_enter=True, width=70, step=0, min_value=0.0, min_clamped=True, format="%.4g")
                with dpg.tooltip(i):
                    dpg.add_text("Time tolerance: the envelope is the max/min of the reference\nover +/- this time (%: of its period)")
                dpg.add_combo(list(X_UNITS), default_value=self.x_unit, tag="mask_x_unit",
                    callback=self._on_tolerance, width=45)
                dpg.add_text(" Y +/-")
                i = dpg.add_input_float(default_value=self.y_tol, tag="mask_y_tol", callback=self._on_tolerance,
                    on_enter=True, width=70, step=0, min_value=0.0, min_clamped=True, format="%.4g")
                with dpg.tooltip(i):
                    dpg.add_text("Voltage tolerance added above/below (%: of the peak-to-peak\namplitude of the reference)")
                dpg.add_combo(list(Y_UNITS), default_value=self.y_unit, tag="mask_y_unit",
                    callback=self._on_tolerance, width=45)
            with dpg.group(horizontal=True):
                dpg.add_text("----", tag="mask_verdict", color=(150, 150, 150))
                dpg.add_text("No mask: press Set ref on a good waveform", tag="mask_counts", color=(200, 200, 200))
            dpg.add_text("", tag="mask_detail", color=(150, 150, 150))

    # Callbacks.

    def _on_enable(self, sender, value):
        self.enabled = bool(value)
        self.tester.reset()
        self._show()

    def _on_ch(self, sender, value):
        self.channel = int(value[2]) - 1

    def _on_stop(self, sender, value):
        self.tester.stop_on_fail = bool(value)

    def _on_reset(self):
        self.reset()

    def _on_set(self):
        self.set_reference(self._last)

    def _on_tolerance(self):
        self.x_tol, self.x_unit = max(dpg.get_value("mask_x_tol"), 0.0), dpg.get_value("mask_x_unit")
        self.y_tol, self.y_unit = max(dpg.get_value("mask_y_tol"), 0.0), dpg.get_value("mask_y_unit")
        if self._reference is not None:
            self.set_reference(self._reference)

    # Interface.

    def set_reference(self, waveform):
        """Builds the mask from a waveform with the tolerances of the panel. Returns True when done."""
        try:
            x_scale, y_scale = X_UNITS[self.x_unit], Y_UNITS[self.y_unit]
            self.tester.set_reference(waveform, self.channel,
                x_tol=self.x_tol*(x_scale or 1.0), x_unit="%" if x_scale is None else "s",
                y_tol=self.y_tol*(y_scale or 1.0), y_unit="%" if y_scale is None else "V")
        except ValueError as e:
            self.tester.set_mask(None)
            self._reference = None
            self._show(error=str(e))
            return False
        self._reference = waveform
        self._show()
        return True

    def reset(self):
        """Clears the counters (the mask is kept)."""
        self.tester.reset()
        self._show()

    @property
    def stop_requested(self):
        """True when "Stop on fail" is set and the last waveform given to update() failed."""
        return self.enabled and self.tester.stop_requested

    def envelope(self):
        """Mask for an overlay: (time_s, upper_v, lower_v), time from the trigger (from the first
        sample when the reference was not triggered). None when disabled or without mask."""
        mask = self.tester.mask
        if not self.enabled or mask is None:
            return None
        return mask.time_s, mask.upper, mask.lower

    def bounds(self, waveform):
        """Mask on the samples of a waveform, for WaveformPlot.update_mask(waveform, *bounds):
        (upper_v, lower_v) with NaN where not covered, (None, None) when there is nothing to draw."""
        if not self.enabled or self.tester.mask is None:
            return None, None
        bounds = mask_bounds(self.tester.mask, waveform)
        return bounds if bounds is not None else (None, None)

    def update(self, waveform):
        if waveform is None:
            return
        self._last = waveform
        if not self.enabled or self.tester.mask is None:
            return
        self.tester.test(waveform)
        self._show()

    def _show(self, error=None):
        t, mask = self.tester, self.tester.mask
        if error is not None or mask is None:
            dpg.set_value("mask_verdict", "----")
            dpg.configure_item("mask_verdict", color=(150, 150, 150))
            dpg.set_value("mask_counts", error if error else "No mask: press Set ref on a good waveform")
            dpg.set_value("mask_detail", "")
            return
        r = t.last_result
        if r is None or not self.enabled:
            verdict, color = "READY", (150, 150, 150)
        elif not r.tested:
            verdict, color = "SKIP", (255, 200, 80)
        elif r.passed:
            verdict, color = "PASS", (80, 255, 80)
        else:
            verdict, color = "FAIL", (255, 60, 60)
        dpg.set_value("mask_verdict", verdict)
        dpg.configure_item("mask_verdict", color=color)
        dpg.set_value("mask_counts", f"Pass {t.passed}  Fail {t.failed} ({100.0*t.failure_rate:.3g}%)  of {t.total}"
            + (f"  skipped {t.skipped}" if t.skipped else ""))
        if r is not None and not r.tested:
            detail = f"Not tested: {r.reason}"
        elif r is not None and not r.passed:
            detail = (f"{r.n_violations} pts out, first at {_fmt_time(r.first_violation_time_s)}, "
                f"worst {_fmt_volt(r.worst_excess_v)}")
        elif t.first_failure is not None:
            f = t.first_failure
            detail = f"First fail: #{t.first_failure_number} at {_fmt_time(f.first_violation_time_s)}"
        else:
            detail = (f"Mask CH{mask.channel + 1}: +/-{_fmt_time(mask.x_tol_s)}, +/-{_fmt_volt(mask.y_tol_v)}"
                + ("" if mask.triggered else ", not triggered") + (", reference clipped" if mask.clipped else ""))
        dpg.set_value("mask_detail", detail)

    # State (presets/session): the settings, not the mask.

    def get_state(self):
        return {"channel": self.channel, "x_tol": self.x_tol, "x_unit": self.x_unit, "y_tol": self.y_tol,
            "y_unit": self.y_unit, "stop_on_fail": self.tester.stop_on_fail}

    def set_state(self, state):
        self.channel = min(max(int(state.get("channel", self.channel)), 0), 3)
        self.x_tol   = max(float(state.get("x_tol", self.x_tol)), 0.0)
        self.y_tol   = max(float(state.get("y_tol", self.y_tol)), 0.0)
        self.x_unit  = state.get("x_unit", self.x_unit) if state.get("x_unit", self.x_unit) in X_UNITS else "%"
        self.y_unit  = state.get("y_unit", self.y_unit) if state.get("y_unit", self.y_unit) in Y_UNITS else "%"
        self.tester.stop_on_fail = bool(state.get("stop_on_fail", self.tester.stop_on_fail))
        dpg.set_value("mask_ch",     f"CH{self.channel + 1}")
        dpg.set_value("mask_x_tol",  self.x_tol)
        dpg.set_value("mask_x_unit", self.x_unit)
        dpg.set_value("mask_y_tol",  self.y_tol)
        dpg.set_value("mask_y_unit", self.y_unit)
        dpg.set_value("mask_stop",   self.tester.stop_on_fail)
