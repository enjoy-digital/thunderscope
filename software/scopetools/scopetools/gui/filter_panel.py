#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import dearpygui.dearpygui as dpg

from scopetools.core.filters import DigitalFilter, KINDS

# Filter Panel -------------------------------------------------------------------------------------

KIND_LABELS = {"Low-pass": "lowpass", "High-pass": "highpass", "Band-pass": "bandpass", "Band-stop": "bandstop"}
UNITS       = {"Hz": 1.0, "kHz": 1e3, "MHz": 1e6}
CHANNELS    = ["All", "CH1", "CH2", "CH3", "CH4"]

COLOR_INFO  = (140, 140, 140)
COLOR_ERROR = (255, 110, 90)

def _split(frequency_hz):
    """(value, unit) of a frequency for the input fields."""
    for unit in ("MHz", "kHz"):
        if frequency_hz >= UNITS[unit]:
            return frequency_hz/UNITS[unit], unit
    return frequency_hz, "Hz"


def _hz(frequency_hz):
    value, unit = _split(frequency_hz)
    return f"{value:.4g}{unit}"


class FilterPanel:
    """Digital filter of the displayed waveform (zero-phase FIR: low/high/band-pass, band-stop).

    The application calls apply(waveform) on each waveform before the views and the measurements; the
    panel has nothing to do in update().
    """
    def __init__(self, channel_colors=None, on_changed_callback=None):
        self.channel_colors = channel_colors
        self.on_changed     = on_changed_callback if on_changed_callback else (lambda: None)
        self.filter         = DigitalFilter()
        self._status        = None

    def create(self, width=300, height=130):
        with dpg.child_window(width=width, height=height):
            with dpg.group(horizontal=True):
                dpg.add_text("Filter", color=(100, 180, 255))
                dpg.add_checkbox(label="On", tag="filter_enable", callback=self._on_enable)
                dpg.add_combo(list(KIND_LABELS), default_value="Low-pass", tag="filter_kind",
                    callback=self._on_kind, width=95)
                c = dpg.add_combo(CHANNELS, default_value="All", tag="filter_channel",
                    callback=self._on_channel, width=55)
                with dpg.tooltip(c):
                    dpg.add_text("Channels filtered")
            dpg.add_separator()
            for name, label, tip in (
                ("low",  "Cutoff", "Cutoff frequency (-6dB); low one of a band filter"),
                ("high", "High",   "High cutoff frequency (-6dB) of a band filter")):
                with dpg.group(horizontal=True, tag=f"filter_{name}_group"):
                    i = dpg.add_input_float(tag=f"filter_{name}", default_value=1.0, width=110, step=0,
                        format="%.6g", min_value=0.0, min_clamped=True, on_enter=False,
                        callback=self._on_frequency)
                    dpg.add_combo(list(UNITS), default_value="MHz", tag=f"filter_{name}_unit", width=55,
                        callback=self._on_frequency)
                    dpg.add_text(label)
                    with dpg.tooltip(i):
                        dpg.add_text(tip)
            t = dpg.add_text("", tag="filter_status", color=COLOR_INFO)
            with dpg.tooltip(t):
                dpg.add_text("Zero-phase FIR (Kaiser window), 60dB of attenuation.\n"
                             "Transition: 20% of the cutoff, wider when the record is too short for it.\n"
                             "The ends of the record (half of the taps) are extrapolated.")
        self._refresh_widgets()

    # Callbacks.

    def _on_enable(self, sender, value):
        self.filter.enabled = bool(value)
        if not value:
            self._set_status("")
        self.on_changed()

    def _on_kind(self, sender, value):
        self.filter.kind = KIND_LABELS.get(value, "lowpass")
        self._refresh_widgets()
        self.on_changed()

    def _on_channel(self, sender, value):
        self.filter.channels = None if value == "All" else [int(value[2]) - 1]
        self.on_changed()

    def _on_frequency(self, sender=None, value=None):
        self.filter.cutoff_hz      = dpg.get_value("filter_low")*UNITS[dpg.get_value("filter_low_unit")]
        self.filter.cutoff_high_hz = dpg.get_value("filter_high")*UNITS[dpg.get_value("filter_high_unit")]
        self.on_changed()

    def _refresh_widgets(self):
        f = self.filter
        dpg.set_value("filter_enable",  f.enabled)
        dpg.set_value("filter_kind",    {v: k for k, v in KIND_LABELS.items()}[f.kind])
        dpg.set_value("filter_channel", "All" if not f.channels else f"CH{f.channels[0] + 1}")
        for name, frequency in (("low", f.cutoff_hz), ("high", f.cutoff_high_hz)):
            value, unit = _split(frequency)
            dpg.set_value(f"filter_{name}", value)
            dpg.set_value(f"filter_{name}_unit", unit)
        dpg.configure_item("filter_high_group", show=f.kind in ("bandpass", "bandstop"))

    def _set_status(self, text, error=False):
        if (text, error) != self._status:
            self._status = (text, error)
            dpg.set_value("filter_status", text)
            dpg.configure_item("filter_status", color=COLOR_ERROR if error else COLOR_INFO)

    # Waveform.

    def apply(self, waveform):
        """Filtered copy of the waveform; the same object when the filter is off or cannot be applied
        (the reason is then shown in the panel). Never raises."""
        if not self.filter.enabled or waveform is None:
            return waveform
        try:
            filtered = self.filter.apply(waveform)
            design   = self.filter.design
            self._set_status(f"{design.n_taps} taps, transition {_hz(design.transition_hz)}"
                + (" (widened)" if design.widened else ""))
            return filtered
        except ValueError as e:
            self._set_status(str(e)[:1].upper() + str(e)[1:], error=True)
        except Exception as e:
            self._set_status(f"Filter error: {e}", error=True)
        return waveform

    def update(self, waveform):
        """Nothing to display from the waveform (see apply())."""

    # State (presets/session).

    def get_state(self):
        f = self.filter
        return {"enabled": f.enabled, "kind": f.kind, "cutoff_hz": f.cutoff_hz, "cutoff_high_hz": f.cutoff_high_hz,
            "channel": None if not f.channels else f.channels[0]}

    def set_state(self, state):
        f = self.filter
        f.enabled = bool(state.get("enabled", f.enabled))
        f.kind    = state.get("kind", f.kind) if state.get("kind", f.kind) in KINDS else "lowpass"
        for key in ("cutoff_hz", "cutoff_high_hz"):
            try:
                value = float(state.get(key, getattr(f, key)))
            except (TypeError, ValueError):
                continue
            if value > 0:
                setattr(f, key, value)
        channel = state.get("channel", None if not f.channels else f.channels[0])
        f.channels = [int(channel)] if channel in (0, 1, 2, 3) else None
        self._refresh_widgets()
        if not f.enabled:
            self._set_status("")
