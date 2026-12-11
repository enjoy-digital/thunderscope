#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import time

import numpy as np
import dearpygui.dearpygui as dpg

from scopetools.core.spectrogram import spectrogram_waveform, FFT_SIZES

# Spectrogram Plot ---------------------------------------------------------------------------------
#
# Spectrum against the time inside the displayed capture (short-time Fourier transform), drawn as an
# image whose axes are the time of the time view and the frequency. The image is a texture of fixed
# size: the cost of a frame does not depend on the length of the record.

TEXTURE_W = 512  # Time.
TEXTURE_H = 256  # Frequency.
RANGES_DB = ["40", "60", "80", "100"]

# Viridis (dark blue to yellow, uniform in lightness: a level reads the same everywhere on the scale).
COLORMAP = [
    (68, 1, 84), (71, 44, 122), (59, 81, 139), (44, 113, 142), (33, 144, 141),
    (39, 173, 129), (92, 200, 99), (170, 220, 50), (253, 231, 37),
]

def _lut(n=256):
    """Colors of the map as [n, 4] float32 (RGBA, 0..1)."""
    anchors = np.array(COLORMAP, dtype=np.float64)/255.0
    x       = np.linspace(0.0, 1.0, n)
    xp      = np.linspace(0.0, 1.0, len(anchors))
    lut     = np.ones((n, 4), dtype=np.float32)
    for i in range(3):
        lut[:, i] = np.interp(x, xp, anchors[:, i])
    return lut


def _scale(value, units):
    """(factor, unit) to display a value with a prefix."""
    for factor, unit in units:
        if abs(value)*factor >= 1.0:
            return factor, unit
    return units[-1]


TIME_UNITS = ((1.0, "s"), (1e3, "ms"), (1e6, "us"), (1e9, "ns"))
FREQ_UNITS = ((1e-9, "GHz"), (1e-6, "MHz"), (1e-3, "kHz"), (1.0, "Hz"))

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


class SpectrogramPlot:
    """Spectrogram of a channel: frequency content against the time inside the capture."""
    def __init__(self, channel_colors):
        self.channel_colors = channel_colors
        self.channel   = 0
        self.fft_size  = None   # None: automatic.
        self.range_db  = 80.0
        self.result    = None   # Last core.spectrogram.Spectrogram displayed.
        self.throttle  = Throttle()
        self._lut      = _lut()
        # Pixels of the texture (RGBA float32, first row at the top). Dear PyGui reads this buffer
        # without copying it: it is kept here and written in place.
        self.pixels    = np.empty((TEXTURE_H, TEXTURE_W, 4), dtype=np.float32)
        self.pixels[:] = self._lut[0]
        self._waveform = None
        self._t0       = None
        self._extent   = None

    def create(self, height=560):
        with dpg.group():
            with dpg.group(horizontal=True):
                dpg.add_text("Channel:")
                dpg.add_combo(["CH1", "CH2", "CH3", "CH4"], default_value="CH1", tag="spectrogram_channel",
                    callback=self._on_channel, width=60)
                dpg.add_spacer(width=8)
                dpg.add_text("FFT:")
                c = dpg.add_combo(["Auto"] + [str(s) for s in FFT_SIZES], default_value="Auto",
                    tag="spectrogram_fft_size", callback=self._on_fft_size, width=70)
                with dpg.tooltip(c):
                    dpg.add_text("Samples per spectrum.\nLarger: finer in frequency, coarser in time.")
                dpg.add_spacer(width=8)
                dpg.add_text("Range (dB):")
                dpg.add_combo(RANGES_DB, default_value="80", tag="spectrogram_range",
                    callback=self._on_range, width=55)
                dpg.add_spacer(width=10)
                dpg.add_text("", tag="spectrogram_info", color=(140, 140, 140))

            with dpg.texture_registry():
                dpg.add_raw_texture(TEXTURE_W, TEXTURE_H, self.pixels.reshape(-1), format=dpg.mvFormat_Float_rgba,
                    tag="spectrogram_texture")
            with dpg.colormap_registry():
                dpg.add_colormap([list(c) + [255] for c in COLORMAP], qualitative=False, tag="spectrogram_colormap")

            with dpg.theme() as theme:
                with dpg.theme_component(dpg.mvPlot):
                    dpg.add_theme_color(dpg.mvPlotCol_PlotBg, (8, 8, 12), category=dpg.mvThemeCat_Plots)

            with dpg.group(horizontal=True):
                with dpg.plot(tag="spectrogram_plot", height=height - 30, width=-90, no_title=True):
                    dpg.bind_item_theme("spectrogram_plot", theme)
                    dpg.add_plot_axis(dpg.mvXAxis, label="Time (s)", tag="spectrogram_x_axis")
                    dpg.add_plot_axis(dpg.mvYAxis, label="Frequency (Hz)", tag="spectrogram_y_axis")
                    dpg.add_image_series("spectrogram_texture", (0.0, 0.0), (1.0, 1.0),
                        parent="spectrogram_y_axis", tag="spectrogram_image")
                dpg.add_colormap_scale(tag="spectrogram_scale", min_scale=-self.range_db, max_scale=0.0,
                    colormap="spectrogram_colormap", height=height - 30, width=80, label="dBV")

    # Callbacks.

    def _on_channel(self, sender, value):
        self.channel = int(value[2]) - 1
        self._refresh()

    def _on_fft_size(self, sender, value):
        self.fft_size = None if value == "Auto" else int(value)
        self._refresh()

    def _on_range(self, sender, value):
        self.range_db = float(value)
        self._refresh()

    def _refresh(self):
        """Settings changed: compute the last waveform again (the acquisition can be stopped)."""
        if self._waveform is not None:
            self.update(self._waveform, t0=self._t0, force=True)

    # Display.

    def update(self, waveform, t0=None, force=False):
        """Compute and display (at most 10 times per second unless force).

        t0: time of the origin of the time axis from the first sample, in seconds (as for the time
        view); None: the trigger of the waveform, else its first sample.
        """
        if waveform is None:
            return
        self._waveform, self._t0 = waveform, t0
        if not (force or self.throttle.ready()):
            return
        start = time.monotonic()
        try:
            self._show(waveform, t0)
        except Exception as e:  # (Never to the application.)
            dpg.set_value("spectrogram_info", f"CH{self.channel + 1}: {e}")
        self.throttle.done(start)

    def _show(self, waveform, t0):
        s = spectrogram_waveform(waveform, self.channel, self.fft_size, max_columns=TEXTURE_W, max_rows=TEXTURE_H)
        self.result = s
        if s is None:
            reason = ("off" if self.channel not in waveform.raw_data else
                "not on peak-detect data" if waveform.mode == "peak" else "not enough samples")
            dpg.set_value("spectrogram_info", f"CH{self.channel + 1}: {reason}")
            return
        if t0 is None:
            t0 = waveform.trigger_time if waveform.trigger_time is not None else 0.0

        # Colors: the top of the scale is the maximum of the image (rounded up to 10dB so that the
        # scale does not move with the noise), over the range chosen.
        rows, columns = s.shape
        top    = 10.0*np.ceil(float(np.max(s.power_db))/10.0)
        bottom = top - self.range_db
        index  = np.clip((s.power_db - bottom)*(255.0/self.range_db), 0, 255).astype(np.uint8)
        # Texture of fixed size (nearest cell); its first row is the top of the image: highest frequency.
        r = (np.arange(TEXTURE_H)*rows//TEXTURE_H)[::-1]
        c = np.arange(TEXTURE_W)*columns//TEXTURE_W
        self.pixels[:] = self._lut[index[r[:, None], c[None, :]]]
        dpg.set_value("spectrogram_texture", self.pixels.reshape(-1))

        t_factor, t_unit = _scale(waveform.duration, TIME_UNITS)
        f_factor, f_unit = _scale(waveform.sample_rate/2, FREQ_UNITS)
        x0, x1 = (s.t_start - t0)*t_factor, (s.t_end - t0)*t_factor
        y0, y1 = s.f_start*f_factor, s.f_end*f_factor
        dpg.configure_item("spectrogram_image", bounds_min=(x0, y0), bounds_max=(x1, y1))
        dpg.configure_item("spectrogram_x_axis", label=f"Time ({t_unit})")
        dpg.configure_item("spectrogram_y_axis", label=f"Frequency ({f_unit})")
        # The axes follow the image when its extent changes (timebase, sample rate, FFT size); in
        # between, the zoom of the user is kept.
        extent = (round(x0, 9), round(x1, 9), round(y0, 9), round(y1, 9), t_unit, f_unit)
        if extent != self._extent:
            self._extent = extent
            dpg.fit_axis_data("spectrogram_x_axis")
            dpg.fit_axis_data("spectrogram_y_axis")
        dpg.configure_item("spectrogram_scale", min_scale=bottom, max_scale=top)

        r_factor, r_unit = _scale(s.resolution_hz, FREQ_UNITS)
        d_factor, d_unit = _scale(s.resolution_s, TIME_UNITS)
        dpg.set_value("spectrogram_info",
            f"FFT {s.fft_size} (Hann, 50% overlap) | resolution {s.resolution_hz*r_factor:.3g} {r_unit}, "
            f"{s.resolution_s*d_factor:.3g} {d_unit}")

    # State (presets/session).

    def get_state(self):
        return {"channel": self.channel, "fft_size": self.fft_size, "range_db": self.range_db}

    def set_state(self, state):
        channel = state.get("channel", self.channel)
        self.channel = int(channel) if channel in (0, 1, 2, 3) else 0
        size = state.get("fft_size", self.fft_size)
        self.fft_size = int(size) if size in FFT_SIZES else None
        range_db = state.get("range_db", self.range_db)
        self.range_db = float(range_db) if str(range_db).replace(".0", "") in RANGES_DB else 80.0
        dpg.set_value("spectrogram_channel",  f"CH{self.channel + 1}")
        dpg.set_value("spectrogram_fft_size", "Auto" if self.fft_size is None else str(self.fft_size))
        dpg.set_value("spectrogram_range",    f"{self.range_db:.0f}")
        self.throttle.reset()
