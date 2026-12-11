#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np

# Acquisition Modes --------------------------------------------------------------------------------

class AcquisitionProcessor:
    """Acquisition mode.

    Modes:
        normal:   Samples of the ADC (decimated by the device).
        peak:     Min/max of each decimation interval, by the device (glitches stay visible).
        hires:    Average of each decimation interval, by the device (more resolution).
        average:  Average of the successive captures, here (needs a stable trigger).
    """
    AVERAGE_COUNTS = [2, 4, 8, 16, 32, 64, 128, 256]

    def __init__(self):
        self.mode = "normal"  # "normal", "average", "peak", "hires"
        self.average_count = 16
        self._avg = {}        # {ch: np.ndarray float64}
        self._avg_n = 0
        self._avg_key = None

    @property
    def device_mode(self):
        """Capture mode to ask the device for."""
        return {"peak": "peak", "hires": "hires"}.get(self.mode, "sample")

    def reset(self):
        """Clear accumulation buffers."""
        self._avg.clear()
        self._avg_n = 0
        self._avg_key = None

    def process(self, waveform):
        """Process waveform according to current mode (returns a new Waveform when it changes)."""
        if self.mode != "average":
            return waveform
        # Restart when the capture settings change.
        key = (waveform.n_samples, waveform.sample_rate, tuple(waveform.channel_list),
            tuple((c.resolution, c.offset_v) for c in waveform.channels.values()))
        if key != self._avg_key:
            self.reset()
            self._avg_key = key
        self._avg_n = min(self._avg_n + 1, self.average_count)
        alpha   = 1.0/self._avg_n # Mean of the first captures, then exponential.
        new_raw = {}
        # The average is no longer ADC codes: the clipping is the one of the last capture.
        clipped = frozenset(ch for ch in waveform.raw_data if waveform.clipped(ch))
        for ch, data in waveform.raw_data.items():
            data = data.astype(np.float64)
            self._avg[ch] = data if ch not in self._avg else self._avg[ch]*(1 - alpha) + data*alpha
            new_raw[ch] = self._avg[ch].copy()
        return waveform.replace(new_raw, clipped_channels=clipped)
