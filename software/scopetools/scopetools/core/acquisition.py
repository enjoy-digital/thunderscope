#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np

# Acquisition Modes --------------------------------------------------------------------------------

class AcquisitionProcessor:
    """Processes waveform data according to the selected acquisition mode.

    Modes:
        Normal:    Pass-through (no processing).
        Average:   Running average over N captures (reduces noise).
        Peak:      Track min/max envelope over captures.
        High Res:  Box-car average adjacent samples (reduces noise + bandwidth).
    """
    AVERAGE_COUNTS = [2, 4, 8, 16, 32, 64, 128, 256]

    def __init__(self):
        self.mode = "normal"  # "normal", "average", "peak", "hires"
        self.average_count = 16
        self._avg_accum = {}   # {ch: np.ndarray float64}
        self._avg_n = 0
        self._peak_min = {}    # {ch: np.ndarray uint8}
        self._peak_max = {}    # {ch: np.ndarray uint8}

    def reset(self):
        """Clear accumulation buffers."""
        self._avg_accum.clear()
        self._avg_n = 0
        self._peak_min.clear()
        self._peak_max.clear()

    def process(self, waveform):
        """Process waveform according to current mode.

        Returns a new Waveform with processed raw_data.
        """
        if self.mode == "normal":
            return waveform

        elif self.mode == "average":
            return self._process_average(waveform)

        elif self.mode == "peak":
            return self._process_peak(waveform)

        elif self.mode == "hires":
            return self._process_hires(waveform)

        return waveform

    def _process_average(self, waveform):
        """Running average: accumulate and divide."""
        from scopetools.core.waveform import Waveform

        new_raw = {}
        for ch, data in waveform.raw_data.items():
            fdata = data.astype(np.float64)
            if ch not in self._avg_accum or len(self._avg_accum[ch]) != len(fdata):
                self._avg_accum[ch] = fdata
                self._avg_n = 1
            else:
                self._avg_accum[ch] += fdata
                self._avg_n = min(self._avg_n + 1, self.average_count)
                if self._avg_n >= self.average_count:
                    # Exponential moving average to avoid saturation.
                    alpha = 1.0 / self.average_count
                    self._avg_accum[ch] = self._avg_accum[ch] * (1 - alpha) + fdata * alpha
                    new_raw[ch] = np.clip(self._avg_accum[ch], 0, 255).astype(np.uint8)
                    continue
            # Still accumulating.
            avg = self._avg_accum[ch] / self._avg_n
            new_raw[ch] = np.clip(avg, 0, 255).astype(np.uint8)

        return Waveform(
            channels=waveform.channels,
            raw_data=new_raw,
            sample_rate=waveform.sample_rate,
            timestamp=waveform.timestamp,
        )

    def _process_peak(self, waveform):
        """Peak detect: track min/max envelope."""
        from scopetools.core.waveform import Waveform

        new_raw = {}
        for ch, data in waveform.raw_data.items():
            if ch not in self._peak_min or len(self._peak_min[ch]) != len(data):
                self._peak_min[ch] = data.copy()
                self._peak_max[ch] = data.copy()
            else:
                self._peak_min[ch] = np.minimum(self._peak_min[ch], data)
                self._peak_max[ch] = np.maximum(self._peak_max[ch], data)
            # Display as the max envelope (could also interleave min/max).
            new_raw[ch] = self._peak_max[ch]

        return Waveform(
            channels=waveform.channels,
            raw_data=new_raw,
            sample_rate=waveform.sample_rate,
            timestamp=waveform.timestamp,
        )

    def _process_hires(self, waveform):
        """High resolution: box-car average of adjacent samples."""
        from scopetools.core.waveform import Waveform

        new_raw = {}
        kernel_size = 4  # Average 4 adjacent samples.
        kernel = np.ones(kernel_size) / kernel_size

        for ch, data in waveform.raw_data.items():
            smoothed = np.convolve(data.astype(np.float64), kernel, mode="same")
            new_raw[ch] = np.clip(smoothed, 0, 255).astype(np.uint8)

        return Waveform(
            channels=waveform.channels,
            raw_data=new_raw,
            sample_rate=waveform.sample_rate,
            timestamp=waveform.timestamp,
        )
