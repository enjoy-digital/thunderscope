#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import time
from dataclasses import dataclass, field

import numpy as np

# Channel Info -------------------------------------------------------------------------------------

@dataclass
class ChannelInfo:
    """Per-channel configuration snapshot at capture time."""
    index:      int
    coupling:   str   = "dc"    # "ac" or "dc"
    range_v:    float = 10.0    # Full-scale voltage range
    resolution: float = 10/256  # Volts per ADC count
    bwl:        str   = "full"  # "full" or "20mhz"
    offset_v:   float = 0.0     # Voltage offset

# Waveform -----------------------------------------------------------------------------------------

@dataclass
class Waveform:
    """Universal waveform data container.

    Holds raw ADC data (uint8) for one or more channels along with
    channel configuration and timing information.
    """
    channels:    dict             # {ch_index: ChannelInfo}
    raw_data:    dict             # {ch_index: np.ndarray (uint8)}
    sample_rate: float = 1e9     # Sa/s
    timestamp:   float = field(default_factory=time.time)

    @property
    def n_samples(self):
        """Number of samples (from longest channel)."""
        if not self.raw_data:
            return 0
        return max(len(d) for d in self.raw_data.values())

    @property
    def duration(self):
        """Capture duration in seconds."""
        return self.n_samples / self.sample_rate

    @property
    def time_axis(self):
        """Time array in seconds."""
        return np.arange(self.n_samples) / self.sample_rate

    def voltage(self, ch):
        """Convert raw ADC data to voltage for a given channel."""
        info = self.channels[ch]
        raw  = self.raw_data[ch].astype(np.float64)
        return (raw - 128) * info.resolution + info.offset_v

    @property
    def channel_list(self):
        """Sorted list of channel indices."""
        return sorted(self.channels.keys())

    def __repr__(self):
        chs = ", ".join(f"CH{c}" for c in self.channel_list)
        return (
            f"Waveform({chs}, "
            f"{self.n_samples} samples, "
            f"{self.sample_rate/1e6:.1f} MSa/s, "
            f"{self.duration*1e6:.1f} us)"
        )
