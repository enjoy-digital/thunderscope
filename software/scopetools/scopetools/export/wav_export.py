#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import wave
import struct

import numpy as np

# WAV Export ---------------------------------------------------------------------------------------

def export_wav(waveform, path):
    """Export waveform data to WAV audio format.

    Each scope channel maps to a WAV audio channel.
    The data is converted to 16-bit PCM (channel range = PCM full-scale).
    The sample rate is preserved (may be very high for scope data;
    use downsampling to bring it into audio range if needed).

    Note: WAV sample rate is stored as integer and capped at 4 GHz.
    """
    channels = waveform.channel_list
    n_channels = len(channels)
    n_samples = waveform.n_samples
    sample_rate = min(int(waveform.sample_rate), 4_000_000_000)

    with wave.open(path, "w") as wf:
        wf.setnchannels(n_channels)
        wf.setsampwidth(2)  # 16-bit PCM.
        wf.setframerate(sample_rate)

        # Interleave channels; full-scale of the channel range -> full-scale of the 16-bit PCM.
        frames = np.zeros((n_samples, n_channels), dtype=np.int16)
        for i, ch in enumerate(channels):
            info = waveform.channels[ch]
            norm = (waveform.voltage(ch) - info.offset_v) / (info.range_v / 2)
            frames[:len(norm), i] = np.clip(np.round(norm * 32767), -32768, 32767)

        wf.writeframes(frames.tobytes())

    print(f"WAV exported to {path} ({n_samples} samples, {n_channels} channels, {sample_rate} Hz)")
