#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np

# NumPy Export -------------------------------------------------------------------------------------

def export_numpy(waveform, path):
    """Export waveform data to NumPy .npz format.

    The archive contains:
        time:          Time axis array (seconds).
        ch<N>:         Voltage data for each channel.
        ch<N>_raw:     Raw data (signed codes) of each channel.
        sample_rate:   Sample rate (scalar).
        channel_info:  Structured metadata string.
    """
    data = {
        "time": waveform.time_axis,
        "sample_rate": np.array(waveform.sample_rate),
    }

    info_lines = []
    for ch in waveform.channel_list:
        ci = waveform.channels[ch]
        data[f"ch{ch}"] = waveform.voltage(ch)
        data[f"ch{ch}_raw"] = waveform.raw_data[ch]
        info_lines.append(
            f"ch{ch}: range={ci.range_v}V coupling={ci.coupling} "
            f"resolution={ci.resolution} bwl={ci.bwl} offset={ci.offset_v}"
        )
    data["channel_info"] = np.array("\n".join(info_lines))
    if waveform.trigger_index is not None:
        data["trigger_index"]    = np.array(waveform.trigger_index)
        data["trigger_fraction"] = np.array(waveform.trigger_fraction)

    np.savez(path, **data)
    print(f"NumPy exported to {path} ({waveform.n_samples} samples)")
