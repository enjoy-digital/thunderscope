#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import re
import numpy as np

from scopetools.core.waveform import Waveform, ChannelInfo

# NumPy Import -------------------------------------------------------------------------------------

def load_numpy(path):
    """Load a Waveform from a .npz file previously exported by export_numpy.

    Returns:
        Waveform object reconstructed from the archive.
    """
    data = np.load(path, allow_pickle=True)

    sample_rate = float(data["sample_rate"])

    # Parse channel info metadata.
    channel_info_str = str(data["channel_info"]) if "channel_info" in data else ""
    ch_infos = {}
    raw_data = {}

    # Discover channels from keys like "ch0_raw", "ch1_raw", etc.
    for key in data.files:
        m = re.match(r"ch(\d+)_raw", key)
        if m:
            ch = int(m.group(1))
            raw_data[ch] = data[key]

            # Try to parse channel info from metadata string.
            info = _parse_channel_info(channel_info_str, ch)
            ch_infos[ch] = info

    # Fallback: if no _raw keys, try voltage keys and reverse-engineer raw.
    if not raw_data:
        for key in data.files:
            m = re.match(r"ch(\d+)$", key)
            if m:
                ch = int(m.group(1))
                voltage = data[key]
                info = _parse_channel_info(channel_info_str, ch)
                # Reverse: raw = (voltage - offset) / resolution.
                raw_data[ch] = np.clip(np.round((voltage - info.offset_v) / info.resolution), -128, 127).astype(np.int8)
                ch_infos[ch] = info

    return Waveform(
        channels=ch_infos,
        raw_data=raw_data,
        sample_rate=sample_rate,
        trigger_index=int(data["trigger_index"]) if "trigger_index" in data.files else None,
        trigger_fraction=float(data["trigger_fraction"]) if "trigger_fraction" in data.files else 0.0,
    )


def _parse_channel_info(info_str, ch):
    """Parse a ChannelInfo from the metadata string for a given channel."""
    defaults = ChannelInfo(index=ch)

    for line in info_str.split("\n"):
        if not line.startswith(f"ch{ch}:"):
            continue
        # Parse key=value pairs.
        parts = line.split(": ", 1)
        if len(parts) < 2:
            continue
        params = parts[1]
        for token in params.split():
            if "=" in token:
                k, v = token.split("=", 1)
                v = v.rstrip("V")
                try:
                    if k == "range":
                        defaults.range_v = float(v)
                    elif k == "coupling":
                        defaults.coupling = v
                    elif k == "resolution":
                        defaults.resolution = float(v)
                    elif k == "bwl":
                        defaults.bwl = v
                    elif k == "offset":
                        defaults.offset_v = float(v)
                except ValueError:
                    pass
        break

    return defaults
