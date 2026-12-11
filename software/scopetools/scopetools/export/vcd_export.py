#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import math

# VCD Export ---------------------------------------------------------------------------------------

def export_vcd(waveform, path):
    """Export waveform data to Value Change Dump (.vcd) format.

    Each channel is represented as an 8-bit signal (raw ADC values).
    Compatible with GTKWave and other VCD viewers.
    """
    channels = waveform.channel_list
    timescale_ps = int(1e12 / waveform.sample_rate)

    # Map channels to VCD identifiers.
    ids = {ch: chr(ord("!") + i) for i, ch in enumerate(channels)}

    with open(path, "w") as f:
        # Header.
        f.write("$date today $end\n")
        f.write("$version 360nosc0pe scope export $end\n")
        f.write(f"$timescale {timescale_ps}ps $end\n")
        f.write("$scope module scope $end\n")
        for ch in channels:
            f.write(f"$var wire 8 {ids[ch]} CH{ch} [7:0] $end\n")
        f.write("$upscope $end\n")
        f.write("$enddefinitions $end\n")

        # Initial values.
        f.write("#0\n")
        for ch in channels:
            val = waveform.raw_data[ch][0]
            f.write(f"b{val:08b} {ids[ch]}\n")

        # Data - only write on value changes.
        prev = {ch: waveform.raw_data[ch][0] for ch in channels}
        for i in range(1, waveform.n_samples):
            changed = False
            for ch in channels:
                val = waveform.raw_data[ch][i]
                if val != prev[ch]:
                    if not changed:
                        f.write(f"#{i}\n")
                        changed = True
                    f.write(f"b{val:08b} {ids[ch]}\n")
                    prev[ch] = val

    print(f"VCD exported to {path} ({waveform.n_samples} samples, {len(channels)} channels)")
