#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import csv

# CSV Export ---------------------------------------------------------------------------------------

def export_csv(waveform, path):
    """Export waveform data to CSV with metadata header.

    Format:
        # Thunderscope Waveform Export
        # Sample Rate: 1000000000.0 Sa/s
        # CH0: range=10.0V coupling=dc
        Time, CH0, CH1, ...
        0.000000000000000, 0.123456, ...
    """
    channels = waveform.channel_list
    time_axis = waveform.time_axis

    with open(path, "w", newline="") as f:
        # Metadata header.
        f.write("# Thunderscope Waveform Export\n")
        f.write(f"# Sample Rate: {waveform.sample_rate} Sa/s\n")
        f.write(f"# Samples: {waveform.n_samples}\n")
        for ch in channels:
            info = waveform.channels[ch]
            f.write(f"# CH{ch}: range={info.range_v}V coupling={info.coupling} bwl={info.bwl}\n")

        # Data.
        writer = csv.writer(f)
        header = ["Time"] + [f"CH{ch}" for ch in channels]
        writer.writerow(header)
        for i in range(waveform.n_samples):
            row = [f"{time_axis[i]:.15e}"]
            for ch in channels:
                voltage = waveform.voltage(ch)
                row.append(f"{voltage[i]:.6f}")
            writer.writerow(row)

    print(f"CSV exported to {path} ({waveform.n_samples} samples, {len(channels)} channels)")
