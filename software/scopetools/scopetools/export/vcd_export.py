#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import math

import numpy as np

# VCD Export ---------------------------------------------------------------------------------------

def export_vcd(waveform, path):
    """Export waveform data to Value Change Dump (.vcd) format.

    Each channel is represented as an 8-bit signal (raw ADC values).
    Compatible with GTKWave and other VCD viewers.
    """
    channels = waveform.channel_list
    timescale_ps = max(int(round(1e12 / waveform.sample_rate)), 1)

    # Map channels to VCD identifiers.
    ids = {ch: chr(ord("!") + i) for i, ch in enumerate(channels)}
    volts = {ch: waveform.voltage(ch) for ch in channels}

    with open(path, "w") as f:
        # Header.
        f.write("$date today $end\n")
        f.write("$version scopetools export $end\n")
        f.write(f"$timescale {timescale_ps}ps $end\n")
        f.write("$scope module scope $end\n")
        for ch in channels:
            f.write(f"$var real 64 {ids[ch]} CH{ch + 1} $end\n")
        f.write("$upscope $end\n")
        f.write("$enddefinitions $end\n")

        # Values (volts), only written when they change.
        changes = {}
        for ch in channels:
            v = volts[ch]
            idx = np.concatenate(([0], np.flatnonzero(v[1:] != v[:-1]) + 1)) if len(v) else []
            for i in idx:
                changes.setdefault(int(i), []).append(f"r{v[i]:.6g} {ids[ch]}\n")
        for i in sorted(changes):
            f.write(f"#{i}\n")
            f.writelines(changes[i])

    print(f"VCD exported to {path} ({waveform.n_samples} samples, {len(channels)} channels)")
