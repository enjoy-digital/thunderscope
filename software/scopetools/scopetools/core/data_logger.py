#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import os
import time
import csv

# Data Logger --------------------------------------------------------------------------------------

class DataLogger:
    """Continuous data logging: saves measurements from each capture to CSV.

    Each row: timestamp, capture#, then selected measurements per channel.
    """
    def __init__(self):
        self.enabled = False
        self.filepath = "scope_log.csv"
        self.parameters = ["Vpp", "Freq"]
        self.channels = [0]
        self._file = None
        self._writer = None
        self._count = 0

    def start(self, filepath=None, parameters=None, channels=None):
        self.stop()
        if filepath: self.filepath = filepath
        if parameters: self.parameters = parameters
        if channels: self.channels = channels
        self._file = open(self.filepath, "w", newline="")
        self._writer = csv.writer(self._file)
        # Header.
        header = ["Timestamp", "Capture"]
        for ch in self.channels:
            for p in self.parameters:
                header.append(f"CH{ch}_{p}")
        self._writer.writerow(header)
        self._count = 0
        self.enabled = True

    def stop(self):
        self.enabled = False
        if self._file:
            self._file.close()
            self._file = None
            self._writer = None

    def log(self, waveform):
        if not self.enabled or self._writer is None or waveform is None:
            return
        self._count += 1
        row = [f"{time.time():.3f}", self._count]
        for ch in self.channels:
            if ch in waveform.raw_data:
                m = waveform.measure(ch)
                for p in self.parameters:
                    row.append(f"{m.get(p, 0):.6g}")
            else:
                for p in self.parameters:
                    row.append("")
        self._writer.writerow(row)
        if self._count % 10 == 0:
            self._file.flush()

    @property
    def count(self):
        return self._count
