#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Data logger: chosen measurements written to a CSV file at a chosen interval.

    time_iso,elapsed_s,CH1_Vpp_V,CH1_Freq_Hz
    2026-12-11T10:00:00.000+01:00,0.000,1.99218750,10000012.5
    2026-12-11T10:00:01.000+01:00,1.000,1.99218750,10000011.9

Made to run for days: one small append per row, flushed to the system at most FLUSH_INTERVAL seconds
later (a crash of the application loses nothing that was flushed), the waveform is only measured when
a row is due, and a write error stops the logger instead of raising.
"""

import os
import csv
import datetime

from scopetools.core.trending import UNITS, measurement_value

# Data Logger --------------------------------------------------------------------------------------

FLUSH_INTERVAL = 1.0   # Seconds.

def column_name(channel, key):
    """Header of a column: channel as on the front panel (from 1), measurement, unit."""
    unit = {"%": "pct"}.get(UNITS.get(key, ""), UNITS.get(key, ""))
    return f"CH{channel + 1}_{key}_{unit}" if unit else f"CH{channel + 1}_{key}"


def iso_time(t):
    """Local time with its UTC offset, to the millisecond (unambiguous, sorts as text within a zone)."""
    return datetime.datetime.fromtimestamp(t).astimezone().isoformat(timespec="milliseconds")


class DataLogger:
    """Logs measurements of the waveforms to a CSV file.

    Usage: start(path, columns, interval, now), then log(waveform, now) for each waveform, then stop().
    The time is given by the caller (time.time()) so that it can be injected in tests.
    """
    def __init__(self):
        self.path     = None
        self.columns  = []     # [(channel, key), ...]
        self.interval = 1.0    # Seconds between rows (0: every waveform).
        self.rows     = 0      # Rows written since start().
        self.error    = None   # Message of the error that stopped the logger.
        self._file    = None
        self._writer  = None

    @property
    def running(self):
        return self._file is not None

    def start(self, path, columns, interval=1.0, now=0.0):
        """Opens the file and writes the header.

        columns: [(channel, key), ...] with the keys of Waveform.measure().
        An existing file with the same header is continued (restart after a crash); with another
        content it is refused (ValueError) rather than overwritten.
        Raises OSError/ValueError when the file cannot be used.
        """
        self.stop()
        columns = [(int(ch), str(key)) for ch, key in columns]
        if not columns:
            raise ValueError("no measurement to log")
        unknown = [key for _, key in columns if key not in UNITS]
        if unknown:
            raise ValueError(f"unknown measurement: {unknown[0]}")
        header = ["time_iso", "elapsed_s"] + [column_name(ch, key) for ch, key in columns]

        exists = os.path.exists(path) and os.path.getsize(path) > 0
        if exists:
            with open(path, "r", newline="") as f:
                if next(csv.reader(f), None) != header:
                    raise ValueError("file exists with other columns")
        self._file   = open(path, "a", newline="")
        self._writer = csv.writer(self._file)
        try:
            if not exists:
                self._writer.writerow(header)
            self._file.flush()
        except OSError:
            self._close()
            raise
        self.path, self.columns, self.interval = path, columns, max(float(interval), 0.0)
        self.rows, self.error = 0, None
        self._start      = now
        self._next       = now    # First row on the first waveform.
        self._last_flush = now

    def stop(self):
        """Closes the file (flushed). Safe to call at any time."""
        self._close()

    def _close(self):
        f, self._file, self._writer = self._file, None, None
        if f is not None:
            try:
                f.close()
            except OSError as e:
                self.error = str(e)

    def log(self, waveform, now):
        """Writes a row when the interval elapsed. Returns True when a row was written. Never raises.

        The row has the measurements of this waveform (a sample at the interval, not an average); a
        cell is empty when the channel is not captured or the measurement cannot be made (no edges).
        Cost: nothing between the rows; Waveform.measure() per logged channel and one append on a row.
        """
        if self._file is None or waveform is None or now < self._next:
            return False
        # Next row on the grid of the interval (no drift), from now when rows were missed.
        self._next += self.interval
        if self._next <= now:
            self._next = now + self.interval

        measurements = {}
        row = [iso_time(now), f"{now - self._start:.3f}"]
        for ch, key in self.columns:
            if ch not in waveform.raw_data:
                row.append("")
                continue
            if ch not in measurements:
                measurements[ch] = waveform.measure(ch)
            value = measurement_value(measurements[ch], key)
            row.append("" if value is None else f"{value:.9g}")
        try:
            self._writer.writerow(row)
            if now - self._last_flush >= FLUSH_INTERVAL or self.interval >= FLUSH_INTERVAL:
                self._file.flush()
                self._last_flush = now
        except (OSError, ValueError) as e:
            # Disk full, file system gone...: stop and say why.
            self._close()
            self.error = str(e)
            return False
        self.rows += 1
        return True
