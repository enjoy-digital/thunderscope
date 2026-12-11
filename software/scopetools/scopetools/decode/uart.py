#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
from dataclasses import dataclass

from scopetools.core.waveform import schmitt

# UART Decoder -------------------------------------------------------------------------------------

@dataclass
class UARTFrame:
    """A decoded UART frame."""
    timestamp:   float  # Time in seconds of the start bit.
    sample_idx:  int    # Sample index of the start bit.
    byte_value:  int    # Decoded byte (0-255).
    parity_ok:   bool   # True if parity check passed (or no parity).
    framing_ok:  bool   # True if stop bit(s) were valid.

    @property
    def char(self):
        """Decoded byte as ASCII character (or '.' for non-printable)."""
        if 32 <= self.byte_value < 127:
            return chr(self.byte_value)
        return "."

    def __repr__(self):
        return (f"UARTFrame(t={self.timestamp*1e6:.1f}us, "
                f"0x{self.byte_value:02X} '{self.char}', "
                f"{'OK' if self.framing_ok else 'FRAME_ERR'})")


def _digitize(voltage, threshold=None):
    """Logic levels (int8) with hysteresis (+/-10% of the swing around the threshold, default: the
    middle of the signal): the noise on a level or on a slow edge does not make edges."""
    voltage = np.asarray(voltage, dtype=np.float64)
    vmin, vmax = (float(np.min(voltage)), float(np.max(voltage))) if len(voltage) else (0.0, 0.0)
    if threshold is None:
        threshold = (vmin + vmax) / 2.0
    return schmitt(voltage, threshold, 0.1 * (vmax - vmin)).astype(np.int8)


def _decode_from(digital, first, samples_per_bit, sample_rate, data_bits, parity, stop_bits):
    """Frames found from the sample `first` on."""
    n = len(digital)
    frame_bits = 1 + data_bits + (1 if parity else 0) + stop_bits
    # Falling edges (idle high -> start bit low): index of the first low sample.
    starts = np.flatnonzero((digital[:-1] == 1) & (digital[1:] == 0)) + 1
    frames = []
    i = first
    while True:
        k = np.searchsorted(starts, i)
        if k >= len(starts):
            break
        start_idx = int(starts[k])
        # Sample at the center of each bit.
        bit_center = start_idx + samples_per_bit * 0.5
        # The whole frame (up to the middle of its last stop bit) must be in the capture.
        if int(bit_center + samples_per_bit * (frame_bits - 1)) >= n:
            break
        # Verify start bit is low at center.
        if digital[int(bit_center)] != 0:
            i = start_idx + 1
            continue

        # Read data bits (LSB first).
        byte_val = 0
        for bit_n in range(data_bits):
            if digital[int(bit_center + samples_per_bit * (1 + bit_n))]:
                byte_val |= (1 << bit_n)

        # Read parity bit (if any).
        parity_ok = True
        offset = 1 + data_bits
        if parity is not None:
            parity_bit = int(digital[int(bit_center + samples_per_bit * offset)])
            ones = bin(byte_val).count("1")
            if parity == "even":
                parity_ok = ((ones + parity_bit) % 2 == 0)
            elif parity == "odd":
                parity_ok = ((ones + parity_bit) % 2 == 1)
            offset += 1

        # Read stop bit(s).
        framing_ok = True
        for stop_n in range(stop_bits):
            if digital[int(bit_center + samples_per_bit * (offset + stop_n))] != 1:
                framing_ok = False

        frames.append(UARTFrame(
            timestamp=start_idx / sample_rate,
            sample_idx=start_idx,
            byte_value=byte_val,
            parity_ok=parity_ok,
            framing_ok=framing_ok,
        ))

        # Next start bit: from the middle of the last stop bit (the falling edge of a frame that
        # follows without idle time is right at its end).
        i = int(bit_center + samples_per_bit * (frame_bits - 1))
    return frames


def decode_uart(voltage, sample_rate, baud_rate,
                threshold=None, data_bits=8, parity=None, stop_bits=1,
                idle_high=True):
    """Decode UART from a voltage waveform.

    Args:
        voltage:     numpy array of voltage values.
        sample_rate: Sample rate in Sa/s.
        baud_rate:   UART baud rate (e.g. 115200).
        threshold:   Voltage threshold for logic levels. Auto-detected if None.
        data_bits:   Number of data bits (5-8, default: 8).
        parity:      Parity: None, "even", "odd".
        stop_bits:   Number of stop bits (1 or 2).
        idle_high:   True if idle state is high (standard RS-232 logic).

    Returns:
        List of UARTFrame objects. A frame cut by the end of the capture is not returned.

    A capture that starts inside a frame (no idle time of a frame before the first falling edge)
    has no known first start bit: the decoder tries the falling edges of the first frame time and
    keeps the one that gives the fewest framing/parity errors (then the most frames). With idle
    time between the bytes several alignments can be free of errors: the first one is kept.
    """
    n = len(voltage)
    samples_per_bit = sample_rate / baud_rate
    if n < 2 or samples_per_bit <= 0:
        return []

    # Convert to digital: 1 = above threshold, 0 = below.
    digital = _digitize(voltage, threshold)

    # In standard UART, idle is high (mark), start bit is low (space).
    if not idle_high:
        digital = (1 - digital).astype(np.int8)

    frame_len = samples_per_bit * (1 + data_bits + (1 if parity else 0) + stop_bits)
    starts = np.flatnonzero((digital[:-1] == 1) & (digital[1:] == 0)) + 1
    if not len(starts):
        return []
    args = (samples_per_bit, sample_rate, data_bits, parity, stop_bits)
    # Idle for a frame before the first edge (all high): it is a start bit.
    if starts[0] >= frame_len and digital[:starts[0]].all():
        return _decode_from(digital, 0, *args)
    best = None
    for start in starts[starts < starts[0] + frame_len]:
        frames = _decode_from(digital, int(start) - 1, *args)
        errors = sum(1 for f in frames if not (f.framing_ok and f.parity_ok))
        key    = (errors, -len(frames))
        if best is None or key < best[0]:
            best = (key, frames)
    return best[1]


def auto_detect_baud(voltage, sample_rate, threshold=None, idle_high=True):
    """Attempt to auto-detect UART baud rate from the widths of the pulses.

    The bit time starts from the short pulses (5th percentile of the widths: a glitch is not a
    bit) and is refined over all the pulses, each one being a whole number of bits.

    Args:
        voltage:     numpy array of voltage values.
        sample_rate: Sample rate in Sa/s.
        threshold:   Voltage threshold. Auto-detected if None.
        idle_high:   True if idle state is high.

    Returns:
        Estimated baud rate (nearest standard rate, by ratio), or 0 if detection fails.
    """
    if len(voltage) < 2:
        return 0
    digital = _digitize(voltage, threshold)

    # Find edges.
    edges = np.where(np.diff(digital) != 0)[0]
    if len(edges) < 2:
        return 0

    widths = np.diff(edges).astype(np.float64)
    bit = float(np.percentile(widths, 5))
    if bit <= 0:
        return 0
    for _ in range(4):
        bits = np.round(widths / bit)
        keep = (bits >= 1) & (bits <= 10)  # A frame has at most 10 identical bits in a row.
        if not keep.any():
            break
        bit = float(np.sum(widths[keep]) / np.sum(bits[keep]))

    raw_baud = sample_rate / bit

    # Nearest standard baud rate (ratio: the rates are a geometric series).
    standard_bauds = [300, 1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200,
                      230400, 460800, 921600, 1000000, 2000000, 3000000]
    return min(standard_bauds, key=lambda b: abs(np.log(b / raw_baud)))


def format_decoded(frames, mode="hex"):
    """Format decoded UART frames as a string.

    Args:
        mode: "hex" for hex dump, "ascii" for ASCII text, "both" for both.

    Returns:
        Formatted string.
    """
    if mode == "ascii":
        return "".join(f.char for f in frames)
    elif mode == "hex":
        return " ".join(f"0x{f.byte_value:02X}" for f in frames)
    elif mode == "both":
        lines = []
        for i in range(0, len(frames), 16):
            chunk = frames[i:i+16]
            hex_part = " ".join(f"{f.byte_value:02X}" for f in chunk)
            ascii_part = "".join(f.char for f in chunk)
            lines.append(f"{i:04X}  {hex_part:<48s}  |{ascii_part}|")
        return "\n".join(lines)
    else:
        raise ValueError(f"Unknown format mode: {mode!r}")
