#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
from dataclasses import dataclass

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
        List of UARTFrame objects.
    """
    n = len(voltage)
    samples_per_bit = sample_rate / baud_rate

    # Auto-detect threshold as midpoint between min and max.
    if threshold is None:
        threshold = (np.min(voltage) + np.max(voltage)) / 2.0

    # Convert to digital: 1 = above threshold, 0 = below.
    digital = (voltage > threshold).astype(np.int8)

    # In standard UART, idle is high (mark), start bit is low (space).
    if not idle_high:
        digital = 1 - digital

    frames = []
    i = 0

    while i < n - int(samples_per_bit * (1 + data_bits + (1 if parity else 0) + stop_bits)):
        # Look for falling edge (idle high -> start bit low).
        if digital[i] == 1 and digital[i + 1] == 0:
            # Found potential start bit. Sample at center of each bit.
            start_idx = i + 1
            bit_center = start_idx + samples_per_bit * 0.5

            # Verify start bit is low at center.
            center_sample = int(bit_center)
            if center_sample >= n or digital[center_sample] != 0:
                i += 1
                continue

            # Read data bits (LSB first).
            byte_val = 0
            valid = True
            for bit_n in range(data_bits):
                sample_pos = int(bit_center + samples_per_bit * (1 + bit_n))
                if sample_pos >= n:
                    valid = False
                    break
                if digital[sample_pos]:
                    byte_val |= (1 << bit_n)

            if not valid:
                break

            # Read parity bit (if any).
            parity_ok = True
            parity_offset = 1 + data_bits
            if parity is not None:
                sample_pos = int(bit_center + samples_per_bit * parity_offset)
                if sample_pos < n:
                    parity_bit = digital[sample_pos]
                    ones = bin(byte_val).count("1")
                    if parity == "even":
                        parity_ok = ((ones + parity_bit) % 2 == 0)
                    elif parity == "odd":
                        parity_ok = ((ones + parity_bit) % 2 == 1)
                parity_offset += 1

            # Read stop bit(s).
            framing_ok = True
            for stop_n in range(stop_bits):
                sample_pos = int(bit_center + samples_per_bit * (parity_offset + stop_n))
                if sample_pos < n and digital[sample_pos] != 1:
                    framing_ok = False

            timestamp = start_idx / sample_rate
            frames.append(UARTFrame(
                timestamp=timestamp,
                sample_idx=start_idx,
                byte_value=byte_val,
                parity_ok=parity_ok,
                framing_ok=framing_ok,
            ))

            # Advance past this frame.
            i = int(start_idx + samples_per_bit * (1 + data_bits + (1 if parity else 0) + stop_bits))
        else:
            i += 1

    return frames


def auto_detect_baud(voltage, sample_rate, threshold=None, idle_high=True):
    """Attempt to auto-detect UART baud rate from the shortest pulse width.

    Args:
        voltage:     numpy array of voltage values.
        sample_rate: Sample rate in Sa/s.
        threshold:   Voltage threshold. Auto-detected if None.
        idle_high:   True if idle state is high.

    Returns:
        Estimated baud rate (rounded to nearest standard rate), or 0 if detection fails.
    """
    if threshold is None:
        threshold = (np.min(voltage) + np.max(voltage)) / 2.0

    digital = (voltage > threshold).astype(np.int8)
    if not idle_high:
        digital = 1 - digital

    # Find edges.
    edges = np.where(np.diff(digital) != 0)[0]
    if len(edges) < 2:
        return 0

    # Shortest pulse = 1 bit period.
    pulse_widths = np.diff(edges)
    min_width = np.min(pulse_widths)
    bit_period = min_width / sample_rate

    if bit_period <= 0:
        return 0

    raw_baud = 1.0 / bit_period

    # Round to nearest standard baud rate.
    standard_bauds = [300, 1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200,
                      230400, 460800, 921600, 1000000, 2000000, 3000000]
    return min(standard_bauds, key=lambda b: abs(b - raw_baud))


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
