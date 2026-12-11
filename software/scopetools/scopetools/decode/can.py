#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
from dataclasses import dataclass, field

# CAN Bus Decoder ----------------------------------------------------------------------------------

@dataclass
class CANFrame:
    """A decoded CAN bus frame."""
    timestamp:   float
    sample_idx:  int
    arbitration_id: int
    is_extended: bool  = False  # Extended (29-bit) ID.
    is_rtr:      bool  = False  # Remote Transmission Request.
    dlc:         int   = 0      # Data Length Code (0-8).
    data:        list  = field(default_factory=list)
    crc_ok:      bool  = True

    def __repr__(self):
        data_hex = " ".join(f"{b:02X}" for b in self.data)
        id_str = f"0x{self.arbitration_id:08X}" if self.is_extended else f"0x{self.arbitration_id:03X}"
        return (f"CAN(t={self.timestamp*1e6:.1f}us, ID={id_str}, "
                f"DLC={self.dlc}, data=[{data_hex}])")


def decode_can(voltage, sample_rate, baud_rate=500000, threshold=None, dominant_low=True):
    """Decode CAN bus from a single-wire voltage waveform (CAN_H or CAN_L).

    CAN uses NRZ with bit stuffing. Dominant = logic 0, Recessive = logic 1.

    Args:
        voltage:      Voltage array (single CAN line).
        sample_rate:  Sample rate in Sa/s.
        baud_rate:    CAN baud rate (default 500 kbit/s).
        threshold:    Voltage threshold for dominant/recessive.
        dominant_low: True if dominant is below threshold (CAN_H centered).

    Returns:
        List of CANFrame objects.
    """
    n = len(voltage)
    if n < 20:
        return []

    if threshold is None:
        threshold = (np.max(voltage) + np.min(voltage)) / 2.0

    # Digitize: 1 = recessive (idle), 0 = dominant.
    if dominant_low:
        digital = (voltage > threshold).astype(np.int8)
    else:
        digital = (voltage < threshold).astype(np.int8)

    samples_per_bit = sample_rate / baud_rate
    if samples_per_bit < 2:
        return []

    # Extract bits by sampling at bit centers.
    bits = []
    bit_starts = []
    i = 0
    # Find first falling edge (SOF = dominant after idle recessive).
    while i < n - 1:
        if digital[i] == 1 and digital[i + 1] == 0:
            break
        i += 1

    if i >= n - 1:
        return []

    # Sample bits from SOF.
    pos = i + samples_per_bit * 0.5  # Center of SOF bit.
    while pos < n:
        idx = int(pos)
        if idx >= n:
            break
        bits.append(int(digital[idx]))
        bit_starts.append(idx)
        pos += samples_per_bit

    if len(bits) < 20:
        return []

    # Remove bit stuffing (after 5 consecutive same bits, next is stuffed).
    destuffed = []
    destuffed_starts = []
    consecutive = 0
    last_bit = -1
    for i, bit in enumerate(bits):
        if bit == last_bit:
            consecutive += 1
        else:
            consecutive = 1
            last_bit = bit
        if consecutive == 6:
            # Stuff error or end of frame.
            break
        if consecutive == 5 and i + 1 < len(bits):
            # Next bit is stuffed - skip it.
            destuffed.append(bit)
            destuffed_starts.append(bit_starts[i])
            # The next iteration will skip the stuff bit.
            consecutive = 0
            last_bit = -1
            continue
        destuffed.append(bit)
        destuffed_starts.append(bit_starts[i])

    frames = []
    try:
        frame = _parse_can_frame(destuffed, destuffed_starts, sample_rate)
        if frame:
            frames.append(frame)
    except (IndexError, ValueError):
        pass

    return frames


def _parse_can_frame(bits, starts, sample_rate):
    """Parse a CAN frame from destuffed bits."""
    if len(bits) < 19:  # Minimum: SOF(1) + ID(11) + RTR(1) + IDE(1) + r0(1) + DLC(4)
        return None

    idx = 0

    # SOF (should be 0 = dominant).
    if bits[idx] != 0:
        return None
    sof_sample = starts[idx]
    idx += 1

    # Arbitration ID (11 bits).
    arb_id = 0
    for i in range(11):
        arb_id = (arb_id << 1) | bits[idx]
        idx += 1

    # RTR bit.
    rtr = bits[idx]
    idx += 1

    # IDE bit (0 = standard, 1 = extended).
    ide = bits[idx]
    idx += 1

    is_extended = (ide == 1)

    if is_extended:
        # Extended ID: 18 more bits.
        ext_id = 0
        for i in range(18):
            if idx >= len(bits):
                return None
            ext_id = (ext_id << 1) | bits[idx]
            idx += 1
        arb_id = (arb_id << 18) | ext_id
        # RTR bit for extended.
        if idx < len(bits):
            rtr = bits[idx]
            idx += 1
        # r1 bit.
        idx += 1

    # r0 bit.
    if idx >= len(bits):
        return None
    idx += 1

    # DLC (4 bits).
    dlc = 0
    for i in range(4):
        if idx >= len(bits):
            return None
        dlc = (dlc << 1) | bits[idx]
        idx += 1
    dlc = min(dlc, 8)

    # Data field.
    data = []
    for byte_n in range(dlc):
        byte_val = 0
        for bit_n in range(8):
            if idx >= len(bits):
                break
            byte_val = (byte_val << 1) | bits[idx]
            idx += 1
        data.append(byte_val)

    return CANFrame(
        timestamp=sof_sample / sample_rate,
        sample_idx=sof_sample,
        arbitration_id=arb_id,
        is_extended=is_extended,
        is_rtr=(rtr == 1),
        dlc=dlc,
        data=data,
    )


def format_can(frames, mode="hex"):
    """Format CAN frames as string."""
    lines = []
    for f in frames:
        id_str = f"0x{f.arbitration_id:08X}" if f.is_extended else f"0x{f.arbitration_id:03X}"
        data_hex = " ".join(f"{b:02X}" for b in f.data)
        rtr = " RTR" if f.is_rtr else ""
        lines.append(f"[{f.timestamp*1e6:8.1f}us] ID={id_str}{rtr} DLC={f.dlc} [{data_hex}]")
    return "\n".join(lines)
