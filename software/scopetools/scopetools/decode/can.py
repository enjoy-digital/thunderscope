#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
from dataclasses import dataclass, field

from scopetools.core.waveform import schmitt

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


class _End(Exception):
    """End of the capture inside a frame."""

class _StuffError(Exception):
    """Six identical bits in a row: not a frame (or an error frame)."""


def _crc15(bits):
    """CRC of CAN (x^15 + x^14 + x^10 + x^8 + x^7 + x^4 + x^3 + 1) of a list of bits."""
    crc = 0
    for bit in bits:
        feedback = bit ^ ((crc >> 14) & 1)
        crc = (crc << 1) & 0x7FFF
        if feedback:
            crc ^= 0x4599
    return crc


class _BitReader:
    """Bits of the bus from a start of frame: sampled in the middle of the bit, the bit timing
    being synchronized again on every edge (as a receiver does: a small error of the baud rate
    does not add up over the frame)."""
    def __init__(self, digital, edges, sof, samples_per_bit):
        self.digital, self.edges, self.spb = digital, edges, samples_per_bit
        self.pos   = sof + 0.5*samples_per_bit  # sof: first dominant sample.
        self.last  = -1
        self.count = 0
        self.stuffed = True

    def raw(self):
        index = int(self.pos)
        if index >= len(self.digital):
            raise _End()
        bit = int(self.digital[index])
        # Edge before the next sampling point: the next bit starts there.
        k = np.searchsorted(self.edges, index, side="right")
        nxt = self.pos + self.spb
        if k < len(self.edges) and self.edges[k] <= nxt:
            nxt = self.edges[k] + 0.5*self.spb
        self.index, self.pos = index, nxt
        return bit

    def bit(self):
        """Next bit of the frame, stuff bits removed (in the stuffed part of the frame)."""
        bit = self.raw()
        if self.stuffed and self.count == 5:
            # Stuff bit: the opposite of the 5 identical bits before it; it starts the next run.
            if bit == self.last:
                raise _StuffError()
            self.last, self.count = bit, 1
            bit = self.raw()
        if bit == self.last:
            self.count += 1
        else:
            self.last, self.count = bit, 1
        return bit

    def bits(self, n):
        value = 0
        for _ in range(n):
            value = (value << 1) | self.bit()
        return value


def _read_frame(reader, sof, sample_rate):
    """One frame from its start of frame; raises _End / _StuffError."""
    stream = []
    def field(n):
        value = reader.bits(n)
        stream.extend((value >> i) & 1 for i in range(n - 1, -1, -1))
        return value
    if field(1) != 0:  # SOF.
        raise _StuffError()
    arb_id = field(11)
    rtr    = field(1)  # RTR (SRR of an extended frame).
    ide    = field(1)
    if ide:
        arb_id = (arb_id << 18) | field(18)
        rtr    = field(1)
        field(1)       # r1.
    field(1)           # r0.
    dlc  = field(4)
    data = [] if rtr else [field(8) for _ in range(min(dlc, 8))]
    crc_ok = (_crc15(stream) == reader.bits(15))
    # CRC delimiter, ACK slot, ACK delimiter: not stuffed. A stuff bit can still follow the CRC.
    if reader.count == 5:
        reader.raw()
    reader.stuffed = False
    delimiter = reader.raw()
    reader.raw()
    reader.raw()
    return CANFrame(
        timestamp=sof / sample_rate,
        sample_idx=int(sof),
        arbitration_id=arb_id,
        is_extended=bool(ide),
        is_rtr=bool(rtr),
        dlc=min(dlc, 8),
        data=data,
        crc_ok=crc_ok and delimiter == 1,
    ), reader.index


def decode_can(voltage, sample_rate, baud_rate=500000, threshold=None, dominant_low=True):
    """Decode CAN bus from a single-wire voltage waveform (CAN_H or CAN_L).

    CAN uses NRZ with bit stuffing. Dominant = logic 0, Recessive = logic 1.

    All the frames of the capture are returned, with their CRC checked (crc_ok). A start of frame
    is a dominant edge after at least 6 recessive bits. The first dominant edge of a capture
    without this idle time before it can be inside a frame: what is decoded from it is only
    returned when its CRC is right. A frame cut by the end of the capture is not returned.
    The timestamp is the edge of the start of frame.

    Args:
        voltage:      Voltage array (single CAN line).
        sample_rate:  Sample rate in Sa/s.
        baud_rate:    CAN baud rate (default 500 kbit/s).
        threshold:    Voltage threshold for dominant/recessive.
        dominant_low: True if dominant is below threshold (CAN_H centered).

    Returns:
        List of CANFrame objects.
    """
    voltage = np.asarray(voltage, dtype=np.float64)
    n = len(voltage)
    if n < 20:
        return []

    vmin, vmax = float(np.min(voltage)), float(np.max(voltage))
    if threshold is None:
        threshold = (vmax + vmin) / 2.0

    # Digitize with hysteresis: 1 = recessive (idle), 0 = dominant.
    digital = schmitt(voltage, threshold, 0.1*(vmax - vmin))
    digital = (digital if dominant_low else ~digital).astype(np.int8)

    samples_per_bit = sample_rate / baud_rate
    if samples_per_bit < 2:
        return []

    edges   = np.flatnonzero(np.diff(digital)) + 1       # First sample of each new level.
    falling = edges[digital[edges] == 0]
    frames  = []
    position = 0
    for k, sof in enumerate(falling):
        if sof < position:
            continue
        # Recessive time before this edge.
        j = np.searchsorted(edges, sof) - 1
        since = sof - (edges[j] if j >= 0 else 0)
        idle  = since >= 5.5*samples_per_bit
        if not idle and j >= 0:
            continue
        try:
            frame, end = _read_frame(_BitReader(digital, edges, sof, samples_per_bit), sof, sample_rate)
        except _End:
            break
        except _StuffError:
            continue
        if not idle and not frame.crc_ok:
            continue  # Start of the capture inside a frame.
        frames.append(frame)
        position = end

    return frames


def format_can(frames, mode="hex"):
    """Format CAN frames as string."""
    lines = []
    for f in frames:
        id_str = f"0x{f.arbitration_id:08X}" if f.is_extended else f"0x{f.arbitration_id:03X}"
        data_hex = " ".join(f"{b:02X}" for b in f.data)
        rtr = " RTR" if f.is_rtr else ""
        crc = "" if f.crc_ok else " CRC ERR"
        lines.append(f"[{f.timestamp*1e6:8.1f}us] ID={id_str}{rtr} DLC={f.dlc} [{data_hex}]{crc}")
    return "\n".join(lines)
