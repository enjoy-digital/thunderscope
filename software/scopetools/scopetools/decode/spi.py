#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
from dataclasses import dataclass

from scopetools.core.waveform import schmitt

# SPI Decoder --------------------------------------------------------------------------------------

@dataclass
class SPITransaction:
    """A decoded SPI transaction."""
    timestamp:  float      # Time in seconds.
    sample_idx: int        # Sample index.
    mosi_data:  list       # List of MOSI bytes.
    miso_data:  list       # List of MISO bytes (empty if no MISO).

    def __repr__(self):
        mosi_hex = " ".join(f"0x{b:02X}" for b in self.mosi_data)
        miso_hex = " ".join(f"0x{b:02X}" for b in self.miso_data) if self.miso_data else "N/A"
        return (f"SPITransaction(t={self.timestamp*1e6:.1f}us, "
                f"MOSI=[{mosi_hex}], MISO=[{miso_hex}])")


def decode_spi(clk_voltage, mosi_voltage, miso_voltage=None, cs_voltage=None,
               sample_rate=1e9, threshold=None,
               cpol=0, cpha=0, word_size=8, cs_active_low=True):
    """Decode SPI from voltage waveforms.

    Args:
        clk_voltage:   CLK channel voltage array.
        mosi_voltage:  MOSI channel voltage array.
        miso_voltage:  MISO channel voltage array (optional).
        cs_voltage:    CS channel voltage array (optional).
        sample_rate:   Sample rate in Sa/s.
        threshold:     Voltage threshold of all the lines. Auto-detected per line if None.
        cpol:          Clock polarity (0 or 1).
        cpha:          Clock phase (0 or 1).
        word_size:     Bits per word (default: 8).
        cs_active_low: True if CS is active low.

    Returns:
        List of SPITransaction objects.
    """
    n = len(clk_voltage)

    # Logic levels with hysteresis, one threshold per line (the lines can have different levels):
    # the middle of the line, or the one of the clock for a line that does not move.
    clk_voltage = np.asarray(clk_voltage, dtype=np.float64)
    clk_span = float(np.max(clk_voltage) - np.min(clk_voltage)) if n else 0.0
    clk_mid  = float(np.max(clk_voltage) + np.min(clk_voltage)) / 2.0 if n else 0.0
    def digitize(voltage):
        voltage = np.asarray(voltage, dtype=np.float64)
        span = float(np.max(voltage) - np.min(voltage))
        mid  = float(np.max(voltage) + np.min(voltage)) / 2.0
        if threshold is not None:
            mid = threshold
        elif span < 0.2 * clk_span:
            mid, span = clk_mid, clk_span
        return schmitt(voltage, mid, 0.1 * span).astype(np.int8)
    if n == 0:
        return []
    clk_dig  = digitize(clk_voltage)
    mosi_dig = digitize(mosi_voltage)
    miso_dig = digitize(miso_voltage) if miso_voltage is not None else None

    # CS: if provided, find active regions.
    if cs_voltage is not None:
        cs_dig = digitize(cs_voltage)
        if cs_active_low:
            cs_active = (cs_dig == 0)
        else:
            cs_active = (cs_dig == 1)
    else:
        cs_active = np.ones(n, dtype=bool)

    # Find clock edges.
    # CPOL=0: idle low,  sample on rising (CPHA=0) or falling (CPHA=1).
    # CPOL=1: idle high, sample on falling (CPHA=0) or rising (CPHA=1).
    clk_edges = np.diff(clk_dig)

    if (cpol == 0 and cpha == 0) or (cpol == 1 and cpha == 1):
        # Sample on rising edge.
        sample_edges = np.where(clk_edges == 1)[0] + 1
    else:
        # Sample on falling edge.
        sample_edges = np.where(clk_edges == -1)[0] + 1

    # Filter edges by CS active.
    sample_edges = sample_edges[sample_edges < n]
    sample_edges = sample_edges[cs_active[sample_edges]]
    # CS already active at the start of the capture: the transaction began before it, its first
    # bits are missing and the words cannot be aligned. It is dropped.
    if cs_voltage is not None and cs_active[0]:
        inactive = np.flatnonzero(~cs_active)
        first = inactive[0] if len(inactive) else n
        sample_edges = sample_edges[sample_edges > first]

    if len(sample_edges) == 0:
        return []

    # Group edges into transactions (split by CS gaps or time gaps).
    transactions = []
    current_mosi_bits = []
    current_miso_bits = []
    current_start = sample_edges[0]

    for i, edge_idx in enumerate(sample_edges):
        current_mosi_bits.append(mosi_dig[edge_idx])
        if miso_dig is not None:
            current_miso_bits.append(miso_dig[edge_idx])

        # Check for end of transaction.
        is_last = (i == len(sample_edges) - 1)
        gap = False
        if not is_last:
            next_idx = sample_edges[i + 1]
            # Gap detection: if CS goes inactive between edges.
            if cs_voltage is not None:
                between = cs_active[edge_idx:next_idx]
                if not np.all(between):
                    gap = True

        if len(current_mosi_bits) >= word_size and (len(current_mosi_bits) % word_size == 0):
            if is_last or gap:
                # Convert bits to bytes.
                mosi_bytes = _bits_to_bytes(current_mosi_bits, word_size)
                miso_bytes = _bits_to_bytes(current_miso_bits, word_size) if current_miso_bits else []

                transactions.append(SPITransaction(
                    timestamp=current_start / sample_rate,
                    sample_idx=int(current_start),
                    mosi_data=mosi_bytes,
                    miso_data=miso_bytes,
                ))
                current_mosi_bits = []
                current_miso_bits = []
                if not is_last:
                    current_start = sample_edges[i + 1]

    # Flush remaining bits.
    if current_mosi_bits:
        mosi_bytes = _bits_to_bytes(current_mosi_bits, word_size)
        miso_bytes = _bits_to_bytes(current_miso_bits, word_size) if current_miso_bits else []
        transactions.append(SPITransaction(
            timestamp=current_start / sample_rate,
            sample_idx=int(current_start),
            mosi_data=mosi_bytes,
            miso_data=miso_bytes,
        ))

    return transactions


def _bits_to_bytes(bits, word_size=8):
    """Convert a list of bits (MSB first) to bytes."""
    result = []
    for i in range(0, len(bits) - word_size + 1, word_size):
        val = 0
        for j in range(word_size):
            val = (val << 1) | bits[i + j]
        result.append(val)
    return result


def format_spi(transactions, mode="hex"):
    """Format SPI transactions as string."""
    lines = []
    for t in transactions:
        mosi = " ".join(f"0x{b:02X}" for b in t.mosi_data)
        line = f"[{t.timestamp*1e6:8.1f}us] MOSI: {mosi}"
        if t.miso_data:
            miso = " ".join(f"0x{b:02X}" for b in t.miso_data)
            line += f"  MISO: {miso}"
        lines.append(line)
    return "\n".join(lines)
