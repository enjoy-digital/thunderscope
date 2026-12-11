#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np
from dataclasses import dataclass, field

# I2C Decoder --------------------------------------------------------------------------------------

@dataclass
class I2CTransaction:
    """A decoded I2C transaction."""
    timestamp:  float           # Time in seconds of START condition.
    sample_idx: int             # Sample index of START.
    address:    int             # 7-bit slave address.
    read:       bool            # True = read, False = write.
    data:       list = field(default_factory=list)  # List of data bytes.
    acks:       list = field(default_factory=list)  # List of ACK/NAK for each byte (True=ACK).
    addr_ack:   bool = True     # ACK for the address byte.

    @property
    def direction(self):
        return "R" if self.read else "W"

    def __repr__(self):
        data_hex = " ".join(f"0x{b:02X}" for b in self.data)
        ack_str = "ACK" if self.addr_ack else "NAK"
        return (f"I2CTransaction(t={self.timestamp*1e6:.1f}us, "
                f"addr=0x{self.address:02X} {self.direction} {ack_str}, "
                f"data=[{data_hex}])")


def decode_i2c(sda_voltage, scl_voltage, sample_rate,
               threshold=None):
    """Decode I2C from voltage waveforms.

    Args:
        sda_voltage: SDA channel voltage array.
        scl_voltage: SCL channel voltage array.
        sample_rate: Sample rate in Sa/s.
        threshold:   Voltage threshold. Auto-detected if None.

    Returns:
        List of I2CTransaction objects.
    """
    n = len(sda_voltage)

    if threshold is None:
        all_data = np.concatenate([sda_voltage, scl_voltage])
        threshold = (np.min(all_data) + np.max(all_data)) / 2.0

    sda = (sda_voltage > threshold).astype(np.int8)
    scl = (scl_voltage > threshold).astype(np.int8)

    # Find START and STOP conditions.
    # START: SDA falls while SCL is high.
    # STOP:  SDA rises while SCL is high.
    starts = []
    stops = []

    for i in range(n - 1):
        if scl[i] == 1 and scl[i + 1] == 1:
            if sda[i] == 1 and sda[i + 1] == 0:
                starts.append(i + 1)
            elif sda[i] == 0 and sda[i + 1] == 1:
                stops.append(i + 1)

    if not starts:
        return []

    # Find SCL rising edges (data sampling points).
    scl_rising = np.where(np.diff(scl) == 1)[0] + 1

    transactions = []

    for start_idx in starts:
        # Find the next STOP or START after this START.
        end_idx = n
        for s in stops:
            if s > start_idx:
                end_idx = s
                break
        for s in starts:
            if s > start_idx and s < end_idx:
                end_idx = s
                break

        # Get SCL rising edges within this transaction.
        edges = scl_rising[(scl_rising > start_idx) & (scl_rising < end_idx)]

        if len(edges) < 9:  # Need at least 8 bits + 1 ACK for address.
            continue

        # Read address byte (7 bits + R/W + ACK).
        addr_bits = [sda[e] for e in edges[:8]]
        address = 0
        for bit in addr_bits[:7]:
            address = (address << 1) | bit
        read = bool(addr_bits[7])
        addr_ack = (sda[edges[8]] == 0)  # ACK = SDA low.

        # Read data bytes.
        data_bytes = []
        acks = []
        edge_idx = 9  # Start after address byte + ACK.

        while edge_idx + 8 < len(edges):
            byte_val = 0
            for bit_n in range(8):
                byte_val = (byte_val << 1) | sda[edges[edge_idx + bit_n]]
            data_bytes.append(byte_val)

            # ACK/NAK.
            if edge_idx + 8 < len(edges):
                ack = (sda[edges[edge_idx + 8]] == 0)
                acks.append(ack)
            edge_idx += 9

        transactions.append(I2CTransaction(
            timestamp=start_idx / sample_rate,
            sample_idx=int(start_idx),
            address=address,
            read=read,
            data=data_bytes,
            acks=acks,
            addr_ack=addr_ack,
        ))

    return transactions


def format_i2c(transactions, mode="hex"):
    """Format I2C transactions as string."""
    lines = []
    for t in transactions:
        addr_str = f"0x{t.address:02X}"
        ack_str = "ACK" if t.addr_ack else "NAK"
        data_hex = " ".join(f"0x{b:02X}" for b in t.data)
        ack_list = " ".join("A" if a else "N" for a in t.acks)
        line = (f"[{t.timestamp*1e6:8.1f}us] "
                f"{'START':5s} addr={addr_str} {t.direction} {ack_str}")
        if t.data:
            line += f"  data=[{data_hex}] acks=[{ack_list}]"
        line += " STOP"
        lines.append(line)
    return "\n".join(lines)
