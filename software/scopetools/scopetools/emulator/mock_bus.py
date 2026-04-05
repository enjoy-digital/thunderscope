#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np

from scopetools.emulator.signal_gen import SignalGenerator

# Mock Register ------------------------------------------------------------------------------------

class MockRegister:
    """Emulates a single hardware register (read/write)."""
    def __init__(self, name="", read_handler=None):
        self._value = 0
        self._name = name
        self._read_handler = read_handler

    def write(self, value):
        self._value = value

    def read(self):
        if self._read_handler:
            return self._read_handler(self._name, self._value)
        return self._value

# Mock Regs ----------------------------------------------------------------------------------------

class MockRegs:
    """Dynamically creates registers on attribute access, matching LiteX RemoteClient.regs."""
    def __init__(self, read_handler=None):
        self._regs = {}
        self._read_handler = read_handler

    def __getattr__(self, name):
        if name.startswith("_"):
            return super().__getattribute__(name)
        if name not in self._regs:
            self._regs[name] = MockRegister(name, self._read_handler)
        return self._regs[name]

# Mock Bus -----------------------------------------------------------------------------------------

class MockBus:
    """Emulates the LiteX RemoteClient bus for demo/test mode.

    All driver code (SPIDriver, ADCDriver, etc.) runs against this mock
    without modification. The mock intercepts register reads that need
    dynamic behavior (e.g., SPI status "done", ADC statistics).
    """
    def __init__(self, signal_configs=None, **kwargs):
        self.signal_gen = SignalGenerator(signal_configs)
        self.regs = MockRegs(read_handler=self._read_handler)
        self._dma_done = {}

    def open(self):
        pass

    def close(self):
        pass

    def generate(self, ch, n_samples, sample_rate):
        """Generate emulated ADC data for a channel."""
        return self.signal_gen.generate(ch, n_samples, sample_rate)

    def _read_handler(self, name, stored_value):
        """Provide dynamic read behavior for special registers."""
        # SPI: Always report done.
        if name == "spi_status":
            return 1

        # ADC DMA: Report done once enabled.
        if name.endswith("_dma_done"):
            return 1

        # ADC range: Return synthetic min/max centered around 128.
        if name.endswith("_range"):
            adc_min, adc_max = 100, 156
            return (adc_min << 0) | (adc_max << 8) | (adc_min << 16) | (adc_max << 24)

        # ADC count: Return a plausible sample count (for samplerate calc).
        if name.endswith("_count"):
            return 500_000_000  # 500M samples in 0.5s = 1 GSa/s.

        return stored_value
