#!/usr/bin/env python3

# Tests for scopetools.decode (UART, SPI, I2C)

import numpy as np
import pytest
from scopetools.decode.uart import decode_uart, auto_detect_baud, format_decoded
from scopetools.decode.spi import decode_spi, format_spi
from scopetools.decode.i2c import decode_i2c, format_i2c


def _make_uart_signal(text, baud=115200, sample_rate=10e6):
    """Generate UART signal for given text."""
    spb = int(sample_rate / baud)
    idle = [1] * (spb * 5)
    signal = list(idle)
    for char in text:
        byte_val = ord(char)
        bits = [0]  # Start.
        for i in range(8):
            bits.append((byte_val >> i) & 1)
        bits.append(1)  # Stop.
        for b in bits:
            signal.extend([b] * spb)
        signal.extend([1] * (spb * 2))  # Gap.
    signal.extend(idle)
    return np.array(signal, dtype=np.float64) * 3.3


def _make_spi_signal(data_bytes, clk_freq=1e6, sample_rate=10e6):
    """Generate SPI CLK + MOSI signals."""
    spb = int(sample_rate / clk_freq / 2)  # Samples per half-clock.
    clk = []
    mosi = []
    for byte_val in data_bytes:
        for bit in range(8):
            b = (byte_val >> (7 - bit)) & 1
            clk.extend([0] * spb)
            mosi.extend([b] * spb)
            clk.extend([1] * spb)
            mosi.extend([b] * spb)
    # Add idle.
    idle = [0] * (spb * 20)
    clk = idle + clk + idle
    mosi = idle + mosi + idle
    return np.array(clk, dtype=np.float64) * 3.3, np.array(mosi, dtype=np.float64) * 3.3


class TestUARTDecode:
    def test_decode_hello(self):
        voltage = _make_uart_signal("Hi")
        frames = decode_uart(voltage, 10e6, 115200)
        assert len(frames) == 2
        assert frames[0].byte_value == ord('H')
        assert frames[1].byte_value == ord('i')

    def test_framing(self):
        voltage = _make_uart_signal("A")
        frames = decode_uart(voltage, 10e6, 115200)
        assert len(frames) == 1
        assert frames[0].framing_ok

    def test_auto_detect_baud(self):
        voltage = _make_uart_signal("Test", baud=9600, sample_rate=1e6)
        detected = auto_detect_baud(voltage, 1e6)
        assert detected == 9600

    def test_format_hex(self):
        voltage = _make_uart_signal("AB")
        frames = decode_uart(voltage, 10e6, 115200)
        result = format_decoded(frames, mode="hex")
        assert "0x41" in result
        assert "0x42" in result

    def test_format_ascii(self):
        voltage = _make_uart_signal("AB")
        frames = decode_uart(voltage, 10e6, 115200)
        result = format_decoded(frames, mode="ascii")
        assert result == "AB"

    def test_empty_signal(self):
        voltage = np.ones(1000) * 3.3  # Idle high.
        frames = decode_uart(voltage, 10e6, 115200)
        assert len(frames) == 0


class TestSPIDecode:
    def test_decode_single_byte(self):
        clk, mosi = _make_spi_signal([0xA5])
        transactions = decode_spi(clk, mosi, sample_rate=10e6)
        assert len(transactions) >= 1
        assert 0xA5 in transactions[0].mosi_data

    def test_format(self):
        clk, mosi = _make_spi_signal([0x42])
        transactions = decode_spi(clk, mosi, sample_rate=10e6)
        result = format_spi(transactions)
        assert "0x42" in result


class TestI2CDecode:
    def test_format_empty(self):
        result = format_i2c([])
        assert result == ""

    def test_decode_no_signal(self):
        sda = np.ones(1000) * 3.3  # Idle high.
        scl = np.ones(1000) * 3.3
        transactions = decode_i2c(sda, scl, 10e6)
        assert len(transactions) == 0
