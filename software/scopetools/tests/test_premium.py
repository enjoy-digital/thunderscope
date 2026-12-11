#!/usr/bin/env python3

# Extended tests for premium features: deeper coverage of jitter, correlation,
# anomaly, audio, search, notebook, filters, decoders, recorder, CLI, SCPI.

import os
import time
import numpy as np
import pytest
from scopetools.core.waveform import Waveform, ChannelInfo


def _wf(freq=1e3, amp=0.8, n=10000, sr=100e3, noise=0.0, channels=None):
    if channels is None:
        channels = [0]
    raw_data = {}
    ch_infos = {}
    for ch in channels:
        t = np.arange(n) / sr
        sig = amp * np.sin(2 * np.pi * freq * t + ch * 0.5) + noise * np.random.randn(n)
        raw = np.clip(np.round(sig * 127), -128, 127).astype(np.int8)
        raw_data[ch] = raw
        ch_infos[ch] = ChannelInfo(index=ch, resolution=1.0/127)
    return Waveform(channels=ch_infos, raw_data=raw_data, sample_rate=sr)





# ---- Audio Measurements (deeper) ----

class TestAudioPremium:
    def test_enob(self):
        from scopetools.core.audio_measurements import measure_spectral
        sr = 100e3
        t = np.arange(100000) / sr
        v = np.sin(2 * np.pi * 1e3 * t)
        result = measure_spectral(v, sr)
        assert result.enob > 0

    def test_sfdr(self):
        from scopetools.core.audio_measurements import measure_spectral
        sr = 100e3
        t = np.arange(100000) / sr
        # Pure sine: SFDR should be high.
        v = np.sin(2 * np.pi * 1e3 * t)
        result = measure_spectral(v, sr)
        assert result.sfdr > 30  # >30dB for a clean sine.

    def test_fundamental_detection(self):
        from scopetools.core.audio_measurements import measure_spectral
        sr = 100e3
        t = np.arange(50000) / sr
        v = np.sin(2 * np.pi * 5e3 * t)
        result = measure_spectral(v, sr)
        assert abs(result.fundamental_hz - 5e3) < 500

    def test_channel_power(self):
        from scopetools.core.audio_measurements import measure_spectral
        sr = 100e3
        t = np.arange(50000) / sr
        v = np.sin(2 * np.pi * 1e3 * t)
        result = measure_spectral(v, sr)
        assert result.channel_power > -50  # Should be reasonable.





# ---- I2C (actual decode) ----

class TestI2CPremium:
    def _make_i2c_signal(self, address, data_bytes, sample_rate=10e6, bit_time=10e-6):
        """Generate I2C SDA + SCL for a write transaction."""
        spb = int(sample_rate * bit_time)
        sda = []
        scl = []

        def add_bit(sda_val, with_clock=True):
            if with_clock:
                sda.extend([sda_val] * spb)
                scl.extend([0] * (spb // 2) + [1] * (spb // 2))
            else:
                sda.extend([sda_val] * spb)
                scl.extend([1] * spb)

        # Idle.
        sda.extend([1] * (spb * 5))
        scl.extend([1] * (spb * 5))

        # START: SDA falls while SCL high.
        sda.extend([1] * (spb // 2) + [0] * (spb // 2))
        scl.extend([1] * spb)

        # Address byte (7 bits + W).
        addr_byte = (address << 1) | 0  # Write.
        for i in range(8):
            bit = (addr_byte >> (7 - i)) & 1
            add_bit(bit)
        add_bit(0)  # ACK.

        # Data bytes.
        for byte_val in data_bytes:
            for i in range(8):
                bit = (byte_val >> (7 - i)) & 1
                add_bit(bit)
            add_bit(0)  # ACK.

        # STOP: SDA rises while SCL high.
        sda.extend([0] * (spb // 2) + [1] * (spb // 2))
        scl.extend([1] * spb)

        # Idle.
        sda.extend([1] * (spb * 5))
        scl.extend([1] * (spb * 5))

        return np.array(sda, dtype=np.float64) * 3.3, np.array(scl, dtype=np.float64) * 3.3

    def test_decode_write(self):
        from scopetools.decode.i2c import decode_i2c
        sda, scl = self._make_i2c_signal(0x50, [0xAB])
        transactions = decode_i2c(sda, scl, 10e6)
        assert len(transactions) >= 1
        t = transactions[0]
        assert t.address == 0x50
        assert not t.read  # Write.

    def test_decode_data(self):
        from scopetools.decode.i2c import decode_i2c
        sda, scl = self._make_i2c_signal(0x20, [0x42, 0xFF])
        transactions = decode_i2c(sda, scl, 10e6)
        assert len(transactions) >= 1
        assert 0x42 in transactions[0].data


# ---- SPI (deeper) ----

class TestSPIPremium:
    def test_multi_byte(self):
        from scopetools.decode.spi import decode_spi
        from tests.test_decode import _make_spi_signal
        clk, mosi = _make_spi_signal([0x12, 0x34, 0x56])
        transactions = decode_spi(clk, mosi, sample_rate=10e6)
        assert len(transactions) >= 1
        all_bytes = []
        for t in transactions:
            all_bytes.extend(t.mosi_data)
        assert 0x12 in all_bytes
        assert 0x34 in all_bytes

    def test_empty_clock(self):
        from scopetools.decode.spi import decode_spi
        clk = np.zeros(1000)  # No clock.
        mosi = np.zeros(1000)
        transactions = decode_spi(clk, mosi, sample_rate=10e6)
        assert len(transactions) == 0




# ---- Signal Generator (deeper) ----

class TestSignalGenPremium:
    def test_am_modulation_envelope(self):
        from scopetools.emulator.signal_gen import SignalGenerator
        sg = SignalGenerator({0: {"type": "am", "freq": 10e3, "amp": 0.8,
                                   "offset": 0, "noise": 0,
                                   "mod_freq": 1e3, "mod_depth": 0.5}})
        data = sg.generate(0, 50000, 1e6)
        raw = data.astype(float)
        # AM signal should have varying envelope.
        envelope = np.abs(raw)
        assert envelope.max() > envelope.min() * 1.3  # Modulation visible.

    def test_chirp_frequency_increases(self):
        from scopetools.emulator.signal_gen import SignalGenerator
        sg = SignalGenerator({0: {"type": "chirp", "freq": 1e3, "amp": 0.8,
                                   "offset": 0, "noise": 0, "freq_end": 10e3}})
        data = sg.generate(0, 50000, 1e6)
        raw = data.astype(float)
        # First half should have lower frequency (longer zero-crossings).
        first = raw[:25000]
        second = raw[25000:]
        zc1 = np.sum(np.abs(np.diff(np.signbit(first))))
        zc2 = np.sum(np.abs(np.diff(np.signbit(second))))
        assert zc2 > zc1  # More zero crossings = higher frequency.

    def test_pulse_rise_time(self):
        from scopetools.emulator.signal_gen import SignalGenerator
        sg = SignalGenerator({0: {"type": "pulse", "freq": 1e3, "amp": 0.8,
                                   "offset": 0, "noise": 0,
                                   "pulse_width": 3e-4, "rise_time": 5e-5,
                                   "fall_time": 5e-5}})
        data = sg.generate(0, 10000, 1e6)
        assert data.max() > 72  # Has high pulses.
        assert data.min() < -78   # Has low regions.

    def test_square_duty_cycle(self):
        from scopetools.emulator.signal_gen import SignalGenerator
        sg = SignalGenerator({0: {"type": "square", "freq": 1e3, "amp": 0.8,
                                   "offset": 0, "noise": 0, "duty": 0.25}})
        data = sg.generate(0, 10000, 100e3)
        high = np.sum(data > 52)
        low = np.sum(data < -48)
        # With 25% duty, high should be ~25% of total.
        ratio = high / (high + low) if (high + low) > 0 else 0
        assert 0.15 < ratio < 0.35


# ---- CLI ----

class TestCLI:
    def test_parse_channels(self):
        from scopetools.cli.main import parse_channels
        assert parse_channels("0") == [0]
        assert parse_channels("01") == [0, 1]
        assert parse_channels("0,1,2,3") == [0, 1, 2, 3]
        assert parse_channels("0123") == [0, 1, 2, 3]

    def test_capture_demo_direct(self, tmp_path):
        """Test capture logic directly (avoids subprocess migen import)."""
        from scopetools.core.device import open_device
        from scopetools.export import export
        scope = bus = open_device("demo")
        scope.configure_channel(0, range_v=4.0)
        wf = scope.capture([0], 1000, downsampling=100)
        out = str(tmp_path / "out.npz")
        export(wf, out)
        bus.close()
        assert os.path.exists(out)
        assert wf.n_samples == 1000

    def test_load_and_reexport_direct(self, tmp_path):
        """Test load + re-export directly."""
        from scopetools.core.device import open_device
        from scopetools.export import export, load
        scope = bus = open_device("demo")
        scope.configure_channel(0, range_v=4.0)
        wf = scope.capture([0], 500, downsampling=100)
        npz = str(tmp_path / "data.npz")
        export(wf, npz)
        bus.close()
        # Load and re-export.
        loaded = load(npz)
        csv = str(tmp_path / "data.csv")
        export(loaded, csv)
        assert os.path.exists(csv)
        assert loaded.n_samples == 500

    def test_decode_uart_direct(self, tmp_path):
        """Test UART decode on saved file directly."""
        from tests.test_decode import _make_uart_signal
        from scopetools.export import export, load
        from scopetools.decode.uart import decode_uart, format_decoded
        voltage = _make_uart_signal("OK", baud=9600, sample_rate=1e6)
        raw = np.clip(np.round(voltage / 3.3 * 127), -128, 127).astype(np.int8)
        wf = Waveform(
            channels={0: ChannelInfo(index=0, resolution=3.3/256)},
            raw_data={0: raw}, sample_rate=1e6)
        npz = str(tmp_path / "uart.npz")
        export(wf, npz)
        # Load and decode.
        loaded = load(npz)
        v = loaded.voltage(0)
        frames = decode_uart(v, loaded.sample_rate, 9600)
        text = format_decoded(frames, mode="ascii")
        assert "OK" in text

    def test_compute_math(self):
        """Test math expression parsing."""
        from scopetools.cli.main import _compute_math
        wf = _wf(channels=[0, 1])
        result = _compute_math(wf, "0-1", [0, 1])
        assert len(result) == wf.n_samples

    def test_compute_math_invalid(self):
        from scopetools.cli.main import _compute_math
        wf = _wf()
        with pytest.raises(ValueError):
            _compute_math(wf, "invalid", [0])
