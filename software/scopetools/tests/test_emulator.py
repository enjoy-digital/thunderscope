#!/usr/bin/env python3

# Tests for scopetools.emulator (MockBus + SignalGenerator)

import numpy as np
import pytest
from scopetools.emulator.mock_bus import MockBus, MockRegister, MockRegs
from scopetools.emulator.signal_gen import SignalGenerator


class TestMockRegister:
    def test_write_read(self):
        reg = MockRegister("test")
        reg.write(42)
        assert reg.read() == 42

    def test_default_zero(self):
        reg = MockRegister("test")
        assert reg.read() == 0

    def test_read_handler(self):
        handler = lambda name, val: val + 10
        reg = MockRegister("test", read_handler=handler)
        reg.write(5)
        assert reg.read() == 15


class TestMockRegs:
    def test_dynamic_creation(self):
        regs = MockRegs()
        regs.some_register.write(123)
        assert regs.some_register.read() == 123

    def test_different_registers(self):
        regs = MockRegs()
        regs.reg_a.write(1)
        regs.reg_b.write(2)
        assert regs.reg_a.read() == 1
        assert regs.reg_b.read() == 2


class TestMockBus:
    def test_open_close(self):
        bus = MockBus()
        bus.open()
        bus.close()  # Should not raise.

    def test_spi_status_always_done(self):
        bus = MockBus()
        assert bus.regs.spi_status.read() == 1

    def test_dma_done(self):
        bus = MockBus()
        assert bus.regs.adc0_dma_done.read() == 1

    def test_generate(self):
        bus = MockBus()
        data = bus.generate(0, 1000, 1e6)
        assert isinstance(data, np.ndarray)
        assert data.dtype == np.uint8
        assert len(data) == 1000


class TestSignalGenerator:
    def test_sine(self):
        sg = SignalGenerator()
        data = sg.generate(0, 10000, 100e3)
        assert data.dtype == np.uint8
        assert len(data) == 10000
        pp = int(data.max()) - int(data.min())
        assert pp > 100  # Should have visible amplitude.

    def test_all_basic_types(self):
        for sig_type in ["sine", "square", "triangle", "sawtooth", "noise", "dc", "ramp"]:
            sg = SignalGenerator({0: {"type": sig_type, "freq": 1e3, "amp": 0.5, "offset": 0, "noise": 0}})
            data = sg.generate(0, 1000, 100e3)
            assert len(data) == 1000

    def test_advanced_types(self):
        for sig_type in ["am", "fm", "chirp", "pulse", "multitone"]:
            sg = SignalGenerator({0: {"type": sig_type, "freq": 1e3, "amp": 0.5, "offset": 0, "noise": 0}})
            data = sg.generate(0, 1000, 100e3)
            assert len(data) == 1000

    def test_configure_channel(self):
        sg = SignalGenerator()
        sg.configure_channel(0, type="square", freq=5e3)
        config = sg.signal_configs[0]
        assert config["type"] == "square"
        assert config["freq"] == 5e3

    def test_unknown_type_raises(self):
        sg = SignalGenerator({0: {"type": "invalid", "freq": 1e3, "amp": 0.5, "offset": 0, "noise": 0}})
        with pytest.raises(ValueError):
            sg.generate(0, 100, 1e6)

    def test_slow_sample_rate_not_flat(self):
        """At slow sample rates, signal should not be flat (min/max decimation)."""
        sg = SignalGenerator()
        data = sg.generate(0, 10000, 2e3)  # 2kSa/s for 1kHz signal.
        pp = int(data.max()) - int(data.min())
        assert pp > 100, f"Signal is flat at slow rate: pp={pp}"

    def test_dc_offset(self):
        sg = SignalGenerator({0: {"type": "dc", "freq": 0, "amp": 0, "offset": 0.5, "noise": 0}})
        data = sg.generate(0, 100, 1e6)
        mean = np.mean(data.astype(float))
        assert abs(mean - (128 + 0.5 * 127)) < 5
