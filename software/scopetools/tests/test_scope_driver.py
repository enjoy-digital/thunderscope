#!/usr/bin/env python3

# Tests for scopetools.core.scope_driver

import pytest
from scopetools.core.scope_driver import ScopeDriver, create_bus
from scopetools.core.waveform import Waveform
from scopetools.emulator.mock_bus import MockBus


class TestCreateBus:
    def test_demo_mode(self):
        bus = create_bus("demo")
        assert isinstance(bus, MockBus)

    def test_demo_open_close(self):
        bus = create_bus("demo")
        bus.open()
        bus.close()


class TestScopeDriver:
    @pytest.fixture
    def scope(self):
        bus = create_bus("demo")
        bus.open()
        s = ScopeDriver(bus)
        s.init()
        yield s
        bus.close()

    def test_init(self, scope):
        assert scope._initialized

    def test_configure_channel(self, scope):
        info = scope.configure_channel(0, range_v=10.0, coupling="dc")
        assert info.index == 0
        assert info.coupling == "dc"

    def test_capture_single_channel(self, scope):
        scope.configure_channel(0, range_v=4.0)
        wf = scope.capture([0], 5000, downsampling=100)
        assert isinstance(wf, Waveform)
        assert wf.n_samples == 5000
        assert 0 in wf.raw_data

    def test_capture_multi_channel(self, scope):
        scope.configure_channel(0, range_v=4.0)
        scope.configure_channel(1, range_v=4.0)
        wf = scope.capture([0, 1], 3000, downsampling=100)
        assert 0 in wf.raw_data
        assert 1 in wf.raw_data

    def test_capture_resolution_scales_with_range(self, scope):
        scope.configure_channel(0, range_v=4.0)
        wf1 = scope.capture([0], 1000, downsampling=100)
        scope.configure_channel(0, range_v=8.0)
        wf2 = scope.capture([0], 1000, downsampling=100)
        # Higher range -> higher resolution -> higher voltage values.
        assert wf2.channels[0].resolution > wf1.channels[0].resolution

    def test_capture_continuous(self, scope):
        scope.configure_channel(0, range_v=4.0)
        gen = scope.capture_continuous([0], 1000, downsampling=100)
        wf1 = next(gen)
        wf2 = next(gen)
        assert isinstance(wf1, Waveform)
        assert isinstance(wf2, Waveform)
