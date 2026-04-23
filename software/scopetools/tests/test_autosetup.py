"""Unit tests for the shared autosetup algorithm (no hardware required)."""

import unittest

from scopetools.core.scope_driver import ScopeDriver, create_bus
from scopetools.core.scope_tables import TIME_DIV_STEPS, VDIV_STEPS


class AutosetupOnEmulator(unittest.TestCase):
    def setUp(self):
        self.bus = create_bus("demo", signal_configs={
            0: {"type": "sine", "freq": 1_000.0, "amp": 0.6},
            1: {"type": "sine", "freq": 10_000.0, "amp": 0.3},
        })
        self.bus.open()
        self.scope = ScopeDriver(self.bus)
        self.scope.init()

    def tearDown(self):
        self.bus.close()

    def test_single_channel(self):
        result = self.scope.autosetup(channels=[0])
        self.assertEqual(result.channels, [0])
        self.assertIn(0, result.vdiv_index)
        self.assertGreater(result.dominant_freq_hz, 0)
        # 1 kHz tone → expect low-microsecond or millisecond timebase.
        self.assertLess(result.timebase_s, 1.0)
        self.assertGreater(result.timebase_s, 1e-9)
        self.assertEqual(result.trigger_source, 0)

    def test_multi_channel_picks_strongest_as_trigger(self):
        result = self.scope.autosetup(channels=[0, 1])
        self.assertEqual(set(result.channels), {0, 1})
        # CH0 (amp 0.6) is louder than CH1 (amp 0.3) — the trigger source
        # should go to the channel with the strongest fundamental, since
        # a louder signal is a more reliable trigger.
        self.assertEqual(result.trigger_source, 0)

    def test_coupling_and_bwl_are_reported(self):
        result = self.scope.autosetup(channels=[0])
        self.assertIn(0, result.coupling)
        self.assertIn(result.coupling[0], {"dc", "ac"})
        self.assertEqual(result.bwl[0], "full")

    def test_summary_is_well_formed(self):
        result = self.scope.autosetup(channels=[0])
        s = result.summary()
        self.assertIn("Auto:", s)
        self.assertIn("CH1", s)
        self.assertIn("/div", s)

    def test_defaults_to_ch0(self):
        result = self.scope.autosetup()
        self.assertEqual(result.channels, [0])


if __name__ == "__main__":
    unittest.main()
