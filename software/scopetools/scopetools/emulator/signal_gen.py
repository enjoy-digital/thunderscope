#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import numpy as np

# Signal Generator ---------------------------------------------------------------------------------

# Default per-channel signal configurations.
DEFAULT_SIGNAL_CONFIGS = {
    0: {"type": "sine",     "freq": 1e3, "amp": 0.8, "offset": 0.0, "noise": 0.02},
    1: {"type": "square",   "freq": 1e3, "amp": 0.6, "offset": 0.0, "noise": 0.02},
    2: {"type": "triangle", "freq": 5e3, "amp": 0.5, "offset": 0.0, "noise": 0.02},
    3: {"type": "sine",     "freq": 10e3,"amp": 0.4, "offset": 0.0, "noise": 0.05},
}

class SignalGenerator:
    """Generates synthetic waveform data for emulator mode.

    Produces uint8 arrays (0-255) as if coming from the real ADC.
    The center value (128) represents 0V.
    """
    def __init__(self, signal_configs=None):
        # Start from defaults and merge any user overrides.
        self.signal_configs = {ch: dict(cfg) for ch, cfg in DEFAULT_SIGNAL_CONFIGS.items()}
        if signal_configs:
            for ch, overrides in signal_configs.items():
                if ch in self.signal_configs:
                    self.signal_configs[ch].update(overrides)
                else:
                    base = dict(DEFAULT_SIGNAL_CONFIGS.get(0, {}))
                    base.update(overrides)
                    self.signal_configs[ch] = base
        self._phase = {ch: 0.0 for ch in range(4)}

    def configure_channel(self, ch, **kwargs):
        """Update signal configuration for a channel."""
        if ch not in self.signal_configs:
            self.signal_configs[ch] = dict(DEFAULT_SIGNAL_CONFIGS.get(ch, DEFAULT_SIGNAL_CONFIGS[0]))
        self.signal_configs[ch].update(kwargs)

    def generate(self, ch, n_samples, sample_rate):
        """Generate n_samples of synthetic ADC data for channel ch.

        Returns:
            np.ndarray of uint8 values.
        """
        config = self.signal_configs.get(ch, DEFAULT_SIGNAL_CONFIGS.get(ch, DEFAULT_SIGNAL_CONFIGS[0]))
        sig_type = config["type"]
        freq     = config["freq"]
        amp      = config["amp"]
        offset   = config["offset"]
        noise    = config.get("noise", 0.0)

        t = (np.arange(n_samples) + self._phase.get(ch, 0)) / sample_rate
        self._phase[ch] = self._phase.get(ch, 0) + n_samples

        signal = self._generate_signal(sig_type, t, freq, amp, offset)

        # Add noise.
        if noise > 0:
            signal = signal + noise * np.random.randn(n_samples)

        # Convert to uint8 (center=128, full-scale=0-255).
        adc_data = np.clip(signal * 127 + 128, 0, 255).astype(np.uint8)
        return adc_data

    @staticmethod
    def _generate_signal(sig_type, t, freq, amp, offset):
        """Generate a normalized signal (-1.0 to 1.0 range before amp/offset)."""
        phase = 2 * np.pi * freq * t
        if sig_type == "sine":
            return amp * np.sin(phase) + offset
        elif sig_type == "square":
            return amp * np.sign(np.sin(phase)) + offset
        elif sig_type == "triangle":
            return amp * (2 * np.abs(2 * (freq * t % 1) - 1) - 1) + offset
        elif sig_type == "sawtooth":
            return amp * (2 * (freq * t % 1) - 1) + offset
        elif sig_type == "noise":
            return amp * np.random.randn(len(t)) + offset
        elif sig_type == "dc":
            return np.full(len(t), offset)
        elif sig_type == "ramp":
            return amp * (np.arange(len(t)) % 256) / 128 - 1 + offset
        else:
            raise ValueError(f"Unknown signal type: {sig_type!r}")
