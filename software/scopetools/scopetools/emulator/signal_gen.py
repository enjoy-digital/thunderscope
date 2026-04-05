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
    """Advanced synthetic waveform generator for emulator mode.

    Produces uint8 arrays (0-255) as if coming from the real ADC.
    Center value (128) = 0V.

    Supported signal types:
        Basic:    sine, square, triangle, sawtooth, noise, dc, ramp
        Advanced: am, fm, chirp, pulse, multitone
    """
    def __init__(self, signal_configs=None):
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
        """Generate n_samples of synthetic ADC data."""
        config = self.signal_configs.get(ch, DEFAULT_SIGNAL_CONFIGS.get(ch, DEFAULT_SIGNAL_CONFIGS[0]))
        sig_type = config["type"]
        freq     = config["freq"]
        amp      = config["amp"]
        offset   = config["offset"]
        noise    = config.get("noise", 0.0)

        t = (np.arange(n_samples) + self._phase.get(ch, 0)) / sample_rate
        self._phase[ch] = self._phase.get(ch, 0) + n_samples

        signal = self._generate_signal(sig_type, t, freq, amp, offset, config)

        if noise > 0:
            signal = signal + noise * np.random.randn(n_samples)

        adc_data = np.clip(signal * 127 + 128, 0, 255).astype(np.uint8)
        return adc_data

    @staticmethod
    def _generate_signal(sig_type, t, freq, amp, offset, config=None):
        """Generate signal. Config dict provides extra parameters for advanced types."""
        config = config or {}
        phase = 2 * np.pi * freq * t

        # --- Basic signals ---
        if sig_type == "sine":
            return amp * np.sin(phase) + offset

        elif sig_type == "square":
            duty = config.get("duty", 0.5)
            return amp * (2.0 * ((freq * t) % 1.0 < duty) - 1.0) + offset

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

        # --- Advanced signals ---
        elif sig_type == "am":
            # Amplitude modulation.
            mod_freq = config.get("mod_freq", freq / 10)
            mod_depth = config.get("mod_depth", 0.5)  # 0-1
            carrier = np.sin(phase)
            envelope = 1.0 + mod_depth * np.sin(2 * np.pi * mod_freq * t)
            return amp * carrier * envelope + offset

        elif sig_type == "fm":
            # Frequency modulation.
            mod_freq = config.get("mod_freq", freq / 10)
            mod_index = config.get("mod_index", 5.0)  # Deviation / mod_freq
            fm_phase = 2 * np.pi * freq * t + mod_index * np.sin(2 * np.pi * mod_freq * t)
            return amp * np.sin(fm_phase) + offset

        elif sig_type == "chirp":
            # Linear frequency sweep.
            freq_end = config.get("freq_end", freq * 10)
            duration = t[-1] - t[0] if len(t) > 1 else 1.0
            # Instantaneous frequency: f(t) = f0 + (f1-f0)*t/T
            k = (freq_end - freq) / duration if duration > 0 else 0
            chirp_phase = 2 * np.pi * (freq * t + 0.5 * k * t * t)
            return amp * np.sin(chirp_phase) + offset

        elif sig_type == "pulse":
            # Pulse with configurable rise/fall time and width.
            period = 1.0 / freq if freq > 0 else 1.0
            width = config.get("pulse_width", period * 0.3)
            rise_time = config.get("rise_time", period * 0.05)
            fall_time = config.get("fall_time", period * 0.05)

            t_mod = t % period
            signal = np.zeros_like(t)
            # Rising edge.
            mask_rise = (t_mod >= 0) & (t_mod < rise_time)
            if rise_time > 0:
                signal[mask_rise] = t_mod[mask_rise] / rise_time
            # High.
            mask_high = (t_mod >= rise_time) & (t_mod < rise_time + width)
            signal[mask_high] = 1.0
            # Falling edge.
            mask_fall = (t_mod >= rise_time + width) & (t_mod < rise_time + width + fall_time)
            if fall_time > 0:
                signal[mask_fall] = 1.0 - (t_mod[mask_fall] - rise_time - width) / fall_time
            return amp * (2.0 * signal - 1.0) + offset

        elif sig_type == "multitone":
            # Sum of multiple frequencies.
            freqs = config.get("frequencies", [freq, freq * 2, freq * 3])
            amps = config.get("amplitudes", [1.0] * len(freqs))
            signal = np.zeros_like(t)
            for f, a in zip(freqs, amps):
                signal += a * np.sin(2 * np.pi * f * t)
            # Normalize.
            peak = np.max(np.abs(signal)) if np.max(np.abs(signal)) > 0 else 1
            return amp * signal / peak + offset

        else:
            raise ValueError(f"Unknown signal type: {sig_type!r}")
