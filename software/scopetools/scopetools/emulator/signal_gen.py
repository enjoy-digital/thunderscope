#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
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

    Produces signals as fractions of a reference amplitude (generate_signal, +/-1.0), or
    quantized as int8 ADC codes with +/-1.0 at the limits of the range (generate).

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
        self._time_offset = {ch: 0.0 for ch in range(4)}  # Phase in seconds.

    def configure_channel(self, ch, **kwargs):
        """Update signal configuration for a channel."""
        if ch not in self.signal_configs:
            self.signal_configs[ch] = dict(DEFAULT_SIGNAL_CONFIGS.get(ch, DEFAULT_SIGNAL_CONFIGS[0]))
        self.signal_configs[ch].update(kwargs)

    def generate(self, ch, n_samples, sample_rate):
        """Generate n_samples of synthetic ADC data (int8, 0 = 0V, +/-1.0 = +/-127)."""
        signal = self.generate_signal(ch, n_samples, sample_rate)
        return np.clip(np.round(signal * 127), -128, 127).astype(np.int8)

    def generate_signal(self, ch, n_samples, sample_rate):
        """Generate n_samples of the signal of a channel (float, amplitude 1.0 = reference).

        If the requested sample_rate is too low to properly represent the
        signal (< 20x the signal frequency), generates at a higher internal
        rate and decimates, just like real scope hardware does.
        """
        config = self.signal_configs.get(ch, DEFAULT_SIGNAL_CONFIGS.get(ch, DEFAULT_SIGNAL_CONFIGS[0]))
        sig_type = config["type"]
        freq     = config["freq"]
        amp      = config["amp"]
        offset   = config["offset"]
        noise    = config.get("noise", 0.0)

        # Compute time axis in seconds (phase tracked in seconds for consistency).
        duration = n_samples / sample_rate
        t_start = self._time_offset.get(ch, 0.0)
        self._time_offset[ch] = t_start + duration

        # Ensure adequate sampling: at least 50 samples per signal period.
        min_rate = freq * 50 if freq > 0 else sample_rate
        if sample_rate < min_rate:
            # Generate at higher rate, then decimate with peak preservation.
            # This mimics real scope hardware: fast ADC -> decimation engine.
            oversample = int(np.ceil(min_rate / sample_rate))
            hi_n = n_samples * oversample
            hi_rate = sample_rate * oversample
            t = t_start + np.arange(hi_n) / hi_rate

            signal = self._generate_signal(sig_type, t, freq, amp, offset, config)
            if noise > 0:
                signal = signal + noise * np.random.randn(hi_n)

            # Min/max envelope decimation (like scope peak-detect mode):
            # For each chunk, pick the sample with the largest deviation from center.
            # This preserves signal amplitude even at very low output rates.
            chunks = signal[:n_samples * oversample].reshape(n_samples, oversample)
            chunk_min = np.min(chunks, axis=1)
            chunk_max = np.max(chunks, axis=1)
            # Pick min or max depending on which has larger deviation from center.
            signal = np.where(
                np.abs(chunk_max) > np.abs(chunk_min),
                chunk_max, chunk_min)
        else:
            t = t_start + np.arange(n_samples) / sample_rate

            signal = self._generate_signal(sig_type, t, freq, amp, offset, config)
            if noise > 0:
                signal = signal + noise * np.random.randn(n_samples)

        return signal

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
            jitter_s = config.get("jitter", 0)  # Timing jitter in seconds (RMS).
            if jitter_s > 0 and freq > 0:
                # Build jittered clock: each edge gets a random timing offset.
                period = 1.0 / freq
                n_periods = int((t[-1] - t[0]) / period) + 2
                rng = np.random.RandomState(config.get("seed", 77))
                # Cumulative jitter: each edge offset accumulates.
                edge_jitter = rng.randn(n_periods * 2) * jitter_s
                # Build jittered edge times.
                signal = np.full_like(t, -1.0)  # Start low.
                for k in range(n_periods):
                    rise_time = t[0] + k * period + edge_jitter[k * 2]
                    fall_time = t[0] + (k + duty) * period + edge_jitter[k * 2 + 1]
                    signal[(t >= rise_time) & (t < fall_time)] = 1.0
                return amp * signal + offset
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

        elif sig_type == "nrz":
            # Random NRZ (Non-Return-to-Zero) data pattern.
            # freq = bit rate, each bit is one period of the bit clock.
            # Generates random 0/1 bits with configurable rise/fall time.
            if freq <= 0:
                return np.full_like(t, offset)
            bit_period = 1.0 / freq
            rise_time = config.get("rise_time", bit_period * 0.15)
            # Generate random bits (seeded by channel for reproducibility across captures).
            n_bits = int(np.ceil((t[-1] - t[0]) / bit_period)) + 2
            seed = config.get("seed", 42)
            rng = np.random.RandomState(seed)
            bits = rng.randint(0, 2, size=n_bits)
            # Map time to bit index and build signal.
            bit_idx = ((t - t[0]) / bit_period).astype(int)
            bit_idx = np.clip(bit_idx, 0, len(bits) - 1)
            target = bits[bit_idx].astype(np.float64) * 2.0 - 1.0  # Map 0/1 to -1/+1.
            # Apply rise/fall time with exponential smoothing.
            signal = _apply_rise_fall(target, t, rise_time)
            return amp * signal + offset

        elif sig_type == "prbs":
            # PRBS (Pseudo-Random Bit Sequence) using LFSR.
            # freq = bit rate. More deterministic than nrz.
            if freq <= 0:
                return np.full_like(t, offset)
            bit_period = 1.0 / freq
            rise_time = config.get("rise_time", bit_period * 0.15)
            prbs_order = config.get("prbs_order", 7)  # PRBS-7 default.
            # Generate PRBS bits.
            n_bits = int(np.ceil((t[-1] - t[0]) / bit_period)) + 2
            bits = _generate_prbs(n_bits, order=prbs_order)
            bit_idx = ((t - t[0]) / bit_period).astype(int)
            bit_idx = np.clip(bit_idx, 0, len(bits) - 1)
            target = bits[bit_idx].astype(np.float64) * 2.0 - 1.0
            signal = _apply_rise_fall(target, t, rise_time)
            return amp * signal + offset

        elif sig_type == "uart":
            # Generate UART signal (8N1) transmitting a text message.
            # freq = baud rate. config["message"] = text to send.
            if freq <= 0:
                return np.full_like(t, amp) + offset  # Idle high.
            message = config.get("message", "Hello Thunderscope!")
            bit_time = 1.0 / freq
            rise_time = config.get("rise_time", bit_time * 0.05)
            # Build bit sequence: idle, then [start + 8 data + stop] per byte, with gaps.
            bits_list = [1] * max(1, int(freq * 0.0001))  # 0.1ms idle start.
            for ch in message:
                byte_val = ord(ch)
                bits_list.append(0)  # Start bit.
                for i in range(8):
                    bits_list.append((byte_val >> i) & 1)
                bits_list.append(1)  # Stop bit.
                bits_list.extend([1] * max(1, int(freq * 0.00005)))  # Short gap.
            bits_list.extend([1] * max(1, int(freq * 0.0002)))  # Short tail.
            # Repeat to fill capture.
            total_bits_needed = int((t[-1] - t[0]) / bit_time) + 2
            while len(bits_list) < total_bits_needed:
                bits_list.extend(bits_list[:])  # Repeat message.
            bits = np.array(bits_list[:total_bits_needed], dtype=np.float64)
            bit_idx = ((t - t[0]) / bit_time).astype(int)
            bit_idx = np.clip(bit_idx, 0, len(bits) - 1)
            target = bits[bit_idx] * 2.0 - 1.0  # Map 0/1 to -1/+1.
            signal = _apply_rise_fall(target, t, rise_time)
            return amp * signal + offset

        else:
            raise ValueError(f"Unknown signal type: {sig_type!r}")


def _apply_rise_fall(target, t, rise_time):
    """Apply exponential rise/fall smoothing to a digital signal."""
    if rise_time <= 0 or len(t) < 2:
        return target.copy()
    dt = t[1] - t[0]  # Sample period.
    # Number of samples in the rise time.
    samples_per_rise = max(1, rise_time / dt)
    alpha = min(1.0, 2.0 / samples_per_rise)
    signal = np.empty_like(target)
    signal[0] = target[0]
    for i in range(1, len(signal)):
        signal[i] = signal[i - 1] + alpha * (target[i] - signal[i - 1])
    return signal


def _generate_prbs(n_bits, order=7):
    """Generate maximal-length PRBS using Galois LFSR.

    Galois LFSR feedback polynomials (verified maximal-length):
        PRBS-7:  x^7 + x^6 + 1         -> mask 0x60
        PRBS-9:  x^9 + x^5 + 1         -> mask 0x110
        PRBS-11: x^11 + x^9 + 1        -> mask 0x500
        PRBS-15: x^15 + x^14 + 1       -> mask 0x6000
        PRBS-23: x^23 + x^18 + 1       -> mask 0x040000
        PRBS-31: x^31 + x^28 + 1       -> mask 0x10000000
    """
    # Galois LFSR feedback masks (XOR taps applied during shift).
    masks = {
        7:  0x60,
        9:  0x110,
        11: 0x500,
        15: 0x6000,
        23: 0x040000,
        31: 0x10000000,
    }
    mask = masks.get(order, 0x60)
    max_val = (1 << order) - 1
    state = 1  # Non-zero initial state.
    bits = np.zeros(n_bits, dtype=np.int8)
    for i in range(n_bits):
        bits[i] = state & 1
        lsb = state & 1
        state >>= 1
        if lsb:
            state ^= mask
        state &= max_val
    return bits
