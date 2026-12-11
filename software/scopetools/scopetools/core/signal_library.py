#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

# Signal Library -----------------------------------------------------------------------------------

# Built-in signal presets for learning and demonstration.
# Each entry configures the 4-channel signal generator with a description.

SIGNAL_LIBRARY = {
    "Basic Waveforms": {
        "description": "Fundamental signal types: sine, square, triangle, sawtooth.",
        "channels": {
            0: {"type": "sine",     "freq": 1e3, "amp": 0.8, "noise": 0.01},
            1: {"type": "square",   "freq": 1e3, "amp": 0.8, "noise": 0.01},
            2: {"type": "triangle", "freq": 1e3, "amp": 0.8, "noise": 0.01},
            3: {"type": "sawtooth", "freq": 1e3, "amp": 0.8, "noise": 0.01},
        },
    },
    "AM Modulation": {
        "description": "Amplitude modulated carrier (1kHz carrier, 100Hz modulation at 50% depth).",
        "channels": {
            0: {"type": "am",   "freq": 1e3, "amp": 0.8, "mod_freq": 100, "mod_depth": 0.5, "noise": 0.01},
            1: {"type": "sine", "freq": 100, "amp": 0.4, "noise": 0.01},  # Modulation signal.
            2: {"type": "sine", "freq": 1e3, "amp": 0.8, "noise": 0.01},  # Carrier reference.
        },
    },
    "FM Modulation": {
        "description": "Frequency modulated signal (10kHz carrier, 500Hz modulation).",
        "channels": {
            0: {"type": "fm",   "freq": 10e3, "amp": 0.8, "mod_freq": 500, "mod_index": 5, "noise": 0.01},
            1: {"type": "sine", "freq": 500, "amp": 0.4, "noise": 0.01},
        },
    },
    "Frequency Sweep (Chirp)": {
        "description": "Linear frequency sweep from 1kHz to 50kHz.",
        "channels": {
            0: {"type": "chirp", "freq": 1e3, "amp": 0.8, "freq_end": 50e3, "noise": 0.01},
        },
    },
    "Digital Pulse": {
        "description": "Digital pulse with realistic rise/fall times.",
        "channels": {
            0: {"type": "pulse", "freq": 10e3, "amp": 0.8, "pulse_width": 3e-5, "rise_time": 2e-6, "fall_time": 2e-6, "noise": 0.02},
            1: {"type": "pulse", "freq": 10e3, "amp": 0.8, "pulse_width": 5e-5, "rise_time": 1e-7, "fall_time": 1e-7, "noise": 0.02},
        },
    },
    "Noisy Signal": {
        "description": "Clean sine vs increasingly noisy. CH1=clean, CH2=noisy, CH3=very noisy.",
        "channels": {
            0: {"type": "sine", "freq": 1e3, "amp": 0.3, "noise": 0.01},
            1: {"type": "sine", "freq": 1e3, "amp": 0.3, "noise": 0.4},
            2: {"type": "sine", "freq": 1e3, "amp": 0.3, "noise": 0.8},
        },
    },
    "Multi-Tone (IMD Test)": {
        "description": "Two-tone signal for intermodulation distortion testing.",
        "channels": {
            0: {"type": "multitone", "freq": 1e3, "amp": 0.8,
                "frequencies": [1e3, 1.1e3], "amplitudes": [1.0, 1.0], "noise": 0.01},
            1: {"type": "sine", "freq": 1e3, "amp": 0.8, "noise": 0.01},
        },
    },
    "Clock Jitter": {
        "description": "1MHz clock with 5ns RMS timing jitter. CH1=jittery, CH2=clean reference.",
        "channels": {
            0: {"type": "square", "freq": 1e6, "amp": 0.8, "noise": 0.02, "jitter": 5e-9},
            1: {"type": "square", "freq": 1e6, "amp": 0.8, "noise": 0.01, "jitter": 0},
        },
    },
    "Power Rail Ripple": {
        "description": "DC rail with switching ripple (simulates SMPS output). Use AC coupling.",
        "channels": {
            0: {"type": "sine", "freq": 500e3, "amp": 0.05, "offset": 0.9, "noise": 0.01},
            1: {"type": "sine", "freq": 500e3, "amp": 0.02, "offset": 0.9, "noise": 0.005},
        },
    },
    "Phase Difference": {
        "description": "Two sines with 90-degree phase difference. Use XY mode for circle.",
        "channels": {
            0: {"type": "sine", "freq": 1e3, "amp": 0.8, "noise": 0.01},
            1: {"type": "sine", "freq": 1e3, "amp": 0.8, "noise": 0.01},
            # Note: phase difference is achieved via the signal generator's internal phase tracking.
        },
    },
    "Serial NRZ (Eye Diagram)": {
        "description": "1 Mbit/s random NRZ data with rise time. Eye tab: set 1.0 Mbit/s.",
        "channels": {
            0: {"type": "nrz", "freq": 1e6, "amp": 0.8, "rise_time": 200e-9, "noise": 0.03, "seed": 42},
            1: {"type": "nrz", "freq": 1e6, "amp": 0.8, "rise_time": 400e-9, "noise": 0.08, "seed": 99},
        },
    },
    "PRBS-7 (Eye Diagram)": {
        "description": "1 Mbit/s PRBS-7 pattern. Eye tab: set 1.0 Mbit/s. Compare CH1 (clean) vs CH2 (noisy).",
        "channels": {
            0: {"type": "prbs", "freq": 1e6, "amp": 0.8, "rise_time": 200e-9, "noise": 0.03, "prbs_order": 7},
            1: {"type": "prbs", "freq": 1e6, "amp": 0.8, "rise_time": 400e-9, "noise": 0.08, "prbs_order": 7},
        },
    },
    "High-Speed Serial (Eye)": {
        "description": "10 Mbit/s NRZ with ISI. Eye tab: set 10.0 Mbit/s.",
        "channels": {
            0: {"type": "nrz", "freq": 10e6, "amp": 0.8, "rise_time": 15e-9, "noise": 0.02, "seed": 7},
            1: {"type": "nrz", "freq": 10e6, "amp": 0.8, "rise_time": 40e-9, "noise": 0.06, "seed": 13},
        },
    },
    "Rich Harmonics (FFT Demo)": {
        "description": "Square wave (rich odd harmonics) + multi-tone. Ideal for FFT and Harmonics tabs.",
        "channels": {
            0: {"type": "square", "freq": 1e3, "amp": 0.8, "noise": 0.01},
            1: {"type": "multitone", "freq": 1e3, "amp": 0.7,
                "frequencies": [1e3, 2.5e3, 4e3, 7e3], "amplitudes": [1.0, 0.6, 0.3, 0.15], "noise": 0.01},
        },
    },
    "Lissajous (XY Demo)": {
        "description": "Sine 1kHz vs Sine 3kHz. XY tab shows a 3-lobe Lissajous figure.",
        "channels": {
            0: {"type": "sine", "freq": 1e3, "amp": 0.8, "noise": 0.01},
            1: {"type": "sine", "freq": 3e3, "amp": 0.8, "noise": 0.01},
        },
    },
    "UART Data (Decode Demo)": {
        "description": "115200 baud UART sending 'Hello!'. Decode with: scope decode uart",
        "channels": {
            0: {"type": "uart", "freq": 115200, "amp": 0.8, "noise": 0.02,
                "message": "Hello!", "rise_time": 200e-9},
        },
    },
    "PWM Signal (Decode Demo)": {
        "description": "10kHz PWM at 75% duty. Common in motor control and LED dimming.",
        "channels": {
            0: {"type": "square", "freq": 10e3, "amp": 0.8, "noise": 0.02, "duty": 0.75},
            1: {"type": "square", "freq": 10e3, "amp": 0.8, "noise": 0.02, "duty": 0.25},
        },
    },
    "Frequency Jitter (Trend Demo)": {
        "description": "Sine with slight noise causing frequency jitter. Trend/M.Hist shows distribution.",
        "channels": {
            0: {"type": "sine", "freq": 1e3, "amp": 0.8, "noise": 0.08},
        },
    },
}


def get_library_names():
    """Return list of signal library preset names."""
    return list(SIGNAL_LIBRARY.keys())


def get_library_entry(name):
    """Get a signal library entry by name."""
    return SIGNAL_LIBRARY.get(name)


def apply_library_to_generator(name, signal_gen):
    """Apply a signal library preset to a SignalGenerator."""
    entry = get_library_entry(name)
    if entry is None:
        return False
    for ch, config in entry.get("channels", {}).items():
        signal_gen.configure_channel(ch, **config)
    return True
