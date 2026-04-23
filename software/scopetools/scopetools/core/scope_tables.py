"""Instrument step tables used by both the core (autosetup) and GUI.

Kept in core/ so `scopetools.core.autosetup` doesn't have to import from
the GUI package (which would pull in dearpygui in headless/CLI paths).
"""

# V/div steps in 1-2-5 sequence: (label, volts_per_div).
VDIV_STEPS = [
    ("5 mV",   0.005), ("10 mV",  0.010), ("20 mV",  0.020),
    ("50 mV",  0.050), ("100 mV", 0.100), ("200 mV", 0.200), ("500 mV", 0.500),
    ("1 V",    1.0),   ("2 V",    2.0),   ("5 V",    5.0),
    ("10 V",  10.0),   ("20 V",  20.0),   ("50 V",  50.0),   ("100 V", 100.0),
]

# Standard 1-2-5 time/div sequence: (label, seconds_per_div).
TIME_DIV_STEPS = [
    ("1 ns",   1e-9),  ("2 ns",   2e-9),  ("5 ns",   5e-9),
    ("10 ns",  10e-9), ("20 ns",  20e-9), ("50 ns",  50e-9),
    ("100 ns", 100e-9),("200 ns", 200e-9),("500 ns", 500e-9),
    ("1 us",   1e-6),  ("2 us",   2e-6),  ("5 us",   5e-6),
    ("10 us",  10e-6), ("20 us",  20e-6), ("50 us",  50e-6),
    ("100 us", 100e-6),("200 us", 200e-6),("500 us", 500e-6),
    ("1 ms",   1e-3),  ("2 ms",   2e-3),  ("5 ms",   5e-3),
    ("10 ms",  10e-3), ("20 ms",  20e-3), ("50 ms",  50e-3),
    ("100 ms", 100e-3),("200 ms", 200e-3),("500 ms", 500e-3),
    ("1 s",    1.0),
]

# 8 divisions on screen → full-scale voltage = V/div * 8.
AFE_DIVS_PER_SCREEN = 8

# Horizontal shows 10 divisions.
N_TIME_DIVS = 10

# Hardware native sample rate (1 GSa/s per ADC).
BASE_SAMPLE_RATE = 1e9
