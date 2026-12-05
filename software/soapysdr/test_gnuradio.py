#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause
#
# Test of the Thunderscope SoapySDR module with the GNU Radio Soapy source (gr-soapy), on the
# simulated device: same calls as the "Soapy Custom Source" block of GNU Radio Companion.
#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>

import sys

import numpy as np
from gnuradio import gr, blocks, soapy

SAMPLES  = 200000
failures = 0

def check(cond, msg):
    global failures
    if not cond:
        failures += 1
        print(f"  FAIL: {msg}")
    return cond

def run(nchan, fmt, rate, settings=None):
    """Flowgraph: soapy source -> head -> vector sink (per channel); returns the samples and the source."""
    tb  = gr.top_block()
    src = soapy.source("driver=thunderscope", fmt, nchan, "device=sim:realtime=1", "", [""] * nchan,
        settings or [""] * nchan)
    src.set_sample_rate(0, rate)
    sinks = []
    for ch in range(nchan):
        src.set_bandwidth(ch, 0)
        src.set_antenna(ch, "DC")
        src.set_frequency(ch, 0)
        src.set_frequency_correction(ch, 0)
        src.set_gain_mode(ch, False)
        src.set_gain(ch, 20)
        src.set_dc_offset_mode(ch, False)
        src.set_dc_offset(ch, 0)
        src.set_iq_balance(ch, 0)
        if fmt == "fc32":
            head, sink = blocks.head(gr.sizeof_gr_complex, SAMPLES), blocks.vector_sink_c()
            tb.connect((src, ch), head, sink)
        else:
            # Complex integers: vectors of 2 values (I, Q).
            item = gr.sizeof_short if fmt == "sc16" else gr.sizeof_char
            head = blocks.head(item * 2, SAMPLES)
            v2s  = blocks.vector_to_stream(item, 2)
            sink = blocks.vector_sink_s() if fmt == "sc16" else blocks.vector_sink_b()
            tb.connect((src, ch), head, v2s, sink)
        sinks.append(sink)
    tb.run()
    data = []
    for sink in sinks:
        d = np.array(sink.data())
        if fmt == "sc8":
            d = d.astype(np.int8)
        if fmt != "fc32":
            d = d.reshape(-1, 2)
            d = d[:, 0] + 1j * d[:, 1]
        data.append(d)
    return data, src

def test(nchan, fmt, rate, scale):
    data, src = run(nchan, fmt, rate)
    actual = src.get_sample_rate(0)
    check(abs(actual / rate - 1) < 0.01, f"sample rate {actual}")
    text = []
    for ch, d in enumerate(data):
        expected = 1e6 * (ch + 1)
        volts = d.real * scale(src, ch)
        v = volts - np.mean(volts)
        f = np.count_nonzero((v[:-1] < 0) & (v[1:] >= 0)) * actual / len(v)
        check(len(d) == SAMPLES, f"CH{ch + 1}: {len(d)} samples")
        check(not np.any(d.imag), f"CH{ch + 1}: Q != 0")
        check(0.27 < np.max(volts) < 0.32 and -0.32 < np.min(volts) < -0.27,
            f"CH{ch + 1}: min/max {np.min(volts):+.3f}/{np.max(volts):+.3f}V")
        check(abs(f - expected) < 0.01 * expected, f"CH{ch + 1}: {f/1e6:.4f}MHz, expected {expected/1e6:.0f}MHz")
        text.append(f"CH{ch + 1}: max {np.max(volts):+.3f}V freq {f/1e6:.3f}MHz")
    check(abs(src.get_gain(0) - 20) < 0.01 and src.get_antenna(0) == "DC", "gain/antenna readback")
    return "; ".join(text)

def test_settings():
    """Per-channel "Other settings" of the block, non-standard sample rate."""
    tb  = gr.top_block()
    src = soapy.source("driver=thunderscope", "fc32", 2, "device=sim", "", ["", ""],
        ["range=2,offset=0.1,probe=1", "coupling=AC"])
    src.set_sample_rate(0, 3e6)
    # The stream is set up when the flowgraph starts: until then, the rate is the one of 1 channel.
    check(src.get_sample_rate(0) == 1e9 / 333, f"sample rate {src.get_sample_rate(0)}")
    check(abs(float(src.read_setting(0, "range")) - 2.28) < 0.01, "range of channel 0")
    check(float(src.read_setting(0, "offset")) == 0.1, "offset of channel 0")
    check(src.read_setting(1, "coupling") == "AC" and src.get_antenna(1) == "AC", "coupling of channel 1")
    check(src.read_setting(0, "coupling") == "DC", "coupling of channel 0")
    src.set_bandwidth(1, 30e6)
    check(src.get_bandwidth(1) == 100e6, "bandwidth")
    return "ok"

def identity(src, ch):
    return 1.0

def code16(src, ch):
    return float(src.read_setting(ch, "volts_per_lsb")) / 256.0

def code8(src, ch):
    return float(src.read_setting(ch, "volts_per_lsb"))

def main():
    tests = [
        ("fc32 1 channel  10MS/s",   lambda: test(1, "fc32", 10e6,   identity)),
        ("fc32 2 channels 25MS/s",   lambda: test(2, "fc32", 25e6,   identity)),
        ("sc16 2 channels 20MS/s",   lambda: test(2, "sc16", 20e6,   code16)),
        ("sc8  1 channel  12.5MS/s", lambda: test(1, "sc8",  12.5e6, code8)),
        ("channel settings",         test_settings),
    ]
    print(f"GNU Radio {gr.version()}")
    for name, function in tests:
        before = failures
        try:
            text = function()
        except Exception as e:
            check(False, f"exception: {e!r}")
            text = ""
        print(f"{name:24s} {'ok    ' if failures == before else 'FAILED'} {text}")
    print(f"{failures} failure(s)")
    return 1 if failures else 0

if __name__ == "__main__":
    sys.exit(main())
