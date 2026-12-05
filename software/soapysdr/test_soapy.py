#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause
#
# Tests of the Thunderscope SoapySDR module on the simulated device (SoapySDR Python bindings).
#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
#
# Simulated device (default): 0.3V (peak) signals, CH1: 1MHz sine, CH2: 2MHz square, CH3: 3MHz
# triangle, CH4: 4MHz saw.

import sys
import time

import numpy as np
import SoapySDR
from SoapySDR import SOAPY_SDR_RX, SOAPY_SDR_S8, SOAPY_SDR_S16, SOAPY_SDR_F32
from SoapySDR import SOAPY_SDR_CS8, SOAPY_SDR_CS16, SOAPY_SDR_CF32, SOAPY_SDR_TIMEOUT

RX       = SOAPY_SDR_RX
RATE     = 50e6
SAMPLES  = 100000
AMP      = 0.3
failures = 0

DTYPES = {
    SOAPY_SDR_S8   : (np.int8,      1),
    SOAPY_SDR_S16  : (np.int16,     1),
    SOAPY_SDR_F32  : (np.float32,   1),
    SOAPY_SDR_CS8  : (np.int8,      2),
    SOAPY_SDR_CS16 : (np.int16,     2),
    SOAPY_SDR_CF32 : (np.complex64, 1),
}

def check(cond, msg):
    global failures
    if not cond:
        failures += 1
        print(f"  FAIL: {msg}")
    return cond

def make(device="sim", **kwargs):
    # SoapySDR returns the already opened device when the discovery gives the same result (same
    # `device`): the tests release their device (sdr = None) before making a new one.
    args = dict(driver="thunderscope", device=device)
    args.update(kwargs)
    return SoapySDR.Device(args)

def capture(sdr, fmt, channels, samples=SAMPLES, args=None, timeout_us=1000000):
    """Reads `samples` samples per channel; returns one array per channel (complex formats: N x 2
    for the integer ones)."""
    dtype, width = DTYPES[fmt]
    stream = sdr.setupStream(RX, fmt, channels, args or {})
    mtu    = sdr.getStreamMTU(stream)
    bufs   = [np.zeros(samples * width, dtype) for _ in channels]
    tmp    = [np.zeros(mtu * width, dtype) for _ in channels]
    check(sdr.activateStream(stream) == 0, "activateStream")
    done = 0
    while done < samples:
        n  = min(mtu, samples - done)
        sr = sdr.readStream(stream, tmp, n, timeoutUs=timeout_us)
        if sr.ret <= 0:
            check(False, f"readStream returned {sr.ret} ({fmt}, channels {channels})")
            break
        for b, t in zip(bufs, tmp):
            b[done * width:(done + sr.ret) * width] = t[:sr.ret * width]
        done += sr.ret
    check(sdr.deactivateStream(stream) == 0, "deactivateStream")
    sdr.closeStream(stream)
    return [b.reshape(-1, width) if width == 2 else b for b in bufs]

def frequency(volts, rate):
    """Frequency from the rising zero crossings."""
    v = volts - np.mean(volts)
    rising = np.count_nonzero((v[:-1] < 0) & (v[1:] >= 0))
    return rising * rate / len(v)

def check_signal(name, volts, rate, channel):
    """Checks amplitude and frequency of the simulated signal of a scope channel (volts)."""
    expected = 1e6 * (channel + 1)
    lo, hi, f = float(np.min(volts)), float(np.max(volts)), frequency(volts, rate)
    ok  = check(abs(hi - AMP) < 0.02 and abs(lo + AMP) < 0.02, f"{name}: min/max {lo:+.3f}/{hi:+.3f}V, expected +/-{AMP}V")
    ok &= check(abs(f - expected) < 0.01 * expected, f"{name}: frequency {f/1e6:.4f}MHz, expected {expected/1e6:.0f}MHz")
    return ok, f"min {lo:+.3f}V max {hi:+.3f}V freq {f/1e6:.3f}MHz"

def to_volts(sdr, fmt, data, channel):
    """Stream data -> volts, with the conversion published by the channel settings."""
    lsb    = float(sdr.readSetting(RX, channel, "volts_per_lsb"))
    offset = float(sdr.readSetting(RX, channel, "volts_offset"))
    if fmt == SOAPY_SDR_S8:
        return data * lsb + offset
    if fmt == SOAPY_SDR_S16:
        return data / 256.0 * lsb + offset
    if fmt == SOAPY_SDR_F32:
        return data.astype(np.float64)
    if fmt == SOAPY_SDR_CS8:
        check(not np.any(data[:, 1]), "CS8: Q != 0")
        return data[:, 0] * lsb + offset
    if fmt == SOAPY_SDR_CS16:
        check(not np.any(data[:, 1]), "CS16: Q != 0")
        return data[:, 0] / 256.0 * lsb + offset
    check(not np.any(data.imag), "CF32: Q != 0")
    return data.real.astype(np.float64)

# Tests --------------------------------------------------------------------------------------------

def test_info():
    sdr = make()
    check(sdr.getDriverKey() == "thunderscope", "driver key")
    check(sdr.getHardwareKey() == "Thunderscope", "hardware key")
    info = dict(sdr.getHardwareInfo())
    check("Thunderscope" in info.get("ident", ""), f"hardware info ident: {info}")
    check(len(info.get("dna", "")) == 16, "hardware info dna")
    check(sdr.getNumChannels(RX) == 4, "4 RX channels")
    check(sdr.getNumChannels(SoapySDR.SOAPY_SDR_TX) == 0, "no TX channel")
    formats = list(sdr.getStreamFormats(RX, 0))
    for fmt in DTYPES:
        check(fmt in formats, f"stream format {fmt}")
    sensors = list(sdr.listSensors())
    for key in ("fpga_temp", "fpga_vccint", "fpga_vccaux", "fpga_vccbram", "frontend_power_good", "adc_power_good"):
        check(key in sensors, f"sensor {key}")
    check(abs(float(sdr.readSensor("fpga_temp")) - 40.0) < 1e-3, "fpga_temp (simulated: 40C)")
    check(sdr.readSensor("adc_power_good") == "true", "adc_power_good")
    check(sdr.getFrequency(RX, 0) == 0, "frequency 0Hz")
    sdr.setFrequency(RX, 0, 0)
    return f"{info['ident']}, DNA {info['dna']}"

def test_sample_rates():
    sdr = make()
    # 1 channel (default).
    rates = list(sdr.listSampleRates(RX, 0))
    check(max(rates) == 1e9 and rates == sorted(rates), "1 channel: rates up to 1GS/s, increasing")
    # Closest integer decimation of the maximum sample rate, within the listed rates.
    for request, expected in ((1e9, 1e9), (2e9, 1e9), (10e6, 10e6), (11e6, 1e9 / 91), (2.4e6, 1e9 / 417),
                              (700e6, 1e9), (1, min(rates))):
        sdr.setSampleRate(RX, 0, request)
        check(sdr.getSampleRate(RX, 0) == expected, f"rate {request} -> {sdr.getSampleRate(RX, 0)}, expected {expected}")
    # 2 and 4 channels: 500MS/s and 250MS/s per channel at most.
    result = []
    for channels, top in (([0], 1e9), ([0, 1], 500e6), ([1, 3], 500e6), ([0, 1, 2], 250e6), ([0, 1, 2, 3], 250e6)):
        sdr.setSampleRate(RX, 0, 1e9)
        stream = sdr.setupStream(RX, SOAPY_SDR_S8, channels)
        rates  = list(sdr.listSampleRates(RX, 0))
        ranges = sdr.getSampleRateRange(RX, 0)
        check(max(rates) == top, f"channels {channels}: max rate {max(rates)}, expected {top}")
        check(len(ranges) == 1 and ranges[0].maximum() == top and ranges[0].minimum() == min(rates),
            f"channels {channels}: rate range")
        check(sdr.getSampleRate(RX, 0) == top, f"channels {channels}: rate {sdr.getSampleRate(RX, 0)}, expected {top}")
        sdr.activateStream(stream)
        check(sdr.getSampleRate(RX, 0) == top, f"channels {channels}: running rate")
        # Same rate announced before and given by the running capture.
        sdr.deactivateStream(stream)
        for request in (3e6, 48e3, 123456.7):
            sdr.setSampleRate(RX, 0, request)
            announced = sdr.getSampleRate(RX, 0)
            sdr.activateStream(stream)
            check(sdr.getSampleRate(RX, 0) == announced and abs(announced / request - 1) < 0.01,
                f"channels {channels}: rate {request} -> {announced}, running {sdr.getSampleRate(RX, 0)}")
            sdr.deactivateStream(stream)
        sdr.setSampleRate(RX, 0, 1e9)
        sdr.activateStream(stream)
        sdr.deactivateStream(stream)
        sdr.closeStream(stream)
        result.append(f"{len(channels)}ch:{top/1e6:.0f}MS/s")
    return " ".join(result)

def test_gain_settings():
    sdr = make()
    r = sdr.getGainRange(RX, 0)
    check(r.minimum() == 0 and 55 < r.maximum() < 65, f"gain range {r.minimum()}..{r.maximum()}dB")
    check(list(sdr.listGains(RX, 0)) == ["RANGE"], "gain element")
    full = float(sdr.getSettingInfo(RX, 0)[0].range.maximum())
    # Gain <-> range: higher gain = smaller full-scale.
    previous = None
    for gain in (0, 10, 20, 33, 60):
        sdr.setGain(RX, 1, gain)
        actual = sdr.getGain(RX, 1)
        rng    = float(sdr.readSetting(RX, 1, "range"))
        check(abs(actual - min(gain, r.maximum())) <= 1.01, f"gain {gain} -> {actual:.2f}dB")
        check(abs(20 * np.log10(full / rng) - actual) < 0.01, f"gain {actual:.2f}dB <-> range {rng}Vpp")
        check(previous is None or rng < previous, "range decreases with the gain")
        previous = rng
    sdr.setGain(RX, 1, 100)
    check(sdr.getGain(RX, 1) == r.maximum(), "gain clamped to the range")
    sdr.setGain(RX, 1, "RANGE", 20)
    check(abs(sdr.getGain(RX, 1, "RANGE") - 20) < 0.01, "gain element")
    check(abs(float(sdr.readSetting(RX, 0, "range")) - 1.14) < 0.01, "CH1 range not modified by CH2 gain")
    # Range: smallest full-scale covering the request.
    for request in (0.05, 0.5, 2.0, 8.0):
        sdr.writeSetting(RX, 2, "range", str(request))
        rng = float(sdr.readSetting(RX, 2, "range"))
        check(request <= rng < request * 1.27, f"range {request} -> {rng}Vpp")
        check(abs(float(sdr.readSetting(RX, 2, "volts_per_lsb")) * 256 - rng) < 1e-6, "volts_per_lsb")
    # Probe: scales the range.
    sdr.writeSetting(RX, 2, "range", "1.0")
    sdr.writeSetting(RX, 2, "probe", "10")
    sdr.writeSetting(RX, 2, "range", "10.0")
    check(abs(float(sdr.readSetting(RX, 2, "range")) - 11.4) < 0.01, "10X probe: 10Vpp -> 11.4Vpp")
    check(sdr.readSetting(RX, 2, "probe") == "10", "probe readback")
    # Offset/coupling.
    sdr.writeSetting(RX, 3, "offset", "0.2")
    check(sdr.readSetting(RX, 3, "offset") == "0.2", "offset readback")
    check(abs(float(sdr.readSetting(RX, 3, "volts_offset")) - 0.2) < 0.005, "volts_offset follows the offset")
    check(list(sdr.listAntennas(RX, 0)) == ["DC", "AC"], "antennas")
    sdr.setAntenna(RX, 3, "AC")
    check(sdr.getAntenna(RX, 3) == "AC" and sdr.readSetting(RX, 3, "coupling") == "AC", "AC coupling by the antenna")
    sdr.writeSetting(RX, 3, "coupling", "DC")
    check(sdr.getAntenna(RX, 3) == "DC", "DC coupling by the setting")
    # Bandwidth.
    for request, expected in ((20e6, 20e6), (25e6, 100e6), (350e6, 350e6), (700e6, 750e6), (800e6, 900e6), (0, 900e6)):
        sdr.setBandwidth(RX, 0, request)
        check(sdr.getBandwidth(RX, 0) == expected, f"bandwidth {request} -> {sdr.getBandwidth(RX, 0)}, expected {expected}")
    check(list(sdr.listBandwidths(RX, 0)) == [20e6, 100e6, 200e6, 350e6, 650e6, 750e6, 900e6], "bandwidths")
    # Global settings: all the channels or ch<N>_<key>.
    sdr.writeSetting("range", "2.0")
    check(all(abs(float(sdr.readSetting(RX, ch, "range")) - 2.28) < 0.01 for ch in (0, 1, 3)), "global range")
    sdr.writeSetting("ch1_offset", "-0.1")
    check(sdr.readSetting(RX, 1, "offset") == "-0.1" and sdr.readSetting("ch1_offset") == "-0.1" and
          sdr.readSetting(RX, 0, "offset") == "0", "ch1_offset")
    # Errors.
    for call in (lambda: sdr.writeSetting(RX, 0, "range", "-1"), lambda: sdr.writeSetting(RX, 0, "coupling", "GND"),
                 lambda: sdr.writeSetting(RX, 0, "bogus", "1"), lambda: sdr.writeSetting(RX, 0, "volts_per_lsb", "1"),
                 lambda: sdr.readSetting(RX, 4, "range"), lambda: sdr.setupStream(RX, "CU8", [0]),
                 lambda: sdr.setupStream(RX, SOAPY_SDR_S8, [0, 0]), lambda: sdr.setupStream(RX, SOAPY_SDR_S8, [4])):
        try:
            call()
            check(False, "invalid call accepted")
        except Exception:
            pass
    # Device arguments.
    sdr = None
    sdr = make(range="0.5", coupling="AC", probe="10", offset="1")
    for ch in (0, 1, 2, 3):
        values = [sdr.readSetting(RX, ch, key) for key in ("range", "coupling", "probe", "offset")]
        check(values[1:] == ["AC", "10", "1"] and abs(float(values[0]) - 0.57) < 0.01, f"device arguments: {values}")
    return f"gain 0..{r.maximum():.1f}dB, range up to {full:.2f}Vpp"

def test_stream(channels, fmt):
    sdr = make()
    sdr.setSampleRate(RX, 0, RATE)
    data = capture(sdr, fmt, channels)
    rate = sdr.getSampleRate(RX, 0)
    check(rate == RATE, f"sample rate {rate}")
    results = []
    for channel, d in zip(channels, data):
        ok, text = check_signal(f"{fmt} CH{channel + 1}", to_volts(sdr, fmt, d, channel), rate, channel)
        results.append(f"CH{channel + 1}: {text}")
    return "; ".join(results)

def test_formats_consistency():
    """The formats give the same samples (the simulated stream is deterministic)."""
    ref = None
    sdr = None
    for fmt in DTYPES:
        sdr = None
        sdr = make("sim:noise=0")
        sdr.setSampleRate(RX, 0, RATE)
        volts = to_volts(sdr, fmt, capture(sdr, fmt, [0, 1], 4096)[1], 1)
        if ref is None:
            ref = volts
        check(np.allclose(volts, ref, atol=1e-6), f"{fmt}: samples differ from S8")
    sdr = None
    sdr = make("sim:noise=0")
    sdr.setSampleRate(RX, 0, RATE)
    d    = capture(sdr, SOAPY_SDR_CF32, [0], 4096, args={"scale": "fullscale"})[0]
    code = capture(sdr, SOAPY_SDR_S8, [0], 4096)[0]
    check(np.allclose(d.real, code / 128.0, atol=1e-6) and not np.any(d.imag), "scale=fullscale: code/128")
    return "S8/S16/F32/CS8/CS16/CF32 identical, scale=fullscale ok"

def test_range_offset():
    """Volts independent of the range; offset/AC coupling/probe applied."""
    result = []
    for gain in (0, 15, 22):
        sdr = None
        sdr = make()
        sdr.setSampleRate(RX, 0, RATE)
        sdr.setGain(RX, 0, gain)
        volts = capture(sdr, SOAPY_SDR_F32, [0])[0]
        rng   = float(sdr.readSetting(RX, 0, "range"))
        check(abs(np.max(volts) - AMP) < 0.02 + rng / 128 and abs(np.min(volts) + AMP) < 0.02 + rng / 128,
            f"gain {gain}dB (range {rng:.2f}Vpp): min/max {np.min(volts):+.3f}/{np.max(volts):+.3f}V")
        result.append(f"{rng:.2f}Vpp:{np.max(volts):+.3f}V")
    # 0.5V DC + sine, offset 0.5V: centered in a 1Vpp range.
    sdr = None
    sdr = make("sim:dc=0.5")
    sdr.setSampleRate(RX, 0, RATE)
    sdr.writeSetting(RX, 0, "offset", "0.5")
    volts = capture(sdr, SOAPY_SDR_F32, [0])[0]
    check(abs(np.mean(volts) - 0.5) < 0.01 and abs(np.max(volts) - 0.8) < 0.02, f"offset: mean {np.mean(volts):.3f}V")
    code = capture(sdr, SOAPY_SDR_S8, [0])[0]
    check(abs(np.mean(code)) < 2, f"offset: codes centered (mean {np.mean(code):.2f})")
    # Options of the simulated device separated by ';': 0.1V 5MHz square on CH1.
    sdr = None
    sdr = make("sim:signal=square;freq=5e6;amp=0.1")
    sdr.setSampleRate(RX, 0, RATE)
    volts = capture(sdr, SOAPY_SDR_F32, [0])[0]
    f = frequency(volts, RATE)
    check(abs(np.max(volts) - 0.1) < 0.01 and abs(f - 5e6) < 50e3 and np.mean(np.abs(volts)) > 0.09,
        f"sim options: max {np.max(volts):.3f}V, {f/1e6:.3f}MHz")
    # AC coupling removes the DC.
    sdr = None
    sdr = make("sim:dc=0.5")
    sdr.setSampleRate(RX, 0, RATE)
    sdr.setAntenna(RX, 0, "AC")
    volts = capture(sdr, SOAPY_SDR_CF32, [0])[0].real
    check(abs(np.mean(volts)) < 0.01, f"AC coupling: mean {np.mean(volts):.3f}V")
    return " ".join(result) + ", offset/AC ok"

def test_live_changes():
    """Configuration while streaming (the capture is restarted), timeouts, re-activation."""
    sdr = make("sim:realtime=1")
    sdr.setSampleRate(RX, 0, 1e6)
    stream = sdr.setupStream(RX, SOAPY_SDR_F32, [0, 1])
    buf = [np.zeros(65536, np.float32) for _ in range(2)]
    # Not active: error; active: paced by the (real-time) simulated device.
    check(sdr.readStream(stream, buf, 1024).ret < 0, "readStream when not active")
    check(sdr.activateStream(stream) == 0, "activateStream")
    check(sdr.readStream(stream, buf, 1024, timeoutUs=0).ret in (SOAPY_SDR_TIMEOUT, 1024) , "readStream with timeout 0")
    start, total = time.time(), 0
    while total < 200000:
        sr = sdr.readStream(stream, buf, 65536, timeoutUs=500000)
        if not check(sr.ret > 0, f"real-time readStream: {sr.ret}"):
            break
        total += sr.ret
    elapsed = time.time() - start
    check(0.15 < elapsed < 0.6, f"200000 samples at 1MS/s in {elapsed:.3f}s")
    # Timeout: nothing more than the real-time samples (100S/s: a sample every 10ms).
    sdr.setSampleRate(RX, 0, 100)
    check(sdr.getSampleRate(RX, 0) == 100, "sample rate changed while streaming")
    rets, t0 = [], time.time()
    for _ in range(10):
        rets.append(sdr.readStream(stream, buf, 65536, timeoutUs=3000).ret)
    waited = time.time() - t0
    check(rets.count(SOAPY_SDR_TIMEOUT) >= 5 and all(r == SOAPY_SDR_TIMEOUT or 0 < r <= 3 for r in rets),
        f"timeouts expected: {rets}")
    check(0.015 < waited < 0.1, f"timeouts honored: {waited:.3f}s for 10 reads of 3ms")
    # Gain/coupling/bandwidth while streaming.
    sdr.setSampleRate(RX, 0, 10e6)
    sdr.setGain(RX, 0, 22)
    sdr.setAntenna(RX, 1, "AC")
    sdr.setBandwidth(RX, 0, 100e6)
    sdr.writeSetting(RX, 1, "offset", "0.05")
    total = 0
    volts = []
    while total < 50000:
        sr = sdr.readStream(stream, buf, 65536, timeoutUs=500000)
        if not check(sr.ret > 0, f"readStream after live changes: {sr.ret}"):
            break
        volts.append(buf[0][:sr.ret].copy())
        total += sr.ret
    if volts:
        check_signal("live gain change CH1", np.concatenate(volts), 10e6, 0)
    # Deactivate/activate again.
    check(sdr.deactivateStream(stream) == 0, "deactivateStream")
    check(sdr.readStream(stream, buf, 1024).ret < 0, "readStream after deactivateStream")
    check(sdr.activateStream(stream) == 0, "activateStream again")
    check(sdr.readStream(stream, buf, 1024, timeoutUs=500000).ret > 0, "readStream after re-activation")
    # A single stream.
    try:
        sdr.setupStream(RX, SOAPY_SDR_S8, [2])
        check(False, "second stream accepted")
    except Exception:
        pass
    sdr.closeStream(stream)
    return f"200000 samples at 1MS/s in {elapsed:.3f}s, timeouts and live changes ok"

def test_find():
    check(len(SoapySDR.Device.enumerate("driver=thunderscope,device=sim")) == 1, "find device=sim")
    check(len(SoapySDR.Device.enumerate("driver=thunderscope,device=sim:freq=2e6")) == 1, "find device=sim:freq=2e6")
    check(len(SoapySDR.Device.enumerate("driver=thunderscope,device=sim:bogus=1")) == 0, "find invalid sim options")
    check(len(SoapySDR.Device.enumerate("driver=thunderscope,device=/dev/does-not-exist")) == 0, "find missing device")
    found = SoapySDR.Device.enumerate("driver=thunderscope")
    check(all(not dict(d)["device"].startswith("sim") for d in found), "sim not found without device=sim")
    try:
        make("/dev/does-not-exist")
        check(False, "missing device opened")
    except Exception:
        pass
    return f"{len(found)} board(s) found without device argument"

def main():
    tests = [
        ("find",        test_find),
        ("info",        test_info),
        ("sample rates", test_sample_rates),
        ("gain/settings", test_gain_settings),
    ]
    for channels in ([0], [0, 1], [1, 3], [0, 1, 2], [0, 1, 2, 3]):
        for fmt in (SOAPY_SDR_S8, SOAPY_SDR_F32, SOAPY_SDR_CF32):
            name = f"stream {fmt:4s} CH{'+'.join(str(c + 1) for c in channels)}"
            tests.append((name, lambda channels=channels, fmt=fmt: test_stream(channels, fmt)))
    tests += [
        ("stream CS16 CH1+2+3+4", lambda: test_stream([0, 1, 2, 3], SOAPY_SDR_CS16)),
        ("stream CS8  CH4+1",     lambda: test_stream([3, 0], SOAPY_SDR_CS8)),
        ("formats consistency",   test_formats_consistency),
        ("range/offset/coupling", test_range_offset),
        ("live changes/timeouts", test_live_changes),
    ]
    for name, test in tests:
        before = failures
        try:
            text = test()
        except Exception as e:
            check(False, f"exception: {e!r}")
            text = ""
        print(f"{name:24s} {'ok    ' if failures == before else 'FAILED'} {text}")
    print(f"{failures} failure(s)")
    return 1 if failures else 0

if __name__ == "__main__":
    sys.exit(main())
