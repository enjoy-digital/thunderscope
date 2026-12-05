#!/usr/bin/env python3
# SPDX-License-Identifier: BSD-2-Clause
#
# Checks the analog channels of a sigrok session file (.sr); used by test.sh.
#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>

import argparse
import configparser
import math
import re
import struct
import sys
import zipfile

# Signals of the simulated device (libthunderscope, default options): shape, frequency (Hz).
SIGNALS = {
    "CH1": ("sine",     1e6),
    "CH2": ("square",   2e6),
    "CH3": ("triangle", 3e6),
    "CH4": ("saw",      4e6),
}
AMPLITUDE = 0.3
RMS = {"sine": 1 / math.sqrt(2), "square": 1.0, "triangle": 1 / math.sqrt(3), "saw": 1 / math.sqrt(3)}

SI = {"Hz": 1, "kHz": 1e3, "MHz": 1e6, "GHz": 1e9}


def load(path):
    """Returns (samplerate, {channel name: samples (V)})."""
    with zipfile.ZipFile(path) as z:
        metadata = configparser.ConfigParser()
        metadata.read_string(z.read("metadata").decode())
        device = metadata["device 1"]
        value, unit = device["samplerate"].split()
        samplerate = float(value) * SI[unit]
        channels = {}
        for key, name in device.items():
            m = re.fullmatch(r"analog(\d+)", key)
            if not m:
                continue
            prefix = "analog-1-%s-" % m.group(1)
            chunks = sorted((int(n[len(prefix):]), n) for n in z.namelist() if n.startswith(prefix))
            data = b"".join(z.read(n) for _, n in chunks)
            channels[name] = struct.unpack("<%df" % (len(data) // 4), data)
    return samplerate, channels


def bounds(text):
    lo, hi = text.split(":")
    return float(lo), float(hi)


def frequency(samples, samplerate):
    """Frequency from the rising crossings of the mean (with hysteresis)."""
    mean = sum(samples) / len(samples)
    hyst = 0.1 * (max(samples) - min(samples))
    armed, crossings = False, []
    for i, v in enumerate(samples):
        if v < mean - hyst:
            armed = True
        elif armed and v > mean + hyst:
            armed = False
            crossings.append(i)
    if len(crossings) < 2:
        return 0.0
    return (len(crossings) - 1) * samplerate / (crossings[-1] - crossings[0])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("file")
    parser.add_argument("--channels",   required=True,  help="Expected channels (CH1,CH2...).")
    parser.add_argument("--samples",    required=True,  help="Expected samples per channel (N or MIN:MAX).")
    parser.add_argument("--samplerate", type=float,     help="Expected sample rate (Hz).")
    parser.add_argument("--signals",    action="store_true", help="Default signals of the simulated device.")
    parser.add_argument("--amp",        type=float,     help="Expected amplitude of all the channels (V).")
    parser.add_argument("--freq",       type=float,     help="Expected frequency of the first channel (Hz).")
    parser.add_argument("--min",        type=bounds,    help="Bounds of the minimum (LO:HI, V).")
    parser.add_argument("--max",        type=bounds,    help="Bounds of the maximum (LO:HI, V).")
    parser.add_argument("--mean",       type=bounds,    help="Bounds of the mean (LO:HI, V).")
    parser.add_argument("--peak",       action="store_true", help="Peak detection: (min, max) pairs.")
    parser.add_argument("--trigger",    action="append", default=[],
        help="Edge expected at a sample: INDEX:r|f:LEVEL[:CHANNEL].")
    args = parser.parse_args()

    errors = []

    def expect(condition, message):
        if not condition:
            errors.append(message)

    samplerate, channels = load(args.file)
    names = args.channels.split(",")
    expect(sorted(channels) == sorted(names), "channels: %s, expected %s" % (sorted(channels), sorted(names)))
    if args.samplerate:
        expect(samplerate == args.samplerate, "sample rate: %g, expected %g" % (samplerate, args.samplerate))
    if ":" in args.samples:
        smin, smax = (int(v) for v in args.samples.split(":"))
    else:
        smin = smax = int(args.samples)

    for index, name in enumerate(names):
        samples = channels.get(name)
        if samples is None:
            continue
        n = len(samples)
        expect(smin <= n <= smax, "%s: %d samples, expected %s" % (name, n, args.samples))
        if n == 0:
            continue
        expect(all(math.isfinite(v) for v in samples), "%s: non-finite samples" % name)
        vmin, vmax = min(samples), max(samples)
        mean = sum(samples) / n
        rms  = math.sqrt(sum((v - mean) ** 2 for v in samples) / n)
        freq = frequency(samples, samplerate)
        print("%s: %d samples, min %+.4fV, max %+.4fV, mean %+.4fV, rms %.4fV, %.4gHz at %gS/s" % (
            name, n, vmin, vmax, mean, rms, freq, samplerate))

        amp = AMPLITUDE if args.signals else args.amp
        if amp is not None:
            expect(0.9 * amp <= vmax <= 1.1 * amp, "%s: max %+.4fV, expected +%gV" % (name, vmax, amp))
            expect(-1.1 * amp <= vmin <= -0.9 * amp, "%s: min %+.4fV, expected -%gV" % (name, vmin, amp))
        if args.signals:
            shape, f = SIGNALS[name]
            expect(abs(mean) < 0.02, "%s: mean %+.4fV, expected 0V" % (name, mean))
            expect(abs(rms / (AMPLITUDE * RMS[shape]) - 1) < 0.1,
                "%s: rms %.4fV, expected %.4fV (%s)" % (name, rms, AMPLITUDE * RMS[shape], shape))
            expect(abs(freq / f - 1) < 0.02, "%s: %gHz, expected %gHz" % (name, freq, f))
        if args.freq and index == 0:
            expect(abs(freq / args.freq - 1) < 0.02, "%s: %gHz, expected %gHz" % (name, freq, args.freq))
        if args.min:
            expect(args.min[0] <= vmin <= args.min[1], "%s: min %+.4fV not in %s" % (name, vmin, args.min))
        if args.max:
            expect(args.max[0] <= vmax <= args.max[1], "%s: max %+.4fV not in %s" % (name, vmax, args.max))
        if args.mean:
            expect(args.mean[0] <= mean <= args.mean[1], "%s: mean %+.4fV not in %s" % (name, mean, args.mean))
        if args.peak:
            pairs = list(zip(samples[0::2], samples[1::2]))
            expect(all(lo <= hi for lo, hi in pairs), "%s: (min, max) pairs not ordered" % name)
            expect(any(lo < hi for lo, hi in pairs), "%s: (min, max) pairs all equal" % name)

    # Trigger: the edge is at the expected sample (the level is crossed between the previous
    # sample and this one; tolerance: hysteresis/noise/quantization).
    for trigger in args.trigger:
        fields = trigger.split(":")
        index, slope, level = int(fields[0]), fields[1], float(fields[2])
        name = fields[3] if len(fields) > 3 else names[0]
        samples = channels.get(name, ())
        if index >= len(samples):
            errors.append("%s: no sample at the trigger position %d" % (name, index))
            continue
        tol = 0.01
        at = samples[index]
        print("%s: trigger at %d: %s" % (name, index,
            ", ".join("%+.4fV" % v for v in samples[max(index - 2, 0):index + 3])))
        if slope == "r":
            expect(at >= level - tol, "%s: sample %d (%+.4fV) below the level %+gV" % (name, index, at, level))
            if index:
                expect(samples[index - 1] < level + tol,
                    "%s: sample %d (%+.4fV) not below the level %+gV" % (name, index - 1, samples[index - 1], level))
        else:
            expect(at <= level + tol, "%s: sample %d (%+.4fV) above the level %+gV" % (name, index, at, level))
            if index:
                expect(samples[index - 1] > level - tol,
                    "%s: sample %d (%+.4fV) not above the level %+gV" % (name, index - 1, samples[index - 1], level))

    for error in errors:
        print("ERROR: " + error)
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
