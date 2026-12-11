#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Python bindings of libthunderscope (ctypes), with NumPy arrays in volts.

    from thunderscope import Thunderscope

    with Thunderscope("sim") as scope:              # or "pcie:/dev/litepcie0"
        scope.channel(1, range=1.0, coupling="DC")
        wave = scope.acquire(samples=10000, samplerate=100e6, trigger="rising", level=0.1, pretrigger=1000)
        wave.time, wave.volts[1]                     # NumPy arrays; wave.trigger_index, wave.samplerate
"""

import os
import ctypes

import numpy as np

CHANNELS = 4

MODES         = {"sample": 0, "peak": 1, "hires": 2}
SOURCES       = {"adc": 0, "ramp": 1, "counter": 2}
TRIGGER_MODES = {"off": 0, "normal": 1, "auto": 2}
TRIGGER_TYPES = {"rising": 0, "falling": 1, "both": 2, "enter": 3, "exit": 4}
COUPLINGS     = {"dc": 0, "ac": 1}

ERR_EOF = -5

# Structures (libthunderscope/thunderscope.h) -----------------------------------------------------

class _Info(ctypes.Structure):
    _fields_ = [
        ("ident",               ctypes.c_char*256),
        ("backend",             ctypes.c_char*16),
        ("dna",                 ctypes.c_uint64),
        ("temperature",         ctypes.c_double),
        ("vccint",              ctypes.c_double),
        ("vccaux",              ctypes.c_double),
        ("vccbram",             ctypes.c_double),
        ("adc_rate",            ctypes.c_double),
        ("capture_depth",       ctypes.c_uint32),
        ("frontend_power_good", ctypes.c_int),
        ("adc_power_good",      ctypes.c_int),
    ]

class _Channel(ctypes.Structure):
    _fields_ = [
        ("enable",        ctypes.c_int),
        ("coupling",      ctypes.c_int),
        ("range",         ctypes.c_double),
        ("offset",        ctypes.c_double),
        ("bandwidth_mhz", ctypes.c_int),
        ("probe",         ctypes.c_double),
    ]

class _ChannelInfo(ctypes.Structure):
    _fields_ = [
        ("range",         ctypes.c_double),
        ("volts_per_lsb", ctypes.c_double),
        ("volts_offset",  ctypes.c_double),
        ("attenuation",   ctypes.c_int),
        ("preamp_db",     ctypes.c_int),
        ("ladder_db",     ctypes.c_int),
        ("dac",           ctypes.c_int),
    ]

class _Trigger(ctypes.Structure):
    _fields_ = [
        ("mode",            ctypes.c_int),
        ("type",            ctypes.c_int),
        ("channel",         ctypes.c_int),
        ("level",           ctypes.c_double),
        ("level2",          ctypes.c_double),
        ("hysteresis",      ctypes.c_double),
        ("auto_timeout_ms", ctypes.c_int),
    ]

class _Config(ctypes.Structure):
    _fields_ = [
        ("samplerate", ctypes.c_double),
        ("mode",       ctypes.c_int),
        ("source",     ctypes.c_int),
        ("samples",    ctypes.c_uint64),
        ("pretrigger", ctypes.c_uint64),
        ("trigger",    _Trigger),
    ]

class _CaptureInfo(ctypes.Structure):
    _fields_ = [
        ("samplerate",  ctypes.c_double),
        ("decimation",  ctypes.c_uint32),
        ("mode",        ctypes.c_int),
        ("channels",    ctypes.c_int),
        ("channel_map", ctypes.c_int*CHANNELS),
        ("frame_bytes", ctypes.c_int),
        ("samples",     ctypes.c_uint64),
        ("pretrigger",  ctypes.c_uint64),
    ]

class _Status(ctypes.Structure):
    _fields_ = [
        ("state",            ctypes.c_int),
        ("triggered",        ctypes.c_int),
        ("forced",           ctypes.c_int),
        ("overflow",         ctypes.c_int),
        ("trigger_frame",    ctypes.c_uint64),
        ("trigger_fraction", ctypes.c_double),
        ("frames_read",      ctypes.c_uint64),
    ]

# Library ------------------------------------------------------------------------------------------

def _load():
    names = [
        os.environ.get("THUNDERSCOPE_LIB"),
        os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "user", "libthunderscope", "libthunderscope.so"),
        "libthunderscope.so",
    ]
    error = None
    for name in names:
        if not name:
            continue
        try:
            lib = ctypes.CDLL(name)
            break
        except OSError as e:
            error = e
    else:
        raise OSError(f"libthunderscope.so not found (build software/user or set THUNDERSCOPE_LIB): {error}")
    p = ctypes.POINTER
    v = ctypes.c_void_p
    lib.ts_strerror.restype = ctypes.c_char_p
    lib.ts_strerror.argtypes         = [ctypes.c_int]
    lib.ts_open.argtypes             = [ctypes.c_char_p, p(v)]
    lib.ts_close.argtypes            = [v]
    lib.ts_close.restype             = None
    lib.ts_get_info.argtypes         = [v, p(_Info)]
    lib.ts_channel_set.argtypes      = [v, ctypes.c_int, p(_Channel)]
    lib.ts_channel_get.argtypes      = [v, ctypes.c_int, p(_Channel), p(_ChannelInfo)]
    lib.ts_ranges.argtypes           = [v, p(ctypes.c_double), ctypes.c_int]
    lib.ts_samplerates.argtypes      = [v, ctypes.c_int, ctypes.c_int, p(ctypes.c_double), ctypes.c_int]
    lib.ts_capture_start.argtypes    = [v, p(_Config)]
    lib.ts_capture_get_info.argtypes = [v, p(_CaptureInfo)]
    lib.ts_capture_read.argtypes     = [v, v, ctypes.c_size_t, ctypes.c_int]
    lib.ts_capture_status.argtypes   = [v, p(_Status)]
    lib.ts_capture_force.argtypes    = [v]
    lib.ts_capture_stop.argtypes     = [v]
    lib.ts_capture_abort.argtypes    = [v]
    lib.ts_acquire.argtypes          = [v, p(_Config), v, ctypes.c_size_t, p(_CaptureInfo), p(_Status), ctypes.c_int]
    lib.ts_acquire.restype           = ctypes.c_int64
    lib.ts_reg_read.argtypes         = [v, ctypes.c_uint32, p(ctypes.c_uint32)]
    lib.ts_reg_write.argtypes        = [v, ctypes.c_uint32, ctypes.c_uint32]
    lib.ts_adc_align.argtypes        = [v, ctypes.c_int]
    lib.ts_adc_measure_rate.argtypes = [v, p(ctypes.c_double)]
    lib.ts_calibrate.argtypes        = [v, ctypes.c_int]
    lib.ts_calibration_save.argtypes = [v, ctypes.c_char_p]
    lib.ts_calibration_load.argtypes = [v, ctypes.c_char_p]
    return lib

class ThunderscopeError(Exception):
    def __init__(self, lib, code, what=""):
        self.code = code
        Exception.__init__(self, f"{what}: {lib.ts_strerror(code).decode()}" if what else lib.ts_strerror(code).decode())

class Waveform:
    """Result of a capture.

    volts : {channel (1..4): array} (peak mode: array of shape (samples, 2): min, max).
    raw   : {channel: int8/int16 array} (ADC codes; hires: 1/256 LSB).
    time  : seconds, relative to the trigger.
    """
    def __init__(self):
        self.samplerate       = 0.0
        self.mode             = "sample"
        self.triggered        = False
        self.forced           = False
        self.trigger_index    = 0
        self.trigger_fraction = 0.0
        self.volts            = {}
        self.raw              = {}
        self.time             = np.zeros(0)

# Thunderscope -------------------------------------------------------------------------------------

class Thunderscope:
    def __init__(self, device=None):
        self._lib = _load()
        self._dev = ctypes.c_void_p()
        ret = self._lib.ts_open(device.encode() if device else None, ctypes.byref(self._dev))
        if ret < 0:
            self._dev = None
            raise ThunderscopeError(self._lib, ret, f"open {device}")

    def close(self):
        if self._dev:
            self._lib.ts_close(self._dev)
            self._dev = None

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()

    def _check(self, ret, what=""):
        if ret < 0:
            raise ThunderscopeError(self._lib, ret, what)
        return ret

    # Device.

    def info(self):
        info = _Info()
        self._check(self._lib.ts_get_info(self._dev, ctypes.byref(info)), "info")
        r = {name: getattr(info, name) for name, _ in _Info._fields_}
        r["ident"]   = r["ident"].decode()
        r["backend"] = r["backend"].decode()
        return r

    def ranges(self):
        values = (ctypes.c_double*64)()
        return list(values[:self._lib.ts_ranges(self._dev, values, 64)])

    def samplerates(self, channels=1, mode="sample"):
        values = (ctypes.c_double*64)()
        return list(values[:self._lib.ts_samplerates(self._dev, channels, MODES[mode], values, 64)])

    def reg_read(self, addr):
        value = ctypes.c_uint32()
        self._check(self._lib.ts_reg_read(self._dev, addr, ctypes.byref(value)), "reg_read")
        return value.value

    def reg_write(self, addr, value):
        self._check(self._lib.ts_reg_write(self._dev, addr, value), "reg_write")

    def adc_rate(self):
        rate = ctypes.c_double()
        self._check(self._lib.ts_adc_measure_rate(self._dev, ctypes.byref(rate)), "adc_rate")
        return rate.value

    def adc_align(self, verbose=False):
        self._check(self._lib.ts_adc_align(self._dev, int(verbose)), "adc_align")

    def calibrate(self, verbose=False, save=None):
        self._check(self._lib.ts_calibrate(self._dev, int(verbose)), "calibrate")
        if save is not None:
            self._check(self._lib.ts_calibration_save(self._dev, save.encode() if save else None), "calibration save")

    # Channels (1..4).

    def channel(self, n, enable=True, range=None, offset=None, coupling=None, bandwidth=None, probe=None):
        """Configures a channel; returns its actual settings (range, volts_per_lsb, volts_offset...)."""
        c = _Channel()
        self._check(self._lib.ts_channel_get(self._dev, n - 1, ctypes.byref(c), None), "channel")
        c.enable = int(enable)
        if range is not None:
            c.range = range
        if offset is not None:
            c.offset = offset
        if coupling is not None:
            c.coupling = COUPLINGS[coupling.lower()]
        if bandwidth is not None:
            c.bandwidth_mhz = int(bandwidth)
        if probe is not None:
            c.probe = probe
        self._check(self._lib.ts_channel_set(self._dev, n - 1, ctypes.byref(c)), f"channel {n}")
        return self.channel_info(n)

    def channel_info(self, n):
        c, i = _Channel(), _ChannelInfo()
        self._check(self._lib.ts_channel_get(self._dev, n - 1, ctypes.byref(c), ctypes.byref(i)), "channel")
        r = {name: getattr(i, name) for name, _ in _ChannelInfo._fields_}
        r.update(enable=bool(c.enable), coupling="AC" if c.coupling else "DC", bandwidth=c.bandwidth_mhz, probe=c.probe)
        return r

    # Capture.

    def _config(self, samples, samplerate, mode, source, trigger, level, level2, hysteresis, trigger_channel,
        pretrigger, auto_ms):
        config = _Config()
        config.samplerate = samplerate
        config.mode       = MODES[mode]
        config.source     = SOURCES[source]
        config.samples    = samples
        config.pretrigger = pretrigger
        if trigger:
            config.trigger.mode = TRIGGER_MODES["auto" if auto_ms else "normal"]
            config.trigger.type = TRIGGER_TYPES[trigger]
            if trigger_channel is None:
                trigger_channel = [n for n in range(1, CHANNELS + 1) if self.channel_info(n)["enable"]][0]
            config.trigger.channel         = trigger_channel - 1
            config.trigger.level           = level
            config.trigger.level2          = level2
            config.trigger.hysteresis      = hysteresis
            config.trigger.auto_timeout_ms = auto_ms or 0
        return config

    def _waveform(self, data, info, status):
        wave   = Waveform()
        frames = len(data)//info.frame_bytes
        wave.samplerate       = info.samplerate
        wave.mode             = {v: k for k, v in MODES.items()}[info.mode]
        wave.triggered        = bool(status.triggered)
        wave.forced           = bool(status.forced)
        wave.trigger_index    = status.trigger_frame
        wave.trigger_fraction = status.trigger_fraction
        wave.time             = (np.arange(frames) - float(status.trigger_frame) + status.trigger_fraction)/info.samplerate
        for slot in range(info.channels):
            n  = info.channel_map[slot] + 1
            ci = self.channel_info(n)
            if not ci["enable"]:
                continue
            if wave.mode == "sample":
                raw   = np.frombuffer(data, dtype=np.int8).reshape(frames, info.channels)[:, slot]
                volts = raw*ci["volts_per_lsb"] + ci["volts_offset"]
            elif wave.mode == "peak":
                raw   = np.frombuffer(data, dtype=np.int8).reshape(frames, info.channels, 2)[:, slot, :]
                volts = raw*ci["volts_per_lsb"] + ci["volts_offset"]
            else:
                raw   = np.frombuffer(data, dtype="<i2").reshape(frames, info.channels)[:, slot]
                volts = raw*(ci["volts_per_lsb"]/256) + ci["volts_offset"]
            wave.raw[n]   = raw.copy()
            wave.volts[n] = volts
        return wave

    def acquire(self, samples, samplerate=1e9, mode="sample", source="adc", trigger=None, level=0.0, level2=0.0,
        hysteresis=0.0, trigger_channel=None, pretrigger=0, auto_ms=None, timeout=2.0):
        """Single capture. trigger: None (immediate), "rising", "falling", "both", "enter", "exit".
        Returns a Waveform, or None when not triggered within timeout (auto_ms forces the trigger)."""
        config = self._config(samples, samplerate, mode, source, trigger, level, level2, hysteresis,
            trigger_channel, pretrigger, auto_ms)
        buf    = ctypes.create_string_buffer(samples*2*CHANNELS)
        info   = _CaptureInfo()
        status = _Status()
        n = self._lib.ts_acquire(self._dev, ctypes.byref(config), buf, len(buf), ctypes.byref(info),
            ctypes.byref(status), int(timeout*1000))
        self._check(n, "acquire")
        if n == 0:
            return None
        return self._waveform(buf.raw[:n*info.frame_bytes], info, status)

    def abort(self):
        """From another thread: makes the acquire() in progress return None."""
        self._lib.ts_capture_abort(self._dev)

    def stream(self, samplerate=1e9, mode="sample", source="adc", chunk=1 << 20):
        """Continuous capture: generator of raw frames (int8 array of shape (frames, channels), or
        (frames, channels, 2) in peak mode, int16 (frames, channels) in hires mode)."""
        config = self._config(0, samplerate, mode, source, None, 0, 0, 0, None, 0, None)
        self._check(self._lib.ts_capture_start(self._dev, ctypes.byref(config)), "start")
        try:
            info = _CaptureInfo()
            self._lib.ts_capture_get_info(self._dev, ctypes.byref(info))
            self.stream_info = {name: getattr(info, name) for name, _ in _CaptureInfo._fields_}
            self.stream_info["channel_map"] = list(info.channel_map)
            buf = ctypes.create_string_buffer(chunk - chunk % info.frame_bytes)
            while True:
                n = self._lib.ts_capture_read(self._dev, buf, len(buf), 1000)
                if n == ERR_EOF:
                    return
                self._check(n, "read")
                if n == 0:
                    continue
                if info.mode == MODES["sample"]:
                    yield np.frombuffer(buf.raw[:n], dtype=np.int8).reshape(-1, info.channels)
                elif info.mode == MODES["peak"]:
                    yield np.frombuffer(buf.raw[:n], dtype=np.int8).reshape(-1, info.channels, 2)
                else:
                    yield np.frombuffer(buf.raw[:n], dtype="<i2").reshape(-1, info.channels)
        finally:
            self._lib.ts_capture_stop(self._dev)
