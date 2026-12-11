#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Scope devices: the interface the CLI and the GUI use, and its implementations.

    open_device("demo")                  Emulator (synthetic signals, no library needed).
    open_device("sim")                   Simulated device of libthunderscope.
    open_device("pcie:/dev/litepcie0")   Board.
    open_device("remote:host")           Board behind thunderscope_scopehal_bridge (see remote.py).

Channels are numbered from 0.
"""

import os
import threading
from dataclasses import dataclass

import numpy as np

from scopetools.core.waveform import Waveform, ChannelInfo

N_CHANNELS = 4

# Trigger ------------------------------------------------------------------------------------------

@dataclass
class TriggerConfig:
    """Trigger of a capture."""
    source:     int   = 0          # Channel index.
    type:       str   = "rising"   # "rising", "falling", "both", "enter", "exit".
    level:      float = 0.0        # Volts.
    level2:     float = 0.0        # Volts (upper bound of the window: enter/exit).
    hysteresis: float = 0.0        # Volts (0: default of the device).
    mode:       str   = "auto"     # "auto": forced after auto_ms without trigger, "normal": waits.
    auto_ms:    int   = 100
    position:   float = 0.5        # Part of the record before the trigger (0..1).

# Scope Device -------------------------------------------------------------------------------------

class ScopeDevice:
    """Interface of a scope. Every public method takes the device lock (GUI callbacks, capture
    thread and autosetup can call it concurrently)."""
    name        = "scope"
    is_emulated = False
    n_channels  = N_CHANNELS
    bandwidths  = (0,)       # MHz, 0: full.
    trigger_types = ("rising", "falling", "both")
    max_samples = 1_000_000

    def __init__(self):
        self.lock = threading.RLock()
        self._abort = threading.Event()
        self._channel_info = {ch: ChannelInfo(index=ch) for ch in range(self.n_channels)}

    # Device.

    def info(self):
        """Dictionary describing the device (ident, serial, temperature...)."""
        return {"ident": self.name}

    def close(self):
        pass

    def abort(self):
        """From another thread: the capture in progress (and the next ones) return None, until
        clear_abort()."""
        self._abort.set()
        self._abort_capture()

    def clear_abort(self):
        self._abort.clear()

    def _abort_capture(self):
        pass

    def calibrate(self):
        """Offset self-calibration (inputs open or grounded)."""
        raise NotImplementedError(f"{self.name}: no calibration")

    # Capabilities.

    def ranges(self):
        """Available full-scale ranges (V peak-to-peak, probe 1X), increasing."""
        raise NotImplementedError

    def samplerates(self, n_channels=1, mode="sample"):
        """Available sample rates (per channel) with n_channels enabled, decreasing."""
        raise NotImplementedError

    def pick_samplerate(self, samplerate, n_channels=1, mode="sample"):
        """Slowest available rate that is at least samplerate (else the fastest one)."""
        rates = self.samplerates(n_channels, mode)
        ok = [r for r in rates if r >= samplerate*(1 - 1e-9)]
        return min(ok) if ok else max(rates)

    def max_pretrigger(self, n_channels=1, mode="sample"):
        """Maximum number of samples before the trigger."""
        return self.max_samples

    # Channels.

    def configure_channel(self, ch, range_v=10.0, coupling="dc", bwl="full", offset_v=0.0, probe=1.0,
        center=False):
        """Configures a channel. range_v: full-scale at the probe tip; offset_v: voltage at the center
        of the range. Returns the ChannelInfo with the actual settings. `center` is accepted for
        compatibility (the devices are calibrated: nothing to search)."""
        raise NotImplementedError

    def configure_channels(self, channels, **kwargs):
        return {ch: self.configure_channel(ch, **kwargs) for ch in channels}

    def channel_info(self, ch):
        return self._channel_info[ch]

    # Capture.

    def capture(self, channels, n_samples, downsampling=1, samplerate=None, mode="sample", trigger=None,
        timeout=2.0):
        """Single capture of n_samples per channel.

        samplerate: requested rate (default: 1e9/downsampling); the device uses pick_samplerate().
        mode:       "sample", "peak" (min/max pairs: 2*n_samples points at twice the rate), "hires".
        trigger:    TriggerConfig or None (immediate).
        Returns a Waveform, or None when not triggered within timeout (normal mode)."""
        raise NotImplementedError

    def capture_continuous(self, channels, n_samples, downsampling=1, **kwargs):
        while True:
            yield self.capture(channels, n_samples, downsampling, **kwargs)

    def autosetup(self, channels=None):
        from scopetools.core.autosetup import run_autosetup
        with self.lock:
            return run_autosetup(self, channels=channels)

    def get_statistics(self, ch):
        """Min/max (codes) and sample rate seen on a channel with its current settings."""
        with self.lock:
            w = self.capture([ch], 10000)
            raw = w.raw_data[ch]
            return {"min": int(raw.min()), "max": int(raw.max()), "dynamic": int(raw.max()) - int(raw.min()),
                "sample_rate": w.sample_rate}

    @staticmethod
    def _bwl_mhz(bwl):
        if bwl in (None, "full", 0):
            return 0
        return int(str(bwl).lower().replace("mhz", ""))

def _edges(v, level, hyst, rising):
    """Samples where v crosses level in one direction, after having been beyond level -/+ hyst."""
    if not rising:
        v, level = -v, -level
    cross = np.flatnonzero((v[1:] >= level) & (v[:-1] < level)) + 1
    if not len(cross):
        return cross
    armed = np.maximum.accumulate(np.where(v < level - hyst, np.arange(len(v)), -1)) # Last sample below.
    prev  = np.concatenate(([0], cross[:-1]))
    return cross[armed[cross - 1] >= prev]

def software_trigger(waveform, trigger):
    """Trigger events (sample indexes, sorted) of a capture, with the rules of the hardware trigger
    (edges with hysteresis); for devices without one."""
    v    = waveform.voltage(trigger.source)
    hyst = trigger.hysteresis if trigger.hysteresis > 0 else 0.02*waveform.channels[trigger.source].range_v
    events = []
    if trigger.type in ("rising", "both"):
        events.append(_edges(v, trigger.level, hyst, True))
    if trigger.type in ("falling", "both"):
        events.append(_edges(v, trigger.level, hyst, False))
    return np.sort(np.concatenate(events)) if events else np.zeros(0, dtype=int)

# Emulator -----------------------------------------------------------------------------------------

class EmulatorDevice(ScopeDevice):
    """Synthetic signals (scopetools.emulator.signal_gen), for demos and tests.

    The amplitude 1.0 of the signal generator is REFERENCE_V volts at the input: the signals keep
    their voltage when the range changes, and clip like on a real input."""
    name        = "emulator"
    is_emulated = True
    REFERENCE_V = 2.0
    RATES       = [1e9/d for m in (1, 10, 100, 1000, 10000, 100000, 1000000) for d in (1*m, 2*m, 5*m)]
    VDIVS       = [0.001, 0.002, 0.005, 0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1, 2, 5, 10]
    bandwidths  = (0, 20)

    def __init__(self, signal_configs=None):
        ScopeDevice.__init__(self)
        from scopetools.emulator.signal_gen import SignalGenerator
        self.signal_gen = SignalGenerator(signal_configs)
        for ch in range(self.n_channels):
            self.configure_channel(ch, range_v=4.0)

    def info(self):
        return {"ident": "Emulator", "backend": "emulator"}

    def ranges(self):
        return [v*8 for v in self.VDIVS]

    def samplerates(self, n_channels=1, mode="sample"):
        return list(self.RATES)

    def calibrate(self):
        pass

    def configure_channel(self, ch, range_v=10.0, coupling="dc", bwl="full", offset_v=0.0, probe=1.0,
        center=False):
        with self.lock:
            info = ChannelInfo(index=ch, coupling=coupling.lower(), range_v=range_v, resolution=range_v/256,
                bwl=bwl, offset_v=offset_v, probe=probe)
            self._channel_info[ch] = info
            return info

    def _volts(self, ch, n, rate):
        info  = self._channel_info[ch]
        volts = self.signal_gen.generate_signal(ch, n, rate)*self.REFERENCE_V*info.probe
        if info.coupling == "ac":
            volts = volts - self.signal_gen.signal_configs[ch].get("offset", 0.0)*self.REFERENCE_V*info.probe
        return volts

    def capture(self, channels, n_samples, downsampling=1, samplerate=None, mode="sample", trigger=None,
        timeout=2.0):
        with self.lock:
            if self._abort.is_set():
                return None
            rate = self.pick_samplerate(samplerate if samplerate else 1e9/max(downsampling, 1))
            pre, total = 0, n_samples
            if trigger is not None:
                pre   = int(min(max(trigger.position, 0.0), 1.0)*n_samples)
                total = n_samples + max(2*n_samples, 20000) # Room to find a trigger with `pre` samples before it.
            volts = {ch: self._volts(ch, total, rate) for ch in channels}
            start, trigger_index, fraction = 0, None, 0.0
            if trigger is not None and trigger.source in volts:
                probe = Waveform(channels={trigger.source: ChannelInfo(index=trigger.source, resolution=1.0,
                    range_v=self._channel_info[trigger.source].range_v)},
                    raw_data={trigger.source: volts[trigger.source]}, sample_rate=rate)
                events = software_trigger(probe, trigger)
                events = events[(events >= pre) & (events <= total - (n_samples - pre))]
                if len(events):
                    k = int(events[0])
                    v = volts[trigger.source]
                    d = v[k] - v[k - 1]
                    fraction      = float(np.clip((v[k] - trigger.level)/d, 0, 1)) if d != 0 else 0.0
                    start         = k - pre
                    trigger_index = pre
                elif trigger.mode == "normal":
                    return None
            raw_data, infos = {}, {}
            for ch in channels:
                info = self._channel_info[ch]
                v    = volts[ch][start:start + n_samples]
                if mode == "hires":
                    raw_data[ch] = np.clip(np.round((v - info.offset_v)/(info.resolution/256)), -32768, 32767).astype(np.int16)
                    infos[ch]    = ChannelInfo(**{**info.__dict__, "resolution": info.resolution/256})
                else:
                    raw_data[ch] = np.clip(np.round((v - info.offset_v)/info.resolution), -128, 127).astype(np.int8)
                    infos[ch]    = ChannelInfo(**info.__dict__)
            return Waveform(channels=infos, raw_data=raw_data, sample_rate=rate, trigger_index=trigger_index,
                trigger_fraction=fraction, mode="hires" if mode == "hires" else "sample")

# Thunderscope (libthunderscope) ---------------------------------------------------------------------

def _import_thunderscope():
    """Python bindings of libthunderscope: the installed ones, else those of the repository
    (software/python, next to software/scopetools)."""
    import importlib
    import importlib.util
    try:
        module = importlib.import_module("thunderscope")
        if hasattr(module, "Thunderscope"):
            return module
    except ImportError:
        pass
    here = os.path.dirname(os.path.abspath(__file__))
    path = os.path.join(here, "..", "..", "..", "python", "thunderscope", "__init__.py")
    if not os.path.exists(path):
        raise ImportError("thunderscope Python bindings not found (software/python of the repository)")
    spec   = importlib.util.spec_from_file_location("thunderscope_bindings", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module

class ThunderscopeDevice(ScopeDevice):
    """Board ("pcie:/dev/litepcie0") or simulated device ("sim", "sim:key=value,...") of
    libthunderscope, through its Python bindings."""
    name          = "thunderscope"
    bandwidths    = (0, 20, 100, 200, 350, 650, 750)
    trigger_types = ("rising", "falling", "both", "enter", "exit")
    max_samples   = 10_000_000

    def __init__(self, device=None):
        ScopeDevice.__init__(self)
        self._module = _import_thunderscope()
        try:
            self.ts  = self._module.Thunderscope(device)
        except self._module.ThunderscopeError as e:
            raise OSError(f"{e} (board not there or driver not loaded? try --device sim or --demo)") from e
        self._info   = self.ts.info()
        self.is_emulated = self._info.get("backend") == "sim"
        self._enabled = None
        self._settings = {}
        for ch in range(self.n_channels):
            self.configure_channel(ch, range_v=4.0)

    def info(self):
        with self.lock:
            return self.ts.info()

    def close(self):
        with self.lock:
            self.ts.close()

    def _abort_capture(self):
        self.ts.abort()

    def calibrate(self):
        with self.lock:
            self.ts.calibrate(save="")
            self._settings.clear()

    def ranges(self):
        return sorted(self.ts.ranges())

    def samplerates(self, n_channels=1, mode="sample"):
        return self.ts.samplerates(n_channels, mode)

    def max_pretrigger(self, n_channels=1, mode="sample"):
        slots = 1 if n_channels <= 1 else (2 if n_channels == 2 else 4)
        return self._info["capture_depth"]//(slots*(1 if mode == "sample" else 2))

    def configure_channel(self, ch, range_v=10.0, coupling="dc", bwl="full", offset_v=0.0, probe=1.0,
        center=False):
        with self.lock:
            settings = dict(range=float(range_v), offset=float(offset_v), coupling=coupling.lower(),
                bandwidth=self._bwl_mhz(bwl), probe=float(probe))
            if self._settings.get(ch) != settings:
                enable = True if self._enabled is None else (ch in self._enabled)
                self.ts.channel(ch + 1, enable=enable, **settings)
                self._settings[ch] = settings
            return self._update_info(ch)

    def _update_info(self, ch):
        ci   = self.ts.channel_info(ch + 1)
        info = ChannelInfo(index=ch, coupling=ci["coupling"].lower(), range_v=ci["range"],
            resolution=ci["volts_per_lsb"], bwl="full" if not ci["bandwidth"] else f"{ci['bandwidth']}mhz",
            offset_v=ci["volts_offset"], probe=ci["probe"])
        self._channel_info[ch] = info
        return info

    def _enable(self, channels):
        channels = sorted(set(channels))
        if self._enabled == channels:
            return
        for ch in range(self.n_channels):
            self.ts.channel(ch + 1, enable=ch in channels)
        self._enabled = channels
        for ch in channels:
            self._update_info(ch)

    def capture(self, channels, n_samples, downsampling=1, samplerate=None, mode="sample", trigger=None,
        timeout=2.0):
        with self.lock:
            if self._abort.is_set():
                return None
            self._enable(channels)
            rate = self.pick_samplerate(samplerate if samplerate else 1e9/max(downsampling, 1), len(channels), mode)
            kwargs = {}
            if trigger is not None and trigger.source in channels:
                pre = int(min(max(trigger.position, 0.0), 1.0)*n_samples)
                kwargs = dict(trigger=trigger.type, level=trigger.level, level2=trigger.level2,
                    hysteresis=trigger.hysteresis, trigger_channel=trigger.source + 1,
                    pretrigger=min(pre, self.max_pretrigger(len(channels), mode)),
                    auto_ms=trigger.auto_ms if trigger.mode == "auto" else None)
            w = self.ts.acquire(n_samples, samplerate=rate, mode=mode, timeout=timeout, **kwargs)
            if w is None:
                return None
            raw_data, infos = {}, {}
            for ch in channels:
                info = ChannelInfo(**self._channel_info[ch].__dict__)
                raw  = w.raw[ch + 1]
                if mode == "peak":
                    raw = raw.reshape(-1) # min, max, min, max...
                elif mode == "hires":
                    info.resolution /= 256
                raw_data[ch], infos[ch] = raw, info
            scale = 2 if mode == "peak" else 1
            return Waveform(channels=infos, raw_data=raw_data, sample_rate=w.samplerate*scale,
                trigger_index=w.trigger_index*scale if kwargs and w.triggered and not w.forced else None,
                trigger_fraction=w.trigger_fraction, mode=mode)

# Open ---------------------------------------------------------------------------------------------

def open_device(spec=None, **kwargs):
    """Opens a device from its name: "demo"/"emulator", "sim[:...]", "pcie:<device>", "remote:<host>
    [:<port>[:<data port>]]"; default: $THUNDERSCOPE_DEVICE, else the board."""
    spec = spec or os.environ.get("THUNDERSCOPE_DEVICE") or "pcie:/dev/litepcie0"
    if spec in ("demo", "emulator"):
        return EmulatorDevice(**kwargs)
    if spec.startswith("remote:"):
        from scopetools.core.remote import RemoteDevice
        return RemoteDevice(spec[len("remote:"):])
    return ThunderscopeDevice(spec)
