#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Board of another machine, through thunderscope_scopehal_bridge (software/scopehal/README.md).

    host:   ./software/user/thunderscope_scopehal_bridge            (listens on the loopback)
    here:   ssh -N -L 5025:localhost:5025 -L 5026:localhost:5026 host
            scope gui --device remote:localhost

The bridge speaks the protocol of the ngscopeclient "thunderscope" driver: SCPI commands on a socket,
waveforms on a second one. Each capture is a SINGLE acquisition."""

import functools
import math
import select
import socket
import struct
import time

import numpy as np

from scopetools.core.device import ScopeDevice
from scopetools.core.waveform import ChannelInfo, Waveform

# Remote Device ------------------------------------------------------------------------------------

DATATYPE_I8  = 2
DATATYPE_I16 = 4

MIN_SAMPLES = 1000 # Of the bridge.

class RemoteDevice(ScopeDevice):
    """ScopeDevice on a thunderscope_scopehal_bridge: "host[:port[:data port]]" (default ports: 5025
    and port + 1).

    Limits of the protocol: edge triggers (rising/falling/both), sample and hires modes (peak detect is
    captured in sample mode), no calibration."""
    name          = "remote"
    bandwidths    = (0, 20, 100, 200, 350, 650, 750)
    trigger_types = ("rising", "falling", "both")
    max_samples   = 10_000_000

    def __init__(self, address="localhost", timeout=5.0):
        ScopeDevice.__init__(self)
        fields    = address.split(":")
        self.host      = fields[0] or "localhost"
        self.port      = int(fields[1]) if len(fields) > 1 else 5025
        self.data_port = int(fields[2]) if len(fields) > 2 else self.port + 1
        self.address   = f"{self.host}:{self.port}:{self.data_port}"
        self.timeout   = timeout
        self.scpi = self.data = None
        self._requested = {}  # Channel settings asked for (sent again after a reconnection).
        self._connect()
        for ch in range(self.n_channels):
            self.configure_channel(ch, range_v=4.0)

    def _connect(self):
        self._disconnect()
        try:
            self.scpi = socket.create_connection((self.host, self.port), timeout=self.timeout)
            self.data = socket.create_connection((self.host, self.data_port), timeout=self.timeout)
        except OSError as e:
            self._disconnect()
            raise IOError(f"no bridge at {self.address} ({e}): is thunderscope_scopehal_bridge running "
                "there, and the tunnel up?") from e
        self.scpi.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.data.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self._rx       = b""
        self._last_seq = 0
        self._state    = {}   # Last value sent of each setting.
        self._rates    = {}   # (channels, hires): rates.
        self._enabled  = None

        self.idn = self._query("*IDN?")
        fields = self.idn.split(",")
        if len(fields) != 4:
            raise IOError(f"{self.address}: not a thunderscope bridge ({self.idn!r})")
        self.vendor, self.model, self.serial, self.version = fields
        self._send("STOP")
        self.data.sendall(b"T") # Flow control: a waveform is sent when the previous one is acknowledged.
        self._drain()
        self.max_samples = max(int(d) for d in self._query("ACQ:DEPTHS?").split(","))
        reply = self._query(":CHAN1:RANGES?") if self._has_ranges() else ""
        self._ranges = sorted(float(v) for v in reply.split(",")) if reply else None

    def _disconnect(self):
        for sock in (self.scpi, self.data):
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass
        self.scpi = self.data = None

    def _io(method):
        """A timeout or a closed connection leaves the two sockets in an unknown state (reply of the
        previous query still to come, waveform half read): the connection is dropped, and made again
        (with the settings sent again) at the next call."""
        @functools.wraps(method)
        def wrapper(self, *args, **kwargs):
            with self.lock:
                try:
                    if self.scpi is None:
                        self._connect()
                        for ch, settings in list(self._requested.items()):
                            self._configure(ch, **settings)
                    return method(self, *args, **kwargs)
                except (OSError, ValueError, struct.error) as e:
                    self._disconnect()
                    raise IOError(f"{self.address}: connection lost ({e or type(e).__name__})") from e
        return wrapper

    # SCPI socket.

    def _send(self, command):
        self.scpi.sendall((command + "\n").encode())

    def _query(self, command):
        self._send(command)
        while b"\n" not in self._rx:
            chunk = self.scpi.recv(4096)
            if not chunk:
                raise IOError(f"{self.address}: connection closed")
            self._rx += chunk
        reply, self._rx = self._rx.split(b"\n", 1)
        return reply.decode().strip()

    def _set(self, key, command):
        """Sends a setting when it changed."""
        if self._state.get(key) != command:
            self._send(command)
            self._state[key] = command
            return True
        return False

    def _has_ranges(self):
        # Unknown queries are not answered: ask with a query that is always answered behind.
        self._send(":CHAN1:RANGES?")
        self._send("*OPC?")
        replies = []
        deadline = time.time() + self.scpi.gettimeout()
        while time.time() < deadline:
            while b"\n" not in self._rx:
                self._rx += self.scpi.recv(4096)
            reply, self._rx = self._rx.split(b"\n", 1)
            replies.append(reply.decode().strip())
            if replies[-1] == "1":
                break
        return len(replies) == 2

    # Data socket.

    def _read(self, n):
        buf = bytearray()
        while len(buf) < n:
            chunk = self.data.recv(min(n - len(buf), 1 << 20))
            if not chunk:
                raise IOError(f"{self.address}: data connection closed")
            buf += chunk
        return bytes(buf)

    def _read_waveform(self):
        """Reads and acknowledges a waveform: (header fields, {ch: (raw, scale, offset, clipping)})."""
        tag, length = struct.unpack("<4sI", self._read(8))
        if tag != b"DATA":
            raise IOError(f"{self.address}: bad waveform tag {tag!r}")
        payload = self._read(length)
        version, seq, n_channels, fs_per_sample, trigger_fs, wfms_s = struct.unpack_from("<BIHQqd", payload, 0)
        self._last_seq = seq
        self.data.sendall(struct.pack("<I", seq))
        pos, channels, trigphase = 31, {}, 0.0
        for _ in range(n_channels):
            ch, depth = struct.unpack_from("<BQ", payload, pos)
            scale, offset, trigphase, clipping, datatype = struct.unpack_from("<fffBB", payload, pos + 9)
            pos += 23
            dtype  = np.dtype("<i2") if datatype == DATATYPE_I16 else np.dtype(np.int8)
            raw    = np.frombuffer(payload, dtype=dtype, count=depth, offset=pos)
            pos   += depth*dtype.itemsize
            channels[ch] = (raw, scale, offset, clipping)
        return (fs_per_sample, trigger_fs, trigphase), channels

    def _drain(self):
        """Drops the waveforms captured before (stopped acquisition)."""
        seq = int(self._query("SEQNUM?"))
        while self._last_seq < seq or select.select([self.data], [], [], 0)[0]:
            if not select.select([self.data], [], [], 1.0)[0]:
                break
            self._read_waveform()

    # Device.

    @_io
    def info(self):
        return {"backend": "remote", "ident": f"{self.model} ({self.address})", "serial": self.serial,
            "version": self.version, "temperature": float(self._query("TEMP?"))}

    def close(self):
        with self.lock:
            try:
                if self.scpi is not None:
                    self._send("STOP")
            except OSError:
                pass
            self._disconnect()

    def calibrate(self):
        raise NotImplementedError("calibration is done on the machine of the board (thunderscope_util cal)")

    def ranges(self):
        # Without the list (older bridge): 1-2-5 steps, the bridge takes the smallest range covering.
        return list(self._ranges) if self._ranges else [m*d for d in (0.01, 0.1, 1.0, 10.0) for m in (1, 2, 5)]

    @_io
    def samplerates(self, n_channels=1, mode="sample"):
        hires = (mode == "hires")
        key   = (min(max(n_channels, 1), 4), hires)
        if key not in self._rates:
            # The list of the bridge is the one of its enabled channels and resolution.
            self._enable(list(range(key[0])) if self._enabled is None or len(self._enabled) != key[0]
                else self._enabled)
            self._set("res", f"ACQ:RES {12 if hires else 8}")
            self._rates[key] = sorted((float(r) for r in self._query("ACQ:RATES?").split(",")), reverse=True)
        return list(self._rates[key])

    def max_pretrigger(self, n_channels=1, mode="sample"):
        return self.max_samples # Limited by the bridge (the actual position comes with the waveform).

    @_io
    def configure_channel(self, ch, range_v=10.0, coupling="dc", bwl="full", offset_v=0.0, probe=1.0,
        center=False):
        self._requested[ch] = dict(range_v=range_v, coupling=coupling, bwl=bwl, offset_v=offset_v, probe=probe)
        return self._configure(ch, **self._requested[ch])

    def _configure(self, ch, range_v, coupling, bwl, offset_v, probe):
        n   = ch + 1
        mhz = self._bwl_mhz(bwl)
        # The bridge works at the input of the board: the probe is applied here.
        changed  = self._set(f"range{ch}", ":CHAN%d:RANGE %f" % (n, range_v/probe))
        changed |= self._set(f"offs{ch}",  ":CHAN%d:OFFS %f"  % (n, offset_v/probe))
        changed |= self._set(f"coup{ch}",  f":CHAN{n}:COUP {coupling.upper()}")
        changed |= self._set(f"band{ch}",  f":CHAN{n}:BAND " + (f"{mhz}M" if mhz else "FULL"))
        if changed or self._channel_info[ch].probe != probe:
            actual  = float(self._query(f":CHAN{n}:RANG:ACT?"))*probe
            self._channel_info[ch] = ChannelInfo(index=ch, coupling=coupling.lower(), range_v=actual,
                resolution=actual/256, bwl="full" if not mhz else f"{mhz}mhz",
                offset_v=float(self._query(f":CHAN{n}:OFFS:ACT?"))*probe, probe=probe)
        return self._channel_info[ch]

    def _enable(self, channels):
        channels = sorted(set(channels))
        if self._enabled != channels:
            for ch in range(self.n_channels):
                self._send(f":CHAN{ch + 1}:" + ("ON" if ch in channels else "OFF"))
            self._enabled = channels

    @_io
    def capture(self, channels, n_samples, downsampling=1, samplerate=None, mode="sample", trigger=None,
        timeout=2.0):
        if self._abort.is_set():
            return None
        mode = "hires" if mode == "hires" else "sample"
        self._enable(channels)
        self._set("res", f"ACQ:RES {12 if mode == 'hires' else 8}")
        rate  = self.pick_samplerate(samplerate if samplerate else 1e9/max(downsampling, 1), len(channels), mode)
        depth = min(max(int(n_samples), MIN_SAMPLES), self.max_samples)
        self._set("rate",  f"ACQ:RATE {int(rate)}")
        self._set("depth", f"ACQ:DEPTH {depth}")
        triggered = trigger is not None and trigger.source in channels
        if triggered:
            position = min(max(trigger.position, 0.0), 1.0)
            probe    = self._channel_info[trigger.source].probe
            # (The bridge has a minimum depth: the first n_samples are kept.)
            self._set("trig_del", f"TRIG:DELAY {int(position*min(n_samples, depth)/rate*1e15)}")
            self._set("trig_sou", f"TRIG:SOU CHAN{trigger.source + 1}")
            self._set("trig_lev", "TRIG:EDGE:LEV %f" % (trigger.level/probe))
            self._set("trig_dir", "TRIG:EDGE:DIR " +
                {"rising": "RISING", "falling": "FALLING"}.get(trigger.type, "ANY"))
            if trigger.hysteresis:
                info = self._channel_info[trigger.source]
                self._set("trig_hys", "TRIG:EDGE:HYS %f" % (100*trigger.hysteresis/info.range_v))
        else:
            self._set("trig_del", "TRIG:DELAY 0")

        self._send("SINGLE")
        forced = not triggered
        if forced:
            self._send("FORCE")
        # Auto mode: forced when no trigger came (the pre-trigger part has to be captured first).
        auto_at = None
        if triggered and trigger.mode == "auto":
            auto_at = time.time() + trigger.auto_ms*1e-3 + position*depth/rate
        # The timeout is for the trigger: it counts once the pre-trigger part is recorded, and the
        # capture then has to complete.
        deadline = time.time() + timeout + (trigger.auto_ms*1e-3 if auto_at else 0) + 2*depth/rate
        while not select.select([self.data], [], [], 0.005)[0]:
            now = time.time()
            if self._abort.is_set():
                self._send("STOP")
                self._drain()
                return None
            if auto_at is not None and now >= auto_at:
                self._send("FORCE")
                forced, auto_at = True, None
            if now >= deadline:
                self._send("STOP")
                self._drain()
                return None
        (fs_per_sample, trigger_fs, trigphase), data = self._read_waveform()

        raw_data, infos = {}, {}
        for ch in channels:
            if ch not in data:
                return None
            raw, scale, offset, clipping = data[ch]
            info  = self._channel_info[ch]
            infos[ch] = ChannelInfo(index=ch, coupling=info.coupling, range_v=info.range_v, bwl=info.bwl,
                resolution=scale*info.probe, offset_v=offset*info.probe, probe=info.probe)
            raw_data[ch] = raw[:n_samples]
            if mode == "sample":
                self._channel_info[ch] = infos[ch]
        trigger_index, trigger_fraction = None, 0.0
        if not forced:
            position         = (trigger_fs - trigphase)/fs_per_sample
            trigger_index    = int(math.ceil(position - 1e-9))
            trigger_fraction = min(max(trigger_index - position, 0.0), 1.0)
        return Waveform(channels=infos, raw_data=raw_data, sample_rate=1e15/fs_per_sample,
            trigger_index=trigger_index, trigger_fraction=trigger_fraction, mode=mode)
