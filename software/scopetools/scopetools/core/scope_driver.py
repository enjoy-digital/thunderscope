#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import sys
import os
import time

import numpy as np

from scopetools.core.waveform import Waveform, ChannelInfo

# Ensure peripherals/ is importable.
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", ".."))

from peripherals.spi         import SPIDriver
from peripherals.adf4360_pll import ADF4360PLLDriver
from peripherals.had1511_adc import HAD1511ADCDriver, HAD1511DMADriver
from peripherals.offset_dac  import OffsetDACDriver
from peripherals.frontend    import FrontendDriver
from peripherals.trigger     import TriggerDriver
from peripherals.dma_upload  import DMAUploadDriver
from peripherals.frontpanel  import FP_LEDS

# Scope Driver -------------------------------------------------------------------------------------

class ScopeDriver:
    """Unified high-level driver for the 360nosc0pe oscilloscope.

    Wraps all peripheral drivers behind a simple API. Works with both
    real hardware (via LiteX RemoteClient) and the emulator (MockBus).
    """
    DMA_BASES = {0: 0x0000_0000, 1: 0x0400_0000}

    def __init__(self, bus):
        import threading
        self.bus = bus
        # Every high-level ScopeDriver entry point (configure_channel,
        # capture, autosetup, get_statistics) acquires this lock so that
        # the GUI's widget callbacks can't race the capture loop or an
        # in-flight autosetup thread. Concurrent SPI writes or register
        # reads corrupt the Etherbone stream and blow up the bridge.
        self._lock = threading.RLock()
        self.spi = SPIDriver(bus)
        self.pll = ADF4360PLLDriver(bus, self.spi)
        self.adcs = {i: HAD1511ADCDriver(bus, self.spi, n=i) for i in range(2)}
        self.dmas = {i: HAD1511DMADriver(bus, n=i) for i in range(2)}
        self.offsetdac = OffsetDACDriver(bus, self.spi)
        self.frontend = FrontendDriver(bus, self.spi, self.offsetdac, self.adcs)
        self.trigger = TriggerDriver(bus)
        self.upload = DMAUploadDriver(bus)
        self._channel_info = {}
        self._initialized = False
        # Base (pre-downsample) ADC rate, measured once at init(). A single
        # get_samplerate() call is noisy by a few percent between runs
        # because it's a short statistical measurement; we cache a longer,
        # more accurate reading here and scale it by the current downsampling
        # ratio at capture time.
        self._base_sample_rate = None

    # Initialization -------------------------------------------------------------------------------

    def init(self):
        """Full hardware initialization sequence."""
        with self._lock:
            return self._init_locked()

    def _init_locked(self):
        import time
        from peripherals.had1511_adc import (
            HAD1511_CORE_CONTROL_FRAME_RST,
            HAD1511_CORE_CONTROL_DELAY_RST,
        )

        print("Initializing scope...")

        # PLL.
        print("- ADF4360 PLL Init...")
        self.pll.init()

        # OffsetDAC.
        print("- OffsetDAC Init...")
        self.offsetdac.init()

        # Trigger.
        self.trigger.reset()

        # ADC LVDS delay + frame reset. After a cold boot (scope power-
        # cycle or bitstream reload) the ISERDES bitslip logic doesn't
        # always converge to the right phase by itself: the gateware's
        # auto-bitslip is on a 1 ms retry timer and can latch on a wrong
        # but plausible frame byte. Without this reset, the first capture
        # comes back rail-to-rail garbage regardless of AFE gain. Kicking
        # the delay + frame reset and giving the bitslip logic 500 ms to
        # settle fixes it reliably.
        from scopetools.emulator.mock_bus import MockBus
        if not isinstance(self.bus, MockBus):
            print("- ADC LVDS sync...")
            for adc in self.adcs.values():
                adc.control.write(HAD1511_CORE_CONTROL_DELAY_RST)
                adc.control.write(HAD1511_CORE_CONTROL_FRAME_RST)
            time.sleep(0.5)

        # Measure the base ADC sample rate once, with a long window, so the
        # FFT axis of every subsequent capture lines up precisely. The count
        # register is post-downsample, so we set downsampling=1 first.
        # The counter reads 0 for a beat right after reset (ADC frame not
        # yet running), so we retry a few times and fall back to the
        # nominal 1 GSa/s if even that fails — captures will still be
        # correct byte-for-byte, only the FFT axis scaling will be off.
        from scopetools.emulator.mock_bus import MockBus
        if not isinstance(self.bus, MockBus):
            for adc in self.adcs.values():
                adc.downsampling.write(1)
            rates = []
            for _ in range(4):
                r = self.adcs[0].get_samplerate(duration=1.0)
                if r > 1e6:
                    rates.append(r)
                    if len(rates) >= 2:
                        break
            if rates:
                self._base_sample_rate = sum(rates) / len(rates)
            else:
                self._base_sample_rate = 1e9  # nominal fallback
                print("- WARNING: base-rate measurement returned 0, "
                      "falling back to 1 GSa/s")
            print(f"- Base ADC rate: {self._base_sample_rate/1e6:.2f} MSa/s")

        self._initialized = True
        print("Scope initialized.")

    # Channel Configuration ------------------------------------------------------------------------

    def configure_channel(self, ch, range_v=10.0, coupling="dc", bwl="full", center=False):
        """Configure a scope channel.

        Args:
            ch:       Channel index (0-3).
            range_v:  Full-scale voltage range (e.g. 10.0 for +/-5V).
            coupling: "dc" or "ac".
            bwl:      "full" or "20mhz".
            center:   If True, auto-center using offset DAC.

        Returns:
            ChannelInfo for the configured channel.
        """
        with self._lock:
            return self._configure_channel_locked(ch, range_v, coupling, bwl, center)

    def _configure_channel_locked(self, ch, range_v, coupling, bwl, center):
        assert 0 <= ch <= 3

        # ADC Init.
        adc = self.adcs[ch // 2]
        adc.reset()
        adc.data_mode(n=[ch])

        # DMA Init.
        self.dmas[ch // 2].reset()

        # AFE.
        self.frontend.set_coupling(ch, coupling)
        self.frontend.set_bwl(ch, bwl)
        resolution = self.frontend.set_range(ch, range_v)

        if center:
            self.frontend.center(ch)

        info = ChannelInfo(
            index=ch,
            coupling=coupling,
            range_v=range_v,
            resolution=resolution,
            bwl=bwl,
        )
        self._channel_info[ch] = info
        return info

    def configure_channels(self, channels, range_v=10.0, coupling="dc", bwl="full", center=False):
        """Configure multiple channels at once.

        Args:
            channels: List of channel indices (e.g. [0, 1]).
        """
        n_channels = len(channels)

        for ch in channels:
            adc = self.adcs[ch // 2]
            adc.reset()
            adc.data_mode(n={1: [ch], 2: [0, 1], 4: [0, 1]}[n_channels])
            self.dmas[ch // 2].reset()
            self.frontend.set_coupling(ch, coupling)
            self.frontend.set_bwl(ch, bwl)
            resolution = self.frontend.set_range(ch, range_v)
            if center:
                self.frontend.center(ch)
            self._channel_info[ch] = ChannelInfo(
                index=ch,
                coupling=coupling,
                range_v=range_v,
                resolution=resolution,
                bwl=bwl,
            )

    # Capture --------------------------------------------------------------------------------------

    def capture(self, channels, n_samples, downsampling=1):
        """Single-shot capture returning a Waveform.

        Args:
            channels:     List of channel indices (e.g. [0] or [0, 1]).
            n_samples:    Number of samples per channel.
            downsampling: Downsampling ratio (1 = full rate).

        Returns:
            Waveform object with captured data.
        """
        with self._lock:
            from scopetools.emulator.mock_bus import MockBus
            if isinstance(self.bus, MockBus):
                return self._capture_emulated(channels, n_samples, downsampling)
            return self._capture_hardware(channels, n_samples, downsampling)

    def _capture_hardware(self, channels, n_samples, downsampling=1):
        """Capture from real hardware via DMA + UDP upload.

        Byte layout: the FPGA writes 8-byte words to DRAM per gateware
        clock; in single-channel mode all 8 bytes are time-sequential
        CH0 samples (verified against the ADC's ramp pattern and sine-fit
        residuals). In dual-channel mode bytes 0-3 are CH0 and bytes 4-7
        are CH1, each a 4-sample burst at half the aggregate rate.

        Sample-rate reporting matches: single-channel → full ADC rate;
        dual-channel → half per channel.
        """
        # Group the requested channels by ADC so each ADC is configured for
        # the right number of streams (single-channel vs. dual-channel mode).
        channels_by_adc = {}
        for ch in channels:
            channels_by_adc.setdefault(ch // 2, []).append(ch)

        # Set downsampling on the ADCs we actually use.
        for n_adc in channels_by_adc:
            self.adcs[n_adc].downsampling.write(downsampling)

        # Sample-rate reporting: the HMCAD1511 counter increments by the
        # number of active internal ADC slices per gateware clock. With
        # single-channel interleaving all 4 slices feed CH0 so the byte
        # rate equals the per-channel sample rate. With dual-channel
        # interleaving, 2 slices per channel → byte rate = 2 × per-channel.
        max_ch_per_adc = max(len(v) for v in channels_by_adc.values())
        if self._base_sample_rate is not None:
            raw_rate = self._base_sample_rate / max(downsampling, 1)
        else:
            adc0 = next(iter(channels_by_adc))
            raw_rate = self.adcs[adc0].get_samplerate()
        sample_rate = raw_rate / max_ch_per_adc

        # DMA length scales with channel count — each channel needs its own
        # n_samples bytes written to DRAM.
        for n_adc, chs in channels_by_adc.items():
            dma_length = 2 * len(chs) * n_samples  # matches legacy "FIXME X2"
            self.dmas[n_adc].start(
                base=self.DMA_BASES[n_adc],
                length=dma_length,
            )

        # Trigger and wait.
        self.trigger.enable()
        for n_adc in channels_by_adc:
            self.dmas[n_adc].wait()

        # Upload + de-interleave per ADC.
        upload = DMAUploadDriver(self.bus)
        raw_data = {}
        for n_adc, chs in channels_by_adc.items():
            n_ch = len(chs)
            adc_dump = upload.run(
                base=self.DMA_BASES[n_adc],
                length=2 * n_ch * n_samples,
            )
            arr = np.asarray(adc_dump, dtype=np.uint8)
            if n_ch == 1:
                # Single-channel mode: all bytes are sequential CH0 samples.
                raw_data[chs[0]] = arr[:n_samples]
            else:
                # Dual-channel mode: each 8-byte word carries a 4-sample
                # burst for CH0 (bytes 0-3) and CH1 (bytes 4-7).
                arr = arr[:2 * 2 * n_samples]
                for m in range(2):
                    ch_idx = n_adc * 2 + m
                    if ch_idx not in channels:
                        continue
                    offset = 4 * m
                    ch_data = []
                    while offset + 4 <= len(arr):
                        ch_data.extend(arr[offset:offset + 4])
                        offset += 8
                    raw_data[ch_idx] = np.asarray(
                        ch_data[:n_samples], dtype=np.uint8)

        # Build channel info for any channels not yet configured.
        ch_infos = {}
        for ch in channels:
            ch_infos[ch] = self._channel_info.get(ch, ChannelInfo(index=ch))

        return Waveform(
            channels=ch_infos,
            raw_data=raw_data,
            sample_rate=sample_rate,
        )

    def _capture_emulated(self, channels, n_samples, downsampling=1):
        """Generate synthetic waveform data (demo/emulator mode).

        In emulator mode, the signal generator produces raw uint8 values where
        128=center and amplitude is a fraction of full scale. We set the
        resolution so that the configured V/div maps correctly:
        - amp=0.8 in generator = ±80% of (V/div * 8) on display.
        - resolution = V/div * 8 / 256 (so full ADC range = full screen).
        """
        effective_rate = 1e9 / max(downsampling, 1)
        raw_data = {}
        ch_infos = {}

        for ch in channels:
            info = self._channel_info.get(ch, ChannelInfo(index=ch))
            # In demo mode: set resolution so raw ADC 0-255 maps to the
            # configured voltage range (V/div * 8 divisions).
            info.resolution = info.range_v / 256.0
            ch_infos[ch] = info
            raw_data[ch] = self.bus.generate(ch, n_samples, effective_rate)

        return Waveform(
            channels=ch_infos,
            raw_data=raw_data,
            sample_rate=effective_rate,
        )

    def capture_continuous(self, channels, n_samples, downsampling=1):
        """Generator yielding Waveform objects for continuous acquisition."""
        while True:
            yield self.capture(channels, n_samples, downsampling)

    # Autosetup ------------------------------------------------------------------------------------

    def autosetup(self, channels=None):
        """Probe the given channels and pick sensible V/div + timebase + trigger.

        See :mod:`scopetools.core.autosetup` for the algorithm. Returns an
        ``AutosetupResult`` that both the GUI and CLI render for the user.

        Note: the lock is re-entrant, so run_autosetup() calling back into
        self.configure_channel()/self.capture() doesn't deadlock.
        """
        with self._lock:
            from scopetools.core.autosetup import run_autosetup
            return run_autosetup(self, channels=channels)

    # LEDs -----------------------------------------------------------------------------------------

    def set_channel_leds(self, channels):
        """Light up the front-panel LEDs for the active channels."""
        leds = 0
        for ch in channels:
            leds |= FP_LEDS[f"CHANNEL_{ch + 1:d}"].value
        leds |= FP_LEDS["TRIGGER_AUTO"].value
        leds |= FP_LEDS["RUN_STOP_GREEN"].value
        self.bus.regs.fpleds_value.write(leds)

    # Statistics -----------------------------------------------------------------------------------

    def get_statistics(self, ch):
        """Get ADC statistics for a channel."""
        with self._lock:
            adc = self.adcs[ch // 2]
            adc_min, adc_max = adc.get_range(n=ch % 2)
            sample_rate = adc.get_samplerate()
            return {
                "min": adc_min,
                "max": adc_max,
                "dynamic": abs(adc_max - adc_min),
                "sample_rate": sample_rate,
            }


# Bus Creation -------------------------------------------------------------------------------------

class HardwareBus:
    """RemoteClient wrapper that manages a litex_server bridge subprocess.

    Without this, users have to launch `litex_server --udp --udp-ip <scope>`
    in a second terminal before every session. HardwareBus spawns the bridge
    on open() and tears it down on close(), unless one is already running
    on the chosen port.
    """
    def __init__(self, ip="192.168.1.50", port=1234, csr_csv=None,
                 bridge_timeout=5.0):
        self.ip = ip
        self.port = port
        self.csr_csv = csr_csv or self._default_csr_csv()
        self.bridge_timeout = bridge_timeout
        self._bridge = None
        self._client = None

    @staticmethod
    def _default_csr_csv():
        """Find the CSR CSV emitted by the FPGA build.

        RemoteClient resolves register names via this file. The LiteX
        builder emits it under ``test/csr.csv`` for this project; we
        also fall back to ``build/.../csr.csv`` and the cwd.
        """
        import os
        here = os.path.abspath(os.path.dirname(__file__))
        repo = os.path.abspath(os.path.join(here, "..", ".."))
        for rel in (
            "test/csr.csv",
            "build/siglent_sds1104xe/csr.csv",
            "csr.csv",
        ):
            cand = os.path.join(repo, rel)
            if os.path.exists(cand):
                return cand
        return None

    def _bridge_already_running(self):
        import socket
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.settimeout(0.2)
            try:
                s.connect(("127.0.0.1", self.port))
                return True
            except (ConnectionRefusedError, socket.timeout, OSError):
                return False

    def _spawn_bridge(self):
        import shutil, subprocess, socket, time
        exe = shutil.which("litex_server")
        if exe is None:
            raise RuntimeError(
                "litex_server not found in PATH. Install LiteX "
                "(https://github.com/enjoy-digital/litex) or start a bridge "
                "manually and pass its port via --port."
            )
        self._bridge = subprocess.Popen(
            [exe, "--udp", f"--udp-ip={self.ip}", f"--bind-port={self.port}"],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        # Wait for the bridge's TCP port to come up.
        deadline = time.monotonic() + self.bridge_timeout
        while time.monotonic() < deadline:
            if self._bridge.poll() is not None:
                raise RuntimeError(
                    f"litex_server exited with code {self._bridge.returncode} "
                    f"while starting up (scope IP {self.ip})."
                )
            if self._bridge_already_running():
                return
            time.sleep(0.1)
        raise RuntimeError(
            f"litex_server did not bind port {self.port} within "
            f"{self.bridge_timeout:.1f}s. Check that the scope at {self.ip} "
            "is reachable (e.g. `ping {ip}`) and that the FPGA bitstream is loaded."
        )

    def open(self):
        from litex import RemoteClient
        if self._bridge_already_running():
            # Someone (the user, or a previous run) already started a bridge.
            # Reuse it rather than conflicting for the TCP port.
            pass
        else:
            self._spawn_bridge()
        kwargs = {"port": self.port}
        if self.csr_csv is not None:
            kwargs["csr_csv"] = self.csr_csv
        self._client = RemoteClient(**kwargs)
        try:
            self._client.open()
        except Exception:
            self.close()
            raise

    def close(self):
        if self._client is not None:
            try:
                self._client.close()
            except Exception:
                pass
            self._client = None
        if self._bridge is not None:
            self._bridge.terminate()
            try:
                self._bridge.wait(timeout=2.0)
            except Exception:
                self._bridge.kill()
            self._bridge = None

    # Delegate everything else (regs, read, write, ...) to the RemoteClient.
    def __getattr__(self, name):
        client = self.__dict__.get("_client")
        if client is None:
            raise AttributeError(
                f"HardwareBus.{name} accessed before open(). Call bus.open() first."
            )
        return getattr(client, name)


def create_bus(mode="hardware", **kwargs):
    """Factory to create a bus connection.

    Args:
        mode: "hardware" for real LiteX RemoteClient, "demo" for MockBus emulator.
        **kwargs: Passed to the bus constructor.
            For hardware: ip (str), port (int).
            For demo: signal_configs (dict).

    Returns:
        A bus object compatible with ScopeDriver.
    """
    if mode == "demo":
        from scopetools.emulator.mock_bus import MockBus
        # MockBus takes no ip/port kwargs; strip them if a caller forwards them blindly.
        kwargs.pop("ip", None)
        kwargs.pop("port", None)
        return MockBus(**kwargs)
    else:
        return HardwareBus(
            ip=kwargs.get("ip", "192.168.1.50"),
            port=kwargs.get("port", 1234),
            csr_csv=kwargs.get("csr_csv"),
        )
