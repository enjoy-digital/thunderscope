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
        self.bus = bus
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

    # Initialization -------------------------------------------------------------------------------

    def init(self):
        """Full hardware initialization sequence."""
        print("Initializing scope...")

        # PLL.
        print("- ADF4360 PLL Init...")
        self.pll.init()

        # OffsetDAC.
        print("- OffsetDAC Init...")
        self.offsetdac.init()

        # Trigger.
        self.trigger.reset()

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
        from scopetools.emulator.mock_bus import MockBus
        if isinstance(self.bus, MockBus):
            return self._capture_emulated(channels, n_samples, downsampling)
        return self._capture_hardware(channels, n_samples, downsampling)

    def _capture_hardware(self, channels, n_samples, downsampling=1):
        """Capture from real hardware via DMA + UDP upload."""
        n_channels = len(channels)

        # Set downsampling.
        for ch in channels:
            if ch % 2 == 0:
                self.adcs[ch // 2].downsampling.write(downsampling)

        # Get sample rate.
        sample_rate = self.adcs[channels[0] // 2].get_samplerate() / n_channels

        # Start DMAs.
        dma_length = 2 * n_channels * n_samples
        for ch in channels:
            if ch % 2 == 0:
                self.dmas[ch // 2].start(
                    base=self.DMA_BASES[ch // 2],
                    length=dma_length,
                )

        # Trigger and wait.
        self.trigger.enable()
        for ch in channels:
            if ch % 2 == 0:
                self.dmas[ch // 2].wait()

        # Upload data from DRAM.
        upload = DMAUploadDriver(self.bus)
        raw_data = {}
        for n_adc in set(ch // 2 for ch in channels):
            adc_dump = upload.run(
                base=self.DMA_BASES[n_adc],
                length=2 * n_samples,
            )
            # De-interleave channels within each ADC.
            if len(adc_dump) > min(n_channels, 2) * n_samples:
                adc_dump = adc_dump[:min(n_channels, 2) * n_samples]
            for m in range(min(n_channels, 2)):
                offset = 4 * m
                ch_data = []
                while (offset + 4) <= len(adc_dump):
                    ch_data += adc_dump[offset:offset + 4]
                    offset += 8
                ch_idx = n_adc * 2 + m
                if ch_idx in channels:
                    raw_data[ch_idx] = np.array(ch_data[:n_samples], dtype=np.uint8)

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
        """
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
    def __init__(self, ip="192.168.1.50", port=1234, bridge_timeout=5.0):
        self.ip = ip
        self.port = port
        self.bridge_timeout = bridge_timeout
        self._bridge = None
        self._client = None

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
        self._client = RemoteClient(port=self.port)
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
        )
