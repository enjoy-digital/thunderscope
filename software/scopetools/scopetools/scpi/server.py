#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import socket
import threading

# SCPI Server (backed by ScopeDriver) -------------------------------------------------------------

class ScopeSCPIServer:
    """SCPI server for GLScopeClient integration.

    Backed by a ScopeDriver instance, works in both hardware and demo mode.
    Compatible with: glscopeclient --debug myscope:aklabs:lan:127.0.0.1
    """
    def __init__(self, scope_driver,
                 bind_ip="localhost",
                 control_port=5025,
                 waveform_port=50101,
                 n_samples=16384,
                 channels=None):
        self.scope = scope_driver
        self.bind_ip = bind_ip
        self.control_port = control_port
        self.waveform_port = waveform_port
        self.n_samples = n_samples
        self.channels = channels or [0]

        # Configure default channel.
        for ch in self.channels:
            self.scope.configure_channel(ch, range_v=10.0)

    def open(self):
        print(f"SCPI Server: {self.bind_ip}:{self.control_port} (control), "
              f":{self.waveform_port} (waveform)")

        self.control_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.control_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.control_sock.bind((self.bind_ip, self.control_port))
        self.control_sock.listen(1)

        self.waveform_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.waveform_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.waveform_sock.bind((self.bind_ip, self.waveform_port))
        self.waveform_sock.listen(1)

    def close(self):
        print("SCPI Server: closing...")
        self.control_sock.close()
        self.waveform_sock.close()

    def start(self):
        """Start control and waveform threads."""
        self._control_thread = threading.Thread(target=self._control_loop, daemon=True)
        self._control_thread.start()

        self._waveform_thread = threading.Thread(target=self._waveform_loop, daemon=True)
        self._waveform_thread.start()

    def _control_loop(self):
        """Handle SCPI control commands."""
        while True:
            client, addr = self.control_sock.accept()
            print(f"SCPI Control: connected from {addr[0]}:{addr[1]}")
            try:
                while True:
                    data = client.recv(1024).decode("UTF-8")
                    if not data:
                        break
                    if "*IDN?" in data:
                        client.send(b"360nosc0pe,SDS1104X-E,0001,0.1\n")
                    if "GAIN?" in data:
                        client.send(b"1\n")
                    if "OFFS?" in data:
                        client.send(b"0\n")
                    if "RATE?" in data:
                        client.send(f"{int(self.scope.adcs[0].get_samplerate())}\n".encode())
            except (ConnectionResetError, BrokenPipeError):
                pass
            finally:
                print("SCPI Control: disconnected")
                client.close()

    def _waveform_loop(self):
        """Stream waveform data to connected clients."""
        while True:
            client, addr = self.waveform_sock.accept()
            print(f"SCPI Waveform: connected from {addr[0]}:{addr[1]}")
            try:
                while True:
                    waveform = self.scope.capture(self.channels, self.n_samples)
                    ch = self.channels[0]
                    raw = bytes(waveform.raw_data[ch].tolist())
                    client.send(raw)
            except (ConnectionResetError, BrokenPipeError):
                pass
            finally:
                print("SCPI Waveform: disconnected")
                client.close()
