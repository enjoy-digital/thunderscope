"""Tests for HardwareBus — focuses on subprocess management without
actually opening a RemoteClient against a FPGA.
"""

import socket
import time
import unittest
from unittest import mock

from scopetools.core.scope_driver import HardwareBus, create_bus


class FakePopen:
    """subprocess.Popen stand-in that simulates a bridge listening on TCP.

    If `bind_on_start` is True, opens a real TCP server on (127.0.0.1, port)
    so the bus's readiness check succeeds. Terminate/kill close the socket.
    """
    def __init__(self, args, stdout=None, stderr=None, bind_on_start=True,
                 exit_code=None):
        self.args = args
        self._exit = exit_code
        self._sock = None
        if bind_on_start and exit_code is None:
            self._sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            # Find port from --bind-port arg.
            port = 1234
            for a in args:
                if a.startswith("--bind-port="):
                    port = int(a.split("=", 1)[1])
            self._sock.bind(("127.0.0.1", port))
            self._sock.listen(1)
        self.returncode = None
        self._terminated = False

    def poll(self):
        if self._exit is not None:
            self.returncode = self._exit
            return self._exit
        return None

    def terminate(self):
        self._terminated = True
        if self._sock is not None:
            self._sock.close()
            self._sock = None
        self.returncode = 0

    def kill(self):
        self.terminate()

    def wait(self, timeout=None):
        return self.returncode


class HardwareBusTests(unittest.TestCase):
    def test_spawn_bridge_passes_scope_ip_and_port(self):
        recorded_args = []
        def fake_popen(args, **kwargs):
            recorded_args.append(args)
            return FakePopen(args, **kwargs)

        bus = HardwareBus(ip="10.0.0.42", port=4321)
        with mock.patch("shutil.which", return_value="/usr/bin/litex_server"), \
             mock.patch("subprocess.Popen", side_effect=fake_popen), \
             mock.patch("litex.RemoteClient") as RC:
            RC.return_value.open.return_value = None
            bus.open()

        self.assertEqual(len(recorded_args), 1)
        cmdline = recorded_args[0]
        self.assertIn("--udp", cmdline)
        self.assertIn("--udp-ip=10.0.0.42", cmdline)
        self.assertIn("--bind-port=4321", cmdline)
        bus.close()

    def test_bridge_missing_raises(self):
        bus = HardwareBus(ip="10.0.0.42", port=4322)
        with mock.patch("shutil.which", return_value=None):
            with self.assertRaises(RuntimeError) as ctx:
                bus.open()
            self.assertIn("litex_server", str(ctx.exception))

    def test_bridge_exit_during_startup_raises(self):
        bus = HardwareBus(ip="10.0.0.42", port=4323, bridge_timeout=1.0)
        def fake_popen(args, **kwargs):
            return FakePopen(args, bind_on_start=False, exit_code=2, **kwargs)

        with mock.patch("shutil.which", return_value="/usr/bin/litex_server"), \
             mock.patch("subprocess.Popen", side_effect=fake_popen):
            with self.assertRaises(RuntimeError) as ctx:
                bus.open()
            self.assertIn("exited with code 2", str(ctx.exception))

    def test_reuses_existing_bridge(self):
        # Simulate a pre-existing bridge on 127.0.0.1:4324.
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind(("127.0.0.1", 4324))
        server.listen(1)
        try:
            popen_calls = []
            def fake_popen(*a, **kw):
                popen_calls.append(a)
                return FakePopen(*a, **kw)

            bus = HardwareBus(ip="10.0.0.42", port=4324)
            with mock.patch("shutil.which", return_value="/usr/bin/litex_server"), \
                 mock.patch("subprocess.Popen", side_effect=fake_popen), \
                 mock.patch("litex.RemoteClient") as RC:
                RC.return_value.open.return_value = None
                bus.open()
            self.assertEqual(popen_calls, [],
                "should not spawn a bridge when one is already listening")
            bus.close()
        finally:
            server.close()

    def test_create_bus_demo_strips_ip_port(self):
        # Demo mode must not choke if ip/port are forwarded by a caller.
        bus = create_bus("demo", ip="1.2.3.4", port=9999)
        # MockBus has a .open() method.
        bus.open()
        self.assertTrue(hasattr(bus, "signal_gen"),
            "demo bus should expose signal_gen (emulator hallmark)")
        bus.close()

    def test_create_bus_hardware_returns_hardware_bus(self):
        bus = create_bus("hardware", ip="1.2.3.4", port=1234)
        self.assertIsInstance(bus, HardwareBus)
        self.assertEqual(bus.ip, "1.2.3.4")
        self.assertEqual(bus.port, 1234)


if __name__ == "__main__":
    unittest.main()
