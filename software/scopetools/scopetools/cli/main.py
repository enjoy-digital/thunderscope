#!/usr/bin/env python3

#
# This file is part of 360nosc0pe/scope project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import sys
import argparse

# CLI Main -----------------------------------------------------------------------------------------

def add_common_args(parser):
    """Add common arguments shared across subcommands."""
    parser.add_argument("--demo",  action="store_true", help="Use emulated scope (no hardware needed).")
    parser.add_argument("--ip",    default="192.168.1.50", help="Scope IP address (default: 192.168.1.50).")
    parser.add_argument("--port",  default=1234, type=int,  help="LiteX server port (default: 1234).")

def get_scope(args):
    """Create and initialize a ScopeDriver from CLI args."""
    from scopetools.core.scope_driver import ScopeDriver, create_bus
    mode = "demo" if args.demo else "hardware"
    bus = create_bus(mode, port=args.port)
    bus.open()
    scope = ScopeDriver(bus)
    scope.init()
    return scope, bus

def parse_channels(s):
    """Parse channel string like '0', '0,1', '01', '0123'."""
    s = s.replace(",", "")
    return [int(c) for c in s]

# -- capture ---------------------------------------------------------------------------------------

def cmd_capture(args):
    """Capture waveform data from the scope."""
    scope, bus = get_scope(args)
    channels = parse_channels(args.channels)

    scope.configure_channels(
        channels,
        range_v=args.range,
        coupling=args.coupling,
        bwl=args.bwl,
        center=args.center,
    )

    print(f"Capturing {args.samples} samples on CH{channels} (downsampling={args.downsampling})...")
    waveform = scope.capture(channels, args.samples, args.downsampling)
    print(f"Captured: {waveform}")

    # Export.
    if args.output:
        from scopetools.export import export
        export(waveform, args.output)

    # Plot.
    if args.plot:
        import matplotlib.pyplot as plt
        for ch in channels:
            plt.plot(waveform.time_axis * 1e6, waveform.voltage(ch), label=f"CH{ch}")
        plt.xlabel("Time (us)")
        plt.ylabel("Voltage (V)")
        plt.legend()
        plt.grid(True)
        plt.title("360nosc0pe Capture")
        plt.show()

    bus.close()

# -- demo ------------------------------------------------------------------------------------------

def cmd_demo(args):
    """Quick demo: capture with emulator and display."""
    args.demo = True
    args.coupling = "dc"
    args.bwl = "full"
    args.center = False
    if not hasattr(args, "output"):
        args.output = None
    if not hasattr(args, "plot"):
        args.plot = True
    cmd_capture(args)

# -- gui -------------------------------------------------------------------------------------------

def cmd_gui(args):
    """Launch the DearPyGui oscilloscope GUI."""
    from scopetools.gui.app import ScopeApp
    from scopetools.core.scope_driver import ScopeDriver, create_bus

    mode = "demo" if args.demo else "hardware"
    bus = create_bus(mode, port=args.port)
    bus.open()
    scope = ScopeDriver(bus)
    scope.init()

    app = ScopeApp(scope)
    app.run()

    bus.close()

# -- scpi ------------------------------------------------------------------------------------------

def cmd_scpi(args):
    """Start SCPI server for GLScopeClient compatibility."""
    import time
    from scopetools.scpi.server import ScopeSCPIServer
    from scopetools.core.scope_driver import ScopeDriver, create_bus

    mode = "demo" if args.demo else "hardware"
    bus = create_bus(mode, port=args.port)
    bus.open()
    scope = ScopeDriver(bus)
    scope.init()

    server = ScopeSCPIServer(scope,
        bind_ip=args.bind_ip,
        control_port=args.control_port,
        waveform_port=args.waveform_port,
    )
    server.open()
    server.start()
    print("SCPI server running. Press Ctrl+C to stop.")
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
    server.close()
    bus.close()

# -- info ------------------------------------------------------------------------------------------

def cmd_info(args):
    """Show scope connection info and status."""
    scope, bus = get_scope(args)
    for ch in range(4):
        try:
            stats = scope.get_statistics(ch)
            print(f"CH{ch}: min={stats['min']}, max={stats['max']}, "
                  f"dynamic={stats['dynamic']}, "
                  f"rate={stats['sample_rate']/1e6:.1f} MSa/s")
        except Exception as e:
            print(f"CH{ch}: not available ({e})")
    bus.close()

# -- Main ------------------------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(
        prog="scope",
        description="360nosc0pe - Open-Source FPGA Oscilloscope Tool",
    )
    subparsers = parser.add_subparsers(dest="command", help="Available commands")

    # capture.
    p_capture = subparsers.add_parser("capture", help="Capture waveform data")
    add_common_args(p_capture)
    p_capture.add_argument("--channels",     default="0",     help="Channels: 0, 01, 0123 (default: 0).")
    p_capture.add_argument("--samples",      default=10000,   type=int,   help="Number of samples (default: 10000).")
    p_capture.add_argument("--downsampling", default=1,       type=int,   help="Downsampling ratio (default: 1).")
    p_capture.add_argument("--range",        default=10.0,    type=float, help="Voltage range in V (default: 10.0).")
    p_capture.add_argument("--coupling",     default="dc",    help="Coupling: dc or ac (default: dc).")
    p_capture.add_argument("--bwl",          default="full",  help="Bandwidth: full or 20mhz (default: full).")
    p_capture.add_argument("--center",       action="store_true", help="Auto-center with offset DAC.")
    p_capture.add_argument("--output", "-o", default=None,    help="Export file (format from extension: .csv, .vcd, .sr, .npz, .wav).")
    p_capture.add_argument("--plot",         action="store_true", help="Plot captured data with matplotlib.")
    p_capture.set_defaults(func=cmd_capture)

    # demo.
    p_demo = subparsers.add_parser("demo", help="Quick demo with emulated signals")
    p_demo.add_argument("--channels",     default="0123",  help="Channels (default: 0123).")
    p_demo.add_argument("--samples",      default=10000,   type=int,   help="Number of samples (default: 10000).")
    p_demo.add_argument("--downsampling", default=1,       type=int,   help="Downsampling ratio (default: 1).")
    p_demo.add_argument("--range",        default=10.0,    type=float, help="Voltage range (default: 10.0).")
    p_demo.add_argument("--output", "-o", default=None,    help="Export file.")
    p_demo.add_argument("--plot",         action="store_true", default=True, help="Plot (default: True).")
    p_demo.set_defaults(func=cmd_demo, ip="127.0.0.1", port=1234)

    # gui.
    p_gui = subparsers.add_parser("gui", help="Launch oscilloscope GUI")
    add_common_args(p_gui)
    p_gui.set_defaults(func=cmd_gui)

    # scpi.
    p_scpi = subparsers.add_parser("scpi", help="Start SCPI server for GLScopeClient")
    add_common_args(p_scpi)
    p_scpi.add_argument("--bind-ip",       default="localhost", help="SCPI bind address.")
    p_scpi.add_argument("--control-port",  default=5025,  type=int, help="Control port.")
    p_scpi.add_argument("--waveform-port", default=50101, type=int, help="Waveform port.")
    p_scpi.set_defaults(func=cmd_scpi)

    # info.
    p_info = subparsers.add_parser("info", help="Show scope status")
    add_common_args(p_info)
    p_info.set_defaults(func=cmd_info)

    args = parser.parse_args()
    if args.command is None:
        parser.print_help()
        sys.exit(1)

    args.func(args)

if __name__ == "__main__":
    main()
