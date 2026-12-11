#!/usr/bin/env python3

#
# This file is part of Thunderscope-LiteX project.
#
# Copyright (c) 2021-2025 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import sys
import argparse

# CLI Main -----------------------------------------------------------------------------------------

def add_common_args(parser):
    """Add common arguments shared across subcommands."""
    parser.add_argument("--device", "-d", default=None,
        help="Device: demo (emulator), sim (simulated board), pcie:/dev/litepcie0, remote:host[:port[:data port]] "
             "(default: $THUNDERSCOPE_DEVICE, else the board).")
    parser.add_argument("--demo",  action="store_true", help="Same as --device demo.")

def get_scope(args):
    """Open the device selected by the CLI args; returns (scope, scope) (the second one to close)."""
    from scopetools.core.device import open_device
    if getattr(args, "demo", False) and getattr(args, "device", None) not in (None, "demo", "emulator"):
        raise ValueError("--demo and --device are exclusive")
    if getattr(args, "demo", False):
        scope = open_device("demo", signal_configs=getattr(args, "_signal_configs", None))
    else:
        scope = open_device(getattr(args, "device", None))
    return scope, scope

def parse_channels(s):
    """Parse channel string like '0', '0,1', '01', '0123'."""
    s = s.replace(",", "").replace(" ", "")
    if not s or any(c not in "0123" for c in s):
        raise ValueError(f"invalid channels {s!r}: digits 0 to 3 (0: CH1), ex: 0, 01, 0123")
    return sorted(set(int(c) for c in s))

def parse_signal_configs(args):
    """Parse --chN-signal/freq/amp args into signal_configs dict."""
    configs = {}
    for ch in range(4):
        sig = getattr(args, f"ch{ch}_signal", None)
        if sig is not None:
            config = {"type": sig}
            freq = getattr(args, f"ch{ch}_freq", None)
            if freq is not None:
                config["freq"] = freq
            amp = getattr(args, f"ch{ch}_amp", None)
            if amp is not None:
                config["amp"] = amp
            configs[ch] = config
    if configs:
        args._signal_configs = configs

# -- capture ---------------------------------------------------------------------------------------

def cmd_capture(args):
    """Capture waveform data from the scope."""
    channels = parse_channels(args.channels)
    if args.samples <= 0:
        raise ValueError("--samples must be positive")
    if args.range <= 0:
        raise ValueError("--range must be positive")
    if getattr(args, "trigger", None) and args.trigger_channel is not None and args.trigger_channel not in channels:
        raise ValueError(f"--trigger-channel {args.trigger_channel} is not one of the captured channels {channels}")
    scope, bus = get_scope(args)
    mhz = scope._bwl_mhz(args.bwl)
    if mhz not in scope.bandwidths:
        raise ValueError(f"--bwl {args.bwl}: available: full, " + ", ".join(f"{b}mhz" for b in scope.bandwidths if b))

    scope.configure_channels(
        channels,
        range_v=args.range,
        coupling=args.coupling,
        bwl=args.bwl,
        offset_v=getattr(args, "offset", 0.0),
    )

    trigger = None
    if getattr(args, "trigger", None):
        from scopetools.core.device import TriggerConfig
        trigger = TriggerConfig(source=args.trigger_channel if args.trigger_channel is not None else channels[0],
            type=args.trigger, level=args.level, mode="normal", position=args.pre)
    samplerate = getattr(args, "samplerate", None) or 1e9/max(args.downsampling, 1)
    print(f"Capturing {args.samples} samples on " + ", ".join(f"CH{ch + 1}" for ch in channels) + "...")
    waveform = scope.capture(channels, args.samples, samplerate=samplerate, mode=getattr(args, "mode", "sample"),
        trigger=trigger, timeout=getattr(args, "timeout", 2.0))
    if waveform is None:
        print("No trigger.")
        bus.close()
        sys.exit(1)
    print(f"Captured: {waveform}")

    # Math channel.
    math_data = None
    if args.math:
        math_data = _compute_math(waveform, args.math, channels)

    # Export.
    if args.output:
        from scopetools.export import export
        export(waveform, args.output)

    # Plot.
    if args.plot:
        _plot_waveform(waveform, channels, math_data, args.math)

    # FFT plot.
    if args.fft:
        _plot_fft(waveform, channels)

    bus.close()

def _compute_math(waveform, math_str, channels):
    """Parse math string like '0-1' or '0+1' and compute."""
    import re
    m = re.match(r"(\d+)\s*([+\-*])\s*(\d+)", math_str)
    if m:
        ch_a, op, ch_b = int(m.group(1)), m.group(2), int(m.group(3))
        op_map = {"+": "a+b", "-": "a-b", "*": "a*b"}
        return waveform.math(op_map[op], ch_a, ch_b)
    else:
        raise ValueError(f"Invalid math expression: {math_str!r}. Use format: '0-1', '0+1', '0*1'")

def _plot_waveform(waveform, channels, math_data=None, math_label=None):
    """Plot time-domain waveform with matplotlib."""
    import matplotlib.pyplot as plt
    time_us = waveform.time_axis * 1e6
    for ch in channels:
        plt.plot(time_us, waveform.voltage(ch), label=f"CH{ch + 1}")
    if math_data is not None:
        plt.plot(time_us[:len(math_data)], math_data, label=f"Math({math_label})", color="white",
                 linestyle="--")
    plt.xlabel("Time (us)")
    plt.ylabel("Voltage (V)")
    plt.legend()
    plt.grid(True)
    plt.title("Capture")
    plt.show()

def _plot_fft(waveform, channels):
    """Plot FFT spectrum with matplotlib."""
    import matplotlib.pyplot as plt
    for ch in channels:
        freqs, mag_db = waveform.fft(ch)
        freq_scale, freq_unit = _freq_scale(freqs[-1])
        plt.plot(freqs * freq_scale, mag_db, label=f"CH{ch + 1}")
    plt.xlabel(f"Frequency ({freq_unit})")
    plt.ylabel("Magnitude (dB)")
    plt.legend()
    plt.grid(True)
    plt.title("FFT")
    plt.show()

def _freq_scale(max_freq):
    """Choose frequency display scale."""
    if max_freq >= 1e9:
        return 1e-9, "GHz"
    elif max_freq >= 1e6:
        return 1e-6, "MHz"
    elif max_freq >= 1e3:
        return 1e-3, "kHz"
    return 1.0, "Hz"

# -- demo ------------------------------------------------------------------------------------------

def cmd_demo(args):
    """Quick demo: capture with emulator and display."""
    args.demo = True
    args.coupling = "dc"
    args.bwl = "full"
    if not hasattr(args, "output") or args.output is None:
        args.output = None
    if not hasattr(args, "math"):
        args.math = None
    if not hasattr(args, "fft"):
        args.fft = False
    parse_signal_configs(args)
    cmd_capture(args)

# -- load ------------------------------------------------------------------------------------------

def cmd_load(args):
    """Load a previously exported waveform file."""
    from scopetools.export import load

    print(f"Loading {args.file}...")
    waveform = load(args.file)
    print(f"Loaded: {waveform}")

    channels = waveform.channel_list

    # Re-export to different format.
    if args.output:
        from scopetools.export import export
        export(waveform, args.output)

    # Math.
    math_data = None
    if args.math:
        math_data = _compute_math(waveform, args.math, channels)

    # Plot.
    if args.plot:
        _plot_waveform(waveform, channels, math_data, args.math)

    # FFT.
    if args.fft:
        _plot_fft(waveform, channels)

# -- decode ----------------------------------------------------------------------------------------

def cmd_decode(args):
    """Decode a protocol from captured waveform data."""

    protocol = args.protocol.lower()

    if protocol == "uart":
        _decode_uart(args)
    elif protocol == "spi":
        _decode_spi(args)
    elif protocol == "i2c":
        _decode_i2c(args)
    elif protocol == "can":
        _decode_can(args)
    else:
        print(f"Unknown protocol: {protocol}. Supported: uart, spi, i2c, can")
        sys.exit(1)

def _load_or_capture(args, channels=None):
    """Helper: load from file or capture live."""
    if args.input:
        from scopetools.export import load
        waveform = load(args.input)
        if waveform.mode == "peak":
            raise ValueError("decoding needs a sample or hires capture, not a peak-detect one")
        return waveform, None
    else:
        scope, bus = get_scope(args)
        chs = channels or [args.channel]
        for ch in chs:
            scope.configure_channel(ch, range_v=args.range)
        waveform = scope.capture(chs, args.samples, args.downsampling)
        bus.close()
        return waveform, None

def _decode_uart(args):
    from scopetools.decode.uart import decode_uart, auto_detect_baud, format_decoded

    waveform, _ = _load_or_capture(args)
    voltage = waveform.voltage(args.channel)

    baud = args.baud
    if baud == 0:
        baud = auto_detect_baud(voltage, waveform.sample_rate)
        print(f"Auto-detected baud rate: {baud}")
    if baud == 0:
        print("Error: Could not detect baud rate. Specify with --baud.")
        sys.exit(1)

    frames = decode_uart(
        voltage, waveform.sample_rate, baud,
        data_bits=args.data_bits,
        parity=args.parity if args.parity != "none" else None,
        stop_bits=args.stop_bits,
    )
    print(f"Decoded {len(frames)} UART frames at {baud} baud:")
    print(format_decoded(frames, mode=args.format))
    if args.format == "hex" and frames:
        print(f"\nASCII: {format_decoded(frames, mode='ascii')}")

def _decode_spi(args):
    from scopetools.decode.spi import decode_spi, format_spi

    waveform, _ = _load_or_capture(args, channels=[args.clk, args.mosi])
    clk_v = waveform.voltage(args.clk)
    mosi_v = waveform.voltage(args.mosi)
    miso_v = waveform.voltage(args.miso) if args.miso >= 0 and args.miso in waveform.raw_data else None
    cs_v = waveform.voltage(args.cs) if args.cs >= 0 and args.cs in waveform.raw_data else None

    transactions = decode_spi(
        clk_v, mosi_v, miso_v, cs_v,
        sample_rate=waveform.sample_rate,
        cpol=args.cpol, cpha=args.cpha,
        word_size=args.word_size,
    )
    print(f"Decoded {len(transactions)} SPI transactions:")
    print(format_spi(transactions))

def _decode_i2c(args):
    from scopetools.decode.i2c import decode_i2c, format_i2c

    waveform, _ = _load_or_capture(args, channels=[args.sda, args.scl])
    sda_v = waveform.voltage(args.sda)
    scl_v = waveform.voltage(args.scl)

    transactions = decode_i2c(sda_v, scl_v, waveform.sample_rate)
    print(f"Decoded {len(transactions)} I2C transactions:")
    print(format_i2c(transactions))

def _decode_can(args):
    from scopetools.decode.can import decode_can, format_can

    waveform, _ = _load_or_capture(args)
    voltage = waveform.voltage(args.channel)

    baud = getattr(args, 'can_baud', 500000) or 500000
    frames = decode_can(voltage, waveform.sample_rate, baud_rate=baud)
    print(f"Decoded {len(frames)} CAN frames at {baud} baud:")
    print(format_can(frames))

# -- gui -------------------------------------------------------------------------------------------

def cmd_gui(args):
    """Launch the DearPyGui oscilloscope GUI."""
    from scopetools.gui.app import ScopeApp

    scope, _ = get_scope(args)
    app = ScopeApp(scope, session=not args.no_session)
    try:
        app.run(autosetup=not args.no_autosetup)
    finally:
        scope.close()

# -- autosetup -------------------------------------------------------------------------------------

def cmd_autosetup(args):
    """Probe the given channels and configure V/div + timebase + trigger."""
    scope, bus = get_scope(args)
    channels = parse_channels(args.channels)
    result = scope.autosetup(channels=channels)
    print(result.summary())
    for ch in result.channels:
        if ch in result.vdiv_v:
            print(f"  CH{ch+1}: {result.vdiv_v[ch]} V/div")
    print(f"  Timebase: {result.timebase_s*1e9:.1f} ns/div")
    print(f"  Trigger:  CH{result.trigger_source+1} @ {result.trigger_level_v:.3f} V")
    if result.dominant_freq_hz > 0:
        print(f"  Dominant frequency: {result.dominant_freq_hz:.0f} Hz")
    bus.close()

# -- info ------------------------------------------------------------------------------------------

def cmd_info(args):
    """Show the device and what is seen on each channel."""
    scope, bus = get_scope(args)
    for k, v in scope.info().items():
        print(f"{k:<20}: {v:.4g}" if isinstance(v, float) else f"{k:<20}: {v}")
    for ch in range(scope.n_channels):
        w = scope.capture([ch], 10000)
        v = w.voltage(ch)
        print(f"CH{ch + 1}: {v.min():+.4f} to {v.max():+.4f} V at {w.sample_rate/1e6:g} MSa/s"
              f"{' (clipping)' if w.clipped(ch) else ''}")
    bus.close()

def cmd_calibrate(args):
    """Offset self-calibration (inputs open or grounded)."""
    scope, bus = get_scope(args)
    print("Calibrating (a few minutes on the board)...")
    scope.calibrate()
    print("Done.")
    bus.close()

# -- Main ------------------------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(
        prog="scope",
        description="Oscilloscope tools for Thunderscope (LiteX gateware / libthunderscope).",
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
    p_capture.add_argument("--bwl",          default="full",  help="Bandwidth limit: full or <n>mhz (default: full).")
    p_capture.add_argument("--offset",       default=0.0,     type=float, help="Voltage at the center of the range (default: 0).")
    p_capture.add_argument("--samplerate",   default=None,    type=float, help="Sample rate (default: 1e9/downsampling).")
    p_capture.add_argument("--mode",         default="sample", choices=["sample", "peak", "hires"], help="Decimation mode.")
    p_capture.add_argument("--trigger",      default=None,    choices=["rising", "falling", "both", "enter", "exit"],
        help="Trigger type (default: no trigger).")
    p_capture.add_argument("--trigger-channel", default=None, type=int,   help="Trigger channel (default: first channel).")
    p_capture.add_argument("--level",        default=0.0,     type=float, help="Trigger level in V (default: 0).")
    p_capture.add_argument("--pre",          default=0.5,     type=float, help="Part of the capture before the trigger (default: 0.5).")
    p_capture.add_argument("--timeout",      default=2.0,     type=float, help="Trigger timeout in s (default: 2).")
    p_capture.add_argument("--output", "-o", default=None,    help="Export file (format from extension: .csv, .vcd, .sr, .npz, .wav).")
    p_capture.add_argument("--plot",         action="store_true", help="Plot captured data with matplotlib.")
    p_capture.add_argument("--fft",          action="store_true", help="Plot FFT spectrum with matplotlib.")
    p_capture.add_argument("--math",         default=None,    help="Math channel expression: '0-1', '0+1', '0*1'.")
    p_capture.set_defaults(func=cmd_capture)

    # demo.
    p_demo = subparsers.add_parser("demo", help="Quick demo with emulated signals")
    p_demo.add_argument("--channels",     default="0123",  help="Channels (default: 0123).")
    p_demo.add_argument("--samples",      default=10000,   type=int,   help="Number of samples (default: 10000).")
    p_demo.add_argument("--downsampling", default=1,       type=int,   help="Downsampling ratio (default: 1).")
    p_demo.add_argument("--range",        default=10.0,    type=float, help="Voltage range (default: 10.0).")
    p_demo.add_argument("--output", "-o", default=None,    help="Export file.")
    p_demo.add_argument("--plot",         action=argparse.BooleanOptionalAction, default=True, help="Plot (default: True).")
    p_demo.add_argument("--fft",          action="store_true", help="Plot FFT spectrum.")
    p_demo.add_argument("--math",         default=None,    help="Math channel expression.")
    # Per-channel signal configuration.
    for ch in range(4):
        p_demo.add_argument(f"--ch{ch}-signal", default=None,
            help=f"CH{ch} signal type: sine, square, triangle, sawtooth, noise, dc.")
        p_demo.add_argument(f"--ch{ch}-freq",   default=None, type=float,
            help=f"CH{ch} signal frequency in Hz.")
        p_demo.add_argument(f"--ch{ch}-amp",    default=None, type=float,
            help=f"CH{ch} signal amplitude (0.0-1.0).")
    p_demo.set_defaults(func=cmd_demo)

    # load.
    p_load = subparsers.add_parser("load", help="Load and view a saved waveform")
    p_load.add_argument("file",                              help="Waveform file to load (.npz).")
    p_load.add_argument("--output", "-o", default=None,      help="Re-export to different format.")
    p_load.add_argument("--plot",         action="store_true", help="Plot waveform.")
    p_load.add_argument("--fft",          action="store_true", help="Plot FFT spectrum.")
    p_load.add_argument("--math",         default=None,      help="Math channel expression.")
    p_load.set_defaults(func=cmd_load)

    # decode.
    p_decode = subparsers.add_parser("decode", help="Decode protocol from waveform")
    add_common_args(p_decode)
    p_decode.add_argument("protocol",                           help="Protocol: uart, spi, i2c, can.")
    p_decode.add_argument("--input", "-i",  default=None,       help="Input waveform file (.npz). If omitted, captures live.")
    p_decode.add_argument("--channel",      default=0, type=int, help="Channel to decode (default: 0, for UART).")
    # UART options.
    p_decode.add_argument("--baud",         default=0, type=int, help="UART baud rate (0 = auto-detect).")
    p_decode.add_argument("--data-bits",    default=8, type=int, help="UART data bits (default: 8).")
    p_decode.add_argument("--parity",       default="none",     help="UART parity: none, even, odd (default: none).")
    p_decode.add_argument("--stop-bits",    default=1, type=int, help="UART stop bits (default: 1).")
    # SPI options.
    p_decode.add_argument("--clk",          default=0, type=int, help="SPI CLK channel (default: 0).")
    p_decode.add_argument("--mosi",         default=1, type=int, help="SPI MOSI channel (default: 1).")
    p_decode.add_argument("--miso",         default=-1, type=int, help="SPI MISO channel (-1 = none).")
    p_decode.add_argument("--cs",           default=-1, type=int, help="SPI CS channel (-1 = none).")
    p_decode.add_argument("--cpol",         default=0, type=int, help="SPI CPOL (default: 0).")
    p_decode.add_argument("--cpha",         default=0, type=int, help="SPI CPHA (default: 0).")
    p_decode.add_argument("--word-size",    default=8, type=int, help="SPI word size (default: 8).")
    # I2C options.
    p_decode.add_argument("--sda",          default=0, type=int, help="I2C SDA channel (default: 0).")
    p_decode.add_argument("--scl",          default=1, type=int, help="I2C SCL channel (default: 1).")
    # CAN options.
    p_decode.add_argument("--can-baud",     default=500000, type=int, help="CAN baud rate (default: 500000).")
    # Common.
    p_decode.add_argument("--format",       default="both",     help="Output format: hex, ascii, both (default: both).")
    p_decode.add_argument("--samples",      default=100000, type=int, help="Samples for live capture (default: 100000).")
    p_decode.add_argument("--downsampling", default=1,      type=int, help="Downsampling for live capture.")
    p_decode.add_argument("--range",        default=10.0, type=float, help="Voltage range for live capture.")
    p_decode.set_defaults(func=cmd_decode)

    # gui.
    p_gui = subparsers.add_parser("gui", help="Launch oscilloscope GUI")
    add_common_args(p_gui)
    p_gui.add_argument("--no-autosetup", action="store_true", help="Do not run the autosetup at startup.")
    p_gui.add_argument("--no-session",   action="store_true", help="Do not restore/save the settings of the last session.")
    p_gui.set_defaults(func=cmd_gui)

    # autosetup.
    p_auto = subparsers.add_parser("autosetup", help="Auto-configure V/div, timebase, trigger")
    add_common_args(p_auto)
    p_auto.add_argument("--channels", default="0",
        help="Channels to probe: 0, 01, 0123 (default: 0).")
    p_auto.set_defaults(func=cmd_autosetup)

    # info.
    p_info = subparsers.add_parser("info", help="Show scope status")
    add_common_args(p_info)
    p_info.set_defaults(func=cmd_info)

    # calibrate.
    p_cal = subparsers.add_parser("calibrate", help="Offset self-calibration (inputs open or grounded)")
    add_common_args(p_cal)
    p_cal.set_defaults(func=cmd_calibrate)

    args = parser.parse_args()
    if args.command is None:
        parser.print_help()
        sys.exit(1)

    try:
        args.func(args)
    except ModuleNotFoundError as e:
        if e.name in ("dearpygui", "matplotlib"):
            print(f"scope: {e.name} is not installed: pip3 install \"scopetools[full]\" (or pip3 install {e.name})",
                file=sys.stderr)
            sys.exit(1)
        raise
    except (OSError, ValueError, NotImplementedError, RuntimeError) as e:
        # Device not there, bad argument, unknown file format...: a message, not a traceback.
        print(f"scope: {e}", file=sys.stderr)
        sys.exit(1)

if __name__ == "__main__":
    main()
