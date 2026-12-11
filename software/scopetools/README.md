<!--
SPDX-License-Identifier: BSD-2-Clause
This file is part of Thunderscope-LiteX project.
Copyright (c) 2021-2026 Florent Kermarrec <florent@enjoy-digital.fr>
-->

# scopetools: oscilloscope application

Python oscilloscope application for the board: a GUI (Dear PyGui), a command line (`scope`), protocol
decoders and exports. It started as the application of the
[scope_test](https://github.com/enjoy-digital/scope_test) project and now runs on libthunderscope.

![GUI on the board (10MHz on CH1, through the bridge)](doc/gui.png)

## Install

```sh
make -C software/user                          # libthunderscope (for the board and the simulated device).
pip3 install --user -e "software/scopetools[full]"   # scope command, numpy, dearpygui, matplotlib.
```

Without installation: `cd software/scopetools && python3 -m scopetools ...`.

## Devices

All the commands take `--device`/`-d` (default: `$THUNDERSCOPE_DEVICE`, else the board):

| Device                        | What                                                                    |
|-------------------------------|-------------------------------------------------------------------------|
| `pcie:/dev/litepcie0`         | Board of this machine (libthunderscope, hardware trigger).              |
| `sim`, `sim:signal=square,freq=1e5` | Simulated device of libthunderscope (same code path as the board). |
| `remote:host[:port[:data port]]` | Board of another machine, through `thunderscope_scopehal_bridge`.    |
| `demo`                        | Emulator of scopetools with a signal generator (UART, SPI, I2C, CAN, PWM, AM/FM...): no library needed. |

Board in another machine (the bridge only listens on its loopback):

```sh
host$ ./software/user/thunderscope_scopehal_bridge -w 0
here$ ssh -N -L 5025:localhost:5025 -L 5026:localhost:5026 host &
here$ scope gui -d remote:localhost
```

Limits of `remote`: edge triggers only, no peak-detect mode, no calibration (run it on the host).

## GUI

```sh
scope gui                 # Board.
scope gui -d sim          # Simulated device.
scope gui --demo          # Emulator with its signal generator panel.
```

- Run/Stop, Single, Force, Auto (autosetup: range, timebase and trigger from the signal), Cal (offset
  self-calibration). Keyboard: Space, `S`, `A`, `F` (fit), `P` (persistence).
- Channels: V/div, offset (voltage at the center of the screen), DC/AC, probe, bandwidth limit.
- Timebase: the sample rate is the slowest of the device giving 10k points on the screen.
- Trigger of the device: auto/normal, source, slope, level, position on the screen.
- Acquisition: normal, average (software), peak detect and high resolution (device).
- Views: time (cursors, references, persistence), FFT, zoom, XY, histogram, density.
- Measurements with statistics, spectral measurements (THD, SNR, SINAD, ENOB), frequency counter,
  math channel, decoders (UART, SPI, I2C, CAN, PWM), export (CSV, NumPy, WAV, VCD, sigrok).
- Options: `--no-autosetup`, `--no-session` (the settings are kept in `~/.scopetools`).

The captures run in a thread: the GUI stays responsive while the device waits for a trigger.

## Command line

```sh
scope info                                            # Device and levels of the inputs.
scope autosetup
scope capture --channels 0 --samples 100000 --range 5 --trigger rising --level 0.5 -o capture.npz
scope capture --samplerate 125e6 --mode hires --plot  # Formats from the extension: .csv .npz .wav .vcd .sr
scope load capture.npz --plot
scope decode uart --input capture.npz
scope calibrate                                       # Inputs open or grounded.
```

## Python

```python
from scopetools.core.device import open_device, TriggerConfig

scope = open_device("sim")                        # Or "pcie:/dev/litepcie0", "remote:host", "demo".
scope.configure_channel(0, range_v=2.0, coupling="dc", offset_v=0.0)   # Channels from 0.
wave = scope.capture([0], 10000, samplerate=250e6, trigger=TriggerConfig(source=0, level=0.1, position=0.5))
wave.time_axis, wave.voltage(0), wave.trigger_time, wave.measure(0)["Freq"]
```

A new device is a subclass of `ScopeDevice` (`scopetools/core/device.py`); `tests/test_device.py` runs
the same checks on each of them.

## Tests

```sh
python3 -m pytest software/scopetools      # GUI tests need a display: xvfb-run python3 -m pytest ...
```

Emulator, simulated device and bridge (when libthunderscope and the bridge are built), measurements,
decoders, exports, presets and the GUI (every view/panel, autosetup, trigger, presets). No hardware.

## Layout

- `scopetools/core/`: device interface and backends (`device.py`, `remote.py`), waveform and
  measurements, autosetup, acquisition modes, math, presets.
- `scopetools/gui/`: application (`app.py`), views and panels.
- `scopetools/cli/`, `decode/`, `export/`, `emulator/`.

Compared to scope_test: the Siglent SDS1104X-E support was removed, and so were the features that were
not at the level of the rest (mask test, jitter, Bode, anomaly detection, notebook, recorder...); they
can come back one by one on the device interface.
