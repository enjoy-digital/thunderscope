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
  self-calibration), Fit. Keyboard: Space, `S`, `A`, `F` (fit), `P` (persistence).
- Channels: V/div and offset (voltage at the center of the screen) at the probe tip, DC/AC, probe,
  bandwidth limit. The vertical axis is in volts and covers every enabled channel.
- Timebase: the sample rate is the slowest of the device giving 10k points on the screen.
- Trigger of the device: auto/normal, source, slope, level (or drag the red line), position.
- Acquisition: normal, average (software), peak detect and high resolution (device); digital filter
  (zero-phase FIR: low/high/band-pass, band-stop).

Views (tabs above the controls):

| View        | What                                                                            |
|-------------|---------------------------------------------------------------------------------|
| Time        | Traces against the trigger, cursors, references, persistence, mask, search marks, decoded frames. |
| FFT         | Spectrum (dB re 1V peak), windows, averaging, peak hold, markers.               |
| Zoom, XY, Hist, Density | Detail of a part of the record, X/Y, amplitude histogram, density.  |
| Trend       | A measurement against time with its histogram and statistics.                   |
| Eye         | Eye diagram with recovered bit clock, eye height/width.                         |
| Harmonics   | Harmonics in dBc, THD, THD+N, SNR, SINAD, ENOB, SFDR.                           |
| Spectrogram | Time-frequency (STFT) of the record.                                            |

Panels (tabs under the controls):

| Tab       | What                                                                              |
|-----------|-----------------------------------------------------------------------------------|
| Acquire   | Acquisition mode, digital filter, math channel, references, decoders (UART, SPI, I2C, CAN, PWM). |
| Measure   | Measurements with statistics, spectral measurements, frequency counter.          |
| Search    | Edges, pulses by width, glitches, runts, level windows; previous/next moves the cursor. |
| Pass/Fail | Mask test from a reference waveform (stop on fail), anomaly detection against a learned reference, alerts on measurement limits. |
| Analysis  | Jitter (period, cycle-to-cycle, TIE), power (P, S, power factor, energy), delay/phase between two channels. |
| History   | Last waveforms (browse, play, save/load), data logger of measurements to CSV.     |
| File      | Export (CSV, NumPy, WAV, VCD, sigrok), load.                                      |

The Harmonics, Spectrogram and Eye views capture a longer record (50k samples) than the screen of the
time view. Options: `--no-autosetup`, `--no-session` (the settings are kept in `~/.scopetools`).

Everything that talks to the device runs in a thread: the GUI stays responsive while the device waits
for a trigger, calibrates or is unreachable; Stop interrupts a capture in progress. The state is shown
in the toolbar (RUN/WAIT/STOP/ERROR, then Trig'd/Auto/Forced for each waveform).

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

Emulator, simulated device and bridge (when libthunderscope and the bridge are built); measurements,
decoders and analyses against signals with a known answer; exports, presets and the GUI (every
view/panel, autosetup, trigger, slow captures, error cases). No hardware.

## Layout

- `scopetools/core/`: device interface and backends (`device.py`, `remote.py`), waveform and
  measurements, autosetup, acquisition modes, math, presets, and one module per analysis (pure NumPy,
  usable from scripts: `jitter`, `harmonics`, `filters`, `mask_test`, `search`, `power_analysis`...).
- `scopetools/gui/`: application (`app.py`), views and panels.
- `scopetools/cli/`, `decode/`, `export/`, `emulator/`.

Compared to scope_test: the Siglent SDS1104X-E support was removed; the analysis features were rewritten
on the device interface with tests against known signals. Not brought back: Bode plot (no generator on
the board), notebook, command line in the GUI, undo, test sequences.

Note: if an older `scopetools` is installed (for instance an editable install of scope_test),
`import scopetools` outside of this directory finds that one: `pip3 install --user -e software/scopetools`
replaces it.
