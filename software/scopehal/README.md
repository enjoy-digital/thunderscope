<!--
SPDX-License-Identifier: BSD-2-Clause
This file is part of Thunderscope-LiteX project.
Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
-->

# ngscopeclient (scopehal) support

`thunderscope_scopehal_bridge` (`software/user/thunderscope_scopehal_bridge.c`) lets an **unmodified**
[ngscopeclient](https://www.ngscopeclient.org) use the board: it implements, on libthunderscope, the
protocol of the upstream scopehal `thunderscope` driver (`ThunderScopeOscilloscope`, written for the
vendor's TS.NET server). No scopehal driver or patch is needed.

It replaces the old proof of concept (`test/test_glscopeclient.py` and
`test/scopehal/EnjoyDigitalGenericOscilloscope.*`).

```
ngscopeclient  <-- SCPI (5025) + waveforms (5026) -->  thunderscope_scopehal_bridge  -- libthunderscope -->  board
```

## Use

```sh
make -C software/user thunderscope_scopehal_bridge

./software/user/thunderscope_scopehal_bridge                  # Board: pcie:/dev/litepcie0.
./software/user/thunderscope_scopehal_bridge -d sim           # Simulated device (no hardware).
./software/user/thunderscope_scopehal_bridge -d sim:signal=square,freq=1e5,realtime=1
```

| Option       | Description                                                               |
|--------------|---------------------------------------------------------------------------|
| `-d device`  | `pcie:/dev/litepcie0` (default), `sim`, `sim:key=value,...`               |
| `-b address` | Bind address (default `127.0.0.1`; `0.0.0.0` for a remote ngscopeclient)  |
| `-p port`    | SCPI port (default 5025)                                                  |
| `-D port`    | Waveform data port (default: SCPI port + 1)                               |
| `-n samples` | Maximum memory depth (default 10M)                                        |
| `-w rate`    | Maximum waveforms per second (default 100, 0: unlimited)                  |
| `-v`, `-vv`  | Log the SCPI commands (and the waveforms)                                 |

In ngscopeclient: *Add > Oscilloscope > Connect...*

| Field     | Value                                             |
|-----------|---------------------------------------------------|
| Nickname  | anything (ex: `ts`)                               |
| Driver    | `thunderscope`                                    |
| Transport | `twinlan`                                         |
| Path      | `localhost:5025:5026` (`host:scpi_port:data_port`) |

or from the command line: `ngscopeclient ts:thunderscope:twinlan:localhost:5025:5026`.

The protocol has no authentication: the bridge only listens on the loopback by default (for a remote
client, prefer an SSH tunnel of the two ports to `-b 0.0.0.0`). One client at a time: a new connection
replaces the current one. The acquisition is stopped when the client disconnects; the settings are kept.

## Test

```sh
./software/scopehal/test_bridge.py [-v]
```

Starts the bridge on the simulated device (free ports) with a Python transcription of the upstream
driver (same command sequences, same parsing of the data socket), and checks: identification,
rates/depths, 1/2/3/4 channel acquisitions (depth, volts, frequency of the simulated signals), trigger
position (the signal crosses the level at the reported position, also with decimation or when the delay
is limited), offset/range/probe attenuation/clipping, "12 bit" mode, stop/start with stale waveforms,
flow control, single, force, auto, large waveforms, reconnection and Ctrl-C.

## Supported

| ngscopeclient                 | Board (libthunderscope)                                                   |
|-------------------------------|---------------------------------------------------------------------------|
| Channels on/off               | 1 channel: 1GS/s, 2: 500MS/s, 3 or 4: 250MS/s (per channel)               |
| Range, offset                 | Frontend gain/attenuator/offset DAC; the actual scale/offset are sent with each waveform |
| Coupling                      | DC/AC (1MΩ)                                                               |
| Bandwidth limit               | 20, 100, 200, 350, 650, 750MHz, full                                      |
| Probe attenuation             | Handled by the driver                                                     |
| Sample rate                   | Decimations of the list of libthunderscope (1, 2, 4, 5 x 10^n)            |
| Memory depth                  | 1k to 10M samples (1-2-5; `-n` for more)                                  |
| ADC mode "8 bit"              | SAMPLE mode, 8-bit samples                                                |
| ADC mode "12 bit"             | HIRES mode (averaging decimation, 16-bit samples), 125MS/s maximum        |
| Edge trigger                  | Rising/falling/any, level, source CH1-4 (hardware trigger of the gateware) |
| Trigger position              | Pre-trigger of the gateware; sub-sample position sent as trigger phase    |
| Start (normal), auto, single, stop, force | See below                                                     |
| Clipping indicator            | Samples at the limits of the ADC range                                    |

Run modes:

- `NORMAL`: a waveform for each trigger. Without trigger, nothing is sent (the GUI stays responsive:
  the driver only polls the data socket).
- `AUTO`: like `NORMAL`, but the capture is forced after 100ms without trigger (and immediately when
  the trigger source is a disabled channel).
- `SINGLE`: one waveform, then stopped.
- `FORCE`: forces the trigger of the capture in progress (ignored when stopped; the driver sends
  `SINGLE` then `FORCE` for a forced single-shot).

## Protocol

Read from scopehal `c874a799` (2026-11-17): `scopehal/ThunderScopeOscilloscope.cpp`,
`RemoteBridgeOscilloscope.cpp`, `SCPITwinLanTransport.cpp`, `SCPIDevice.cpp` and the conversion shaders;
the behavior of the server (run modes, flow control, replies) from TS.NET `e9bd9166` (2026-10-23):
`docs/protocols/SCPI.md`, `ScpiHandler.cs`, `DataServer.cs`, `ProcessingThread.cs`.

### SCPI socket

ASCII, one command per line (`\n`, `\r\n` accepted), an optional leading `:`, case-insensitive, SCPI
short/long forms (`ACQ`/`ACQuisition`, `CHAN1:RANG`/`CHANnel1:RANGe`...). Only the queries (`?`) are
answered (one line); unknown commands are ignored. (D): sent by the upstream driver.

| Command                               | Reply / argument                          | Notes                              |
|---------------------------------------|-------------------------------------------|------------------------------------|
| `*IDN?` (D)                           | `EnjoyDigital,Thunderscope-LiteX,<dna>,1.0.0` | vendor,model,serial,version    |
| `*OPC?`                               | `1`                                       |                                    |
| `RUN` (D), `STOP` (D)                 |                                           | Start/stop in the current mode     |
| `NORMAL` (D), `AUTO` (D), `STREAM`    |                                           | Mode (`STREAM`: untriggered)       |
| `SINGLE` (D)                          |                                           | Mode, and arms one acquisition     |
| `FORCE` (D)                           |                                           | Only when running                  |
| `STATE?`                              | `RUN`, `STOP`                             |                                    |
| `MODE?`                               | `SINGLE`, `NORMAL`, `AUTO`, `STREAM`      |                                    |
| `SEQNUM?` (D)                         | Sequence number of the last captured waveform | 0: none yet                    |
| `TEMP?`                               | FPGA temperature (C)                      |                                    |
| `ACQ:RATE <Hz>` (D), `ACQ:RATE?` (D)  | Integer, per channel                      | Rounded to an available rate       |
| `ACQ:RATES?` (D)                      | `<r1>,<r2>,...` (decreasing)              | For the enabled channels/ADC mode  |
| `ACQ:DEPTH <n>` (D), `ACQ:DEPTH?` (D) | Samples per channel                       | 1000 to the maximum, else ignored  |
| `ACQ:DEPTHS?` (D)                     | `<d1>,<d2>,...`                           |                                    |
| `ACQ:RES <8\|12>` (D), `ACQ:RES?`     |                                           | 12: HIRES mode                     |
| `TRIG:TYPE EDGE` (D), `TRIG:TYPE?`    | `EDGE`                                    | Other types: ignored               |
| `TRIG:SOU <CHANn\|NONE>` (D), `TRIG:SOU?` |                                       | `EXT`: not available (as `NONE`)   |
| `TRIG:DEL <fs>` (D), `TRIG:DEL?`      | Time from the first sample to the trigger (fs) | The driver sends `TRIG:DELAY` |
| `TRIG:EDGE:LEV <V>` (D), `TRIG:EDGE:LEV?` |                                       | Alias: `TRIG:LEV`                  |
| `TRIG:EDGE:DIR <RISING\|FALLING\|ANY>` (D), `TRIG:EDGE:DIR?` |                    |                                    |
| `TRIG:EDGE:HYS <percent>`, `TRIG:EDGE:HYS?` | Percent of the full-scale (default 2) |                                  |
| `TRIG:INTER <true\|false>`, `TRIG:INTER?` | Sub-sample trigger interpolation (default true) |                        |
| `TRIG:HOLD <fs>`, `TRIG:HOLD?`        |                                           | Stored, not applied                |
| `CHANn:ON` (D), `CHANn:OFF` (D), `CHANn:STATE?` (D) | `ON`, `OFF`                 |                                    |
| `CHANn:BAND <FULL\|20M\|...\|750M>` (D), `CHANn:BAND?` (D) | `FULL`, `<n>M`       |                                    |
| `CHANn:COUP <DC\|AC>` (D), `CHANn:COUP?` |                                        |                                    |
| `CHANn:TERM <1M\|50>` (D), `CHANn:TERM?`, `CHANn:TERM:ACT?` |                     | Stored; actual: always `1M`        |
| `CHANn:OFFS <V>` (D), `CHANn:OFFS?`, `CHANn:OFFS:ACT?` | Voltage at the center of the range | The driver sends -(its offset) |
| `CHANn:RANG <V>` (D), `CHANn:RANG?`, `CHANn:RANG:ACT?` | Full-scale (V peak-to-peak) | The driver sends `RANGE`; actual: smallest range covering the request |
| `CHANn:RANGES?`                       | `<v1>,<v2>,...`                           | Available full-scales (V, 1X probe) |

Sequences of the driver:

- Connection: `*IDN?`; for each channel `COUP DC`, `TERM 1M`, `OFFS -0.000000`, `RANGE 5.000000`
  (it pushes its defaults: the settings of the server are not read back); `T` on the data socket; for
  each channel `BAND?`, `STATE?`; `ACQ:RATE?`; `ACQ:DEPTH?`; then the trigger (`TRIG:TYPE EDGE`,
  `TRIG:DELAY 1000000000`, `TRIG:SOU CHAN1`, `TRIG:EDGE:LEV 0.000000`, `TRIG:EDGE:DIR RISING`).
- Start: `NORMAL`, `RUN` (auto: `AUTO`, `RUN`). Stop: `STOP`, `SEQNUM?`.
- Single: `SEQNUM?`, (`STOP`, `SEQNUM?` when running), `SINGLE`; `SEQNUM?` after the waveform.
- Force: `FORCE` when armed, else `SEQNUM?`, `SINGLE`, `FORCE`.
- Channel enabled: `CHANn:ON`, `ACQ:RATE?` (the maximum rate depends on the number of channels).

The waveforms with a sequence number up to the reply of `SEQNUM?` are dropped by the driver when it
restarts (stale waveforms in flight): the bridge never captures after `STOP`, and numbers the waveforms
from 1.

### Data socket

The client first sends one byte: `T` (credit-based flow control with tags: what the driver uses), `C`
(the same without the tag) or `S` (one waveform, without tag, for each `S`). All the values are
little-endian, without padding.

```
"DATA"            4 bytes      Tag ('T' mode only).
uint32            length       Bytes after this field ('T' mode only).
uint8             version      1
uint32            seq          Sequence number.
uint16            channels     Enabled channels.
uint64            fs_per_sample
int64             trigger_fs   Time of the trigger from the first sample (fs).
float64           wfms_per_s   Capture rate.
for each channel:
    uint8         channel      0 to 3.
    uint64        depth        Samples.
    float32       scale        volts = sample * scale + offset
    float32       offset
    float32       trigphase    Sample i is at i * fs_per_sample + trigphase (fs).
    uint8         clipping
    uint8         datatype     2: int8, 4: int16.
    int8/int16    samples[depth]
```

Flow control (`T`/`C`): the client acknowledges each waveform by sending back its sequence number
(uint32) once the header is read; at most 5 waveforms are sent without acknowledgment. The bridge
captures a waveform only when it can be sent.

Trigger position: `trigger_fs` is the requested delay (`TRIG:DEL`) and `trigphase` places the samples
around it: `trigphase = trigger_fs - (trigger_frame - trigger_fraction) * fs_per_sample`. When the delay
is not available (see the limitations), `trigger_fs` is the actual position, and the driver updates its
trigger offset from it. `trigger_fraction` comes from libthunderscope when the capture is decimated,
else from a linear interpolation between the two samples around the trigger (like TS.NET).

## Limitations

- **Pre-trigger**: limited by the capture FIFO of the gateware (`ts_info.capture_depth`, ~130k samples
  with 1 channel, 65k with 2, 32k with 4; half in "12 bit" mode). The trigger can't be placed later in
  the waveform: the bridge reports the actual position and the trigger arrow of ngscopeclient moves back
  to it. The delay can't be negative either (trigger before the first sample).
- **One capture per waveform**: each waveform is a separate capture of libthunderscope (the DMA is
  restarted on the board): the waveform rate is limited by this, by the transfer, and by `-w`.
- **Edge trigger only** (no burst/window/external trigger, no holdoff). The hysteresis is the one of
  libthunderscope (2% of the full-scale by default, `TRIG:EDGE:HYS`).
- **No 50Ω termination** in libthunderscope: the 50Ω couplings of the GUI are accepted but the input
  stays 1MΩ.
- **"12 bit" mode** is the HIRES mode (more resolution from the averaging, not a 12-bit ADC mode).
  PEAK mode has no equivalent in the driver.
- **Settings are not read back by the driver** at the connection (coupling, offset, range, trigger): it
  pushes its defaults (DC, 0V, 5V full-scale, CH1 rising 0V); the enabled channels, bandwidth, rate and
  depth are read from the bridge. The driver only refreshes the rate when a channel is enabled (or with
  the "12 bit" mode): the bridge keeps the current rate when channels are disabled, the waveforms always
  carry the actual one.
- Not verified here: a run with the ngscopeclient GUI and with the board (developed with the
  simulated device and the test above).
