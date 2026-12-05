# Thunderscope SoapySDR module

SoapySDR module (driver key: `thunderscope`) for the Thunderscope running the LiteX gateware, built on
`libthunderscope` (`../user/libthunderscope`). The scope is used as a wideband **baseband receiver**:
4 real 8-bit RX channels, up to 1GS/s (1 channel), 500MS/s (2 channels) or 250MS/s (3-4 channels).

Usable from SoapySDR applications (SoapySDRUtil, Python/C/C++ API, GNU Radio Soapy source...).

    Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
    SPDX-License-Identifier: BSD-2-Clause

## Build

Requirements: SoapySDR >= 0.8 development files (`libsoapysdr-dev`, `soapysdr-tools`), CMake, a C/C++
compiler. For the tests: `python3-soapysdr`, `python3-numpy` (and optionally GNU Radio with gr-soapy).

    ./build.sh

This builds `libthunderscope.a` in `../user` then the module to `build/libSoapyThunderscope.so` (the
library is linked statically in the module: no runtime dependency, nothing installed, no root).

## Test

    ./test.sh

Runs on the simulated device of the library (no hardware required) and exits with a non-zero status on
failure:

- `SoapySDRUtil --info/--check/--find/--probe` with the module of `build/`.
- `SoapySDRUtil --rate` on the real-time simulated device (1 and 4 channels).
- `test_soapy.py` (SoapySDR Python bindings): sample rates, gain/range, settings, streaming on
  1/2/3/4 channels in S8/F32/CF32 (+ CS8/CS16) with amplitude/frequency checks of the simulated
  signals, timeouts, configuration while streaming.
- `test_gnuradio.py` (only when gr-soapy is installed): flowgraphs with the GNU Radio Soapy source.

## Use / install

Without installation:

    export SOAPY_SDR_PLUGIN_PATH=$PWD/build
    SoapySDRUtil --find="driver=thunderscope"                      # Board(s): /dev/litepcie0 to 3.
    SoapySDRUtil --probe="driver=thunderscope"
    SoapySDRUtil --probe="driver=thunderscope,device=sim"          # Simulated device.
    SoapySDRUtil --args="driver=thunderscope" --rate=100e6 --direction=RX --channels="0, 1"

Or installed in the modules directory of SoapySDR:

    sudo cmake --install build

The board requires the LitePCIe kernel driver (`../kernel`) and access rights to `/dev/litepcie0`.

### Device arguments

| Argument   | Description                                                                              |
|------------|------------------------------------------------------------------------------------------|
| `driver`   | `thunderscope`.                                                                          |
| `device`   | `ts_open()` path: `pcie:/dev/litepcie0` (default; `pcie:` optional) or `sim[:options]`.  |
| `serial`   | Discovery filter: FPGA DNA (16 hex digits).                                              |
| `range`, `offset`, `coupling`, `probe`, `bandwidth` | Initial configuration of the 4 channels (see the settings). |

Simulated device: `device=sim` or `device=sim:signal=square;freq=2e6;amp=0.1;realtime=1`. The options
are the ones of the library (`signal`, `freq`, `amp`, `dc`, `noise`, `errors`, `realtime`) but
**separated by `;`** since `,` separates the SoapySDR arguments. `realtime=1` produces the samples at
the sample rate (default: as fast as read). The simulated device is only discovered when `device=sim...`
is given.

## Features

| Feature       | Support                                                                                |
|---------------|----------------------------------------------------------------------------------------|
| Channels      | 4 RX (Soapy channel 0-3 = CH1-CH4), no TX.                                               |
| Formats       | Real: `S8` (native, full-scale 128), `S16`, `F32`. Complex with Q = 0: `CS8`, `CS16`, `CF32`. |
| Sample rate   | Any integer decimation of the maximum rate (1GS/s, 500MS/s, 250MS/s per channel with 1, 2, 3-4 channels). |
| Gain          | Element `RANGE`: 0 to 60dB in ~2dB steps, selects the input range (0dB: 11.4Vpp, 60dB: 11.4mVpp). |
| Antenna       | `DC`, `AC`: input coupling.                                                               |
| Bandwidth     | Frontend limit: 20/100/200/350/650/750MHz, or none (reported as 900MHz).                 |
| Frequency     | Baseband: 0Hz.                                                                           |
| Settings      | Per channel: `range` (Vpp), `offset` (V), `coupling` (DC/AC), `probe` (attenuation).     |
| Sensors       | `fpga_temp`, `fpga_vccint`, `fpga_vccaux`, `fpga_vccbram`, `frontend_power_good`, `adc_power_good`. |
| Hardware info | `ident` (gateware), `dna` (FPGA), `backend`, `device`, `adc_rate`, `capture_depth`.      |

### Stream

- `setupStream()` enables exactly the channels of the stream. The hardware streams 1, 2 or 4 channels:
  with 3 channels, 4 are captured (250MS/s per channel at most) and 3 delivered. A single stream can
  be opened.
- `activateStream()` starts a continuous, untriggered capture (SAMPLE mode of the library);
  `deactivateStream()` stops it. Timed/burst activation flags are not supported.
- `readStream()` returns the available samples (at most 65536 per call), `SOAPY_SDR_TIMEOUT` when no
  sample was received within `timeoutUs`, `SOAPY_SDR_OVERFLOW` when the host was too slow (the capture
  was stopped by the gateware; it is restarted for the next call: the stream is not continuous across
  an overflow).
- Float formats (`F32`, `CF32`) are in **volts** at the input of the probe (range, offset, probe and
  calibration applied). With the stream argument `scale=fullscale`, they are relative to the ADC
  full-scale (+/-1.0) instead.
- Integer formats are ADC codes (`S16`/`CS16`: code x 256):
  `volts = code * volts_per_lsb + volts_offset`, with the read-only channel settings `volts_per_lsb`
  and `volts_offset` (also in the channel information).
- The complex formats only exist for the applications that require complex samples (GNU Radio): the
  signal is real, I is the sample and Q is 0 (the spectrum is symmetric around 0Hz).

### Sample rate

- The sample rate is per channel and common to the channels. The gateware decimates the maximum rate
  by an integer: `setSampleRate()` selects the closest one and `getSampleRate()` returns the actual
  rate (the one of the capture when the stream is active).
- `listSampleRates()` gives the standard rates of the library (1-2-4-5 decimations) and
  `getSampleRateRange()` the continuous range, both for the currently enabled channels (1 channel
  until a stream is set up). The requested rate is kept and applied again when the number of
  channels changes.
- The decimation of the SAMPLE mode keeps 1 sample out of N **without filtering**: signals above half
  of the sample rate are aliased. Use the bandwidth limit of the frontend (20MHz at least) and/or
  decimate in software.

### Gain, range, offset

- Gain (dB) = 20.log10(largest full-scale / full-scale), for a 1X probe: a higher gain selects a
  smaller full-scale (more sensitive). `setGain()` selects the closest range of the frontend.
- The `range` setting is the requested full-scale in Vpp at the input of the probe: the smallest range
  covering it is selected, and read back. Gain and `range` control the same hardware: the last one
  applied wins.
- `offset` is the voltage shown at the center of the range (limited by the offset DAC); `probe` scales
  range, offset and volts.
- The global settings (`writeSetting(key, value)`) apply `range`, `offset`, `coupling`, `probe` to the
  4 channels, or to one channel with the `ch<N>_` prefix (`ch0_range`... N: Soapy channel 0 to 3).
- Channels can't be configured while a capture is running: when a parameter (gain, coupling,
  bandwidth, sample rate...) is changed while the stream is active, the capture is stopped,
  reconfigured and restarted (short discontinuity in the stream).

### Not supported

- TX, frequency tuning (a non-zero frequency is ignored with a warning, `getFrequency()` is 0), AGC,
  automatic DC removal (use the `AC` antenna), IQ balance, frequency correction.
- Timestamps (`timeNs` is always 0), timed/burst streams, hardware time, direct buffer access.
- Triggered captures and the PEAK/HIRES modes of the library (HIRES would give filtered 16-bit
  samples at the lower rates).
- Several streams on a device, several processes on a board.

## GNU Radio

With `SOAPY_SDR_PLUGIN_PATH` set (or the module installed), use the **Soapy Custom Source** block
(gr-soapy, GNU Radio >= 3.10):

| Parameter                    | Value                                                                   |
|------------------------------|-------------------------------------------------------------------------|
| Driver                       | `thunderscope`                                                          |
| Output Type                  | Complex Float32 (volts), Complex Int16 or Complex Byte (Q = 0)          |
| Num Channels                 | 1 or 2 (limit of the GRC block; up to 4 from Python)                    |
| Device arguments             | empty for the board, or `device=sim:realtime=1` for the simulated device |
| Stream arguments             | empty, or `scale=fullscale` for +/-1.0 floats instead of volts          |
| Sample Rate                  | e.g. `10e6`, `50e6`, `125e6` (see below)                                |
| Ch: Center Freq (Hz)         | `0`                                                                     |
| Ch: Antenna                  | `DC` or `AC` (**required**: the default `RX`/empty value is rejected)    |
| Ch: Automatic DC Removal     | **False** (not supported: the default True is rejected; use `AC`)       |
| Ch: Automatic Gain Control   | False                                                                   |
| Ch: Overall Gain Value       | 0 to 60: input range, e.g. 20 for 1.14Vpp, 40 for 114mVpp               |
| Ch: Bandwidth (Hz)           | `0` (no limit) or `20e6`... `750e6`                                     |
| Ch: Other settings           | e.g. `offset=0.1,probe=10` (per channel settings)                       |
| Frequency Correction, DC Offset, IQ Balance | `0`                                                      |

Python equivalent:

    src = soapy.source("driver=thunderscope", "fc32", 2, "device=sim:realtime=1", "", ["", ""], ["", ""])
    src.set_sample_rate(0, 25e6)
    src.set_antenna(0, "DC"); src.set_antenna(1, "AC")
    src.set_gain(0, 20);      src.set_gain(1, 20)

Notes:

- The block always applies its gain: select the range with the gain rather than with the `range`
  setting.
- gr-soapy sets the sample rate before setting up the stream (when the flowgraph starts) and does not
  read it back: with 2 or 4 channels, use a rate that divides 500MS/s or 250MS/s (`10e6`, `12.5e6`,
  `25e6`, `50e6`, `125e6`, `250e6`...) so that the actual rate is the requested one. For the same
  reason, rates above 500MS/s (2 channels) or 250MS/s (4 channels) are accepted by the block but
  limited by the module.
- The real signal is delivered as complex with Q = 0: use a *Complex to Real* block to process it as
  a real signal, or tune digitally (*Frequency Xlating FIR Filter*) to extract a channel.
- 1GS/s is 1GB/s of 8-bit samples (8GB/s in Complex Float32): GNU Radio will not follow at the highest
  rates. On overflow, `SOAPY_SDR_OVERFLOW` is returned to gr-soapy and the capture restarts.
- SoapySDR gives the already opened device when a second block/application of the same process uses
  the same `device`.

## Status

Developed and tested on the simulated device only (SoapySDR 0.8.1, GNU Radio 3.10.1): not yet
validated on the board. Opening the board (also done by the discovery, for the boards that are not
already opened by the process) initializes it and stops a running capture: do not run
`SoapySDRUtil --find` while another process is streaming.
