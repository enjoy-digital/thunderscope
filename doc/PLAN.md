# Plan / Status

Goal: a full-featured scope gateware and host stack for the Thunderscope board, usable from C tools
and existing software. Each step: implement, simulate, build, test on hardware, document.

"Simulated" below means: gateware in the Migen simulator and the generated Verilog in Verilator
against reference models, host software against the simulated device (`-d sim`).
"Board" means: run on the Rev4 + XC7A50T module (`a50t`), see "Hardware validation".

| # | Phase                 | Status | Notes |
|---|-----------------------|--------|-------|
| 0 | Restructure, LiteX update | Done, built | `gateware/`, `software/`, platform variants. |
| 1 | ADC datapath          | Simulated, built, board | Per-lane IDELAY + bitslip aligned by software with the ADC patterns, 1/2/4 channel modes, fixed stream format, test sources, range statistics. |
| 2 | Capture core          | Simulated, built, board | Decimation by N (sample/peak/high-res), limit, continuous, overflow. |
| 3 | Hardware trigger      | Simulated, built, board | Edges with hysteresis, window; pre-trigger; auto/normal/single/force in the library. |
| 4 | Clocking / rates      | Partial | Fixed 1GHz PLL configuration (LMK61E2/ZL30260) + decimation; `clock`/`freq` measurements. No other ADC clock rates. |
| 5 | C host stack          | Simulated, board (tools) | libthunderscope (pcie + sim), `thunderscope_util`, `thunderscope_record`. |
| 6 | Calibration           | Partial, board | Offset DAC zero/gain per range, stored in a file per board. No gain calibration, not stored in Flash. |
| 7 | ngscopeclient         | Simulated, board (protocol) | `thunderscope_scopehal_bridge`, protocol of the upstream scopehal `thunderscope` driver (no custom driver). Not run against the ngscopeclient GUI. |
| 8 | sigrok / PulseView    | Simulated, board | libsigrok 0.5.2 driver `litex-thunderscope`, tested with sigrok-cli; PulseView only opened headless. |
| 9 | SoapySDR / GNU Radio  | Simulated, board (SoapySDRUtil) | Module `thunderscope`, tested with SoapySDRUtil, Python and headless GNU Radio flowgraphs. |
| 10| SCPI server, Python   | Simulated, board | `thunderscope_scpi`, `software/python/thunderscope`. |
| 11| Update / release      | Not done | Flash over PCIe blocked by the STARTUPE2 use in the CRG (see HARDWARE.md); no release script. |
| 12| Docs                  | Done | This directory. |
| 13| Application (scopetools) | Simulated, board | `software/scopetools`: GUI, `scope` command line, decoders, exports; on the board, the simulated device or a bridge. GUI only run headless (Xvfb). |

## Not implemented

- Segmented captures and the trigger timestamp FIFO in continuous mode; pulse-width/runt triggers;
  holdoff; external trigger.
- Programmable ADC clock (only 1GHz), gain calibration, calibration in Flash.
- Flash update over PCIe / multiboot, release packaging, udev rules.

## Library gaps found by the integrations

- `ts_open` initializes the board (stops a running capture): a second process probing the device
  (e.g. `SoapySDRUtil --find`) interrupts a running stream. A non-intrusive probe is needed.
- No call returning the actual rate for a requested one without starting a capture (the bridge and
  the SoapySDR module duplicate the rounding).
- No re-arm without a full stop/start (waveform rate of the ngscopeclient bridge), no 50 ohm setting,
  offset clamping not reported, `ts_ranges` not per channel, no overflow injection in the simulation.

## Hardware validation

Board on the test machine: Rev4 baseboard + XC7A50T module (`a50t`), PCIe Gen2 x4. Done on
2026-12-05 with nothing but noise on the inputs:

- `info` (identifier, DNA, temperature, supplies, PLL configured), `clock`: 999.998 to 1000.18MS/s between runs (measured against the 25MHz oscillator).
- `check`: ramp/counter sources bit-exact in 1/2/4 channel modes at all the tested decimations;
  `bench`: 1GB/s for 20s, 0 errors. This validates PCIe/DMA/capture/decimation/packing.
- `adc_align`: the 8 lanes aligned at each start (eyes of 11-12 taps, sync pattern on all lanes).
- `cal`: the 176 ranges (4 channels x 44) calibrated in 3min50; then the 4 inputs within +/-2 LSB
  of 0V. DAC zero from 2030 to 2570 depending on channel and range.
- Captures in 1, 2 and 4 channel modes; sample, peak and high-res modes; triggered captures
  (rising/falling, pre-trigger) on the noise of an input: the edge is at the reported sample.
- Python bindings, `thunderscope_scpi` (triggered acquisition, waveform read), SoapySDR module
  (`--find`, `--probe`, 250MS/s stream), `thunderscope_scopehal_bridge` (identification, rates,
  forced captures; the triggered tests of `test_bridge.py` need a signal).

Found and fixed on the board:

- DMA buffer count taken from the gateware (the driver only counts on an interrupt every 32
  buffers), one more buffer captured than requested (a buffer is only seen complete when the next
  one starts), DMA ring from 2MB to 8MB (2ms at 1GB/s did not survive the first page faults of a
  reader).
- ADC pattern register bits; word alignment by software (per lane bitslip, gateware change).
- Offset model per range; 1X path preferred over the attenuator for a range both can do.
- Bit-banged I2C slowed down to ~100kHz (the trim potentiometer missed acknowledges).

With a signal (2026-12-11: 10MHz OCXO sine on CH1, the other inputs open, 50X path):

- Frequency: 10.000062MHz (ADC clock from the 25MHz oscillator 6ppm low). No trace of the signal
  on the 3 other channels in 2 and 4 channel modes (channel mapping).
- Amplitude: the same within 0.3% on the 6 to 45Vpp ranges; `--offset 1` moves the mean by -0.998V;
  AC coupling and the bandwidth filters work (20MHz: -0.9dB at 10MHz).
- Triggers (rising/falling, levels, pre-trigger, 1GS/s, decimated, 4 channels): the sample at the
  reported position is the first one across the level.
- **The amplitude depends on the number of ADC channels**: 3.86Vpp with 1 channel, 4.16Vpp with 2,
  4.60Vpp with 4 (the ADC loads the PGA output more when its branches are interleaved on one
  input). Not corrected: needs a gain factor per mode, and a known amplitude to tell which is right.
- sigrok: `sigrok-cli` of `software/sigrok/build.sh` built on the test machine: scan, captures in
  1/2/4 channel modes, triggers (position, frames), continuous; a live acquisition in the packaged
  PulseView with this libsigrok.
- scopetools (2026-12-11, 10MHz on CH1): command line on the board (`info`, `autosetup`: 10.000061MHz,
  1V/div, 50ns/div; triggered capture with the level crossing at the requested position; hires and
  peak captures); GUI on another machine through the bridge and an SSH tunnel (`remote:`): autosetup,
  trace triggered at the center, 265 waveforms/s. Not looked at on a real display.
- scopetools analyses on the board (2026-12-11, 10MHz on CH2, 8V range): harmonics (10.000055MHz, H3
  at -40.5dBc, SNR 36.9dB), jitter (159ps RMS TIE for an estimated floor of 85ps), search (499 of 500
  edges of the record), mask test (400 of 400 passed), anomaly detection (no false alarm over 400),
  trigger at the center of a 0.5s window with a 250ms timeout.
- ngscopeclient bridge, with the Python transcription of the upstream driver: triggered waveforms
  in 1/2/4 channel modes, decimated, "12 bit", single, normal/auto (400 to 600 waveforms/s).
- Found and fixed: a capture started right after a relay change was shifted (up to 100 LSB, 80ms
  to settle: the 4.8Vpp signal overloads the default 1X path before the range is set). The library
  now waits 150ms after a relay change before a capture.

Not done on the board:

- 1X path with a signal (the 10MHz reference is above its 1.14Vpp maximum), absolute gain, the
  filters above 10MHz.
- The ngscopeclient GUI itself (no build of it here: it needs a Vulkan SDK newer than the one of
  the development machine).
- The `beta` (2022) board.

Items expected to need corrections are listed in [HARDWARE.md](HARDWARE.md).
