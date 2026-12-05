# Plan / Status

Goal: a full-featured scope gateware and host stack for the Thunderscope board, usable from C tools
and existing software. Each step: implement, simulate, build, test on hardware, document.

"Simulated" below means: gateware in the Migen simulator and the generated Verilog in Verilator
against reference models, host software against the simulated device (`-d sim`).
"Board" means: run on the Rev4 + XC7A50T module (`a50t`), see "Hardware validation".

| # | Phase                 | Status | Notes |
|---|-----------------------|--------|-------|
| 0 | Restructure, LiteX update | Done, built | `gateware/`, `software/`, platform variants. |
| 1 | ADC datapath          | Simulated, built, board (no signal) | Per-lane IDELAY + bitslip aligned by software with the ADC patterns, 1/2/4 channel modes, fixed stream format, test sources, range statistics. |
| 2 | Capture core          | Simulated, built, board | Decimation by N (sample/peak/high-res), limit, continuous, overflow. |
| 3 | Hardware trigger      | Simulated, built, board (on noise) | Edges with hysteresis, window; pre-trigger; auto/normal/single/force in the library. |
| 4 | Clocking / rates      | Partial | Fixed 1GHz PLL configuration (LMK61E2/ZL30260) + decimation; `clock`/`freq` measurements. No other ADC clock rates. |
| 5 | C host stack          | Simulated, board (tools) | libthunderscope (pcie + sim), `thunderscope_util`, `thunderscope_record`. |
| 6 | Calibration           | Partial, board | Offset DAC zero/gain per range, stored in a file per board. No gain calibration, not stored in Flash. |
| 7 | ngscopeclient         | Simulated | `thunderscope_scopehal_bridge`, protocol of the upstream scopehal `thunderscope` driver (no custom driver). Not run against the ngscopeclient GUI. |
| 8 | sigrok / PulseView    | Simulated | libsigrok 0.5.2 driver `litex-thunderscope`, tested with sigrok-cli; PulseView only opened headless. |
| 9 | SoapySDR / GNU Radio  | Simulated, board (SoapySDRUtil) | Module `thunderscope`, tested with SoapySDRUtil, Python and headless GNU Radio flowgraphs. |
| 10| SCPI server, Python   | Simulated, board | `thunderscope_scpi`, `software/python/thunderscope`. |
| 11| Update / release      | Not done | Flash over PCIe blocked by the STARTUPE2 use in the CRG (see HARDWARE.md); no release script. |
| 12| Docs                  | Done | This directory. |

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
2026-12-05, with nothing but noise on the inputs (the 10MHz reference gave no signal: see below):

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

Not done on the board:

- **A real signal.** No 10MHz was seen on any input, at any range: only board spurs (2.075MHz,
  ~0.1mV) and, on CH4, FM-band pickup, so a cable is probably on CH4 with its source off. To do
  with a signal: `thunderscope_util -r 2 freq` (ADC clock accuracy, channel mapping), amplitude
  against the nominal gain model, AC coupling, bandwidth filters, attenuator, trigger position.
- ngscopeclient GUI, sigrok-cli/PulseView on the board (no libsigrok build on the test machine).
- The `beta` (2022) board.

Items expected to need corrections are listed in [HARDWARE.md](HARDWARE.md).
