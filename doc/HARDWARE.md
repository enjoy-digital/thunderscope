# Hardware

## Boards (`thunderscope_platform.py`, `--variant`)

| Variant | Board | FPGA | Sys clock | SPI | PLL | Attenuator | Status |
|---------|-------|------|-----------|-----|-----|------------|--------|
| `beta`  | 2022 board (`thunderscope-e-schematic.pdf`) | XC7A100T-FGG484 | Configuration clock (~65MHz, inaccurate) | PGAs and ADC on separate buses | LMK61E2 (0x58) | 10X | Built, never tested with this gateware. |
| `a50t`  | Rev4 baseboard + XC7A50T-CSG325 module | XC7A50T-CSG325 | 25MHz oscillator | One bus: 4 PGAs + ADC (5th chip select) | ZL30260 (0x74) | 50X (relay on = 1X), 50 Ohm termination | Tested on the board (see [PLAN.md](PLAN.md)). |

Common parts: HMCAD1511/1520 ADC (1GS/s 8-bit, 1/2/4 channels, 8 LVDS lanes), 4 x LMH6518 PGA
(10/30dB preamp, 0 to -20dB ladder, bandwidth filters), MCP4728 offset DAC (I2C 0x61 on `beta`,
0x60 on `a50t`), AC/DC coupling relays. The `a50t` board also has a MCP4432 trim potentiometer
(0x2c) and its channels 1..4 are on the ADC inputs IN4..IN1, inverted.

The `a50t` pinout and chip settings come from the EEVengers `thunderscope_litex` / `libtslitex`
projects ("a50t" variant, "beta" hardware), not from a schematic in this repo. The software selects
the board profile from the SoC identifier (`ts_pcie.c`, `boards[]`).

## Frontend model (nominal, `libthunderscope/ts_core.c`)

```
gain (dB)  = -20*log10(attenuation) + preamp (10|30) - ladder (0..20) + 8.86 (PGA output)
full-scale = (2Vpp / ADC coarse gain 2) / gain        -> 11.4mVpp to 11.4Vpp in 44 steps (10X attenuator)
code (0V)  = dac_gain[range] * (dac - dac_zero[range])
```

The offset DAC is modeled per range (attenuation/preamp/ladder): on the `a50t` board the DAC code
giving code 0 moves by ~200 DAC LSB between the lowest and the highest gain (offsets after the PGA)
and the trim potentiometer changes the DAC gain with the range. Measured on one board: zero from
2030 to 2120 at the lowest gain and from 2290 to 2570 at the highest, -0.053 to -1.4 ADC LSB/DAC
LSB (sign opposite to the 2022 board model).
`dac_zero`/`dac_gain` are measured by the self-calibration (`thunderscope_util cal`, inputs open or
grounded, ~4 minutes); without it the offsets are nominal and the highest gains are saturated. The gain
itself is nominal: an absolute gain calibration needs a reference voltage.

After a relay change (attenuator, coupling) the library waits 150ms before a capture: an input
overloaded on the previous path takes up to 80ms to settle.

## LVDS alignment

`ts_open`/each ADC mode change aligns the 8 lanes with the ADC test patterns (`thunderscope_util
adc_align` shows it):

- Bits: IDELAY of each lane at the center of the eye of the deskew pattern (`a50t`: eyes of 11-12
  taps of 78ps, 1ns per bit).
- Words: bitslip of each lane (`adc_phy_control.bitslip`) until the sync pattern is received. The
  frame clock lane is not used as the word reference: its position relative to the data depends on
  its own delay (seen on the board: words off by one bit, differently at each start).

## To verify on the board

- `beta` (2022 board): nothing of this gateware was run on it; channel -> ADC input mapping,
  polarity and offset DAC sign of its profile (`boards[]` in `ts_pcie.c`) come from the schematic.
- `a50t`: frontend gain model (nominal, the one of the 2022 board; the measured amplitude also
  depends on the ADC mode: -16% with 1 channel and -10% with 2, relative to 4 channels), 50 Ohm
  termination (driven low: not in the API yet).
- Flash update over PCIe is not implemented: on `beta` the CRG drives the STARTUPE2 `USRCCLKO` pin with the
  configuration clock, which conflicts with the usual SPI-over-STARTUPE2 flash core. Flash with
  `./thunderscope.py --flash` (Vivado/JTAG).

## Test loop

Bitstreams are built on the development machine and tested on the machine hosting the board with
`scripts/remote.sh` (`sync`, `build`, `detect`, `load`, `init`, `test`). `load` refuses to program
when the JTAG chain does not show the expected FPGA.

After a JTAG load the PCIe link does not come back with a remove/rescan on the test machine (the
endpoint stays in Polling.Compliance, the root port in D3cold): **warm-reboot the host with the
FPGA loaded** (the FPGA keeps its configuration), then `scripts/remote.sh init`. A power cycle
restores the bitstream of the Flash.

```sh
export TS_HOST=<test machine> TS_BIT=$PWD/build_a50t/gateware/thunderscope.bit TS_FPGA_ID=0x362c093 TS_FPGA_PART=xc7a50tcsg325
for c in sync build load; do scripts/remote.sh $c; done      # then: warm reboot of the test machine
scripts/remote.sh init && scripts/remote.sh test
```

A 10MHz reference on one input is enough for an end-to-end check: `thunderscope_util freq` reports
the frequency seen on each input (ADC clock accuracy) and a triggered `thunderscope_record` shows
the trigger position.

Debug: `THUNDERSCOPE_NO_INIT=1` (keep the board state), `THUNDERSCOPE_NO_ALIGN=1` (skip the lane
alignment), `THUNDERSCOPE_DEBUG=1` (I2C/SPI/DMA failures on stderr), `thunderscope_util adc_reg reg
value`, `reg addr [value]`.

DMA: 256 buffers of 32768 bytes (`software/kernel/config.h`): 8ms of data at 1GB/s. A reader has to
have its buffers mapped before a full-rate stream starts. After a change of `config.h`, rebuild the
driver and the tools and reload the module.
