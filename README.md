```
                ________                __
               /_  __/ /  __ _____  ___/ /__ _______ _______  ___  ___
                / / / _ \/ // / _ \/ _  / -_) __(_-</ __/ _ \/ _ \/ -_)
               /_/ /_//_/\_,_/_//_/\_,_/\__/_/ /___/\__/\___/ .__/\__/
                                                           /_/
                         FPGA gateware for Thunderscope hardware.
                                Powered by Migen & LiteX
```

![License](https://img.shields.io/badge/License-BSD%202--Clause-orange.svg)


LiteX based FPGA gateware for Thunderscope.
===========================================

LiteX gateware and host software that turn the Thunderscope board into a 4-channel, 1GS/s, 8-bit
PCIe oscilloscope/digitizer usable from C tools, Python and existing software.

<p align="center"><img src="https://user-images.githubusercontent.com/1450143/179495534-4c54973b-9203-4893-9eaa-d9177413e9bf.png" width="800"></p>

[> Features
-----------
- **Gateware**: HMCAD1511 capture in 1, 2 or 4 channel mode (1GS/s total), decimation by any ratio,
  peak-detect and high-resolution modes, sample-exact hardware trigger (edges with hysteresis,
  window) with pre-trigger, continuous 1GB/s streaming or limited captures over PCIe Gen2 x4, test
  sources to check the whole path.
- **libthunderscope** (C): channels in volts (range, offset, coupling, bandwidth), sample rates,
  trigger modes (normal/auto/single), offset self-calibration; same API on the board and on a
  **simulated device**.
- **Tools**: `thunderscope_util` (info, self-check, bench, clock, levels, calibration...),
  `thunderscope_record` (raw/CSV/WAV/SigMF), `thunderscope_scpi` (SCPI server).
- **Integrations**: ngscopeclient (bridge), sigrok/PulseView (libsigrok driver), SoapySDR/GNU Radio
  (module), Python (NumPy).
- **scopetools**: Python oscilloscope application (GUI, command line, decoders, exports) on the board,
  the simulated device or a board of another machine: [software/scopetools](software/scopetools/README.md).

Status and what is verified on hardware or only in simulation: [doc/PLAN.md](doc/PLAN.md).

[> Layout
---------
- `thunderscope.py`, `thunderscope_platform.py`: LiteX target, board description/variants.
- `gateware/`: CRG, frontend, ADC PHY, datapath (trigger, decimation), capture.
- `software/kernel/`, `software/user/`: LitePCIe driver, libthunderscope and the tools.
- `software/{python,scopehal,sigrok,soapysdr}/`: bindings and integrations.
- `software/scopetools/`: oscilloscope application.
- `test/`: simulations and host software tests (pytest). `scripts/`: remote test loop.
- `doc/`: [GATEWARE](doc/GATEWARE.md), [SOFTWARE](doc/SOFTWARE.md), [HARDWARE](doc/HARDWARE.md), [PLAN](doc/PLAN.md).

[> Prerequisites
----------------
- Python3, LiteX, Vivado (gateware); gcc/make and kernel headers (software).
- A JTAG cable (OpenOCD FT232 configuration, openFPGALoader or a Vivado-compatible one) to load/flash the board.

```sh
$ wget https://raw.githubusercontent.com/enjoy-digital/litex/master/litex_setup.py
$ chmod +x litex_setup.py
$ sudo ./litex_setup.py init install
```

[> Gateware
-----------
```sh
$ ./thunderscope.py --variant a50t --build --load     # Variants: beta (2022 board), a50t (Rev4 + XC7A50T module).
```

[> Software
-----------
```sh
$ make -C software/kernel && sudo software/kernel/init.sh
$ make -C software/user
$ cd software/user
$ ./thunderscope_util info
$ ./thunderscope_util check
$ ./thunderscope_record -c 1 -r 100M -n 100k -t rising --level 0.1 --pre 10k capture.csv
```
Without a board, add `-d sim` to any tool (or `export THUNDERSCOPE_DEVICE=sim`).

[> Tests
--------
```sh
$ python3 -m pytest        # Gateware simulations, CSR map, C library/tools and Python on the simulated device.
```
