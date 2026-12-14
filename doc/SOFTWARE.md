# Software

```
 ngscopeclient         <- thunderscope_scopehal_bridge (SCPI + waveform ports)   software/scopehal
 sigrok-cli/PulseView  <- libsigrok driver "litex-thunderscope"                  software/sigrok
 GNU Radio / SoapySDR  <- SoapySDR module "thunderscope"                         software/soapysdr
 pyvisa, scripts       <- thunderscope_scpi (SCPI server)                        software/user
 Python                <- thunderscope package (ctypes, NumPy)                   software/python
 thunderscope_util, thunderscope_record                                          software/user
                              |
                       libthunderscope (C)                                       software/user/libthunderscope
                        |- pcie: LitePCIe driver (CSRs: ioctl, samples: DMA mmap) software/kernel, liblitepcie
                        `- sim : software model of the board
```

## Build

```sh
make -C software/kernel && sudo software/kernel/init.sh   # LitePCIe driver (/dev/litepcie0).
make -C software/user                                     # Library + tools.
make -C software/user check                               # Tests on the simulated device.
sudo make -C software/user install                        # Optional: /usr/local (lib, header, pkg-config, tools).
```

## Devices

Every tool takes `-d <device>` (default: `$THUNDERSCOPE_DEVICE`, else `pcie:/dev/litepcie0`):

- `pcie:/dev/litepcieN`: the board.
- `bridge[:host[:port]]`: the board through a `litex_server` (default `localhost:1234`), for builds
  with `--with-jtagbone`: registers only (`info`, `clock`, `adc_align`, `reg`...), no samples. For
  bring-up/debug without a PCIe link; needs the CSR map of the PCIe build (not `--no-pcie`).
- `sim` or `sim:key=value,...`: simulated board, same API/stream format. Keys: `signal`
  (sine|square|triangle|saw|dc: channel 1, the next channels take the next shapes), `freq` (channel n:
  n x freq), `amp`, `dc`, `noise` (V), `errors=1` (frontend offset errors, for the calibration),
  `realtime=1`. The trigger is evaluated on decimated samples and peak/high-res use at most 16
  sub-samples per frame; the test sources are exact.

## Library (`thunderscope.h`)

```c
struct ts_dev *dev;
ts_open("pcie:/dev/litepcie0", &dev);

struct ts_channel ch = {.enable = 1, .range = 1.0 /* Vpp */, .offset = 0, .coupling = TS_COUPLING_DC, .probe = 1};
ts_channel_set(dev, 0, &ch);                       /* Picks attenuator/PGA/DAC; ts_channel_get: actual values. */

struct ts_config config = {
    .samplerate = 100e6, .samples = 100000, .pretrigger = 10000,
    .trigger    = {.mode = TS_TRIGGER_AUTO, .type = TS_TRIGGER_RISING, .channel = 0, .level = 0.1},
};
int8_t buf[100000]; struct ts_capture_info info; struct ts_status status;
ts_acquire(dev, &config, buf, sizeof(buf), &info, &status, 1000);   /* Single shot. */
ts_to_volts(dev, &info, buf, 100000, 0, volts);                      /* status.trigger_frame: trigger. */

ts_capture_start(dev, &config); ts_capture_read(dev, buf, len, timeout_ms); ts_capture_stop(dev);  /* Streaming. */
```

- Channels: 1, 2 or 4 stream channels (1GS/s, 500MS/s, 250MS/s per channel) from the enabled inputs
  (3 enabled: 4 channel mode); `ts_capture_info.channel_map` gives the input of each stream channel.
- Sample rate: closest decimation (`ts_samplerates` lists the usual ones). Modes: sample, peak
  (min/max pairs), high-res (16-bit averages).
- Trigger: off (stream directly), normal, auto (forced after `auto_timeout_ms`); rising/falling/both
  with hysteresis, window enter/exit; pre-trigger up to the capture FIFO (131072 bytes).
  The stream delivered by `ts_capture_read` starts exactly `pretrigger` frames before the trigger.
- Errors: negative codes (`ts_strerror`); `TS_ERR_OVERFLOW` when the host does not keep up with a
  continuous capture (gateware FIFO or DMA ring), `TS_ERR_EOF` at the end of a limited one,
  `TS_ERR_ALIGN` when the ADC lanes cannot be aligned.
- Calibration: `ts_calibrate` (inputs open/grounded) measures the offset DAC (zero and gain) of
  each range; saved per board (FPGA DNA) in `~/.config/thunderscope/` and loaded by `ts_open`.

## Tools

```sh
thunderscope_util [-r Vpp] info | rates | ranges | check | bench [s] | clock | levels | freq | adc_align | cal | reg addr [value] | adc_reg reg value
thunderscope_record -c 1,2 -r 100M -n 1M -t rising --level 0.1 --pre 10k capture.csv     # .csv .wav .sigmf or raw
thunderscope_record -r 1G | consumer                                                      # Raw stream to stdout
thunderscope_scpi [-p 5025]                                                               # SCPI server
```

- `check`: gateware test sources through the whole path (all channel modes, several decimations),
  every byte verified. `bench`: 1GB/s counter stream verified for N seconds.
- `freq`: frequency/amplitude seen on each input. `levels`: min/max of each input (`-r`: range).
- `thunderscope_scpi`: command list at the top of `thunderscope_scpi.c`
  (`:CHANnel<n>:...`, `:ACQuire:...`, `:TRIGger:...`, `:SINGle`, `:WAVeform:DATA?`...).

## Python

```python
from thunderscope import Thunderscope      # PYTHONPATH=software/python (uses libthunderscope.so)

with Thunderscope("sim") as scope:
    scope.channel(1, range=1.0, coupling="DC")
    wave = scope.acquire(samples=10000, samplerate=100e6, trigger="rising", level=0.1, pretrigger=1000)
    wave.time, wave.volts[1], wave.trigger_index
    for frames in scope.stream(samplerate=250e6): ...
```

## Integrations

Each has its own README with build/test instructions and limits:

- ngscopeclient: [software/scopehal/README.md](../software/scopehal/README.md)
- sigrok / PulseView: [software/sigrok/README.md](../software/sigrok/README.md)
- SoapySDR / GNU Radio: [software/soapysdr/README.md](../software/soapysdr/README.md)

## Application

`scopetools` (GUI, `scope` command line, decoders, exports) uses the Python bindings, or the bridge for a
board in another machine: [software/scopetools/README.md](../software/scopetools/README.md).

```sh
scope gui -d sim                 # Or the board (default), remote:host, --demo.
```

## Tests

`python3 -m pytest` runs everything that needs no hardware: gateware simulations, generated Verilog
(Verilator), CSR map, C library/tools (`make check`) and the Python bindings on the simulated device.
`python3 -m pytest software/scopetools` runs the tests of the application (emulator, simulated device,
bridge, GUI). On the board: `scripts/remote.sh test` (see [HARDWARE.md](HARDWARE.md)).
