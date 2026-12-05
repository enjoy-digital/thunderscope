# sigrok / PulseView support

libsigrok hardware driver `litex-thunderscope` (4 analog channels, CH1..CH4), on top of
`libthunderscope` (`software/user/libthunderscope`). It works with the real board
(`pcie:/dev/litepcie0`) and with the simulated device of the library (`sim`).

```
litex-thunderscope/                  Driver sources (api.c, protocol.c, protocol.h; GPLv3+ as libsigrok).
libsigrok-litex-thunderscope.patch   configure.ac/Makefile.am changes for libsigrok 0.5.2.
build.sh                             Builds libsigrok + sigrok-cli to build/install (no system install).
test.sh, check_sr.py                 Tests with sigrok-cli and the simulated device.
```

## Build

Needs git, gcc, make, autoconf, automake, libtool, pkg-config, libglib2.0-dev, libzip-dev (and
network access for the first run: clones libsigrok and sigrok-cli from github.com/sigrokproject).

```sh
./build.sh                  # litex-thunderscope + demo drivers only (fast).
ALL_DRIVERS=1 ./build.sh    # All the libsigrok drivers the installed libraries (libusb...) allow.
./build.sh clean
```

- libsigrok is pinned to the 0.5.2 release (`libsigrok.so.4`, the version of the distributions);
  sigrok-cli to a commit of master (for several `--config` with `channel_group=`).
- `libthunderscope.a` is linked into `build/install/lib/libsigrok.so.4`; language bindings and
  protocol decoders (sigrok-cli) are disabled.

## Test

```sh
./test.sh        # -v: shows the measurements of each capture.
```

Runs the locally built sigrok-cli on the simulated device (needs python3): scan, options, captures
on 1/2/3/4 channels (sample count, amplitude, RMS and frequency of each channel), V/div, coupling,
offset, probe factor, peak detection, averaging, trigger (position of the edge, `SR_DF_TRIGGER`
packet, frames), continuous capture and stop.

## Use

### sigrok-cli

```sh
export LD_LIBRARY_PATH=$PWD/build/install/lib
CLI=$PWD/build/install/bin/sigrok-cli

$CLI -d litex-thunderscope:conn=sim --scan                 # Simulated device.
$CLI -d litex-thunderscope --scan                          # Board: pcie:/dev/litepcie0.
$CLI -d litex-thunderscope:conn=/dev/litepcie1 --show      # Options; add -g CH1 for the channel options.

# 100000 samples of CH1/CH2 at 100MS/s, to a session file (opens in PulseView).
$CLI -d litex-thunderscope:conn=sim --channels CH1,CH2 --samples 100000 --config samplerate=100m -o capture.sr

# Channel options: one --config per channel group.
$CLI -d litex-thunderscope:conn=sim --channels CH1 --samples 10000 --config samplerate=1g \
    --config channel_group=CH1:vdiv=50mV:coupling=AC:offset=0.1 -o capture.sr

# Trigger: rising edge of CH1 at 0.1V, 30% of the samples before the trigger, 10 frames.
$CLI -d litex-thunderscope:conn=sim --channels CH1,CH2 --samples 10000 --frames 10 \
    --config samplerate=100m:triggersource=CH1:triggerslope=r:triggerlevel=0.1:captureratio=30 -o capture.sr

# Continuous (until a key is pressed).
$CLI -d litex-thunderscope:conn=sim/realtime=1 --channels CH1 --continuous --config samplerate=10k -O analog
```

`conn` is the device string of libthunderscope. sigrok-cli splits the driver specification on `:`,
so `sim/...` and `pcie/...` are accepted for `sim:...` and `pcie:...` (ex:
`conn=sim/signal=square,freq=2e6,amp=0.1,realtime=1`, `conn=/dev/litepcie0`). Without `conn`, the
driver uses the `THUNDERSCOPE_DEVICE` environment variable, then `pcie:/dev/litepcie0`.

### PulseView

PulseView uses libsigrok through `libsigrokcxx`; a PulseView packaged with libsigrok 0.5.x
(`ldd $(which pulseview) | grep libsigrok.so.4`) loads the locally built library when it comes
first in the library path:

```sh
LD_LIBRARY_PATH=$PWD/build/install/lib pulseview -D -d litex-thunderscope:conn=sim/realtime=1
LD_LIBRARY_PATH=$PWD/build/install/lib pulseview -D -d litex-thunderscope        # Board.
```

or, from the "Connect to Device" dialog (driver "LiteX Thunderscope", then "Scan for devices"; the
dialog has no field for `conn`, select another device than `/dev/litepcie0` with the environment):

```sh
THUNDERSCOPE_DEVICE=sim:realtime=1 LD_LIBRARY_PATH=$PWD/build/install/lib pulseview
```

Notes:
- The default build only has the litex-thunderscope and demo drivers: use `ALL_DRIVERS=1 ./build.sh`
  to keep the other hardware in that PulseView.
- A PulseView built against another libsigrok (master/0.6, AppImage: bundled libraries) cannot load
  this build: the driver then has to be built in that libsigrok tree.
- With the simulated device, use `realtime=1` (else the samples are produced as fast as they are
  read) and a sample count.

## Supported

| sigrok                                | Thunderscope                                                              |
|---------------------------------------|---------------------------------------------------------------------------|
| `conn` (scan)                         | libthunderscope device string (see above).                                |
| `samplerate` (get/set/list)           | Rates of `ts_samplerates()` for the enabled channels and the mode: up to 1GS/s (1 channel), 500MS/s (2), 250MS/s (3/4). An unavailable rate is replaced by the closest one (reported in the capture). |
| `limit_samples`, `limit_time`         | Length of a capture (samples per channel).                                |
| `limit_frames`                        | Number of captures (frames) of `limit_samples`; default 1, 0: until stopped. |
| `continuous`                          | No limit: stream until stopped.                                           |
| `triggersource`                       | `OFF` (default), `CH1`..`CH4` (must be enabled): normal trigger, the capture waits for the edge. |
| `triggerslope`                        | `r` (rising), `f` (falling), `e` (either).                                |
| `triggerlevel`                        | Volts.                                                                    |
| `captureratio`                        | Pre-trigger, % of `limit_samples` (limited by the capture memory: 128KiB of samples for all the channels). |
| `peakdetection`                       | `TS_MODE_PEAK`: the (min, max) pairs are sent as 2 samples, at twice the rate of the pairs. |
| `averaging`                           | `TS_MODE_HIRES` (boxcar average of the decimated samples; rates: power of 2 divisions, rounded to Hz). |
| `vdiv` (per channel, get/set/list)    | 1-2-5 steps; full-scale = **8 divisions** (`num_vdiv`): requested range = 8 x vdiv, libthunderscope selects the smallest frontend range that covers it (ex: 100mV/div -> 0.8V requested, 0.906V actual). |
| `coupling` (per channel)              | `DC`, `AC`.                                                               |
| `offset` (per channel)                | Volts at the center of the range.                                         |
| `probe_factor` (per channel)          | 1, 10, 100 (any value can be set).                                        |

Data: `SR_DF_ANALOG` packets in volts (`ts_to_volts()`), one packet per channel and per read;
`SR_DF_TRIGGER` between the pre and post-trigger samples; `SR_DF_FRAME_BEGIN`/`END` around each
limited capture; the actual sample rate in a `SR_DF_META` packet. The settings are applied when the
acquisition starts.

## Not supported / limitations

- Verified with the simulated device only: sigrok-cli (test.sh) and a start of PulseView 0.4.2
  (device opened); no acquisition from the PulseView GUI and nothing on the real board yet.
- Bandwidth limit (no key in libsigrok 0.5.2), window triggers (enter/exit), trigger hysteresis,
  auto trigger mode/force trigger, test sources (ramp/counter), calibration and ADC alignment (use
  `thunderscope_util`).
- The sub-sample position of the trigger (`trigger_fraction`) is not reported (no way to in sigrok).
- 3 enabled channels are captured as 4 (rates of 4 channels).
- Streaming is limited by the host: libsigrok converts to float and PulseView keeps everything in
  memory, a continuous capture at high rates overflows on the real board (`capture stopped`
  error); use limited captures there.
- `-O csv` of libsigrok 0.5.2 expects analog packets of a constant size with all the channels: it
  loses samples with this driver (as soon as there is a trigger or more than one read) and
  sigrok-cli interleaves its own `CHx: ...` lines. Use session files (`-o file.sr`) or `-O analog`.
- libsigrok master (0.6): the patch does not apply as is and the driver needs small changes
  (`sr_channel_group_new()`).
