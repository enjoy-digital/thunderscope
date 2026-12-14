# Gateware

LiteX SoC (`thunderscope.py`, no CPU) controlled over PCIe (LitePCIe, Gen2 x4, BAR0 CSRs, one DMA
channel for the samples). Board description and variants in `thunderscope_platform.py`.

```
 4 inputs -> AFE (coupling, 1X/10X) -> LMH6518 PGA -> HMCAD1511 (1GS/s, 1/2/4 channels)
                                                        | 8 LVDS lanes, 1Gbps
 adc_frame domain (ADC bit clock/4, 125MHz, 8 samples per cycle)      gateware/adc_phy.py
   PHY (ISERDES, per lane IDELAY and bitslip, set by software)  
   Datapath                                                           gateware/datapath.py
     Source mux (ADC / Ramp / Counter) -> Reorder (lanes -> frames)
       -> Trigger detector (sample-exact)                             gateware/trigger.py
       -> Decimator (sample / peak / high-res)                        gateware/decimation.py
       -> Packer (128-bit words + trigger mark)
 --- clock domain crossing (128-bit: sys only needs to be > 62.5MHz) ---
 sys domain (125MHz)
   Capture controller (pre-trigger ring / FIFO in Block RAM)          gateware/capture.py
     -> LitePCIe DMA -> host
```

## Clocks

| Domain      | Source                                   | Use                                   |
|-------------|------------------------------------------|---------------------------------------|
| `sys`       | FPGA configuration clock (~65MHz) + PLL  | CSRs, capture controller, DMA (125MHz nominal, not accurate). |
| `idelay`    | Same PLL, 200MHz                         | IDELAYCTRL.                           |
| `adc`       | HMCAD1511 bit clock (500MHz), BUFIO      | ISERDES.                              |
| `adc_frame` | Bit clock / 4 (BUFR, regional)           | Datapath: the sample clock, from the LMK61E2. |
| `pcie`      | PCIe PHY                                 | LitePCIe.                             |

`sys` and `adc_frame` are asynchronous (declared as such): data crosses in an AsyncFIFO, control with
synchronizers, and the configuration is only changed while the datapath is disabled.

## Stream format

One *frame* = one sampling instant of all the stream channels. The stream is frame-major and
channel-interleaved, samples are signed 8-bit (ADC offset binary ^ 0x80).

| Mode    | Bytes per frame | Content                                                          |
|---------|-----------------|------------------------------------------------------------------|
| Sample  | channels        | 1 frame kept out of N (any N >= 1).                              |
| Peak    | 2 x channels    | (min, max) of each channel over N frames. N multiple of 8/channels. |
| High-res| 2 x channels    | Average over N = 2^k frames, signed 16-bit LE, 8 fractional bits. |

Channels: 1 (1GS/s), 2 (500MS/s) or 4 (250MS/s), following the HMCAD1511 modes; the decimation N
applies on top. Test sources replace the ADC: `Ramp` (bytes 0, 1, 2...) and `Counter` (64-bit words),
both restart at 0 with each capture so that every byte can be checked by the host.

## Trigger

Evaluated on every full-rate sample of one channel, before decimation, with two thresholds
`lo <= hi`: rising (armed below `lo`, fires at/above `hi`: `hi - lo` is the hysteresis), falling,
both, window enter, window exit.

The trigger marks the first output frame starting at/after it; the capture reports its byte in the
stream (`pre_words`, `trigger_offset`) and `trigger_phase`, the number of full-rate frames between
the trigger and that frame (sub-sample positioning when decimating).

## Capture

States: `Idle -> Flush -> Armed -> Run -> Done`.

- **Armed**: the last `pretrigger` words are kept in the ring (Block RAM, 8192 x 128-bit by default:
  131072 bytes), nothing is sent to the host. A trigger is only accepted once the pre-trigger is
  available. With the trigger disabled, or on `force`, the capture runs directly.
- **Run**: the ring is the FIFO to the DMA; the stream starts `pre_words` words before the trigger
  word. Ends after `limit` words (0: continuous).
- **Done**: limit reached, or `overflow` (FIFO full: host too slow); `start` restarts.

Full-rate streaming is 1GB/s (125M 64-bit words/s), below the PCIe Gen2 x4 DMA throughput.

## CSRs

Generated map: `build/csr.csv`, `software/kernel/csr.h` (regenerate with `./thunderscope.py --driver`
after a change; `test/test_regs.py` checks that the header matches the SoC).

| Block         | Registers                                                                       |
|---------------|---------------------------------------------------------------------------------|
| `frontend`    | `control` (LDO, coupling, attenuation), `status`, `spi` (LMH6518 x4).           |
| `adc`         | `control` (LDO, PLL, reset, power-down), `status`, `spi` (HMCAD1511).           |
| `adc_phy`     | `control` (frame/delay reset, delay inc, stat reset, bitslip), `delay_mask`, `pattern`, `status` (frame, aligned, lane errors), `sample`, `bitslip_count`. |
| `adc_capture` | `control` (start, stop, force, stat_rst, latch), `config` (source, channels, mode, trigger enable, hires shift), `decimation`, `trigger` (type, channel, lo, hi), `pretrigger`, `limit`, `status`, `trigger_phase`, `pre_words`, `delivered`, `level`, `depth`, `range_min/max`, `adc_words`, `sys_cycles`. |
| `i2c`         | Bitbang: MCP4728 (offsets, 0x61), LMK61E2 (ADC clock, 0x58).                     |
| others        | `probe_compensation` (1kHz PWM), `leds`, `xadc`, `dna`, `icap`, `pcie_*`.        |

## Build / Debug

```sh
./thunderscope.py --build [--load] [--flash]     # Vivado; --load: JTAG; --flash: SPI Flash (Vivado).
./thunderscope.py --driver                       # Regenerates software/kernel + liblitepcie.
./thunderscope.py --with-analyzer --with-jtagbone --build   # Debug: LiteScope on the capture.
python3 -m pytest                                # Simulations + host software on the simulated device.
```

Resources (XC7A100T): ~8.3k LUTs (13%), timing met at 125MHz in both `sys` and `adc_frame`.

## openXC7 (experimental)

The a50t variant also builds with the open toolchain (Yosys, nextpnr-himbaechel/xilinx, prjxray):

```sh
$ ./thunderscope.py --variant a50t --toolchain openxc7 \
    --pcie-ip-sources build/gateware/thunderscope.gen/sources_1/ip/pcie_s7 \
    --output-dir build_openxc7 --build
$ openFPGALoader -c digilent_hs2 --fpga-part xc7a50tcsg325 build_openxc7/gateware/thunderscope.bit
```

- The PCIe core is the Xilinx one: `--pcie-ip-sources` points to its sources, as generated by a
  Vivado build of the same variant (`gateware/openxc7/` replaces the two Xilinx macros it uses).
  `--no-pcie --with-jtagbone` builds without it.
- The system clock is 70MHz (125MHz with Vivado), the CSR bus and the capture -> DMA stream are
  registered, and nextpnr runs with its static placer (ADC and system clocks ~25% faster than with
  the default one on this design). The 1GS/s stream needs 62.5MHz.
- No `--flash` (.bit only): load over JTAG, then **warm-reboot the host**. A PCIe rescan after a JTAG
  load is not enough for a valid test (link at Gen1, reads at 0xffffffff).
- nextpnr: a recent main (himbaechel xilinx) plus three fixes, without which the bitstream does not
  work: tie of the open CE/CLR of the BUFR (ADC clock stopped), defaults of the GTPE2_CHANNEL
  parameters the netlist does not set (no PCIe link), bounds in `timing_opt` (abort with
  `-o timing-opt`).
- Timings: nextpnr reports the system clock met (~80MHz for 70MHz), but not the ADC frame clock
  (~105-115MHz for 125MHz) nor the PCIe user clock (~100-117MHz for 125MHz). On the Rev4 + XC7A50T
  board, this build passes `thunderscope_util check` (48 cases, 8 runs) and `bench` (30GB at 1GB/s,
  0 errors) at room temperature: enough to experiment, not a replacement for the Vivado build.

## Simulation

- `test/test_datapath.py`: sources, reorder, trigger, decimation, packer against the reference models
  of `test/common.py` (data bit-exact, every trigger mark checked against a sample-serial detector).
- `test/test_capture.py`: the whole capture core driven through its CSRs: continuous, limit/restart,
  overflow, triggered captures with pre-trigger (position and phase), force, statistics.
- `test/test_regs.py`: CSR map vs the committed header.
