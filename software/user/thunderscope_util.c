/* SPDX-License-Identifier: BSD-2-Clause
 *
 * thunderscope_util: board information, self-checks and maintenance.
 *
 * This file is part of Thunderscope-LiteX project.
 *
 * Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <getopt.h>
#include <time.h>

#include "thunderscope.h"

static double now_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

static void help(void)
{
    printf("Thunderscope utilities.\n"
           "usage: thunderscope_util [-d device] [-r range] command [args]\n"
           "\n"
           "-d device        pcie:/dev/litepcie0 (default), bridge[:host[:port]] (litex_server, registers only),\n"
           "                 sim, sim:key=value,... (or $THUNDERSCOPE_DEVICE).\n"
           "-r range         Full-scale of the inputs for levels/freq (V peak-to-peak, default: 1).\n"
           "\n"
           "commands:\n"
           "info             Board information and status.\n"
           "rates            Sample rates (1, 2 and 4 channels).\n"
           "ranges           Input ranges.\n"
           "check            Datapath self-check with the test sources (all channel modes/decimations).\n"
           "bench [seconds]  Full-rate (1GB/s) streaming test with the counter source.\n"
           "clock            Measure the ADC sample rate.\n"
           "levels [ms]      Min/Max of the 4 inputs.\n"
           "freq             Frequency/amplitude of the signal on each input.\n"
           "adc_align        LVDS lanes eye scan/centering.\n"
           "adc_reg reg val  Write an ADC register (debug; THUNDERSCOPE_NO_INIT=1 keeps the board state).\n"
           "cal [file]       Offset self-calibration (inputs open or grounded), saved for this board.\n"
           "reg addr [value] Read/Write a CSR.\n");
    exit(1);
}

static int check(int ret, const char *what)
{
    if (ret < 0) {
        fprintf(stderr, "%s: %s.\n", what, ts_strerror(ret));
        exit(1);
    }
    return ret;
}

/* Commands --------------------------------------------------------------------------------------*/

static void cmd_info(struct ts_dev *dev)
{
    struct ts_info info;
    double rate = 0;
    int i;
    check(ts_get_info(dev, &info), "info");
    printf("Ident        : %s\n", info.ident);
    printf("Backend      : %s\n", info.backend);
    printf("DNA          : %016llx\n", (unsigned long long)info.dna);
    printf("Temperature  : %.1f C\n", info.temperature);
    printf("VCCINT/AUX/BRAM : %.2f / %.2f / %.2f V\n", info.vccint, info.vccaux, info.vccbram);
    printf("Power-good   : frontend %s, ADC %s\n", info.frontend_power_good ? "ok" : "NO", info.adc_power_good ? "ok" : "NO");
    if (ts_adc_measure_rate(dev, &rate) == TS_OK)
        printf("ADC rate     : %.3f MS/s (measured)\n", rate / 1e6);
    printf("Capture FIFO : %u bytes\n", info.capture_depth);
    for (i = 0; i < TS_CHANNELS; i++) {
        struct ts_channel c;
        struct ts_channel_info ci;
        ts_channel_get(dev, i, &c, &ci);
        printf("CH%d          : %s, %s, %.4g Vpp (%dX, %+ddB, -%ddB), offset %.4g V, %.4g mV/LSB\n", i + 1,
            c.enable ? "on " : "off", c.coupling == TS_COUPLING_AC ? "AC" : "DC", ci.range,
            ci.attenuation, ci.preamp_db, ci.ladder_db, ci.volts_offset, ci.volts_per_lsb * 1e3);
    }
}

static void cmd_rates(struct ts_dev *dev)
{
    static const char *modes[] = {"sample", "peak", "hires"};
    double rates[64];
    int channels, mode, n, i;
    for (channels = 1; channels <= 4; channels *= 2) {
        for (mode = 0; mode < 3; mode++) {
            n = ts_samplerates(dev, channels, mode, rates, 64);
            printf("%d channel%s, %-6s:", channels, channels > 1 ? "s" : " ", modes[mode]);
            for (i = 0; i < n; i++)
                printf(" %.6g", rates[i]);
            printf("\n");
        }
    }
}

static void cmd_ranges(struct ts_dev *dev)
{
    double ranges[64];
    int n = ts_ranges(dev, ranges, 64), i;
    for (i = 0; i < n; i++)
        printf("%.4g Vpp (%.4g mV/LSB)\n", ranges[i], ranges[i] / 256 * 1e3);
}

static double opt_range = 0; /* -r: full-scale of the inputs (V peak-to-peak). */

static void set_channels(struct ts_dev *dev, int count)
{
    int i;
    for (i = 0; i < TS_CHANNELS; i++) {
        struct ts_channel c;
        ts_channel_get(dev, i, &c, NULL);
        c.enable = i < count;
        if (opt_range > 0)
            c.range = opt_range;
        check(ts_channel_set(dev, i, &c), "channel");
    }
}

/* Expected byte `w` of the full-rate stream of a test source. */
static uint8_t test_byte(int source, uint64_t w)
{
    return source == TS_SOURCE_COUNTER ? (uint8_t)((w / 8) >> (8 * (w % 8))) : (uint8_t)w;
}

static void cmd_check(struct ts_dev *dev)
{
    static const uint32_t decimations[] = {1, 2, 3, 5, 8, 10, 100, 1000};
    static uint8_t buf[1 << 20];
    int channels, source, errors_total = 0;
    size_t d;

    for (channels = 1; channels <= 4; channels *= 2) {
        set_channels(dev, channels);
        for (source = TS_SOURCE_RAMP; source <= TS_SOURCE_COUNTER; source++) {
            for (d = 0; d < sizeof(decimations) / sizeof(decimations[0]); d++) {
                struct ts_config config = {
                    .samplerate = 1e9 / channels / decimations[d],
                    .source     = source,
                    .samples    = sizeof(buf) / channels / (decimations[d] >= 100 ? 16 : 1),
                };
                struct ts_capture_info info;
                uint64_t errors = 0, i;
                int64_t n = ts_acquire(dev, &config, buf, sizeof(buf), &info, NULL, 5000);
                if (n != (int64_t)config.samples) {
                    printf("%d channel(s), %s, /%u: capture failed (%lld: %s)\n", channels,
                        source == TS_SOURCE_RAMP ? "ramp   " : "counter", decimations[d], (long long)n,
                        n < 0 ? ts_strerror((int)n) : "short");
                    errors_total++;
                    continue;
                }
                uint64_t first = 0;
                for (i = 0; i < (uint64_t)n * channels; i++) {
                    if (buf[i] != test_byte(source, (i / channels) * info.decimation * channels + i % channels)) {
                        if (!errors)
                            first = i;
                        errors++;
                    }
                }
                printf("%d channel(s), %s, /%-4u: %8llu bytes, %llu errors\n", channels,
                    source == TS_SOURCE_RAMP ? "ramp   " : "counter", info.decimation,
                    (unsigned long long)n * channels, (unsigned long long)errors);
                if (errors) {
                    /* First mismatch: the bytes received around it and the expected ones. */
                    uint64_t from = first >= 8 ? first - 8 : 0;
                    printf("  first error at byte %llu, received:", (unsigned long long)first);
                    for (i = from; i < from + 24 && i < (uint64_t)n * channels; i++)
                        printf(" %02x", buf[i]);
                    printf("\n  expected:");
                    for (i = from; i < from + 24 && i < (uint64_t)n * channels; i++)
                        printf(" %02x", test_byte(source, (i / channels) * info.decimation * channels + i % channels));
                    printf("\n");
                }
                errors_total += errors != 0;
            }
        }
    }
    set_channels(dev, 1);
    printf("%s\n", errors_total ? "FAILED" : "OK");
    if (errors_total)
        exit(1);
}

static void cmd_bench(struct ts_dev *dev, double seconds)
{
    static uint8_t buf[1 << 22];
    struct ts_config config = {.samplerate = 1e9, .source = TS_SOURCE_COUNTER};
    uint64_t total = 0, errors = 0;
    double start, last;
    int ret = 0;

    set_channels(dev, 1);
    memset(buf, 0, sizeof(buf)); /* Pages mapped before the stream starts (the DMA ring is 2ms deep). */
    check(ts_capture_start(dev, &config), "start");
    start = last = now_s();
    while (now_s() - start < seconds) {
        size_t i;
        ret = ts_capture_read(dev, buf, sizeof(buf), 1000);
        if (ret <= 0)
            break;
        /* 64-bit words: check the first one of the read, then the progression. */
        for (i = (8 - total % 8) % 8; i + 8 <= (size_t)ret; i += 8) {
            uint64_t word;
            memcpy(&word, buf + i, 8);
            errors += word != (total + i) / 8;
        }
        total += ret;
        if (now_s() - last > 1.0) {
            last = now_s();
            printf("%8.1f MB/s, %llu errors\n", total / (last - start) / 1e6, (unsigned long long)errors);
        }
    }
    ts_capture_stop(dev);
    printf("%.3f GB in %.1f s: %.1f MB/s, %llu errors%s%s\n", total / 1e9, now_s() - start,
        total / (now_s() - start) / 1e6, (unsigned long long)errors,
        ret < 0 ? ", stopped: " : "", ret < 0 ? ts_strerror(ret) : (ret == 0 ? ", stopped: timeout" : ""));
    if (errors || ret <= 0)
        exit(1);
}

static void cmd_clock(struct ts_dev *dev)
{
    double rate;
    check(ts_adc_measure_rate(dev, &rate), "clock");
    printf("ADC rate: %.6f MS/s\n", rate / 1e6);
}

static void cmd_levels(struct ts_dev *dev, int ms)
{
    int8_t min[TS_CHANNELS], max[TS_CHANNELS];
    int saved, i;
    struct ts_channel c;
    /* 4 channels mode to see all the inputs. */
    ts_channel_get(dev, 0, &c, NULL);
    saved = c.enable;
    set_channels(dev, 4);
    check(ts_ranges_stats(dev, min, max, ms), "levels");
    for (i = 0; i < TS_CHANNELS; i++) {
        struct ts_channel_info ci;
        ts_channel_get(dev, i, NULL, &ci);
        printf("CH%d: %4d to %4d LSB (%+.4f to %+.4f V)%s\n", i + 1, min[i], max[i],
            min[i] * ci.volts_per_lsb + ci.volts_offset, max[i] * ci.volts_per_lsb + ci.volts_offset,
            (min[i] == -128 || max[i] == 127) ? " clipping" : "");
    }
    set_channels(dev, 1);
    (void)saved;
}

/* Frequency/amplitude of the signal of each input (rising crossings of the mid level, interpolated). */
static void cmd_freq(struct ts_dev *dev)
{
    enum { SAMPLES = 1 << 18 };
    static int8_t buf[SAMPLES * TS_CHANNELS];
    struct ts_config config = {.samplerate = 250e6, .samples = SAMPLES};
    struct ts_capture_info info;
    int64_t n;
    int c;

    set_channels(dev, 4);
    n = ts_acquire(dev, &config, buf, sizeof(buf), &info, NULL, 2000);
    if (n <= 0) {
        fprintf(stderr, "Capture failed: %s.\n", n < 0 ? ts_strerror((int)n) : "no data");
        exit(1);
    }
    for (c = 0; c < info.channels; c++) {
        struct ts_channel_info ci;
        int min = 127, max = -128, armed = 0, crossings = 0;
        double mid, hyst, first = 0, last = 0;
        int64_t i;
        ts_channel_get(dev, info.channel_map[c], NULL, &ci);
        for (i = 0; i < n; i++) {
            int v = buf[i * info.frame_bytes + c];
            min = v < min ? v : min;
            max = v > max ? v : max;
        }
        mid  = (min + max) / 2.0;
        hyst = (max - min) * 0.1;
        for (i = 1; i < n; i++) {
            int a = buf[(i - 1) * info.frame_bytes + c], b = buf[i * info.frame_bytes + c];
            if (b < mid - hyst)
                armed = 1;
            if (armed && a < mid && b >= mid) {
                double t = (i - 1) + (mid - a) / (double)(b - a);
                if (!crossings)
                    first = t;
                last = t;
                crossings++;
                armed = 0;
            }
        }
        printf("CH%d: %.4f Vpp", info.channel_map[c] + 1, (max - min) * ci.volts_per_lsb);
        if (max - min >= 8 && crossings >= 3)
            printf(", %.6f MHz (%d periods)", (crossings - 1) / (last - first) * info.samplerate / 1e6, crossings - 1);
        else
            printf(", no signal");
        printf("%s\n", (min == -128 || max == 127) ? ", clipping" : "");
    }
    set_channels(dev, 1);
}

static void cmd_cal(struct ts_dev *dev, const char *device, const char *path)
{
    printf("Offset calibration: the inputs have to be open or grounded.\n");
    check(ts_calibrate(dev, 1), "calibration");
    if (path || strncmp(device ? device : "", "sim", 3)) {
        check(ts_calibration_save(dev, path), "calibration save");
        printf("Calibration saved.\n");
    }
}

static void cmd_reg(struct ts_dev *dev, int argc, char **argv)
{
    uint32_t addr, value;
    if (argc < 1)
        help();
    addr = strtoul(argv[0], NULL, 0);
    if (argc >= 2) {
        value = strtoul(argv[1], NULL, 0);
        check(ts_reg_write(dev, addr, value), "reg write");
    }
    check(ts_reg_read(dev, addr, &value), "reg read");
    printf("0x%08x: 0x%08x\n", addr, value);
}

/* Main ------------------------------------------------------------------------------------------*/

int main(int argc, char **argv)
{
    setvbuf(stdout, NULL, _IOLBF, 0);
    const char *device = NULL, *cmd;
    struct ts_dev *dev;
    int c, ret;

    while ((c = getopt(argc, argv, "+hd:r:")) != -1) {
        switch (c) {
        case 'd': device = optarg; break;
        case 'r': opt_range = atof(optarg); break;
        default:  help();
        }
    }
    if (optind >= argc)
        help();
    cmd = argv[optind++];

    ret = ts_open(device, &dev);
    if (ret < 0) {
        fprintf(stderr, "Could not open the device: %s.\n", ts_strerror(ret));
        return 1;
    }
    if      (!strcmp(cmd, "info"))      cmd_info(dev);
    else if (!strcmp(cmd, "rates"))     cmd_rates(dev);
    else if (!strcmp(cmd, "ranges"))    cmd_ranges(dev);
    else if (!strcmp(cmd, "check"))     cmd_check(dev);
    else if (!strcmp(cmd, "bench"))     cmd_bench(dev, optind < argc ? atof(argv[optind]) : 5.0);
    else if (!strcmp(cmd, "clock"))     cmd_clock(dev);
    else if (!strcmp(cmd, "levels"))    cmd_levels(dev, optind < argc ? atoi(argv[optind]) : 100);
    else if (!strcmp(cmd, "freq"))      cmd_freq(dev);
    else if (!strcmp(cmd, "adc_align")) check(ts_adc_align(dev, 1), "adc_align");
    else if (!strcmp(cmd, "cal"))       cmd_cal(dev, device, optind < argc ? argv[optind] : NULL);
    else if (!strcmp(cmd, "reg"))       cmd_reg(dev, argc - optind, argv + optind);
    else if (!strcmp(cmd, "adc_reg") && argc - optind >= 2)
        check(ts_adc_reg_write(dev, strtoul(argv[optind], NULL, 0), strtoul(argv[optind + 1], NULL, 0)), "adc_reg");
    else {
        ts_close(dev);
        help();
    }
    ts_close(dev);
    return 0;
}
