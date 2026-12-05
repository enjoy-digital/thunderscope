/* SPDX-License-Identifier: BSD-2-Clause
 *
 * libthunderscope tests, on the simulated device.
 *
 * Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "thunderscope.h"

static int failures;

#define CHECK(cond) do { \
    if (!(cond)) { \
        printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        failures++; \
    } \
} while (0)

#define RUN(test) do { \
    int before = failures; \
    test(); \
    printf("%-28s %s\n", #test, failures == before ? "ok" : "FAILED"); \
} while (0)

static void enable_channels(struct ts_dev *dev, int count)
{
    int i;
    for (i = 0; i < TS_CHANNELS; i++) {
        struct ts_channel c;
        ts_channel_get(dev, i, &c, NULL);
        c.enable = i < count;
        CHECK(ts_channel_set(dev, i, &c) == TS_OK);
    }
}

static void test_info(void)
{
    struct ts_dev *dev = NULL;
    struct ts_info info;
    double rates[64], ranges[64];
    int n, i;
    CHECK(ts_open("sim", &dev) == TS_OK);
    CHECK(ts_get_info(dev, &info) == TS_OK);
    CHECK(!strcmp(info.backend, "sim"));
    CHECK(strstr(info.ident, "Thunderscope") != NULL);
    n = ts_samplerates(dev, 1, TS_MODE_SAMPLE, rates, 64);
    CHECK(n > 10 && rates[0] == 1e9);
    for (i = 1; i < n; i++)
        CHECK(rates[i] < rates[i - 1]);
    n = ts_samplerates(dev, 4, TS_MODE_PEAK, rates, 64);
    CHECK(n > 10 && rates[0] == 125e6);
    n = ts_samplerates(dev, 2, TS_MODE_HIRES, rates, 64);
    CHECK(n > 10 && rates[0] == 125e6 && rates[1] == 62.5e6);
    n = ts_ranges(dev, ranges, 64);
    CHECK(n > 20);
    for (i = 1; i < n; i++)
        CHECK(ranges[i] > ranges[i - 1]);
    CHECK(ranges[0] < 0.02 && ranges[n - 1] > 5);
    ts_close(dev);
    CHECK(ts_open("sim:bogus=1", &dev) == TS_ERR_ARG);
    CHECK(ts_open("/dev/does-not-exist", &dev) == TS_ERR_NODEV);
}

static void test_ramp(void)
{
    static uint8_t buf[1 << 16];
    struct ts_dev *dev = NULL;
    struct ts_capture_info info;
    int channels, i;
    CHECK(ts_open("sim", &dev) == TS_OK);
    for (channels = 1; channels <= 4; channels *= 2) {
        struct ts_config config = {.samplerate = 1e9 / channels / 3, .source = TS_SOURCE_RAMP, .samples = 8000};
        int64_t n;
        enable_channels(dev, channels);
        n = ts_acquire(dev, &config, buf, sizeof(buf), &info, NULL, 1000);
        CHECK(n == 8000);
        CHECK(info.channels == channels && info.frame_bytes == channels && info.decimation == 3);
        for (i = 0; i < 8000 * channels; i++) {
            if (buf[i] != (uint8_t)((i / channels) * 3 * channels + i % channels)) {
                CHECK(!"ramp mismatch");
                break;
            }
        }
    }
    /* Continuous, in several reads of odd sizes. */
    {
        struct ts_config config = {.samplerate = 250e6, .source = TS_SOURCE_COUNTER};
        uint64_t expected = 0;
        size_t total = 0;
        int ret, loop;
        enable_channels(dev, 1);
        CHECK(ts_capture_start(dev, &config) == TS_OK);
        CHECK(ts_capture_start(dev, &config) == TS_ERR_STATE);
        for (loop = 0; loop < 20; loop++) {
            ret = ts_capture_read(dev, buf, 1000 + 7 * loop, 100);
            CHECK(ret > 0);
            for (i = 0; i < ret; i++, total++) {
                /* Decimation 4: bytes 0, 4 of each 64-bit counter word. */
                uint64_t w = total * 4;
                uint8_t  e = (uint8_t)((w / 8) >> (8 * (w % 8)));
                if (buf[i] != e)
                    expected++;
            }
        }
        CHECK(expected == 0);
        CHECK(ts_capture_stop(dev) == TS_OK);
        CHECK(ts_capture_read(dev, buf, 16, 0) == TS_ERR_STATE);
    }
    ts_close(dev);
}

static void test_trigger(void)
{
    static int8_t buf[4 * 4096];
    static float volts[4096];
    struct ts_dev *dev = NULL;
    struct ts_capture_info info;
    struct ts_status status;
    int channels, type;
    int64_t n;
    CHECK(ts_open("sim:signal=sine,freq=1e6,amp=0.3,noise=0.001", &dev) == TS_OK);
    for (channels = 1; channels <= 4; channels *= 2) {
        enable_channels(dev, channels);
        for (type = TS_TRIGGER_RISING; type <= TS_TRIGGER_FALLING; type++) {
            struct ts_config config = {
                .samplerate = 125e6, .samples = 4096, .pretrigger = 1000,
                .trigger = {.mode = TS_TRIGGER_NORMAL, .type = type, .channel = channels - 1, .level = 0.1},
            };
            int slot = channels - 1;
            n = ts_acquire(dev, &config, buf, sizeof(buf), &info, &status, 2000);
            CHECK(n == 4096);
            CHECK(status.triggered && !status.forced);
            CHECK(status.trigger_frame == 1000);
            CHECK(ts_to_volts(dev, &info, buf, 4096, slot, volts) == TS_OK);
            /* The signal crosses the level at the trigger frame. */
            if (type == TS_TRIGGER_RISING) {
                CHECK(volts[1000] >= 0.1 - 0.01 && volts[999] < 0.1 + 0.01);
                CHECK(volts[1000 - 10] < volts[1000 + 10]);
            } else {
                CHECK(volts[1000] <= 0.1 + 0.01 && volts[999] > 0.1 - 0.01);
                CHECK(volts[1000 - 10] > volts[1000 + 10]);
            }
        }
    }
    enable_channels(dev, 1);
    /* Normal mode, level never reached: nothing. */
    {
        struct ts_config config = {.samplerate = 125e6, .samples = 1024,
            .trigger = {.mode = TS_TRIGGER_NORMAL, .type = TS_TRIGGER_RISING, .level = 0.45}};
        n = ts_acquire(dev, &config, buf, sizeof(buf), &info, &status, 100);
        CHECK(n == 0);
        CHECK(!status.triggered);
    }
    /* Auto mode: forced. */
    {
        struct ts_config config = {.samplerate = 125e6, .samples = 1024, .pretrigger = 100,
            .trigger = {.mode = TS_TRIGGER_AUTO, .type = TS_TRIGGER_RISING, .level = 0.45, .auto_timeout_ms = 20}};
        n = ts_acquire(dev, &config, buf, sizeof(buf), &info, &status, 1000);
        CHECK(n == 1024);
        CHECK(status.triggered && status.forced);
    }
    /* Window. */
    {
        struct ts_config config = {.samplerate = 125e6, .samples = 1024, .pretrigger = 100,
            .trigger = {.mode = TS_TRIGGER_NORMAL, .type = TS_TRIGGER_EXIT, .level = -0.2, .level2 = 0.2}};
        n = ts_acquire(dev, &config, buf, sizeof(buf), &info, &status, 1000);
        CHECK(n == 1024);
        CHECK(ts_to_volts(dev, &info, buf, 1024, 0, volts) == TS_OK);
        CHECK(fabs(volts[100]) >= 0.2 - 0.01 && fabs(volts[99]) < 0.2 + 0.01);
    }
    /* Invalid: trigger on a disabled channel, pre-trigger larger than the capture. */
    {
        struct ts_config config = {.samplerate = 125e6, .samples = 1024,
            .trigger = {.mode = TS_TRIGGER_NORMAL, .channel = 2}};
        CHECK(ts_capture_start(dev, &config) == TS_ERR_ARG);
        config.trigger.channel = 0;
        config.pretrigger      = 2000;
        CHECK(ts_capture_start(dev, &config) == TS_ERR_ARG);
    }
    ts_close(dev);
}

static void test_modes(void)
{
    static int8_t buf[8 * 2048];
    static float volts[2 * 2048];
    struct ts_dev *dev = NULL;
    struct ts_capture_info info;
    int64_t n;
    int i;
    CHECK(ts_open("sim:signal=sine,freq=1e6,amp=0.3,noise=0", &dev) == TS_OK);
    enable_channels(dev, 2);
    {
        /* Peak: 1MHz sine at 500kS/s: each frame sees the whole swing. */
        struct ts_config config = {.samplerate = 500e3, .mode = TS_MODE_PEAK, .samples = 2048};
        n = ts_acquire(dev, &config, buf, sizeof(buf), &info, NULL, 1000);
        CHECK(n == 2048);
        CHECK(info.frame_bytes == 4 && info.mode == TS_MODE_PEAK);
        CHECK(info.decimation % 4 == 0);
        CHECK(ts_to_volts(dev, &info, buf, 2048, 0, volts) == TS_OK);
        for (i = 0; i < 2048; i++) {
            if (!(volts[2 * i] < -0.25 && volts[2 * i + 1] > 0.25)) {
                CHECK(!"peak");
                break;
            }
        }
    }
    {
        /* High resolution: averages to ~0. */
        struct ts_config config = {.samplerate = 500e3, .mode = TS_MODE_HIRES, .samples = 2048};
        n = ts_acquire(dev, &config, buf, sizeof(buf), &info, NULL, 1000);
        CHECK(n == 2048);
        CHECK(info.frame_bytes == 4 && (info.decimation & (info.decimation - 1)) == 0);
        CHECK(ts_to_volts(dev, &info, buf, 2048, 0, volts) == TS_OK);
        for (i = 0; i < 2048; i++) {
            if (fabs(volts[i]) > 0.08) {
                CHECK(!"hires");
                break;
            }
        }
    }
    ts_close(dev);
}

static double mean_volts(struct ts_dev *dev)
{
    static int8_t buf[4096];
    static float volts[4096];
    struct ts_config config = {.samplerate = 10e6, .samples = 4096};
    struct ts_capture_info info;
    double sum = 0;
    int i;
    if (ts_acquire(dev, &config, buf, sizeof(buf), &info, NULL, 1000) != 4096)
        return NAN;
    ts_to_volts(dev, &info, buf, 4096, 0, volts);
    for (i = 0; i < 4096; i++)
        sum += volts[i];
    return sum / 4096;
}

static void test_volts(void)
{
    static const double ranges[] = {0.05, 0.2, 1.0, 5.0};
    struct ts_dev *dev = NULL;
    struct ts_channel c;
    struct ts_channel_info ci;
    int i;
    CHECK(ts_open("sim:signal=dc,dc=0.02,noise=0.0005", &dev) == TS_OK);
    for (i = 0; i < 4; i++) {
        ts_channel_get(dev, 0, &c, NULL);
        c.range  = ranges[i];
        c.offset = 0;
        CHECK(ts_channel_set(dev, 0, &c) == TS_OK);
        ts_channel_get(dev, 0, NULL, &ci);
        CHECK(ci.range >= ranges[i] * 0.999 && ci.range < ranges[i] * 1.3);
        CHECK(fabs(mean_volts(dev) - 0.02) < 1.5 * ci.volts_per_lsb);
        /* With an offset: same voltage, centered. */
        c.offset = 0.02;
        CHECK(ts_channel_set(dev, 0, &c) == TS_OK);
        ts_channel_get(dev, 0, NULL, &ci);
        CHECK(fabs(mean_volts(dev) - 0.02) < 1.5 * ci.volts_per_lsb);
        CHECK(fabs(ci.volts_offset - 0.02) < 0.0006 * ci.attenuation);
    }
    /* 10X probe: 10 times the voltage. */
    c.range  = 2.0;
    c.offset = 0;
    c.probe  = 10;
    CHECK(ts_channel_set(dev, 0, &c) == TS_OK);
    ts_channel_get(dev, 0, NULL, &ci);
    CHECK(fabs(mean_volts(dev) - 0.2) < 1.5 * ci.volts_per_lsb);
    c.bandwidth_mhz = 123;
    CHECK(ts_channel_set(dev, 0, &c) == TS_ERR_ARG);
    ts_close(dev);
}

static void test_calibration(void)
{
    static const double ranges[] = {0.02, 0.1, 0.5, 2.0, 8.0};
    struct ts_dev *dev = NULL;
    struct ts_channel c;
    struct ts_channel_info ci;
    double worst_before = 0, worst_after = 0;
    int i, pass;
    /* 0V on the inputs, frontend with offset errors. */
    CHECK(ts_open("sim:signal=dc,noise=0.0002,errors=1", &dev) == TS_OK);
    for (pass = 0; pass < 2; pass++) {
        for (i = 0; i < 5; i++) {
            double err;
            ts_channel_get(dev, 0, &c, NULL);
            c.range = ranges[i];
            CHECK(ts_channel_set(dev, 0, &c) == TS_OK);
            ts_channel_get(dev, 0, NULL, &ci);
            err = fabs(mean_volts(dev)) / ci.volts_per_lsb;
            if (pass == 0 && err > worst_before)
                worst_before = err;
            if (pass == 1 && err > worst_after)
                worst_after = err;
        }
        if (pass == 0) {
            CHECK(ts_calibrate(dev, 0) == TS_OK);
            CHECK(ts_calibration_save(dev, "/tmp/thunderscope-test-cal.txt") == TS_OK);
        }
    }
    CHECK(worst_before > 5);
    CHECK(worst_after  < 1.0);
    ts_close(dev);
    /* Calibration file reloaded on another instance. */
    CHECK(ts_open("sim:signal=dc,noise=0.0002,errors=1", &dev) == TS_OK);
    CHECK(ts_calibration_load(dev, "/tmp/thunderscope-test-cal.txt") == TS_OK);
    ts_channel_get(dev, 0, &c, NULL);
    c.range = 0.1;
    CHECK(ts_channel_set(dev, 0, &c) == TS_OK);
    ts_channel_get(dev, 0, NULL, &ci);
    CHECK(fabs(mean_volts(dev)) / ci.volts_per_lsb < 1.0);
    ts_close(dev);
    remove("/tmp/thunderscope-test-cal.txt");
}

int main(void)
{
    RUN(test_info);
    RUN(test_ramp);
    RUN(test_trigger);
    RUN(test_modes);
    RUN(test_volts);
    RUN(test_calibration);
    printf("%s\n", failures ? "FAILED" : "All tests passed.");
    return failures ? 1 : 0;
}
