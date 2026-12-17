/* SPDX-License-Identifier: BSD-2-Clause
 *
 * libthunderscope: device independent part (configuration, capture positioning, conversions).
 *
 * This file is part of Thunderscope-LiteX project.
 *
 * Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <unistd.h>
#include <sys/stat.h>

#include "ts_priv.h"

/* Helpers ---------------------------------------------------------------------------------------*/

int64_t ts_time_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

const char *ts_strerror(int err)
{
    switch (err) {
    case TS_OK:           return "ok";
    case TS_ERR_IO:       return "device access failed";
    case TS_ERR_ARG:      return "invalid argument";
    case TS_ERR_STATE:    return "invalid state";
    case TS_ERR_OVERFLOW: return "overflow (host too slow)";
    case TS_ERR_EOF:      return "capture complete";
    case TS_ERR_NODEV:    return "no device";
    case TS_ERR_UNSUP:    return "not supported";
    case TS_ERR_ALIGN:    return "ADC lanes alignment failed";
    default:              return "unknown error";
    }
}

static int clampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

/* Frontend model --------------------------------------------------------------------------------*/

double ts_frontend_gain_db(int attenuation, int preamp_db, int ladder_db)
{
    return -20.0 * log10((double)attenuation) + preamp_db - ladder_db + TS_PGA_OUTPUT_DB;
}

/* Full-scale (V peak-to-peak) at the scope input. */
static double frontend_range(const struct ts_cal *cal, int attenuation, int preamp_db, int ladder_db)
{
    double gain = pow(10.0, ts_frontend_gain_db(attenuation, preamp_db, ladder_db) / 20.0) * cal->gain;
    return (TS_ADC_FS_VPP / TS_ADC_GAIN) / gain;
}

void ts_cal_default(struct ts_cal *cal, double dac_lsb)
{
    int a, p, l;
    memset(cal, 0, sizeof(*cal));
    cal->gain = 1.0;
    for (a = 0; a < 2; a++) {
        for (p = 0; p < 2; p++) {
            for (l = 0; l < 11; l++) {
                cal->dac_zero[a][p][l] = 2048.0;
                cal->dac_gain[a][p][l] = dac_lsb / (frontend_range(cal, 1, p ? 30 : 10, 2 * l) / 256.0);
            }
        }
    }
}

static void update_stream_channels(struct ts_dev *dev)
{
    int i, n = 0, enabled[TS_CHANNELS];
    for (i = 0; i < TS_CHANNELS; i++)
        if (dev->chan[i].enable)
            enabled[n++] = i;
    for (i = 0; i < TS_CHANNELS; i++)
        dev->channel_map[i] = i;
    if (n <= 1) {
        dev->stream_channels = 1;
        dev->channel_map[0]  = n ? enabled[0] : 0;
    } else if (n == 2) {
        dev->stream_channels = 2;
        dev->channel_map[0]  = enabled[0];
        dev->channel_map[1]  = enabled[1];
    } else {
        dev->stream_channels = 4;
    }
}

/* Computes the conversion of a channel from its hardware settings. */
static void update_channel_info(struct ts_dev *dev, int channel)
{
    struct ts_channel      *c    = &dev->chan[channel];
    struct ts_channel_info *info = &dev->chan_info[channel];
    struct ts_cal          *cal  = &dev->cal[channel];
    double probe = c->probe > 0 ? c->probe : 1.0;
    int a = info->attenuation != 1, p = info->preamp_db == 30, l = info->ladder_db / 2;

    info->range         = frontend_range(cal, info->attenuation, info->preamp_db, info->ladder_db) * probe;
    info->volts_per_lsb = info->range / 256.0;
    /* With 0V on the input: code = dac_gain * (dac - dac_zero). */
    info->volts_offset  = -cal->dac_gain[a][p][l] * (info->dac - cal->dac_zero[a][p][l]) * info->volts_per_lsb;
}

int ts_channel_set_raw(struct ts_dev *dev, int channel, int attenuation, int preamp_db, int ladder_db, int dac)
{
    struct ts_channel_info *info;
    if (channel < 0 || channel >= TS_CHANNELS)
        return TS_ERR_ARG;
    if (dev->running)
        return TS_ERR_STATE;
    info = &dev->chan_info[channel];
    info->attenuation = attenuation;
    info->preamp_db   = preamp_db;
    info->ladder_db   = ladder_db;
    info->dac         = clampi(dac, 0, 4095);
    update_channel_info(dev, channel);
    update_stream_channels(dev);
    return dev->backend->apply_channels(dev);
}

int ts_channel_set(struct ts_dev *dev, int channel, const struct ts_channel *config)
{
    static const int bandwidths[] = {0, 20, 100, 200, 350, 650, 750};
    struct ts_channel_info *info;
    struct ts_cal *cal;
    double probe, want, best = 0, largest = 0;
    int att, pre, lad, i, ok = 0;
    int best_set[3] = {1, 10, 20}, largest_set[3] = {1, 10, 20};

    if (!dev || !config || channel < 0 || channel >= TS_CHANNELS)
        return TS_ERR_ARG;
    if (dev->running)
        return TS_ERR_STATE;
    for (i = 0; i < (int)(sizeof(bandwidths) / sizeof(bandwidths[0])); i++)
        ok |= (config->bandwidth_mhz == bandwidths[i]);
    if (!ok || config->range < 0)
        return TS_ERR_ARG;

    dev->chan[channel] = *config;
    info  = &dev->chan_info[channel];
    cal   = &dev->cal[channel];
    probe = config->probe > 0 ? config->probe : 1.0;
    dev->chan[channel].probe = probe;

    /* Range: smallest full-scale covering the request (1X attenuation preferred). */
    want = (config->range > 0 ? config->range : 1.0) / probe;
    for (att = 1; att <= dev->attenuation && best == 0; att *= dev->attenuation) {
        for (pre = 30; pre >= 10; pre -= 20) {
            for (lad = 0; lad <= 20; lad += 2) {
                double fs = frontend_range(cal, att, pre, lad);
                if (fs >= want * (1 - 1e-6) && (best == 0 || fs < best * (1 - 1e-6))) {
                    best = fs;
                    best_set[0] = att; best_set[1] = pre; best_set[2] = lad;
                }
                if (fs > largest) {
                    largest = fs;
                    largest_set[0] = att; largest_set[1] = pre; largest_set[2] = lad;
                }
            }
        }
    }
    if (best == 0)
        memcpy(best_set, largest_set, sizeof(best_set));
    info->attenuation = best_set[0];
    info->preamp_db   = best_set[1];
    info->ladder_db   = best_set[2];

    /* Offset: DAC code centering `offset` (clamped to the DAC range). */
    {
        int a = info->attenuation != 1, p = info->preamp_db == 30, l = info->ladder_db / 2;
        double vlsb = frontend_range(cal, info->attenuation, info->preamp_db, info->ladder_db) * probe / 256.0;
        info->dac = clampi((int)lround(cal->dac_zero[a][p][l] - config->offset / (cal->dac_gain[a][p][l] * vlsb)), 0, 4095);
    }

    update_channel_info(dev, channel);
    update_stream_channels(dev);
    return dev->backend->apply_channels(dev);
}

int ts_channel_get(struct ts_dev *dev, int channel, struct ts_channel *config, struct ts_channel_info *info)
{
    if (!dev || channel < 0 || channel >= TS_CHANNELS)
        return TS_ERR_ARG;
    if (config)
        *config = dev->chan[channel];
    if (info)
        *info = dev->chan_info[channel];
    return TS_OK;
}

static int cmp_double(const void *a, const void *b)
{
    double d = *(const double *)a - *(const double *)b;
    return d < 0 ? -1 : (d > 0 ? 1 : 0);
}

int ts_ranges(struct ts_dev *dev, double *ranges, int max)
{
    double all[44];
    int att, pre, lad, n = 0, count = 0, i;
    for (att = 1; att <= dev->attenuation; att *= dev->attenuation)
        for (pre = 10; pre <= 30; pre += 20)
            for (lad = 0; lad <= 20; lad += 2)
                all[n++] = frontend_range(&dev->cal[0], att, pre, lad);
    qsort(all, n, sizeof(double), cmp_double);
    for (i = 0; i < n; i++) {
        if (i && all[i] < all[i - 1] * 1.01)
            continue;
        if (count < max)
            ranges[count] = all[i];
        count++;
    }
    return count < max ? count : max;
}

/* Sample rates ----------------------------------------------------------------------------------*/

static int stream_channels_for(int channels)
{
    return channels <= 1 ? 1 : (channels == 2 ? 2 : 4);
}

/* Decimation the closest to the requested rate, with the constraints of the mode. */
static uint32_t decimation_for(int stream_channels, int mode, double samplerate)
{
    double   base = TS_ADC_RATE / stream_channels;
    uint32_t F    = 8 / stream_channels;
    double   n    = samplerate > 0 ? base / samplerate : 1;
    uint32_t d;
    if (n < 1)
        n = 1;
    if (n > TS_MAX_DECIMATION)
        n = TS_MAX_DECIMATION;
    if (mode == TS_MODE_PEAK) {
        d = (uint32_t)lround(n / F) * F;
        if (d < F)
            d = F;
        if (d > TS_MAX_DECIMATION)
            d -= F;
    } else if (mode == TS_MODE_HIRES) {
        int k = (int)lround(log2(n));
        if ((1u << k) < F)
            k = (int)log2(F);
        if (k > 23)
            k = 23;
        d = 1u << k;
    } else {
        d = (uint32_t)lround(n);
    }
    return d;
}

int ts_samplerates(struct ts_dev *dev, int channels, int mode, double *rates, int max)
{
    static const uint32_t steps[] = {1, 2, 4, 5};
    int      sc   = stream_channels_for(channels);
    double   base = TS_ADC_RATE / sc;
    uint32_t F    = 8 / sc, mult, d;
    int      count = 0, i;
    (void)dev;
    if (mode == TS_MODE_HIRES) {
        for (d = F; d <= (1u << 23) && count < max; d *= 2)
            rates[count++] = base / d;
        return count;
    }
    for (mult = 1; mult <= 1000000 && count < max; mult *= 10) {
        for (i = 0; i < 4 && count < max; i++) {
            d = steps[i] * mult * (mode == TS_MODE_PEAK ? F : 1);
            if (d > TS_MAX_DECIMATION)
                break;
            rates[count++] = base / d;
        }
    }
    return count;
}

/* Device ----------------------------------------------------------------------------------------*/

int ts_open(const char *path, struct ts_dev **pdev)
{
    struct ts_dev *dev;
    const char *args;
    struct ts_info info;
    int ret, i;

    if (!pdev)
        return TS_ERR_ARG;
    if (!path || !*path)
        path = getenv("THUNDERSCOPE_DEVICE");
    if (!path || !*path)
        path = "pcie:/dev/litepcie0";

    dev = calloc(1, sizeof(*dev));
    if (!dev)
        return TS_ERR_IO;
    if (!strncmp(path, "sim", 3) && (path[3] == 0 || path[3] == ':')) {
        dev->backend = &ts_backend_sim;
        args = path[3] ? path + 4 : "";
    } else {
        /* "bridge[:host[:port]]" is handled by the same backend (CSRs through a litex_server). */
        dev->backend = &ts_backend_pcie;
        args = !strncmp(path, "pcie:", 5) ? path + 5 : path;
    }
    for (i = 0; i < TS_CHANNELS; i++) {
        dev->chan[i].range = 1.0;
        dev->chan[i].probe = 1.0;
        dev->chan_info[i].attenuation = 1;
        dev->chan_info[i].preamp_db   = 10;
        dev->chan_info[i].ladder_db   = 20;
        dev->chan_info[i].dac         = 2048;
    }
    dev->chan[0].enable = 1;
    dev->capture_depth_words = 8192;
    dev->attenuation         = 10;
    dev->dac_lsb             = 0.5e-3;

    ret = dev->backend->open(dev, args);
    if (ret < 0) {
        free(dev);
        return ret;
    }
    for (i = 0; i < TS_CHANNELS; i++)
        ts_cal_default(&dev->cal[i], dev->dac_lsb);
    if (dev->backend->get_info(dev, &info) == TS_OK)
        dev->dna = info.dna;
    if (dev->backend != &ts_backend_sim)
        ts_calibration_load(dev, NULL); /* Optional (the simulated device only loads explicit files). */

    /* Default configuration: channel 1, 1V full-scale, DC. */
    for (i = 0; i < TS_CHANNELS; i++) {
        struct ts_channel c = dev->chan[i];
        ret = ts_channel_set(dev, i, &c);
        if (ret < 0) {
            dev->backend->close(dev);
            free(dev);
            return ret;
        }
    }
    *pdev = dev;
    return TS_OK;
}

void ts_close(struct ts_dev *dev)
{
    if (!dev)
        return;
    if (dev->running)
        ts_capture_stop(dev);
    dev->backend->close(dev);
    free(dev);
}

int ts_get_info(struct ts_dev *dev, struct ts_info *info)
{
    int ret;
    if (!dev || !info)
        return TS_ERR_ARG;
    memset(info, 0, sizeof(*info));
    ret = dev->backend->get_info(dev, info);
    snprintf(info->backend, sizeof(info->backend), "%s", dev->backend->name);
    info->adc_rate      = TS_ADC_RATE;
    info->capture_depth = dev->capture_depth_words * TS_WORD_BYTES;
    return ret;
}

int ts_reg_read(struct ts_dev *dev, uint32_t addr, uint32_t *value)
{
    return dev->backend->reg_read ? dev->backend->reg_read(dev, addr, value) : TS_ERR_UNSUP;
}

int ts_reg_write(struct ts_dev *dev, uint32_t addr, uint32_t value)
{
    return dev->backend->reg_write ? dev->backend->reg_write(dev, addr, value) : TS_ERR_UNSUP;
}

int ts_adc_align(struct ts_dev *dev, int verbose)
{
    if (dev->running)
        return TS_ERR_STATE;
    return dev->backend->adc_align ? dev->backend->adc_align(dev, verbose) : TS_ERR_UNSUP;
}

int ts_adc_measure_rate(struct ts_dev *dev, double *rate)
{
    return dev->backend->measure_rate ? dev->backend->measure_rate(dev, rate) : TS_ERR_UNSUP;
}

int ts_adc_reg_write(struct ts_dev *dev, uint8_t reg, uint16_t value)
{
    return dev->backend->adc_reg_write ? dev->backend->adc_reg_write(dev, reg, value) : TS_ERR_UNSUP;
}

int ts_ranges_stats(struct ts_dev *dev, int8_t min[TS_CHANNELS], int8_t max[TS_CHANNELS], int duration_ms)
{
    return dev->backend->ranges_stats ? dev->backend->ranges_stats(dev, min, max, duration_ms) : TS_ERR_UNSUP;
}

/* Capture ---------------------------------------------------------------------------------------*/

static int volts_to_code(const struct ts_channel_info *info, double volts)
{
    return clampi((int)lround((volts - info->volts_offset) / info->volts_per_lsb), -128, 127);
}

int ts_capture_start(struct ts_dev *dev, const struct ts_config *config)
{
    struct ts_hw_config    *hw   = &dev->hw;
    struct ts_capture_info *info = &dev->info;
    const struct ts_trigger *trig;
    uint32_t max_pre_words;
    int i, ret;

    if (!dev || !config)
        return TS_ERR_ARG;
    if (dev->running)
        return TS_ERR_STATE;
    if (config->mode < TS_MODE_SAMPLE || config->mode > TS_MODE_HIRES ||
        config->source < TS_SOURCE_ADC || config->source > TS_SOURCE_COUNTER)
        return TS_ERR_ARG;
    if (config->samples && config->pretrigger >= config->samples)
        return TS_ERR_ARG;
    trig = &config->trigger;

    update_stream_channels(dev);
    memset(hw,   0, sizeof(*hw));
    memset(info, 0, sizeof(*info));

    /* Format. */
    info->channels    = dev->stream_channels;
    info->mode        = config->mode;
    info->frame_bytes = dev->stream_channels * (config->mode == TS_MODE_SAMPLE ? 1 : 2);
    info->decimation  = decimation_for(dev->stream_channels, config->mode, config->samplerate);
    info->samplerate  = TS_ADC_RATE / dev->stream_channels / info->decimation;
    info->samples     = config->samples;
    info->pretrigger  = trig->mode == TS_TRIGGER_OFF ? 0 : config->pretrigger;
    for (i = 0; i < TS_CHANNELS; i++)
        info->channel_map[i] = dev->channel_map[i];

    hw->source      = config->source;
    hw->sh          = dev->stream_channels == 1 ? 0 : (dev->stream_channels == 2 ? 1 : 2);
    hw->mode        = config->mode;
    hw->decimation  = info->decimation;
    hw->hires_shift = (int)lround(log2(info->decimation));

    /* Trigger. */
    if (trig->mode != TS_TRIGGER_OFF) {
        const struct ts_channel_info *ci;
        double hyst;
        int slot = -1;
        if (trig->channel < 0 || trig->channel >= TS_CHANNELS || !dev->chan[trig->channel].enable)
            return TS_ERR_ARG;
        for (i = 0; i < dev->stream_channels; i++)
            if (dev->channel_map[i] == trig->channel)
                slot = i;
        if (slot < 0)
            return TS_ERR_ARG;
        ci   = &dev->chan_info[trig->channel];
        hyst = trig->hysteresis > 0 ? trig->hysteresis : 0.02 * ci->range;
        hw->trigger_enable  = 1;
        hw->trigger_type    = trig->type;
        hw->trigger_channel = slot;
        switch (trig->type) {
        case TS_TRIGGER_RISING:
            hw->trigger_hi = volts_to_code(ci, trig->level);
            hw->trigger_lo = volts_to_code(ci, trig->level - hyst);
            if (hw->trigger_lo >= hw->trigger_hi)
                hw->trigger_lo = hw->trigger_hi - 1;
            break;
        case TS_TRIGGER_FALLING:
            hw->trigger_lo = volts_to_code(ci, trig->level);
            hw->trigger_hi = volts_to_code(ci, trig->level + hyst);
            if (hw->trigger_hi <= hw->trigger_lo)
                hw->trigger_hi = hw->trigger_lo + 1;
            break;
        case TS_TRIGGER_BOTH:
            hw->trigger_lo = volts_to_code(ci, trig->level - hyst / 2);
            hw->trigger_hi = volts_to_code(ci, trig->level + hyst / 2);
            if (hw->trigger_hi <= hw->trigger_lo)
                hw->trigger_hi = hw->trigger_lo + 1;
            break;
        case TS_TRIGGER_ENTER:
        case TS_TRIGGER_EXIT:
            hw->trigger_lo = volts_to_code(ci, trig->level);
            hw->trigger_hi = volts_to_code(ci, trig->level2);
            if (hw->trigger_hi <= hw->trigger_lo)
                return TS_ERR_ARG;
            break;
        default:
            return TS_ERR_ARG;
        }
        hw->trigger_lo = clampi(hw->trigger_lo, -128, 127);
        hw->trigger_hi = clampi(hw->trigger_hi, -127, 127);

        /* Pre-trigger (words), limited by the capture FIFO. */
        max_pre_words = dev->capture_depth_words - 64;
        hw->pre_words = (uint32_t)((info->pretrigger * info->frame_bytes + TS_WORD_BYTES - 1) / TS_WORD_BYTES);
        if (hw->pre_words > max_pre_words) {
            hw->pre_words    = max_pre_words;
            info->pretrigger = (uint64_t)max_pre_words * TS_WORD_BYTES / info->frame_bytes;
        }
    }

    /* Length: the stream of the gateware starts up to 2 words before the first frame. */
    if (config->samples) {
        uint64_t words = (config->samples * info->frame_bytes) / TS_WORD_BYTES + 3;
        if (words > 0xffffffffull)
            return TS_ERR_ARG;
        hw->limit_words = (uint32_t)words;
    }

    dev->config           = *config;
    dev->positioned       = (trig->mode == TS_TRIGGER_OFF);
    dev->skip             = 0;
    dev->remaining        = config->samples * info->frame_bytes;
    dev->bytes_read       = 0;
    dev->trigger_frame    = 0;
    dev->trigger_fraction = 0;
    dev->forced           = 0;
    dev->carry_len        = 0;
    dev->start_ms         = ts_time_ms();

    ret = dev->backend->start(dev);
    if (ret < 0)
        return ret;
    dev->running = true;
    return TS_OK;
}

int ts_capture_get_info(struct ts_dev *dev, struct ts_capture_info *info)
{
    if (!dev || !info)
        return TS_ERR_ARG;
    *info = dev->info;
    return TS_OK;
}

/* Once triggered: locates the first frame to deliver in the stream of the gateware. */
/* Time to record the pre-trigger part: no trigger before. */
static int64_t pretrigger_ms(const struct ts_dev *dev)
{
    if (dev->config.trigger.mode == TS_TRIGGER_OFF || dev->info.samplerate <= 0)
        return 0;
    return (int64_t)ceil(dev->info.pretrigger * 1000.0 / dev->info.samplerate);
}

static void capture_position(struct ts_dev *dev, const struct ts_hw_status *st)
{
    uint64_t fb        = dev->info.frame_bytes;
    uint64_t trig_byte = (uint64_t)st->pre_words * TS_WORD_BYTES + st->trigger_offset;
    uint64_t pre       = trig_byte / fb;
    if (pre > dev->info.pretrigger)
        pre = dev->info.pretrigger;
    dev->skip             = trig_byte - pre * fb;
    dev->trigger_frame    = pre;
    dev->trigger_fraction = st->forced ? 0 : (double)st->trigger_phase / dev->info.decimation;
    dev->forced           = st->forced;
    dev->positioned       = true;
}

int ts_capture_read(struct ts_dev *dev, void *buf, size_t len, int timeout_ms)
{
    struct ts_hw_status st;
    uint8_t *out = buf;
    int64_t deadline = ts_time_ms() + timeout_ms;
    size_t fb, got;
    int ret;

    if (!dev || !buf)
        return TS_ERR_ARG;
    if (!dev->running)
        return TS_ERR_STATE;
    fb = dev->info.frame_bytes;
    if (len > (1u << 30))
        len = 1u << 30;
    len -= len % fb;
    if (len == 0)
        return TS_ERR_ARG;

    for (;;) {
        /* Wait for the trigger. */
        if (!dev->positioned) {
            ret = dev->backend->status(dev, &st);
            if (ret < 0)
                return ret;
            if (st.overflow)
                return TS_ERR_OVERFLOW;
            if (st.triggered) {
                capture_position(dev, &st);
            } else {
                int64_t now = ts_time_ms();
                if (dev->config.trigger.mode == TS_TRIGGER_AUTO) {
                    int auto_ms = dev->config.trigger.auto_timeout_ms > 0 ? dev->config.trigger.auto_timeout_ms : 100;
                    if (now - dev->start_ms >= auto_ms + pretrigger_ms(dev))
                        dev->backend->force(dev);
                }
                if (now >= deadline)
                    return 0;
                usleep(500);
                continue;
            }
        }
        if (dev->config.samples && dev->remaining == 0)
            return TS_ERR_EOF;

        /* Drop the bytes before the first frame. */
        while (dev->skip) {
            size_t n = dev->skip < len ? dev->skip : len;
            ret = dev->backend->read(dev, out, n, 10);
            if (ret < 0)
                return ret;
            dev->skip -= ret;
            if (ret == 0 && ts_time_ms() >= deadline)
                return 0;
        }

        /* Read whole frames. */
        if (dev->config.samples && len > dev->remaining)
            len = dev->remaining;
        memcpy(out, dev->carry, dev->carry_len);
        got = dev->carry_len;
        dev->carry_len = 0;
        if (got < len) {
            int remaining_ms = (int)(deadline - ts_time_ms());
            ret = dev->backend->read(dev, out + got, len - got, remaining_ms > 0 ? remaining_ms : 0);
            if (ret < 0)
                return ret;
            got += ret;
        }
        dev->carry_len = got % fb;
        got -= dev->carry_len;
        memcpy(dev->carry, out + got, dev->carry_len);
        if (got) {
            dev->bytes_read += got;
            if (dev->config.samples)
                dev->remaining -= got;
            return (int)got;
        }
        if (dev->backend->status(dev, &st) == TS_OK && st.overflow)
            return TS_ERR_OVERFLOW;
        if (ts_time_ms() >= deadline)
            return 0;
    }
}

int ts_capture_status(struct ts_dev *dev, struct ts_status *status)
{
    struct ts_hw_status st;
    int ret;
    if (!dev || !status)
        return TS_ERR_ARG;
    memset(status, 0, sizeof(*status));
    if (!dev->running)
        return TS_OK;
    ret = dev->backend->status(dev, &st);
    if (ret < 0)
        return ret;
    if (!dev->positioned && st.triggered)
        capture_position(dev, &st);
    status->overflow         = st.overflow;
    status->triggered        = dev->positioned;
    status->forced           = dev->forced;
    status->trigger_frame    = dev->trigger_frame;
    status->trigger_fraction = dev->trigger_fraction;
    status->frames_read      = dev->bytes_read / dev->info.frame_bytes;
    if (dev->config.samples && dev->remaining == 0)
        status->state = TS_STATE_DONE;
    else if (st.overflow)
        status->state = TS_STATE_DONE;
    else
        status->state = dev->positioned ? TS_STATE_RUN : TS_STATE_ARMED;
    return TS_OK;
}

int ts_capture_abort(struct ts_dev *dev)
{
    if (!dev)
        return TS_ERR_ARG;
    dev->abort = 1;
    return TS_OK;
}

int ts_capture_force(struct ts_dev *dev)
{
    if (!dev)
        return TS_ERR_ARG;
    if (!dev->running)
        return TS_ERR_STATE;
    return dev->backend->force(dev);
}

int ts_capture_stop(struct ts_dev *dev)
{
    if (!dev)
        return TS_ERR_ARG;
    if (!dev->running)
        return TS_OK;
    dev->running = false;
    return dev->backend->stop(dev);
}

int64_t ts_acquire(struct ts_dev *dev, const struct ts_config *config, void *buf, size_t len,
    struct ts_capture_info *info, struct ts_status *status, int timeout_ms)
{
    uint8_t *out = buf;
    size_t total, done = 0;
    int64_t deadline;
    int ret;

    if (!dev || !config || !buf || config->samples == 0)
        return TS_ERR_ARG;
    dev->abort = 0;
    ret = ts_capture_start(dev, config);
    if (ret < 0)
        return ret;
    total = config->samples * dev->info.frame_bytes;
    if (len < total) {
        ts_capture_stop(dev);
        return TS_ERR_ARG;
    }
    if (info)
        *info = dev->info;
    deadline = ts_time_ms() + timeout_ms + pretrigger_ms(dev);
    while (done < total) {
        if (dev->abort) {
            dev->abort = 0;
            done = 0;
            break;
        }
        ret = ts_capture_read(dev, out + done, total - done, 50);
        if (ret == TS_ERR_EOF)
            break;
        if (ret < 0) {
            ts_capture_stop(dev);
            return ret;
        }
        done += ret;
        /* The timeout is for the trigger: once triggered, the capture completes. */
        if (ret == 0 && !dev->positioned && ts_time_ms() >= deadline)
            break;
        if (ret == 0 && ts_time_ms() >= deadline + 10000)
            break;
    }
    if (status)
        ts_capture_status(dev, status);
    ts_capture_stop(dev);
    return (int64_t)(done / dev->info.frame_bytes);
}

int ts_to_volts(struct ts_dev *dev, const struct ts_capture_info *info, const void *buf, size_t frames,
    int stream_channel, float *volts)
{
    const struct ts_channel_info *ci;
    const int8_t *in = buf;
    size_t i;
    if (!dev || !info || !buf || !volts || stream_channel < 0 || stream_channel >= info->channels)
        return TS_ERR_ARG;
    ci = &dev->chan_info[info->channel_map[stream_channel]];
    switch (info->mode) {
    case TS_MODE_SAMPLE:
        for (i = 0; i < frames; i++)
            volts[i] = (float)(in[i * info->frame_bytes + stream_channel] * ci->volts_per_lsb + ci->volts_offset);
        break;
    case TS_MODE_PEAK:
        for (i = 0; i < frames; i++) {
            const int8_t *p = in + i * info->frame_bytes + 2 * stream_channel;
            volts[2 * i + 0] = (float)(p[0] * ci->volts_per_lsb + ci->volts_offset);
            volts[2 * i + 1] = (float)(p[1] * ci->volts_per_lsb + ci->volts_offset);
        }
        break;
    case TS_MODE_HIRES:
        for (i = 0; i < frames; i++) {
            const uint8_t *p = (const uint8_t *)in + i * info->frame_bytes + 2 * stream_channel;
            int16_t v = (int16_t)(p[0] | (p[1] << 8));
            volts[i] = (float)(v * ci->volts_per_lsb / 256.0 + ci->volts_offset);
        }
        break;
    default:
        return TS_ERR_ARG;
    }
    return TS_OK;
}

/* Calibration -----------------------------------------------------------------------------------*/

static int calibration_path(struct ts_dev *dev, const char *path, char *out, size_t size, int create)
{
    const char *base = getenv("XDG_CONFIG_HOME");
    const char *home = getenv("HOME");
    char dir[512];
    if (path) {
        snprintf(out, size, "%s", path);
        return TS_OK;
    }
    if (base && *base)
        snprintf(dir, sizeof(dir), "%s/thunderscope", base);
    else if (home && *home)
        snprintf(dir, sizeof(dir), "%s/.config/thunderscope", home);
    else
        return TS_ERR_IO;
    if (create) {
        char parent[512];
        snprintf(parent, sizeof(parent), "%s", dir);
        *strrchr(parent, '/') = 0;
        mkdir(parent, 0755);
        mkdir(dir, 0755);
    }
    snprintf(out, size, "%s/calibration-%s-%016llx.txt", dir, dev->backend->name, (unsigned long long)dev->dna);
    return TS_OK;
}

int ts_calibration_save(struct ts_dev *dev, const char *path)
{
    char file[1024];
    FILE *f;
    int ch, a, p, l;
    if (calibration_path(dev, path, file, sizeof(file), 1) < 0)
        return TS_ERR_IO;
    f = fopen(file, "w");
    if (!f)
        return TS_ERR_IO;
    fprintf(f, "# Thunderscope calibration (DNA %016llx).\n", (unsigned long long)dev->dna);
    for (ch = 0; ch < TS_CHANNELS; ch++) {
        const struct ts_cal *cal = &dev->cal[ch];
        fprintf(f, "channel %d gain %.9g\n", ch, cal->gain);
        for (a = 0; a < 2; a++)
            for (p = 0; p < 2; p++)
                for (l = 0; l < 11; l++)
                    fprintf(f, "range %d %d %d %d dac_zero %.4f dac_gain %.9g\n", ch, a, p, l,
                        cal->dac_zero[a][p][l], cal->dac_gain[a][p][l]);
    }
    fclose(f);
    return TS_OK;
}

int ts_calibration_load(struct ts_dev *dev, const char *path)
{
    char file[1024], line[256];
    FILE *f;
    int ch, a, p, l;
    double gain, zero, lsb;
    if (calibration_path(dev, path, file, sizeof(file), 0) < 0)
        return TS_ERR_IO;
    f = fopen(file, "r");
    if (!f)
        return TS_ERR_IO;
    while (fgets(line, sizeof(line), f)) {
        if (sscanf(line, "channel %d gain %lf", &ch, &gain) == 2) {
            if (ch >= 0 && ch < TS_CHANNELS && gain > 0)
                dev->cal[ch].gain = gain;
        } else if (sscanf(line, "range %d %d %d %d dac_zero %lf dac_gain %lf", &ch, &a, &p, &l, &zero, &lsb) == 6) {
            if (ch >= 0 && ch < TS_CHANNELS && a >= 0 && a < 2 && p >= 0 && p < 2 && l >= 0 && l < 11 && lsb != 0) {
                dev->cal[ch].dac_zero[a][p][l] = zero;
                dev->cal[ch].dac_gain[a][p][l] = lsb;
            }
        }
    }
    fclose(f);
    for (ch = 0; ch < TS_CHANNELS; ch++)
        update_channel_info(dev, ch);
    return TS_OK;
}

/* Mean ADC code of a channel with its current hardware settings. */
static int measure_mean(struct ts_dev *dev, int channel, double *mean)
{
    static int8_t buf[4096];
    struct ts_config config = {.samplerate = TS_ADC_RATE / 64, .samples = sizeof(buf)};
    struct ts_channel saved[TS_CHANNELS];
    int64_t n, i, sum = 0;
    int ch;
    /* Only this channel enabled (1 channel stream). */
    for (ch = 0; ch < TS_CHANNELS; ch++) {
        saved[ch] = dev->chan[ch];
        dev->chan[ch].enable = (ch == channel);
    }
    update_stream_channels(dev);
    n = dev->backend->apply_channels(dev);
    if (n == TS_OK) {
        usleep(dev->backend == &ts_backend_sim ? 0 : 20000); /* Settling. */
        n = ts_acquire(dev, &config, buf, sizeof(buf), NULL, NULL, 1000);
    }
    for (ch = 0; ch < TS_CHANNELS; ch++)
        dev->chan[ch].enable = saved[ch].enable;
    update_stream_channels(dev);
    if (getenv("THUNDERSCOPE_DEBUG") && n <= 0)
        fprintf(stderr, "measure_mean: channel %d: %lld\n", channel, (long long)n);
    if (n < 0)
        return (int)n;
    if (n == 0)
        return TS_ERR_IO;
    for (i = 0; i < n; i++)
        sum += buf[i];
    *mean = (double)sum / n;
    return TS_OK;
}

#define CAL_SAT 100 /* Largest |mean| used (ADC LSB). */

static int cal_mean(struct ts_dev *dev, int ch, int att, int pre, int lad, int dac, double *mean)
{
    int ret = ts_channel_set_raw(dev, ch, att, pre, lad, dac);
    return ret < 0 ? ret : measure_mean(dev, ch, mean);
}

/* Offset DAC of a range: zero and gain (ADC LSB/DAC LSB). `*zero`/`*gain` on entry: guess (gain 0:
 * none). Returns 1 when the range cannot be calibrated (no zero in the DAC range). */
static int cal_range(struct ts_dev *dev, int ch, int att, int pre, int lad, double *zero, double *gain)
{
    double m = 0, m2 = 0, mb = 0, mlo, mhi, g;
    int d = clampi((int)lround(*zero), 0, 4095), d2 = 0, db = -1, lo = 0, hi = 4095, delta, dir, ret, i;
    bool up = *gain > 0, found = false;

    /* A point in the range of the ADC: the guess, else by dichotomy on the sign. */
    if (*gain != 0) {
        if ((ret = cal_mean(dev, ch, att, pre, lad, d, &m)) < 0)
            return ret;
        found = fabs(m) <= CAL_SAT;
    }
    if (!found) {
        if ((ret = cal_mean(dev, ch, att, pre, lad, lo, &mlo)) < 0 || (ret = cal_mean(dev, ch, att, pre, lad, hi, &mhi)) < 0)
            return ret;
        if (fabs(mhi - mlo) < 2 || (mlo > 0) == (mhi > 0))
            return 1;
        up = mhi > mlo;
        for (i = 0; i < 12 && hi - lo > 1; i++) {
            d = (lo + hi) / 2;
            if ((ret = cal_mean(dev, ch, att, pre, lad, d, &m)) < 0)
                return ret;
            if (fabs(m) <= CAL_SAT)
                break;
            if ((m > 0) == up)
                hi = d;
            else
                lo = d;
        }
        if (fabs(m) > CAL_SAT)
            return 1;
    }
    /* A second one, towards the zero, as far as possible. */
    dir = ((m < 0) == up) ? 1 : -1;
    for (delta = 1; delta <= 2048; delta *= 2) {
        d2 = clampi(d + dir * delta, 0, 4095);
        if (d2 == d)
            break;
        if ((ret = cal_mean(dev, ch, att, pre, lad, d2, &m2)) < 0)
            return ret;
        if (fabs(m2) > CAL_SAT + 10)
            break;
        db = d2; mb = m2;
        if (fabs(m2 - m) >= 60 || d2 == 0 || d2 == 4095)
            break;
    }
    if (db < 0 || fabs(mb - m) < 0.5)
        return 1;
    g     = (mb - m) / (db - d);
    *zero = d - m / g;
    *gain = g;
    /* Offset left at the closest DAC code. */
    d = clampi((int)lround(*zero), 0, 4095);
    if ((ret = cal_mean(dev, ch, att, pre, lad, d, &m)) < 0)
        return ret;
    if (fabs(m) <= CAL_SAT)
        *zero = d - m / g;
    return TS_OK;
}

int ts_calibrate(struct ts_dev *dev, int verbose)
{
    static const int preamps[2] = {10, 30};
    int attenuations[2] = {1, 10};
    struct ts_channel_info saved[TS_CHANNELS];
    int ch, a, p, l, ret = TS_OK;

    if (!dev)
        return TS_ERR_ARG;
    attenuations[1] = dev->attenuation;
    if (dev->running)
        return TS_ERR_STATE;
    memcpy(saved, dev->chan_info, sizeof(saved));

    for (ch = 0; ch < TS_CHANNELS && ret >= 0; ch++) {
        struct ts_cal *cal = &dev->cal[ch];
        for (a = 0; a < 2 && ret >= 0; a++) {
            for (p = 0; p < 2 && ret >= 0; p++) {
                /* From the lowest gain (guess for the next ones: same zero, gain x 2dB). */
                double zero = 2048, gain = 0;
                for (l = 10; l >= 0 && ret >= 0; l--) {
                    if (a == 1 && cal->dac_gain[0][p][l] != 0 && gain == 0) {
                        zero = cal->dac_zero[0][p][l];
                        gain = cal->dac_gain[0][p][l];
                    }
                    ret = cal_range(dev, ch, attenuations[a], preamps[p], 2 * l, &zero, &gain);
                    if (ret == TS_OK) {
                        cal->dac_zero[a][p][l] = zero;
                        cal->dac_gain[a][p][l] = gain;
                    }
                    if (verbose) {
                        if (ret == TS_OK)
                            printf("CH%d: %2dX %2ddB -%2ddB: DAC zero %7.2f, %+8.4f LSB/DAC LSB\n", ch + 1,
                                attenuations[a], preamps[p], 2 * l, zero, gain);
                        else if (ret > 0)
                            printf("CH%d: %2dX %2ddB -%2ddB: no zero in the range of the offset DAC: not calibrated.\n",
                                ch + 1, attenuations[a], preamps[p], 2 * l);
                    }
                    if (ret > 0)
                        gain = 0;
                    else
                        gain *= pow(10.0, 2.0 / 20.0);
                }
            }
        }
    }
    if (ret > 0)
        ret = TS_OK;

    /* Back to the user settings (with the new calibration). */
    for (ch = 0; ch < TS_CHANNELS; ch++) {
        struct ts_channel c = dev->chan[ch];
        dev->chan_info[ch] = saved[ch];
        ts_channel_set(dev, ch, &c);
    }
    return ret;
}
