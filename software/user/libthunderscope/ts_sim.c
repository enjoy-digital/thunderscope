/* SPDX-License-Identifier: BSD-2-Clause
 *
 * libthunderscope: simulated device.
 *
 * This file is part of Thunderscope-LiteX project.
 *
 * Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
 *
 * Software model of the board: signal generators on the 4 inputs, the frontend (attenuator, PGA,
 * offset DAC), the ADC and the capture gateware (sources, decimation modes, trigger, pre-trigger),
 * with the stream format/status of the gateware. Used to develop/test the software without hardware.
 *
 * Options (ts_open("sim:key=value,...")):
 *   signal=sine|square|triangle|saw|dc  Waveform of channel 1 (the next channels use the next ones).
 *   freq=<Hz>     Frequency of channel 1 (channel n: n x freq). Default: 1e6.
 *   amp=<V>       Amplitude (peak). Default: 0.3.
 *   dc=<V>        DC offset. Default: 0.
 *   noise=<V>     Noise (peak). Default: 0.002.
 *   errors=1      Frontend offset errors (to exercise the calibration).
 *   realtime=1    Samples produced at the sample rate (default: as fast as read).
 *
 * Simplifications: the trigger is evaluated on the decimated samples and PEAK/HIRES use at most 16
 * sub-samples per frame (the test sources are exact).
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <unistd.h>

#include "ts_priv.h"

enum { SHAPE_SINE, SHAPE_SQUARE, SHAPE_TRIANGLE, SHAPE_SAW, SHAPE_DC, SHAPE_COUNT };

struct sim_signal {
    int    shape;
    double freq, amp, dc, noise;
};

struct sim_priv {
    struct sim_signal sig[TS_CHANNELS];
    double   true_dac_zero[TS_CHANNELS], true_dac_lsb[TS_CHANNELS], true_code_offset[TS_CHANNELS];
    bool     realtime;
    /* Capture. */
    bool     active, triggered, forced;
    uint32_t pre_words;
    int      trigger_offset;
    uint64_t search;       /* Next frame evaluated by the trigger. */
    bool     armed_r, armed_f, seen, prev_in;
    uint64_t pos, end;     /* Stream position/end (bytes of the gateware stream since the start). */
    int64_t  start_ms;
};

/* Signals ---------------------------------------------------------------------------------------*/

static double noise_at(uint64_t index, int channel)
{
    uint64_t z = index * 0x9e3779b97f4a7c15ull + (uint64_t)(channel + 1) * 0xbf58476d1ce4e5b9ull;
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ull;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebull;
    z ^= z >> 31;
    return (double)(z >> 11) / (double)(1ull << 53) * 2.0 - 1.0;
}

static double signal_at(const struct sim_signal *s, double t, int ac)
{
    double phase = t * s->freq;
    double v;
    phase -= floor(phase);
    switch (s->shape) {
    case SHAPE_SQUARE:   v = phase < 0.5 ? 1.0 : -1.0; break;
    case SHAPE_TRIANGLE: v = phase < 0.5 ? 4 * phase - 1 : 3 - 4 * phase; break;
    case SHAPE_SAW:      v = 2 * phase - 1; break;
    case SHAPE_DC:       v = 0; break;
    default:             v = sin(2 * M_PI * phase); break;
    }
    return v * s->amp + (ac ? 0 : s->dc);
}

/* ADC code (not rounded/clamped) of an input at the time of a full-rate sample. */
static double code_at(struct ts_dev *dev, int input, double t, uint64_t index)
{
    struct sim_priv *p = dev->priv;
    const struct ts_channel_info *ci = &dev->chan_info[input];
    double lsb_pga = (TS_ADC_FS_VPP / TS_ADC_GAIN) /
        pow(10.0, ts_frontend_gain_db(1, ci->preamp_db, ci->ladder_db) / 20.0) / 256.0;
    double v = signal_at(&p->sig[input], t, dev->chan[input].coupling == TS_COUPLING_AC) +
        p->sig[input].noise * noise_at(index, input);
    return (v / ci->attenuation + (ci->dac - p->true_dac_zero[input]) * p->true_dac_lsb[input]) / lsb_pga +
        p->true_code_offset[input];
}

static int clamp8(double code)
{
    long v = lround(code);
    return v < -128 ? -128 : (v > 127 ? 127 : (int)v);
}

/* Byte `w` of the full-rate wire stream of a test source. */
static uint8_t test_byte(int source, uint64_t w)
{
    if (source == TS_SOURCE_COUNTER)
        return (uint8_t)((w / 8) >> (8 * (w % 8)));
    return (uint8_t)w;
}

/* Frame `k` of the stream. */
static void frame_at(struct ts_dev *dev, uint64_t k, uint8_t *out)
{
    const struct ts_hw_config *hw = &dev->hw;
    int      nch  = dev->info.channels;
    uint32_t n    = hw->decimation;
    double   rate = TS_ADC_RATE / nch; /* Full-rate frames per second. */
    int c;

    for (c = 0; c < nch; c++) {
        int input = dev->info.channel_map[c];
        if (hw->source != TS_SOURCE_ADC) {
            if (hw->mode == TS_MODE_SAMPLE) {
                out[c] = test_byte(hw->source, (k * n) * nch + c);
            } else {
                int64_t sum = 0;
                int min = 127, max = -128;
                uint32_t j;
                for (j = 0; j < n; j++) {
                    int v = (int8_t)test_byte(hw->source, (k * n + j) * nch + c);
                    sum += v;
                    min  = v < min ? v : min;
                    max  = v > max ? v : max;
                }
                if (hw->mode == TS_MODE_PEAK) {
                    out[2 * c + 0] = (uint8_t)min;
                    out[2 * c + 1] = (uint8_t)max;
                } else {
                    int16_t v = (int16_t)((sum * 256) >> hw->hires_shift);
                    out[2 * c + 0] = v & 0xff;
                    out[2 * c + 1] = (v >> 8) & 0xff;
                }
            }
        } else if (hw->mode == TS_MODE_SAMPLE) {
            out[c] = (uint8_t)clamp8(code_at(dev, input, (double)(k * n) / rate, k * n));
        } else {
            int    sub = n < 16 ? (int)n : 16, j;
            int    min = 127, max = -128;
            double sum = 0;
            for (j = 0; j < sub; j++) {
                uint64_t index = k * n + (uint64_t)j * n / sub;
                int v = clamp8(code_at(dev, input, (double)index / rate, index));
                sum += v;
                min  = v < min ? v : min;
                max  = v > max ? v : max;
            }
            if (hw->mode == TS_MODE_PEAK) {
                out[2 * c + 0] = (uint8_t)min;
                out[2 * c + 1] = (uint8_t)max;
            } else {
                int16_t v = (int16_t)lround(sum / sub * 256);
                out[2 * c + 0] = v & 0xff;
                out[2 * c + 1] = (v >> 8) & 0xff;
            }
        }
    }
}

/* Capture ---------------------------------------------------------------------------------------*/

static void sim_trigger_at(struct ts_dev *dev, uint64_t frame, bool forced)
{
    struct sim_priv *p = dev->priv;
    uint64_t byte = frame * dev->info.frame_bytes;
    uint64_t word = byte / TS_WORD_BYTES;
    p->pre_words      = word < dev->hw.pre_words ? (uint32_t)word : dev->hw.pre_words;
    p->trigger_offset = forced ? 0 : (int)(byte % TS_WORD_BYTES);
    p->pos            = (word - p->pre_words) * TS_WORD_BYTES;
    p->end            = dev->hw.limit_words ? p->pos + (uint64_t)dev->hw.limit_words * TS_WORD_BYTES : UINT64_MAX;
    p->triggered      = true;
    p->forced         = forced;
}

/* Searches the trigger on the next frames. */
static void sim_pump(struct ts_dev *dev, int budget)
{
    struct sim_priv *p = dev->priv;
    const struct ts_hw_config *hw = &dev->hw;
    uint8_t frame[16];
    int fb = dev->info.frame_bytes;

    while (p->active && !p->triggered && budget-- > 0) {
        int  s;
        bool below, above, inside, rise, fall, enter, exit, hit;
        if (p->realtime && p->search > (uint64_t)((ts_time_ms() - p->start_ms) * 1e-3 * dev->info.samplerate))
            break;
        frame_at(dev, p->search, frame);
        if (hw->mode == TS_MODE_SAMPLE)
            s = (int8_t)frame[hw->trigger_channel];
        else if (hw->mode == TS_MODE_PEAK)
            s = (int8_t)frame[2 * hw->trigger_channel + 1];
        else
            s = (int8_t)frame[2 * hw->trigger_channel + 1]; /* MSB of the average. */
        below  = s <  hw->trigger_lo;
        above  = s >= hw->trigger_hi;
        inside = !below && !above;
        rise   = p->armed_r && above;
        fall   = p->armed_f && below;
        enter  = p->seen &&  inside && !p->prev_in;
        exit   = p->seen && !inside &&  p->prev_in;
        switch (hw->trigger_type) {
        case TS_TRIGGER_RISING:  hit = rise;         break;
        case TS_TRIGGER_FALLING: hit = fall;         break;
        case TS_TRIGGER_BOTH:    hit = rise || fall; break;
        case TS_TRIGGER_ENTER:   hit = enter;        break;
        case TS_TRIGGER_EXIT:    hit = exit;         break;
        default:                 hit = false;        break;
        }
        if (below) {
            p->armed_r = true;
            p->armed_f = false;
        } else if (above) {
            p->armed_r = false;
            p->armed_f = true;
        }
        p->seen    = true;
        p->prev_in = inside;
        if (hit && (p->search * fb) / TS_WORD_BYTES >= hw->pre_words) {
            sim_trigger_at(dev, p->search, false);
            break;
        }
        p->search++;
    }
}

static int sim_start(struct ts_dev *dev)
{
    struct sim_priv *p = dev->priv;
    p->active    = true;
    p->triggered = false;
    p->forced    = false;
    p->search    = 0;
    p->armed_r   = p->armed_f = p->seen = p->prev_in = false;
    p->start_ms  = ts_time_ms();
    if (!dev->hw.trigger_enable)
        sim_trigger_at(dev, 0, false);
    return TS_OK;
}

static int sim_stop(struct ts_dev *dev)
{
    struct sim_priv *p = dev->priv;
    p->active = false;
    return TS_OK;
}

static int sim_force(struct ts_dev *dev)
{
    struct sim_priv *p = dev->priv;
    if (p->active && !p->triggered)
        sim_trigger_at(dev, p->search, true);
    return TS_OK;
}

static int sim_read(struct ts_dev *dev, uint8_t *buf, size_t len, int timeout_ms)
{
    struct sim_priv *p = dev->priv;
    uint8_t frame[16];
    size_t fb = dev->info.frame_bytes, done = 0;

    if (!p->active)
        return TS_ERR_STATE;
    if (!p->triggered) {
        sim_pump(dev, 200000);
        if (!p->triggered) {
            if (timeout_ms > 0)
                usleep(1000);
            return 0;
        }
    }
    if (len > p->end - p->pos)
        len = p->end - p->pos;
    if (p->realtime) {
        uint64_t available = (uint64_t)((ts_time_ms() - p->start_ms) * 1e-3 * dev->info.samplerate) * fb;
        if (available <= p->pos) {
            if (timeout_ms > 0)
                usleep(1000);
            return 0;
        }
        if (len > available - p->pos)
            len = available - p->pos;
    }
    while (done < len) {
        uint64_t k   = p->pos / fb;
        size_t   off = p->pos % fb;
        size_t   n   = fb - off;
        if (n > len - done)
            n = len - done;
        if (off == 0 && n == fb) {
            frame_at(dev, k, buf + done);
        } else {
            frame_at(dev, k, frame);
            memcpy(buf + done, frame + off, n);
        }
        done   += n;
        p->pos += n;
    }
    return (int)done;
}

static int sim_status(struct ts_dev *dev, struct ts_hw_status *st)
{
    struct sim_priv *p = dev->priv;
    memset(st, 0, sizeof(*st));
    if (p->active && !p->triggered)
        sim_pump(dev, 200000);
    st->state          = !p->active ? 0 : (!p->triggered ? 2 : (p->pos >= p->end ? 4 : 3));
    st->triggered      = p->triggered;
    st->forced         = p->forced;
    st->pre_words      = p->pre_words;
    st->trigger_offset = p->trigger_offset;
    return TS_OK;
}

/* Device ----------------------------------------------------------------------------------------*/

static int sim_open(struct ts_dev *dev, const char *args)
{
    struct sim_priv *p;
    char *copy, *tok, *save = NULL;
    double freq = 1e6, amp = 0.3, dc = 0, noise = 0.002;
    int shape = SHAPE_SINE, errors = 0, i;

    p = calloc(1, sizeof(*p));
    if (!p)
        return TS_ERR_IO;
    copy = strdup(args);
    for (tok = strtok_r(copy, ",", &save); tok; tok = strtok_r(NULL, ",", &save)) {
        char *value = strchr(tok, '=');
        if (!value) {
            free(copy);
            free(p);
            return TS_ERR_ARG;
        }
        *value++ = 0;
        if (!strcmp(tok, "signal")) {
            if      (!strcmp(value, "sine"))     shape = SHAPE_SINE;
            else if (!strcmp(value, "square"))   shape = SHAPE_SQUARE;
            else if (!strcmp(value, "triangle")) shape = SHAPE_TRIANGLE;
            else if (!strcmp(value, "saw"))      shape = SHAPE_SAW;
            else if (!strcmp(value, "dc"))       shape = SHAPE_DC;
            else { free(copy); free(p); return TS_ERR_ARG; }
        }
        else if (!strcmp(tok, "freq"))     freq   = atof(value);
        else if (!strcmp(tok, "amp"))      amp    = atof(value);
        else if (!strcmp(tok, "dc"))       dc     = atof(value);
        else if (!strcmp(tok, "noise"))    noise  = atof(value);
        else if (!strcmp(tok, "errors"))   errors = atoi(value);
        else if (!strcmp(tok, "realtime")) p->realtime = atoi(value);
        else { free(copy); free(p); return TS_ERR_ARG; }
    }
    free(copy);
    for (i = 0; i < TS_CHANNELS; i++) {
        p->sig[i].shape = shape == SHAPE_DC ? SHAPE_DC : (shape + i) % SHAPE_DC;
        p->sig[i].freq  = freq * (i + 1);
        p->sig[i].amp   = amp;
        p->sig[i].dc    = dc;
        p->sig[i].noise = noise;
        p->true_dac_zero[i]    = 2048.0 + (errors ? 37.0 * (i + 1) - 60.0 : 0);
        p->true_dac_lsb[i]     = 0.5e-3 * (errors ? 1.0 + 0.04 * (i - 1.5) : 1.0);
        p->true_code_offset[i] = errors ? 1.5 - i : 0;
    }
    dev->capture_depth_words = 8192;
    dev->priv = p;
    return TS_OK;
}

static void sim_close(struct ts_dev *dev)
{
    free(dev->priv);
}

static int sim_get_info(struct ts_dev *dev, struct ts_info *info)
{
    (void)dev;
    snprintf(info->ident, sizeof(info->ident), "Thunderscope LiteX SoC (simulation)");
    info->dna         = 0x0051d0000000001ull;
    info->temperature = 40.0;
    info->vccint      = 1.0;
    info->vccaux      = 1.8;
    info->vccbram     = 1.0;
    info->frontend_power_good = 1;
    info->adc_power_good      = 1;
    return TS_OK;
}

static int sim_apply_channels(struct ts_dev *dev)
{
    (void)dev;
    return TS_OK;
}

static int sim_adc_align(struct ts_dev *dev, int verbose)
{
    (void)dev;
    if (verbose)
        printf("Simulated device: nothing to align.\n");
    return TS_OK;
}

static int sim_measure_rate(struct ts_dev *dev, double *rate)
{
    (void)dev;
    *rate = TS_ADC_RATE;
    return TS_OK;
}

static int sim_ranges_stats(struct ts_dev *dev, int8_t *min, int8_t *max, int duration_ms)
{
    int c, i;
    (void)duration_ms;
    for (c = 0; c < TS_CHANNELS; c++) {
        min[c] = 127;
        max[c] = -128;
        for (i = 0; i < 20000; i++) {
            int v = clamp8(code_at(dev, c, i * 1e-9 * 7, i * 7));
            min[c] = v < min[c] ? v : min[c];
            max[c] = v > max[c] ? v : max[c];
        }
    }
    return TS_OK;
}

const struct ts_backend ts_backend_sim = {
    .name           = "sim",
    .open           = sim_open,
    .close          = sim_close,
    .get_info       = sim_get_info,
    .apply_channels = sim_apply_channels,
    .start          = sim_start,
    .stop           = sim_stop,
    .force          = sim_force,
    .read           = sim_read,
    .status         = sim_status,
    .adc_align      = sim_adc_align,
    .measure_rate   = sim_measure_rate,
    .ranges_stats   = sim_ranges_stats,
};
