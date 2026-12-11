/* SPDX-License-Identifier: BSD-2-Clause
 *
 * thunderscope_scopehal_bridge: ngscopeclient (scopehal) server.
 *
 * This file is part of Thunderscope-LiteX project.
 *
 * Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
 *
 * Implements, on libthunderscope, the protocol of the upstream scopehal "thunderscope" driver
 * (ThunderScopeOscilloscope, "twinlan" transport, originally written for TS.NET):
 * - SCPI socket (default 5025)    : ASCII commands/queries, '\n' terminated.
 * - Waveform socket (default 5026): binary waveforms, with credit-based flow control.
 *
 * An unmodified ngscopeclient connects with: driver "thunderscope", transport "twinlan",
 * path "localhost:5025:5026". See software/scopehal/README.md for the details of the protocol.
 */

#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <string.h>
#include <strings.h>
#include <ctype.h>
#include <math.h>
#include <errno.h>
#include <signal.h>
#include <time.h>
#include <unistd.h>
#include <fcntl.h>
#include <poll.h>
#include <netdb.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <arpa/inet.h>

#include "thunderscope.h"
#include "ts_cli.h"

#define BRIDGE_VERSION   "1.0.0"

#define MIN_DEPTH        1000        /* Like TS.NET. */
#define DEFAULT_MAX_DEPTH 10000000
#define MAX_INFLIGHT     5           /* Un-acknowledged waveforms (credit modes), like TS.NET. */
#define READ_CHUNK       (1 << 20)   /* Bytes read from the device between two socket polls. */

#define WAVEFORM_HEADER_BYTES 31
#define CHANNEL_HEADER_BYTES  23
#define DATATYPE_I8      2
#define DATATYPE_I16     4

enum run_mode  { MODE_SINGLE, MODE_NORMAL, MODE_AUTO, MODE_STREAM };
enum data_mode { DATA_DISABLED, DATA_ON_DEMAND, DATA_CREDIT, DATA_CREDIT_TAG };

struct bridge {
    struct ts_dev *dev;
    struct ts_info info;
    int      verbose;
    uint64_t max_depth;
    double   max_wfm_rate;

    /* Settings. */
    struct ts_channel chan[TS_CHANNELS];
    int      term50[TS_CHANNELS];   /* Requested termination (not available on the board). */
    double   rate;                  /* Per channel (S/s). */
    uint64_t depth;
    int      hires;                 /* "12 bit" ADC mode of the driver: HIRES mode, 16-bit samples. */
    int      trig_source;           /* Channel, -1: none. */
    int      trig_type;             /* enum ts_trigger_type. */
    double   trig_level;
    double   trig_hyst_pct;
    int64_t  trig_delay_fs;
    uint64_t trig_holdoff_fs;
    int      trig_interpolation;
    int      mode;                  /* enum run_mode. */
    int      run;
    int      force_pending;

    /* Capture. */
    int      capturing;
    struct ts_capture_info cinfo;
    int      cap_triggered;         /* Capture with the trigger enabled. */
    uint64_t cap_pretrigger;        /* Requested. */
    int      cap_delay_clamped;
    uint8_t *cap;
    size_t   cap_size, cap_done, cap_total;
    uint32_t seq;                   /* Last captured waveform. */
    double   wfm_rate;
    int64_t  last_capture_us, next_start_us, next_error_us;

    /* Sockets. */
    int      scpi_listen, data_listen, scpi_fd, data_fd;
    char     rx[1024];
    size_t   rx_len;
    int      data_mode;
    unsigned inflight, requests;
    uint8_t  ack[4];
    int      ack_len;
    uint8_t *tx;
    size_t   tx_size, tx_len, tx_off;
};

static volatile sig_atomic_t stop;

static void on_signal(int sig)
{
    (void)sig;
    stop = 1;
}

static int64_t time_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000 + ts.tv_nsec / 1000;
}

static void put_le(uint8_t *p, uint64_t v, int bytes)
{
    while (bytes--) {
        *p++ = v & 0xff;
        v >>= 8;
    }
}

static void put_f32(uint8_t *p, float f)
{
    uint32_t v;
    memcpy(&v, &f, 4);
    put_le(p, v, 4);
}

static void put_f64(uint8_t *p, double f)
{
    uint64_t v;
    memcpy(&v, &f, 8);
    put_le(p, v, 8);
}

/* Settings --------------------------------------------------------------------------------------*/

static int enabled_channels(const struct bridge *b)
{
    int i, n = 0;
    for (i = 0; i < TS_CHANNELS; i++)
        n += b->chan[i].enable != 0;
    return n;
}

/* Sample rate the device will use for a requested one, with the current channels/mode. */
static double actual_rate(struct bridge *b, double request)
{
    double rates[64], best;
    int channels = enabled_channels(b), n, i;

    if (channels < 1)
        channels = 1;
    if (!(request > 0))
        request = 1e9;
    if (b->hires) {
        /* Power of 2 decimations: closest rate of the list. */
        n = ts_samplerates(b->dev, channels, TS_MODE_HIRES, rates, 64);
        if (n < 1)
            return request;
        best = rates[0];
        for (i = 1; i < n; i++)
            if (fabs(log(rates[i] / request)) < fabs(log(best / request)))
                best = rates[i];
        return best;
    }
    /* Integer decimations of the maximum rate. */
    n = ts_samplerates(b->dev, channels, TS_MODE_SAMPLE, rates, 64);
    if (n < 1)
        return request;
    best = round(rates[0] / request);
    if (best < 1)
        best = 1;
    if (best > 16777215)
        best = 16777215;
    return rates[0] / best;
}

static void capture_abort(struct bridge *b)
{
    if (b->capturing) {
        ts_capture_stop(b->dev);
        b->capturing = 0;
    }
}

static void channel_apply(struct bridge *b, int channel)
{
    int ret;
    capture_abort(b);
    ret = ts_channel_set(b->dev, channel, &b->chan[channel]);
    if (ret < 0) {
        fprintf(stderr, "CHAN%d: invalid configuration (%s).\n", channel + 1, ts_strerror(ret));
        ts_channel_get(b->dev, channel, &b->chan[channel], NULL);
    }
    /* The maximum rate depends on the number of channels: keeps the rate in sync with the device. */
    b->rate = actual_rate(b, b->rate);
}

/* Capture ---------------------------------------------------------------------------------------*/

static int trigger_valid(const struct bridge *b)
{
    return b->trig_source >= 0 && b->chan[b->trig_source].enable;
}

static int capture_wanted(const struct bridge *b, int64_t now)
{
    if (!b->run || b->tx_len || enabled_channels(b) == 0 || now < b->next_start_us)
        return 0;
    switch (b->data_mode) {
    case DATA_ON_DEMAND:
        if (!b->requests)
            return 0;
        break;
    case DATA_CREDIT:
    case DATA_CREDIT_TAG:
        if (b->inflight >= MAX_INFLIGHT)
            return 0;
        break;
    default:
        return 0;
    }
    /* Without a usable trigger source, NORMAL/SINGLE wait for a forced trigger. */
    return trigger_valid(b) || b->mode == MODE_AUTO || b->mode == MODE_STREAM || b->force_pending;
}

static int capture_begin(struct bridge *b, int64_t now)
{
    struct ts_config config;
    struct ts_channel_info ci;
    uint64_t fs_per_sample;
    size_t size;
    int ret;

    memset(&config, 0, sizeof(config));
    b->rate            = actual_rate(b, b->rate);
    config.samplerate  = b->rate;
    config.mode        = b->hires ? TS_MODE_HIRES : TS_MODE_SAMPLE;
    config.samples     = b->depth;
    fs_per_sample      = (uint64_t)llround(1e15 / b->rate);
    b->cap_delay_clamped = 0;
    b->cap_triggered     = 0;
    if (b->mode != MODE_STREAM && trigger_valid(b)) {
        ts_channel_get(b->dev, b->trig_source, NULL, &ci);
        config.trigger.mode       = b->mode == MODE_AUTO ? TS_TRIGGER_AUTO : TS_TRIGGER_NORMAL;
        config.trigger.type       = b->trig_type;
        config.trigger.channel    = b->trig_source;
        config.trigger.level      = b->trig_level;
        config.trigger.hysteresis = b->trig_hyst_pct / 100.0 * ci.range;
        config.pretrigger         = (uint64_t)b->trig_delay_fs / fs_per_sample;
        b->cap_triggered          = 1;
        if (config.pretrigger >= b->depth) {
            config.pretrigger    = b->depth - 1;
            b->cap_delay_clamped = 1;
        }
    } else {
        b->force_pending = 0; /* Untriggered capture. */
    }
    b->cap_pretrigger = config.pretrigger;

    size = b->depth * TS_CHANNELS * 2;
    if (size > b->cap_size) {
        uint8_t *p = realloc(b->cap, size);
        if (!p) {
            fprintf(stderr, "Out of memory (%zu bytes).\n", size);
            b->run = 0;
            return 0;
        }
        b->cap      = p;
        b->cap_size = size;
    }

    ret = ts_capture_start(b->dev, &config);
    if (ret < 0) {
        if (now >= b->next_error_us) {
            fprintf(stderr, "Could not start the capture: %s.\n", ts_strerror(ret));
            b->next_error_us = now + 2000000;
        }
        b->next_start_us = now + 100000;
        return 0;
    }
    ts_capture_get_info(b->dev, &b->cinfo);
    b->cap_done  = 0;
    b->cap_total = (size_t)b->depth * b->cinfo.frame_bytes;
    b->capturing = 1;
    if (b->max_wfm_rate > 0)
        b->next_start_us = now + (int64_t)(1e6 / b->max_wfm_rate);
    return 1;
}

/* Sample of a stream channel (codes; HIRES: 1/256 of code). */
static int sample_at(const struct bridge *b, uint64_t frame, int slot)
{
    const uint8_t *p = b->cap + frame * b->cinfo.frame_bytes;
    if (b->cinfo.mode == TS_MODE_HIRES)
        return (int16_t)(p[2 * slot] | (p[2 * slot + 1] << 8));
    return (int8_t)p[slot];
}

/* Position of the trigger before the trigger frame (0 to 1 frame).
 *
 * The device gives it when the capture is decimated; otherwise, it is interpolated between the two
 * samples around the trigger (as TS.NET does), when they are around the level. */
static double trigger_fraction(const struct bridge *b, const struct ts_status *st)
{
    struct ts_channel_info ci;
    double lsb, va, vb, f;
    int slot = -1, i;

    if (st->trigger_fraction > 0)
        return st->trigger_fraction < 1 ? st->trigger_fraction : 1;
    if (!b->trig_interpolation || st->trigger_frame == 0 || st->trigger_frame >= b->cinfo.samples)
        return 0;
    for (i = 0; i < b->cinfo.channels; i++)
        if (b->cinfo.channel_map[i] == b->trig_source)
            slot = i;
    if (slot < 0)
        return 0;
    ts_channel_get(b->dev, b->trig_source, NULL, &ci);
    lsb = ci.volts_per_lsb / (b->cinfo.mode == TS_MODE_HIRES ? 256.0 : 1.0);
    va  = sample_at(b, st->trigger_frame - 1, slot) * lsb + ci.volts_offset;
    vb  = sample_at(b, st->trigger_frame,     slot) * lsb + ci.volts_offset;
    if (va == vb)
        return 0;
    f = (vb - b->trig_level) / (vb - va);
    return (f > 0 && f <= 1) ? f : 0;
}

/* Formats the captured waveform for the data socket. */
static void capture_finish(struct bridge *b, int64_t now)
{
    struct ts_status st;
    const struct ts_capture_info *info = &b->cinfo;
    uint64_t depth = info->samples, fs_per_sample, k;
    int      bps   = info->mode == TS_MODE_HIRES ? 2 : 1;
    int      tag   = b->data_mode == DATA_CREDIT_TAG;
    int      channels = 0, i;
    int64_t  trigger_fs;
    double   trigphase = 0;
    size_t   payload, size;
    uint8_t *p;

    ts_capture_status(b->dev, &st);
    ts_capture_stop(b->dev);
    b->capturing     = 0;
    b->force_pending = 0;

    for (i = 0; i < info->channels; i++)
        channels += b->chan[info->channel_map[i]].enable != 0;
    payload = WAVEFORM_HEADER_BYTES + (size_t)channels * (CHANNEL_HEADER_BYTES + depth * bps);
    size    = payload + 8;
    if (size > b->tx_size) {
        p = realloc(b->tx, size);
        if (!p) {
            fprintf(stderr, "Out of memory (%zu bytes).\n", size);
            b->run = 0;
            return;
        }
        b->tx      = p;
        b->tx_size = size;
    }

    /* Trigger position: the driver shows the trigger at trigger_fs, and sample i at
     * i * fs_per_sample + trigphase. The requested delay is reported, unless it was limited (by the
     * depth or by the capture FIFO of the gateware): the driver then updates its trigger offset. */
    fs_per_sample = (uint64_t)llround(1e15 / info->samplerate);
    trigger_fs    = b->trig_delay_fs;
    if (b->cap_triggered) {
        if (b->cap_delay_clamped || info->pretrigger != b->cap_pretrigger)
            trigger_fs = (int64_t)(info->pretrigger * fs_per_sample);
        if (st.triggered && !st.forced)
            trigphase = (double)trigger_fs -
                ((double)st.trigger_frame - trigger_fraction(b, &st)) * (double)fs_per_sample;
    }

    if (b->last_capture_us) {
        double rate = 1e6 / (double)(now - b->last_capture_us + 1);
        b->wfm_rate = b->wfm_rate > 0 ? 0.8 * b->wfm_rate + 0.2 * rate : rate;
    }
    b->last_capture_us = now;
    b->seq++;
    if (b->seq == 0)
        b->seq = 1; /* 0: no waveform yet. */

    p = b->tx;
    if (tag) {
        memcpy(p, "DATA", 4);
        put_le(p + 4, payload, 4);
        p += 8;
    }
    p[0] = 1;                              /* Version. */
    put_le(p + 1, b->seq, 4);
    put_le(p + 5, channels, 2);
    put_le(p + 7, fs_per_sample, 8);
    put_le(p + 15, (uint64_t)trigger_fs, 8);
    put_f64(p + 23, b->wfm_rate);
    p += WAVEFORM_HEADER_BYTES;
    for (i = 0; i < info->channels; i++) {
        struct ts_channel_info ci;
        const uint8_t *in = b->cap + (size_t)i * bps;
        uint8_t *hdr = p, *out;
        int fb = info->frame_bytes, clipping = 0;
        if (!b->chan[info->channel_map[i]].enable)
            continue;
        ts_channel_get(b->dev, info->channel_map[i], NULL, &ci);
        out = p + CHANNEL_HEADER_BYTES;
        if (bps == 1) {
            for (k = 0; k < depth; k++) {
                int8_t v = (int8_t)in[k * fb];
                out[k]   = (uint8_t)v;
                clipping |= (v == 127) | (v == -128);
            }
        } else {
            for (k = 0; k < depth; k++) {
                int16_t v = (int16_t)(in[k * fb] | (in[k * fb + 1] << 8));
                out[2 * k + 0] = in[k * fb];
                out[2 * k + 1] = in[k * fb + 1];
                clipping |= (v >= 127 * 256) | (v <= -128 * 256);
            }
        }
        /* volts = code * scale + offset. */
        hdr[0] = (uint8_t)info->channel_map[i];
        put_le(hdr + 1, depth, 8);
        put_f32(hdr + 9,  (float)(ci.volts_per_lsb / (bps == 2 ? 256.0 : 1.0)));
        put_f32(hdr + 13, (float)ci.volts_offset);
        put_f32(hdr + 17, (float)trigphase);
        hdr[21] = (uint8_t)clipping;
        hdr[22] = bps == 2 ? DATATYPE_I16 : DATATYPE_I8;
        p = out + depth * bps;
    }
    b->tx_off = 0;
    b->tx_len = (size_t)(p - b->tx);

    if (b->data_mode == DATA_ON_DEMAND)
        b->requests--;
    else
        b->inflight++;
    if (b->mode == MODE_SINGLE)
        b->run = 0;
    if (b->verbose > 1)
        fprintf(stderr, "Waveform %u: %d channel(s), %llu samples, trigger %s.\n", b->seq, channels,
            (unsigned long long)depth, !b->cap_triggered ? "off" : (st.forced ? "forced" : "ok"));
}

/* Returns 1 when the capture made progress (more work to do immediately). */
static int capture_service(struct bridge *b)
{
    int64_t now = time_us();
    size_t n;
    int ret;

    if (!b->capturing) {
        if (!capture_wanted(b, now))
            return 0;
        if (!capture_begin(b, now))
            return 0;
    }
    if (b->force_pending) {
        struct ts_status st;
        if (ts_capture_status(b->dev, &st) == TS_OK && !st.triggered)
            ts_capture_force(b->dev);
        b->force_pending = 0;
    }
    n = b->cap_total - b->cap_done;
    if (n > READ_CHUNK)
        n = READ_CHUNK;
    ret = n ? ts_capture_read(b->dev, b->cap + b->cap_done, n, 0) : TS_ERR_EOF;
    if (ret < 0 && ret != TS_ERR_EOF) {
        /* Restarted by the next call. */
        if (now >= b->next_error_us) {
            fprintf(stderr, "Capture error: %s.\n", ts_strerror(ret));
            b->next_error_us = now + 2000000;
        }
        capture_abort(b);
        if (ret != TS_ERR_OVERFLOW)
            b->next_start_us = now + 100000;
        return 0;
    }
    if (ret > 0)
        b->cap_done += ret;
    if (b->cap_done >= b->cap_total || ret == TS_ERR_EOF) {
        if (b->cap_done < b->cap_total)
            memset(b->cap + b->cap_done, 0, b->cap_total - b->cap_done);
        capture_finish(b, time_us());
        return 1;
    }
    return ret > 0;
}

/* SCPI ------------------------------------------------------------------------------------------*/

static void scpi_close(struct bridge *b)
{
    if (b->scpi_fd < 0)
        return;
    close(b->scpi_fd);
    b->scpi_fd = -1;
    b->rx_len  = 0;
    /* Nobody to control the acquisition anymore. */
    capture_abort(b);
    b->run           = 0;
    b->force_pending = 0;
    fprintf(stderr, "SCPI: client disconnected.\n");
}

static void data_close(struct bridge *b)
{
    if (b->data_fd < 0)
        return;
    close(b->data_fd);
    b->data_fd   = -1;
    b->data_mode = DATA_DISABLED;
    b->inflight  = 0;
    b->requests  = 0;
    b->ack_len   = 0;
    b->tx_len    = 0;
    capture_abort(b);
    fprintf(stderr, "Data: client disconnected.\n");
}

static void reply(struct bridge *b, const char *fmt, ...)
{
    char buf[2048];
    size_t len, off = 0;
    va_list ap;

    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf) - 1, fmt, ap);
    va_end(ap);
    if (b->verbose)
        fprintf(stderr, "SCPI < %s\n", buf);
    strcat(buf, "\n");
    len = strlen(buf);
    while (off < len && b->scpi_fd >= 0) {
        ssize_t n = send(b->scpi_fd, buf + off, len - off, MSG_NOSIGNAL);
        if (n > 0) {
            off += n;
        } else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            struct pollfd pfd = {.fd = b->scpi_fd, .events = POLLOUT};
            if (poll(&pfd, 1, 1000) <= 0)
                scpi_close(b);
        } else if (n < 0 && errno == EINTR) {
            if (stop)
                return;
        } else {
            scpi_close(b);
        }
    }
}

/* "0.######". */
static const char *fmt_float(double v, char *buf, size_t size)
{
    char *end;
    snprintf(buf, size, "%.6f", v);
    end = buf + strlen(buf) - 1;
    while (end > buf && *end == '0')
        *end-- = 0;
    if (end > buf && *end == '.')
        *end = 0;
    if (!strcmp(buf, "-0"))
        strcpy(buf, "0");
    return buf;
}

/* SCPI mnemonic ("ACQuisition": ACQ to ACQUISITION; trailing '#': channel number, 1 to 4). */
static int mnemonic_match(const char *pat, size_t n, const char *tok, int *channel)
{
    size_t len = strlen(tok), min = 0;
    int ch = -1;
    if (n && pat[n - 1] == '#') {
        n--;
        if (!len || tok[len - 1] < '1' || tok[len - 1] >= '1' + TS_CHANNELS)
            return 0;
        ch = tok[--len] - '1';
    }
    while (min < n && !islower((unsigned char)pat[min]))
        min++;
    if (len < min || len > n || strncasecmp(tok, pat, len))
        return 0;
    if (ch >= 0)
        *channel = ch;
    return 1;
}

static int scpi_match(const char *pat, char **tok, int ntok, int query, int *channel)
{
    size_t len = strlen(pat);
    int pat_query = len && pat[len - 1] == '?', i;
    if (pat_query != query)
        return 0;
    if (pat_query)
        len--;
    for (i = 0; ; i++) {
        const char *sep = memchr(pat, ':', len);
        size_t n = sep ? (size_t)(sep - pat) : len;
        if (i >= ntok || !mnemonic_match(pat, n, tok[i], channel))
            return 0;
        if (!sep)
            break;
        len -= n + 1;
        pat  = sep + 1;
    }
    return i + 1 == ntok;
}

enum {
    C_RUN, C_STOP, C_FORCE, C_SINGLE, C_NORMAL, C_AUTO, C_STREAM,
    Q_IDN, Q_OPC, Q_STATE, Q_MODE, Q_SEQNUM, Q_TEMP,
    C_RATE, Q_RATE, C_DEPTH, Q_DEPTH, C_RES, Q_RES, Q_RATES, Q_DEPTHS,
    C_TRIG_SOU, Q_TRIG_SOU, C_TRIG_TYPE, Q_TRIG_TYPE, C_TRIG_DEL, Q_TRIG_DEL, C_TRIG_HOLD, Q_TRIG_HOLD,
    C_TRIG_INTER, Q_TRIG_INTER, C_TRIG_LEV, Q_TRIG_LEV, C_TRIG_DIR, Q_TRIG_DIR, C_TRIG_HYS, Q_TRIG_HYS,
    C_CH_ON, C_CH_OFF, Q_CH_STATE, C_CH_BAND, Q_CH_BAND, C_CH_COUP, Q_CH_COUP, C_CH_TERM, Q_CH_TERM,
    Q_CH_TERM_ACT, C_CH_OFFS, Q_CH_OFFS, Q_CH_OFFS_ACT, C_CH_RANG, Q_CH_RANG, Q_CH_RANG_ACT, Q_CH_RANGES,
};

static const struct {
    const char *pattern;
    int         id;
} commands[] = {
    {"RUN", C_RUN}, {"STOP", C_STOP}, {"FORCE", C_FORCE}, {"SINGLE", C_SINGLE}, {"NORMAL", C_NORMAL},
    {"AUTO", C_AUTO}, {"STREAM", C_STREAM},
    {"*IDN?", Q_IDN}, {"*OPC?", Q_OPC}, {"STATE?", Q_STATE}, {"MODE?", Q_MODE}, {"SEQNUM?", Q_SEQNUM},
    {"TEMPerature?", Q_TEMP},
    {"ACQuisition:RATE", C_RATE}, {"ACQuisition:RATE?", Q_RATE},
    {"ACQuisition:DEPTH", C_DEPTH}, {"ACQuisition:DEPTH?", Q_DEPTH},
    {"ACQuisition:RESolution", C_RES}, {"ACQuisition:RESolution?", Q_RES},
    {"ACQuisition:RATES?", Q_RATES}, {"ACQuisition:DEPTHS?", Q_DEPTHS},
    {"TRIGger:SOUrce", C_TRIG_SOU}, {"TRIGger:SOUrce?", Q_TRIG_SOU},
    {"TRIGger:TYPE", C_TRIG_TYPE}, {"TRIGger:TYPE?", Q_TRIG_TYPE},
    {"TRIGger:DELay", C_TRIG_DEL}, {"TRIGger:DELay?", Q_TRIG_DEL},
    {"TRIGger:HOLDoff", C_TRIG_HOLD}, {"TRIGger:HOLDoff?", Q_TRIG_HOLD},
    {"TRIGger:INTERpolation", C_TRIG_INTER}, {"TRIGger:INTERpolation?", Q_TRIG_INTER},
    {"TRIGger:EDGE:LEVel", C_TRIG_LEV}, {"TRIGger:EDGE:LEVel?", Q_TRIG_LEV},
    {"TRIGger:LEVel", C_TRIG_LEV}, {"TRIGger:LEVel?", Q_TRIG_LEV},
    {"TRIGger:EDGE:DIRection", C_TRIG_DIR}, {"TRIGger:EDGE:DIRection?", Q_TRIG_DIR},
    {"TRIGger:EDGE:HYSteresis", C_TRIG_HYS}, {"TRIGger:EDGE:HYSteresis?", Q_TRIG_HYS},
    {"CHANnel#:ON", C_CH_ON}, {"CHANnel#:OFF", C_CH_OFF}, {"CHANnel#:STATE?", Q_CH_STATE},
    {"CHANnel#:BANDwidth", C_CH_BAND}, {"CHANnel#:BANDwidth?", Q_CH_BAND},
    {"CHANnel#:COUPling", C_CH_COUP}, {"CHANnel#:COUPling?", Q_CH_COUP},
    {"CHANnel#:TERMination", C_CH_TERM}, {"CHANnel#:TERMination?", Q_CH_TERM},
    {"CHANnel#:TERMination:ACTual?", Q_CH_TERM_ACT},
    {"CHANnel#:OFFSet", C_CH_OFFS}, {"CHANnel#:OFFSet?", Q_CH_OFFS}, {"CHANnel#:OFFSet:ACTual?", Q_CH_OFFS_ACT},
    {"CHANnel#:RANGe", C_CH_RANG}, {"CHANnel#:RANGe?", Q_CH_RANG}, {"CHANnel#:RANGe:ACTual?", Q_CH_RANG_ACT},
    {"CHANnel#:RANGES?", Q_CH_RANGES},
};

static void set_mode(struct bridge *b, int mode)
{
    capture_abort(b);
    b->mode          = mode;
    b->force_pending = 0;
    if (mode == MODE_SINGLE)
        b->run = 1; /* SINGLE arms the acquisition (like TS.NET). */
}

static void scpi_execute(struct bridge *b, char *line)
{
    static const char *const modes[] = {"SINGLE", "NORMAL", "AUTO", "STREAM"};
    static const int bandwidths[] = {20, 100, 200, 350, 650, 750};
    struct ts_channel_info ci;
    char  *tok[5], *arg, *s, num[64];
    char   list[2048];
    double rates[64], v;
    size_t len;
    int    ntok = 0, query = 0, ch = 0, id = -1, n, i;

    while (*line && (isspace((unsigned char)*line) || *line == ':'))
        line++;
    len = strlen(line);
    while (len && isspace((unsigned char)line[len - 1]))
        line[--len] = 0;
    if (!len)
        return;
    if (b->verbose)
        fprintf(stderr, "SCPI > %s\n", line);

    /* Header/argument. */
    arg = line;
    while (*arg && !isspace((unsigned char)*arg))
        arg++;
    if (*arg) {
        *arg++ = 0;
        while (isspace((unsigned char)*arg))
            arg++;
    }
    len = strlen(line);
    if (len && line[len - 1] == '?') {
        query = 1;
        line[len - 1] = 0;
    }
    for (s = line; ntok < 5; ) {
        tok[ntok++] = s;
        s = strchr(s, ':');
        if (!s)
            break;
        *s++ = 0;
    }
    for (i = 0; i < (int)(sizeof(commands) / sizeof(commands[0])); i++) {
        if (scpi_match(commands[i].pattern, tok, ntok, query, &ch)) {
            id = commands[i].id;
            break;
        }
    }
    if (id < 0 || (!query && !*arg && id >= C_RATE && id != C_CH_ON && id != C_CH_OFF)) {
        /* Like TS.NET: no reply to unknown commands. */
        fprintf(stderr, "SCPI: unknown/incomplete command '%s%s'.\n", line, query ? "?" : "");
        return;
    }
    ts_channel_get(b->dev, ch, NULL, &ci);

    switch (id) {
    /* Global. */
    case C_RUN:
        b->run = 1;
        break;
    case C_STOP:
        capture_abort(b);
        b->run           = 0;
        b->force_pending = 0;
        break;
    case C_FORCE:
        if (b->run)
            b->force_pending = 1;
        break;
    case C_SINGLE: set_mode(b, MODE_SINGLE); break;
    case C_NORMAL: set_mode(b, MODE_NORMAL); break;
    case C_AUTO:   set_mode(b, MODE_AUTO);   break;
    case C_STREAM: set_mode(b, MODE_STREAM); break;
    case Q_IDN:
        reply(b, "EnjoyDigital,Thunderscope-LiteX,%016llx,%s", (unsigned long long)b->info.dna, BRIDGE_VERSION);
        break;
    case Q_OPC:    reply(b, "1"); break;
    case Q_STATE:  reply(b, b->run ? "RUN" : "STOP"); break;
    case Q_MODE:   reply(b, "%s", modes[b->mode]); break;
    case Q_SEQNUM: reply(b, "%u", b->seq); break;
    case Q_TEMP: {
        struct ts_info info;
        ts_get_info(b->dev, &info);
        reply(b, "%.1f", info.temperature);
        break;
    }

    /* Acquisition. */
    case C_RATE:
        v = strtod(arg, NULL);
        if (v > 0) {
            capture_abort(b);
            b->rate = actual_rate(b, v);
        }
        break;
    case Q_RATE:
        reply(b, "%llu", (unsigned long long)llround(b->rate));
        break;
    case C_DEPTH: {
        unsigned long long depth = strtoull(arg, NULL, 10);
        if (depth < MIN_DEPTH || depth > b->max_depth) {
            fprintf(stderr, "SCPI: depth %llu ignored (%d to %llu).\n", depth, MIN_DEPTH,
                (unsigned long long)b->max_depth);
            break;
        }
        capture_abort(b);
        b->depth = depth;
        break;
    }
    case Q_DEPTH:
        reply(b, "%llu", (unsigned long long)b->depth);
        break;
    case C_RES:
        capture_abort(b);
        b->hires = atoi(arg) == 12;
        b->rate  = actual_rate(b, b->rate);
        break;
    case Q_RES:
        reply(b, b->hires ? "12" : "8");
        break;
    case Q_RATES:
        n = ts_samplerates(b->dev, enabled_channels(b) ? enabled_channels(b) : 1,
            b->hires ? TS_MODE_HIRES : TS_MODE_SAMPLE, rates, 64);
        list[0] = 0;
        for (i = 0, len = 0; i < n; i++) {
            /* The driver parses integers (Hz). */
            if (rates[i] < 1 || rates[i] != floor(rates[i]))
                continue;
            len += snprintf(list + len, sizeof(list) - len, "%s%llu", len ? "," : "", (unsigned long long)rates[i]);
        }
        reply(b, "%s", list);
        break;
    case Q_DEPTHS: {
        static const int steps[] = {1, 2, 5};
        uint64_t decade;
        list[0] = 0;
        for (decade = MIN_DEPTH, len = 0; decade <= b->max_depth; decade *= 10)
            for (i = 0; i < 3; i++)
                if (decade * steps[i] <= b->max_depth)
                    len += snprintf(list + len, sizeof(list) - len, "%s%llu", len ? "," : "",
                        (unsigned long long)(decade * steps[i]));
        reply(b, "%s", list);
        break;
    }

    /* Trigger. */
    case C_TRIG_SOU:
        capture_abort(b);
        if (!strncasecmp(arg, "CHAN", 4) && arg[strlen(arg) - 1] >= '1' && arg[strlen(arg) - 1] < '1' + TS_CHANNELS) {
            b->trig_source = arg[strlen(arg) - 1] - '1';
        } else {
            if (strncasecmp(arg, "NONE", 4))
                fprintf(stderr, "SCPI: trigger source '%s' not supported.\n", arg);
            b->trig_source = -1;
        }
        break;
    case Q_TRIG_SOU:
        if (b->trig_source < 0)
            reply(b, "NONE");
        else
            reply(b, "CHAN%d", b->trig_source + 1);
        break;
    case C_TRIG_TYPE:
        if (strncasecmp(arg, "EDGE", 4))
            fprintf(stderr, "SCPI: trigger type '%s' not supported (EDGE only).\n", arg);
        break;
    case Q_TRIG_TYPE:
        reply(b, "EDGE");
        break;
    case C_TRIG_DEL: {
        long long fs = strtoll(arg, NULL, 10);
        capture_abort(b);
        b->trig_delay_fs = fs > 0 ? fs : 0;
        break;
    }
    case Q_TRIG_DEL:
        reply(b, "%lld", (long long)b->trig_delay_fs);
        break;
    case C_TRIG_HOLD:
        b->trig_holdoff_fs = strtoull(arg, NULL, 10); /* Not supported: stored. */
        break;
    case Q_TRIG_HOLD:
        reply(b, "%llu", (unsigned long long)b->trig_holdoff_fs);
        break;
    case C_TRIG_INTER:
        b->trig_interpolation = !strcasecmp(arg, "true") || atoi(arg) == 1;
        break;
    case Q_TRIG_INTER:
        reply(b, b->trig_interpolation ? "true" : "false");
        break;
    case C_TRIG_LEV:
        capture_abort(b);
        b->trig_level = strtod(arg, NULL);
        break;
    case Q_TRIG_LEV:
        reply(b, "%s", fmt_float(b->trig_level, num, sizeof(num)));
        break;
    case C_TRIG_DIR:
        capture_abort(b);
        if (!strncasecmp(arg, "RIS", 3))
            b->trig_type = TS_TRIGGER_RISING;
        else if (!strncasecmp(arg, "FALL", 4))
            b->trig_type = TS_TRIGGER_FALLING;
        else if (!strncasecmp(arg, "ANY", 3))
            b->trig_type = TS_TRIGGER_BOTH;
        else
            fprintf(stderr, "SCPI: trigger direction '%s' not supported.\n", arg);
        break;
    case Q_TRIG_DIR:
        reply(b, b->trig_type == TS_TRIGGER_RISING ? "RISING" : (b->trig_type == TS_TRIGGER_FALLING ? "FALLING" : "ANY"));
        break;
    case C_TRIG_HYS:
        v = strtod(arg, NULL);
        if (v >= 0 && v <= 100) {
            capture_abort(b);
            b->trig_hyst_pct = v;
        }
        break;
    case Q_TRIG_HYS:
        reply(b, "%s", fmt_float(b->trig_hyst_pct, num, sizeof(num)));
        break;

    /* Channels. */
    case C_CH_ON:
    case C_CH_OFF:
        b->chan[ch].enable = id == C_CH_ON;
        channel_apply(b, ch);
        break;
    case Q_CH_STATE:
        reply(b, b->chan[ch].enable ? "ON" : "OFF");
        break;
    case C_CH_BAND:
        n = !strncasecmp(arg, "FULL", 4) ? 0 : atoi(arg);
        for (i = 0; n && i < 6; i++)
            if (n == bandwidths[i])
                break;
        if (n && i == 6) {
            fprintf(stderr, "SCPI: bandwidth '%s' not supported.\n", arg);
            break;
        }
        b->chan[ch].bandwidth_mhz = n;
        channel_apply(b, ch);
        break;
    case Q_CH_BAND:
        if (b->chan[ch].bandwidth_mhz)
            reply(b, "%dM", b->chan[ch].bandwidth_mhz);
        else
            reply(b, "FULL");
        break;
    case C_CH_COUP:
        b->chan[ch].coupling = !strncasecmp(arg, "AC", 2) ? TS_COUPLING_AC : TS_COUPLING_DC;
        channel_apply(b, ch);
        break;
    case Q_CH_COUP:
        reply(b, b->chan[ch].coupling == TS_COUPLING_AC ? "AC" : "DC");
        break;
    case C_CH_TERM:
        b->term50[ch] = !strncmp(arg, "50", 2); /* Not available: stored (the input stays 1M). */
        break;
    case Q_CH_TERM:
        reply(b, b->term50[ch] ? "50" : "1M");
        break;
    case Q_CH_TERM_ACT:
        reply(b, "1M");
        break;
    case C_CH_OFFS:
        v = strtod(arg, NULL);
        b->chan[ch].offset = v < -50 ? -50 : (v > 50 ? 50 : v);
        channel_apply(b, ch);
        break;
    case Q_CH_OFFS:
        reply(b, "%s", fmt_float(b->chan[ch].offset, num, sizeof(num)));
        break;
    case Q_CH_OFFS_ACT:
        reply(b, "%s", fmt_float(ci.volts_offset, num, sizeof(num)));
        break;
    case C_CH_RANG:
        v = strtod(arg, NULL);
        if (!(v > 0))
            break;
        b->chan[ch].range = v > 50 ? 50 : v;
        channel_apply(b, ch);
        break;
    case Q_CH_RANG:
        reply(b, "%s", fmt_float(b->chan[ch].range, num, sizeof(num)));
        break;
    case Q_CH_RANG_ACT:
        reply(b, "%s", fmt_float(ci.range, num, sizeof(num)));
        break;
    case Q_CH_RANGES: {
        double ranges[64];
        n = ts_ranges(b->dev, ranges, 64);
        list[0] = 0;
        for (i = 0, len = 0; i < n; i++)
            len += snprintf(list + len, sizeof(list) - len, "%s%s", len ? "," : "",
                fmt_float(ranges[i], num, sizeof(num)));
        reply(b, "%s", list);
        break;
    }
    default:
        break;
    }
}

static void scpi_receive(struct bridge *b)
{
    char *start, *end;
    ssize_t n = recv(b->scpi_fd, b->rx + b->rx_len, sizeof(b->rx) - 1 - b->rx_len, 0);
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR))
        return;
    if (n <= 0) {
        scpi_close(b);
        return;
    }
    b->rx_len += n;
    b->rx[b->rx_len] = 0;
    start = b->rx;
    while (b->scpi_fd >= 0 && (end = memchr(start, '\n', b->rx_len - (start - b->rx)))) {
        *end = 0;
        scpi_execute(b, start);
        start = end + 1;
    }
    if (b->scpi_fd < 0)
        return;
    b->rx_len -= start - b->rx;
    memmove(b->rx, start, b->rx_len);
    if (b->rx_len == sizeof(b->rx) - 1)
        b->rx_len = 0; /* Line too long. */
}

/* Data socket -----------------------------------------------------------------------------------*/

static void data_receive(struct bridge *b)
{
    uint8_t buf[256];
    ssize_t n = recv(b->data_fd, buf, sizeof(buf), 0), i;
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR))
        return;
    if (n <= 0) {
        data_close(b);
        return;
    }
    for (i = 0; i < n; i++) {
        if (b->data_mode == DATA_CREDIT || b->data_mode == DATA_CREDIT_TAG) {
            /* Acknowledgment: sequence number (uint32) of a received waveform. */
            b->ack[b->ack_len++] = buf[i];
            if (b->ack_len == 4) {
                b->ack_len = 0;
                if (b->inflight)
                    b->inflight--;
            }
        } else if (buf[i] == 'S') {
            b->data_mode = DATA_ON_DEMAND;
            b->requests++;
        } else if (buf[i] == 'C' && b->data_mode == DATA_DISABLED) {
            b->data_mode = DATA_CREDIT;
        } else if (buf[i] == 'T' && b->data_mode == DATA_DISABLED) {
            b->data_mode = DATA_CREDIT_TAG;
        }
    }
}

static void data_send(struct bridge *b)
{
    while (b->tx_off < b->tx_len) {
        ssize_t n = send(b->data_fd, b->tx + b->tx_off, b->tx_len - b->tx_off, MSG_NOSIGNAL | MSG_DONTWAIT);
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR))
            return;
        if (n <= 0) {
            data_close(b);
            return;
        }
        b->tx_off += n;
    }
    b->tx_len = b->tx_off = 0;
}

/* Server ----------------------------------------------------------------------------------------*/

static int server_listen(const char *bind_addr, int port)
{
    struct addrinfo hints, *res = NULL;
    char service[16];
    int fd, one = 1, ret;

    memset(&hints, 0, sizeof(hints));
    hints.ai_family   = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    hints.ai_flags    = AI_PASSIVE;
    snprintf(service, sizeof(service), "%d", port);
    ret = getaddrinfo(bind_addr, service, &hints, &res);
    if (ret != 0 || !res) {
        fprintf(stderr, "Invalid bind address '%s': %s.\n", bind_addr, gai_strerror(ret));
        return -1;
    }
    fd = socket(res->ai_family, res->ai_socktype, res->ai_protocol);
    if (fd >= 0) {
        setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
        if (bind(fd, res->ai_addr, res->ai_addrlen) < 0 || listen(fd, 1) < 0) {
            fprintf(stderr, "Could not listen on %s:%d: %s.\n", bind_addr, port, strerror(errno));
            close(fd);
            fd = -1;
        }
    }
    freeaddrinfo(res);
    return fd;
}

static int server_accept(int listen_fd, const char *name)
{
    struct sockaddr_in addr;
    socklen_t len = sizeof(addr);
    char ip[64] = "?";
    int fd = accept(listen_fd, (struct sockaddr *)&addr, &len), one = 1;
    if (fd < 0)
        return -1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    fcntl(fd, F_SETFL, fcntl(fd, F_GETFL, 0) | O_NONBLOCK);
    inet_ntop(AF_INET, &addr.sin_addr, ip, sizeof(ip));
    fprintf(stderr, "%s: client connected (%s:%d).\n", name, ip, ntohs(addr.sin_port));
    return fd;
}

static void help(void)
{
    printf("Thunderscope ngscopeclient (scopehal) bridge.\n"
           "usage: thunderscope_scopehal_bridge [options]\n"
           "\n"
           "-d device          pcie:/dev/litepcie0 (default), sim, sim:key=value,...\n"
           "-b address         Bind address (default: 127.0.0.1; 0.0.0.0: all the interfaces).\n"
           "-p port            SCPI port (default: 5025).\n"
           "-D port            Waveform data port (default: SCPI port + 1).\n"
           "-n samples         Maximum memory depth (default: %d).\n"
           "-w rate            Maximum waveforms per second (default: 100, 0: unlimited).\n"
           "-v                 Verbose: SCPI commands (-vv: and waveforms).\n"
           "\n"
           "ngscopeclient: Add > Oscilloscope, driver 'thunderscope', transport 'twinlan',\n"
           "path 'localhost:5025:5026'.\n", DEFAULT_MAX_DEPTH);
    exit(1);
}

int main(int argc, char **argv)
{
    static struct bridge bridge;
    struct bridge *b = &bridge;
    const char *device = NULL, *bind_addr = "127.0.0.1";
    int port = 5025, data_port = -1, c, i, ret;
    struct sigaction sa;

    b->max_depth    = DEFAULT_MAX_DEPTH;
    b->max_wfm_rate = 100;
    while ((c = getopt(argc, argv, "hd:b:p:D:n:w:v")) != -1) {
        switch (c) {
        case 'd': device = optarg; break;
        case 'b': bind_addr = optarg; break;
        case 'p': port = atoi(optarg); break;
        case 'D': data_port = atoi(optarg); break;
        case 'n': b->max_depth = (uint64_t)ts_parse_value(optarg); break;
        case 'w': b->max_wfm_rate = ts_parse_value(optarg); break;
        case 'v': b->verbose++; break;
        default: help();
        }
    }
    if (optind < argc || port <= 0 || port > 65535)
        help();
    if (data_port < 0)
        data_port = port + 1;
    if (data_port <= 0 || data_port > 65535 || data_port == port)
        help();
    if (b->max_depth < MIN_DEPTH)
        b->max_depth = MIN_DEPTH;
    if (b->max_depth > 500000000)
        b->max_depth = 500000000; /* Payload length: 32-bit. */

    ret = ts_open(device, &b->dev);
    if (ret < 0) {
        fprintf(stderr, "Could not open the device: %s.\n", ts_strerror(ret));
        return 1;
    }
    ts_get_info(b->dev, &b->info);

    /* Default settings: the ones of the device, the driver then pushes its own. */
    for (i = 0; i < TS_CHANNELS; i++) {
        ts_channel_get(b->dev, i, &b->chan[i], NULL);
        b->chan[i].probe = 1.0; /* Probe attenuation: handled by the driver. */
        ts_channel_set(b->dev, i, &b->chan[i]);
    }
    b->rate               = actual_rate(b, 1e9);
    b->depth              = 100000 <= b->max_depth ? 100000 : b->max_depth;
    b->trig_source        = 0;
    b->trig_type          = TS_TRIGGER_RISING;
    b->trig_hyst_pct      = 2.0;
    b->trig_interpolation = 1;
    b->mode               = MODE_NORMAL;
    b->scpi_fd = b->data_fd = -1;

    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_signal; /* No SA_RESTART: poll() returns. */
    sigaction(SIGINT,  &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
    signal(SIGPIPE, SIG_IGN);

    b->scpi_listen = server_listen(bind_addr, port);
    b->data_listen = b->scpi_listen >= 0 ? server_listen(bind_addr, data_port) : -1;
    if (b->scpi_listen < 0 || b->data_listen < 0) {
        ts_close(b->dev);
        return 1;
    }
    fprintf(stderr, "%s (%s), listening on %s: SCPI port %d, data port %d.\n", b->info.ident, b->info.backend,
        bind_addr, port, data_port);
    fprintf(stderr, "ngscopeclient: driver 'thunderscope', transport 'twinlan', path '%s:%d:%d'.\n",
        !strcmp(bind_addr, "0.0.0.0") ? "<host>" : bind_addr, port, data_port);

    while (!stop) {
        struct pollfd pfd[4];
        int busy = capture_service(b), timeout, n = 0, scpi_idx = -1, data_idx = -1;

        pfd[n].fd = b->scpi_listen; pfd[n++].events = POLLIN;
        pfd[n].fd = b->data_listen; pfd[n++].events = POLLIN;
        if (b->scpi_fd >= 0) {
            scpi_idx = n;
            pfd[n].fd = b->scpi_fd; pfd[n++].events = POLLIN;
        }
        if (b->data_fd >= 0) {
            data_idx = n;
            pfd[n].fd = b->data_fd; pfd[n++].events = POLLIN | (b->tx_len ? POLLOUT : 0);
        }
        if (busy) {
            timeout = 0;
        } else if (b->capturing) {
            timeout = 1;
        } else {
            /* Idle, or waiting for the next capture slot/credits (acknowledgments wake up poll). */
            int64_t now = time_us();
            timeout = 100;
            if (b->run && now < b->next_start_us && (b->next_start_us - now + 999) / 1000 < timeout)
                timeout = (int)((b->next_start_us - now + 999) / 1000);
        }
        if (poll(pfd, n, timeout) <= 0)
            continue;

        /* A new client replaces the current one. */
        if (pfd[0].revents & POLLIN) {
            int fd = server_accept(b->scpi_listen, "SCPI");
            if (fd >= 0) {
                scpi_close(b);
                b->scpi_fd = fd;
                scpi_idx   = -1;
            }
        }
        if (pfd[1].revents & POLLIN) {
            int fd = server_accept(b->data_listen, "Data");
            if (fd >= 0) {
                data_close(b);
                b->data_fd = fd;
                data_idx   = -1;
            }
        }
        if (scpi_idx >= 0 && (pfd[scpi_idx].revents & (POLLIN | POLLHUP | POLLERR)))
            scpi_receive(b);
        if (data_idx >= 0 && b->data_fd >= 0 && (pfd[data_idx].revents & (POLLIN | POLLHUP | POLLERR)))
            data_receive(b);
        if (data_idx >= 0 && b->data_fd >= 0 && b->tx_len)
            data_send(b);
    }

    fprintf(stderr, "\nExiting.\n");
    capture_abort(b);
    if (b->scpi_fd >= 0)
        close(b->scpi_fd);
    if (b->data_fd >= 0)
        close(b->data_fd);
    close(b->scpi_listen);
    close(b->data_listen);
    ts_close(b->dev);
    free(b->cap);
    free(b->tx);
    return 0;
}
