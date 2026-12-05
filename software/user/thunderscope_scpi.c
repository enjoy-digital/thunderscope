/* SPDX-License-Identifier: BSD-2-Clause
 *
 * thunderscope_scpi: SCPI server (raw socket, port 5025) for scripts (pyvisa, netcat...).
 *
 * This file is part of Thunderscope-LiteX project.
 *
 * Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
 *
 * Commands (short or long form, case insensitive; <n>: 1 to 4):
 *
 *   *IDN?  *RST  *OPC?  *CLS  :SYSTem:ERRor?  :SYSTem:TEMPerature?
 *   :CHANnel<n>:DISPlay {0|1|OFF|ON}     :CHANnel<n>:RANGe <Vpp>      :CHANnel<n>:SCALe <V/div> (8 div)
 *   :CHANnel<n>:OFFSet <V>               :CHANnel<n>:COUPling {DC|AC}  :CHANnel<n>:BWLimit {FULL|<MHz>}
 *   :CHANnel<n>:PROBe <ratio>
 *   :ACQuire:SRATe <Hz>                  :ACQuire:POINts <n>          :ACQuire:MODE {SAMPle|PEAK|HIRes}
 *   :ACQuire:SRATe:LIST?                 :ACQuire:STATe?  (-> triggered,forced,points)
 *   :TRIGger:MODE {OFF|NORMal|AUTO}      :TRIGger:SOURce CHANnel<n>   :TRIGger:SLOPe {POSitive|NEGative|EITHer}
 *   :TRIGger:LEVel <V>                   :TRIGger:POSition <samples before the trigger>
 *   :TRIGger:TIMeout <ms>  (NORMal: gives up after it; AUTO: forced after it)
 *   :SINGle  (or :DIGitize)  Acquires (blocking; check with :ACQuire:STATe? or *OPC?).
 *   :WAVeform:SOURce CHANnel<n>          :WAVeform:FORMat {BYTE|REAL|ASCii}
 *   :WAVeform:PREamble?  (-> points,xincrement,xorigin,yincrement,yorigin; volts = yorigin + yincrement*byte)
 *   :WAVeform:DATA?      (BYTE: int8 or int16 (HIRes), REAL: float32 volts: IEEE 488.2 block; ASCii: volts)
 *
 * All the settings have a query form (returns the actual value).
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <ctype.h>
#include <signal.h>
#include <unistd.h>
#include <getopt.h>
#include <errno.h>
#include <stdarg.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <arpa/inet.h>

#include "thunderscope.h"
#include "ts_cli.h"

enum { FORMAT_BYTE, FORMAT_REAL, FORMAT_ASCII };

struct scope {
    struct ts_dev    *dev;
    struct ts_channel channel[TS_CHANNELS];
    struct ts_config  config;
    int               timeout_ms;
    int               wave_source, wave_format;
    /* Last acquisition. */
    uint8_t          *buf;
    size_t            buf_size;
    int64_t           frames;
    struct ts_capture_info info;
    struct ts_status  status;
    struct ts_channel_info chan_info[TS_CHANNELS];
    /* Error queue (last error only). */
    int               error;
    char              error_text[128];
};

static volatile sig_atomic_t quit;

static void on_signal(int sig)
{
    (void)sig;
    quit = 1;
}

/* SCPI helpers ----------------------------------------------------------------------------------*/

/* Matches a mnemonic ("CHANnel": CHAN or CHANNEL) with an optional numeric suffix. */
static int match(const char *token, const char *mnemonic, int *suffix)
{
    size_t short_len = 0, long_len = strlen(mnemonic), len = strlen(token);
    const char *digits;
    while (mnemonic[short_len] && !islower((unsigned char)mnemonic[short_len]))
        short_len++;
    while (len && isdigit((unsigned char)token[len - 1]))
        len--;
    digits = token + len;
    if (*digits && !suffix)
        return 0;
    if (!((len == short_len && !strncasecmp(token, mnemonic, short_len)) ||
          (len == long_len  && !strncasecmp(token, mnemonic, long_len))))
        return 0;
    if (suffix)
        *suffix = *digits ? atoi(digits) : 1;
    return 1;
}

static void set_error(struct scope *s, int code, const char *text)
{
    s->error = code;
    snprintf(s->error_text, sizeof(s->error_text), "%s", text);
}

static void reply(int fd, const char *fmt, ...)
{
    char line[4096];
    va_list ap;
    int n;
    va_start(ap, fmt);
    n = vsnprintf(line, sizeof(line) - 1, fmt, ap);
    va_end(ap);
    line[n++] = '\n';
    if (write(fd, line, n) < 0)
        return;
}

static int write_all(int fd, const void *data, size_t len)
{
    const char *p = data;
    while (len) {
        ssize_t n = write(fd, p, len);
        if (n <= 0)
            return -1;
        p   += n;
        len -= n;
    }
    return 0;
}

static void scope_defaults(struct scope *s)
{
    int i;
    memset(s->channel, 0, sizeof(s->channel));
    for (i = 0; i < TS_CHANNELS; i++) {
        s->channel[i].enable = (i == 0);
        s->channel[i].range  = 1.0;
        s->channel[i].probe  = 1.0;
        ts_channel_set(s->dev, i, &s->channel[i]);
    }
    memset(&s->config, 0, sizeof(s->config));
    s->config.samplerate = 100e6;
    s->config.samples    = 10000;
    s->config.trigger.mode = TS_TRIGGER_AUTO;
    s->timeout_ms  = 1000;
    s->wave_source = 0;
    s->wave_format = FORMAT_BYTE;
    s->frames      = 0;
    s->error       = 0;
}

static int apply_channel(struct scope *s, int ch)
{
    int ret = ts_channel_set(s->dev, ch, &s->channel[ch]);
    if (ret < 0)
        set_error(s, -222, "Data out of range");
    return ret;
}

static void acquire(struct scope *s)
{
    struct ts_config config = s->config;
    size_t need;
    int i;
    if (config.trigger.mode == TS_TRIGGER_AUTO)
        config.trigger.auto_timeout_ms = s->timeout_ms;
    need = config.samples * 2 * TS_CHANNELS;
    if (need > s->buf_size) {
        free(s->buf);
        s->buf      = malloc(need);
        s->buf_size = s->buf ? need : 0;
    }
    s->frames = 0;
    if (!s->buf) {
        set_error(s, -225, "Out of memory");
        return;
    }
    s->frames = ts_acquire(s->dev, &config, s->buf, s->buf_size, &s->info, &s->status, s->timeout_ms);
    if (s->frames < 0) {
        set_error(s, -200, ts_strerror((int)s->frames));
        s->frames = 0;
    }
    for (i = 0; i < TS_CHANNELS; i++)
        ts_channel_get(s->dev, i, NULL, &s->chan_info[i]);
}

/* Stream channel of the waveform source in the last acquisition (-1: not captured). */
static int wave_slot(struct scope *s)
{
    int i;
    if (s->frames <= 0 || !s->channel[s->wave_source].enable)
        return -1;
    for (i = 0; i < s->info.channels; i++)
        if (s->info.channel_map[i] == s->wave_source)
            return i;
    return -1;
}

static void wave_data(struct scope *s, int fd)
{
    int slot = wave_slot(s);
    size_t values = (size_t)s->frames * (s->info.mode == TS_MODE_PEAK ? 2 : 1), i, len;
    char header[16], digits[12];
    if (slot < 0) {
        set_error(s, -230, "No data for this channel");
        reply(fd, "#10");
        return;
    }
    if (s->wave_format == FORMAT_BYTE) {
        int width = s->info.mode == TS_MODE_HIRES ? 2 : 1;
        int step  = s->info.mode == TS_MODE_SAMPLE ? 1 : 2;
        uint8_t *out = malloc(values * width);
        len = 0;
        for (i = 0; i < (size_t)s->frames; i++) {
            const uint8_t *p = s->buf + i * s->info.frame_bytes + slot * step;
            out[len++] = p[0];
            if (step == 2)
                out[len++] = p[1];
        }
        snprintf(digits, sizeof(digits), "%zu", len);
        snprintf(header, sizeof(header), "#%zu%s", strlen(digits), digits);
        if (write_all(fd, header, strlen(header)) == 0 && write_all(fd, out, len) == 0)
            write_all(fd, "\n", 1);
        free(out);
    } else {
        float *volts = malloc(values * sizeof(float));
        ts_to_volts(s->dev, &s->info, s->buf, s->frames, slot, volts);
        if (s->wave_format == FORMAT_REAL) {
            len = values * sizeof(float);
            snprintf(digits, sizeof(digits), "%zu", len);
            snprintf(header, sizeof(header), "#%zu%s", strlen(digits), digits);
            if (write_all(fd, header, strlen(header)) == 0 && write_all(fd, volts, len) == 0)
                write_all(fd, "\n", 1);
        } else {
            char *text = malloc(values * 16 + 2), *p = text;
            for (i = 0; i < values; i++)
                p += sprintf(p, "%s%.6g", i ? "," : "", volts[i]);
            *p++ = '\n';
            write_all(fd, text, p - text);
            free(text);
        }
        free(volts);
    }
}

/* Command ---------------------------------------------------------------------------------------*/

static void command(struct scope *s, int fd, char *line)
{
    char *tokens[4] = {0}, *arg, *p;
    int ntokens = 0, query = 0, n = 1, ch;
    struct ts_info info;

    while (*line == ' ' || *line == ':')
        line++;
    arg = line;
    while (*arg && !isspace((unsigned char)*arg))
        arg++;
    if (*arg) {
        *arg++ = 0;
        while (isspace((unsigned char)*arg))
            arg++;
    }
    p = arg + strlen(arg);
    while (p > arg && isspace((unsigned char)p[-1]))
        *--p = 0;
    if (!*line)
        return;
    if (line[strlen(line) - 1] == '?') {
        query = 1;
        line[strlen(line) - 1] = 0;
    }
    for (p = strtok(line, ":"); p && ntokens < 4; p = strtok(NULL, ":"))
        tokens[ntokens++] = p;

#define T(i, m)     (ntokens > (i) && match(tokens[i], m, NULL))
#define TN(i, m)    (ntokens > (i) && match(tokens[i], m, &n))
#define IS(a, m)    match(a, m, NULL)

    /* Common commands. */
    if (!strcasecmp(tokens[0], "*IDN") && query) {
        ts_get_info(s->dev, &info);
        reply(fd, "EnjoyDigital,Thunderscope-LiteX (%s),%016llx,0.1", info.backend, (unsigned long long)info.dna);
    } else if (!strcasecmp(tokens[0], "*RST")) {
        scope_defaults(s);
    } else if (!strcasecmp(tokens[0], "*CLS")) {
        s->error = 0;
    } else if (!strcasecmp(tokens[0], "*OPC")) {
        if (query)
            reply(fd, "1");
    } else if (T(0, "SYSTem") && T(1, "ERRor") && query) {
        reply(fd, "%d,\"%s\"", s->error, s->error ? s->error_text : "No error");
        s->error = 0;
    } else if (T(0, "SYSTem") && T(1, "TEMPerature") && query) {
        ts_get_info(s->dev, &info);
        reply(fd, "%.1f", info.temperature);
    }
    /* Channels. */
    else if (TN(0, "CHANnel") && ntokens == 2) {
        struct ts_channel_info ci;
        if (n < 1 || n > TS_CHANNELS) {
            set_error(s, -114, "Header suffix out of range");
            if (query)
                reply(fd, "0");
            return;
        }
        ch = n - 1;
        if (!query) {
            if (T(1, "DISPlay"))
                s->channel[ch].enable = !strcasecmp(arg, "ON") || atoi(arg);
            else if (T(1, "RANGe"))
                s->channel[ch].range = ts_parse_value(arg);
            else if (T(1, "SCALe"))
                s->channel[ch].range = ts_parse_value(arg) * 8;
            else if (T(1, "OFFSet"))
                s->channel[ch].offset = ts_parse_value(arg);
            else if (T(1, "COUPling"))
                s->channel[ch].coupling = !strcasecmp(arg, "AC") ? TS_COUPLING_AC : TS_COUPLING_DC;
            else if (T(1, "BWLimit"))
                s->channel[ch].bandwidth_mhz = (!strcasecmp(arg, "FULL") || !strcasecmp(arg, "OFF")) ? 0 :
                    (int)(ts_parse_value(arg) >= 1e6 ? ts_parse_value(arg) / 1e6 : ts_parse_value(arg));
            else if (T(1, "PROBe"))
                s->channel[ch].probe = atof(arg);
            else {
                set_error(s, -113, "Undefined header");
                return;
            }
            if (apply_channel(s, ch) < 0)
                ts_channel_get(s->dev, ch, &s->channel[ch], NULL);
            return;
        }
        ts_channel_get(s->dev, ch, NULL, &ci);
        if      (T(1, "DISPlay"))  reply(fd, "%d", s->channel[ch].enable);
        else if (T(1, "RANGe"))    reply(fd, "%.6g", ci.range);
        else if (T(1, "SCALe"))    reply(fd, "%.6g", ci.range / 8);
        else if (T(1, "OFFSet"))   reply(fd, "%.6g", ci.volts_offset);
        else if (T(1, "COUPling")) reply(fd, "%s", s->channel[ch].coupling == TS_COUPLING_AC ? "AC" : "DC");
        else if (T(1, "BWLimit"))  reply(fd, s->channel[ch].bandwidth_mhz ? "%d" : "FULL", s->channel[ch].bandwidth_mhz);
        else if (T(1, "PROBe"))    reply(fd, "%.6g", s->channel[ch].probe);
        else {
            set_error(s, -113, "Undefined header");
            reply(fd, "0");
        }
    }
    /* Acquisition. */
    else if (T(0, "ACQuire") && T(1, "SRATe") && T(2, "LIST") && query) {
        double rates[64];
        char text[2048], *t = text;
        int enabled = 0, count, i;
        for (i = 0; i < TS_CHANNELS; i++)
            enabled += s->channel[i].enable;
        count = ts_samplerates(s->dev, enabled, s->config.mode, rates, 64);
        for (i = 0; i < count; i++)
            t += sprintf(t, "%s%.9g", i ? "," : "", rates[i]);
        reply(fd, "%s", text);
    } else if (T(0, "ACQuire") && T(1, "SRATe") && ntokens == 2) {
        if (query) {
            /* Actual rate: from a (not started) configuration of the capture. */
            struct ts_config config = s->config;
            struct ts_capture_info ci;
            config.trigger.mode = TS_TRIGGER_OFF;
            config.samples      = 0;
            if (ts_capture_start(s->dev, &config) == TS_OK) {
                ts_capture_get_info(s->dev, &ci);
                ts_capture_stop(s->dev);
                reply(fd, "%.9g", ci.samplerate);
            } else {
                reply(fd, "%.9g", s->config.samplerate);
            }
        } else {
            s->config.samplerate = ts_parse_value(arg);
        }
    } else if (T(0, "ACQuire") && T(1, "POINts")) {
        if (query) {
            reply(fd, "%llu", (unsigned long long)s->config.samples);
        } else {
            double v = ts_parse_value(arg);
            if (v < 1 || v > 64e6)
                set_error(s, -222, "Data out of range");
            else
                s->config.samples = (uint64_t)v;
        }
    } else if (T(0, "ACQuire") && T(1, "MODE")) {
        if (query)
            reply(fd, "%s", s->config.mode == TS_MODE_PEAK ? "PEAK" : (s->config.mode == TS_MODE_HIRES ? "HIR" : "SAMP"));
        else if (IS(arg, "SAMPle")) s->config.mode = TS_MODE_SAMPLE;
        else if (IS(arg, "PEAK"))   s->config.mode = TS_MODE_PEAK;
        else if (IS(arg, "HIRes"))  s->config.mode = TS_MODE_HIRES;
        else set_error(s, -224, "Illegal parameter value");
    } else if (T(0, "ACQuire") && T(1, "STATe") && query) {
        reply(fd, "%d,%d,%lld", s->frames > 0 && s->status.triggered, s->frames > 0 && s->status.forced, (long long)s->frames);
    }
    /* Trigger. */
    else if (T(0, "TRIGger") && T(1, "MODE")) {
        if (query)
            reply(fd, "%s", s->config.trigger.mode == TS_TRIGGER_OFF ? "OFF" : (s->config.trigger.mode == TS_TRIGGER_AUTO ? "AUTO" : "NORM"));
        else if (IS(arg, "OFF"))    s->config.trigger.mode = TS_TRIGGER_OFF;
        else if (IS(arg, "NORMal")) s->config.trigger.mode = TS_TRIGGER_NORMAL;
        else if (IS(arg, "AUTO"))   s->config.trigger.mode = TS_TRIGGER_AUTO;
        else set_error(s, -224, "Illegal parameter value");
    } else if (T(0, "TRIGger") && T(1, "SOURce")) {
        if (query)
            reply(fd, "CHAN%d", s->config.trigger.channel + 1);
        else if (match(arg, "CHANnel", &n) && n >= 1 && n <= TS_CHANNELS)
            s->config.trigger.channel = n - 1;
        else
            set_error(s, -224, "Illegal parameter value");
    } else if (T(0, "TRIGger") && T(1, "SLOPe")) {
        if (query)
            reply(fd, "%s", s->config.trigger.type == TS_TRIGGER_FALLING ? "NEG" : (s->config.trigger.type == TS_TRIGGER_BOTH ? "EITH" : "POS"));
        else if (IS(arg, "POSitive")) s->config.trigger.type = TS_TRIGGER_RISING;
        else if (IS(arg, "NEGative")) s->config.trigger.type = TS_TRIGGER_FALLING;
        else if (IS(arg, "EITHer"))   s->config.trigger.type = TS_TRIGGER_BOTH;
        else set_error(s, -224, "Illegal parameter value");
    } else if (T(0, "TRIGger") && T(1, "LEVel")) {
        if (query)
            reply(fd, "%.6g", s->config.trigger.level);
        else
            s->config.trigger.level = ts_parse_value(arg);
    } else if (T(0, "TRIGger") && T(1, "POSition")) {
        if (query)
            reply(fd, "%llu", (unsigned long long)s->config.pretrigger);
        else
            s->config.pretrigger = (uint64_t)ts_parse_value(arg);
    } else if (T(0, "TRIGger") && T(1, "TIMeout")) {
        if (query)
            reply(fd, "%d", s->timeout_ms);
        else
            s->timeout_ms = atoi(arg) > 0 ? atoi(arg) : 1000;
    }
    else if ((T(0, "SINGle") || T(0, "DIGitize")) && !query) {
        acquire(s);
    }
    /* Waveform. */
    else if (T(0, "WAVeform") && T(1, "SOURce")) {
        if (query)
            reply(fd, "CHAN%d", s->wave_source + 1);
        else if (match(arg, "CHANnel", &n) && n >= 1 && n <= TS_CHANNELS)
            s->wave_source = n - 1;
        else
            set_error(s, -224, "Illegal parameter value");
    } else if (T(0, "WAVeform") && T(1, "FORMat")) {
        if (query)
            reply(fd, "%s", s->wave_format == FORMAT_REAL ? "REAL" : (s->wave_format == FORMAT_ASCII ? "ASC" : "BYTE"));
        else if (IS(arg, "BYTE"))  s->wave_format = FORMAT_BYTE;
        else if (IS(arg, "REAL"))  s->wave_format = FORMAT_REAL;
        else if (IS(arg, "ASCii")) s->wave_format = FORMAT_ASCII;
        else set_error(s, -224, "Illegal parameter value");
    } else if (T(0, "WAVeform") && T(1, "PREamble") && query) {
        int slot = wave_slot(s);
        if (slot < 0) {
            set_error(s, -230, "No data for this channel");
            reply(fd, "0,0,0,0,0");
        } else {
            const struct ts_channel_info *ci = &s->chan_info[s->wave_source];
            double xorigin = (-(double)s->status.trigger_frame + s->status.trigger_fraction) / s->info.samplerate;
            reply(fd, "%lld,%.9g,%.9g,%.9g,%.9g", (long long)s->frames * (s->info.mode == TS_MODE_PEAK ? 2 : 1),
                1.0 / s->info.samplerate / (s->info.mode == TS_MODE_PEAK ? 2 : 1), xorigin,
                ci->volts_per_lsb / (s->info.mode == TS_MODE_HIRES ? 256 : 1), ci->volts_offset);
        }
    } else if (T(0, "WAVeform") && T(1, "DATA") && query) {
        wave_data(s, fd);
    } else {
        set_error(s, -113, "Undefined header");
        if (query)
            reply(fd, "0");
    }
}

/* Main ------------------------------------------------------------------------------------------*/

int main(int argc, char **argv)
{
    const char *device = NULL, *bind_addr = "127.0.0.1";
    struct sockaddr_in addr;
    struct scope scope;
    struct sigaction sa;
    int port = 5025, server, c, ret, one = 1;

    while ((c = getopt(argc, argv, "hd:p:b:")) != -1) {
        switch (c) {
        case 'd': device = optarg; break;
        case 'p': port = atoi(optarg); break;
        case 'b': bind_addr = optarg; break;
        default:
            printf("Thunderscope SCPI server.\n"
                   "usage: thunderscope_scpi [-d device] [-p port (5025)] [-b bind address (127.0.0.1)]\n");
            return 1;
        }
    }
    memset(&scope, 0, sizeof(scope));
    ret = ts_open(device, &scope.dev);
    if (ret < 0) {
        fprintf(stderr, "Could not open the device: %s.\n", ts_strerror(ret));
        return 1;
    }
    scope_defaults(&scope);

    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_signal; /* No SA_RESTART: accept()/read() return on Ctrl-C. */
    sigaction(SIGINT,  &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
    signal(SIGPIPE, SIG_IGN);

    server = socket(AF_INET, SOCK_STREAM, 0);
    setsockopt(server, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port   = htons(port);
    if (inet_pton(AF_INET, bind_addr, &addr.sin_addr) != 1 ||
        bind(server, (struct sockaddr *)&addr, sizeof(addr)) < 0 || listen(server, 1) < 0) {
        perror("bind");
        return 1;
    }
    fprintf(stderr, "SCPI server on %s:%d.\n", bind_addr, port);

    while (!quit) {
        char line[4096];
        size_t len = 0;
        int client = accept(server, NULL, NULL);
        if (client < 0)
            continue;
        setsockopt(client, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
        while (!quit) {
            char ch;
            ssize_t r = read(client, &ch, 1);
            if (r <= 0)
                break;
            if (ch == '\n' || ch == ';') {
                line[len] = 0;
                command(&scope, client, line);
                len = 0;
            } else if (ch != '\r' && len < sizeof(line) - 1) {
                line[len++] = ch;
            }
        }
        close(client);
    }
    close(server);
    free(scope.buf);
    ts_close(scope.dev);
    return 0;
}
