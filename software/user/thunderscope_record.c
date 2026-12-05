/* SPDX-License-Identifier: BSD-2-Clause
 *
 * thunderscope_record: capture to a file (raw, CSV, WAV, SigMF).
 *
 * This file is part of Thunderscope-LiteX project.
 *
 * Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <signal.h>
#include <getopt.h>
#include <time.h>

#include "thunderscope.h"
#include "ts_cli.h"

static volatile sig_atomic_t stop;

static void on_signal(int sig)
{
    (void)sig;
    stop = 1;
}

static void help(void)
{
    printf("Thunderscope capture to file.\n"
           "usage: thunderscope_record [options] [file]   (default/'-': raw to stdout)\n"
           "\n"
           "-d device          pcie:/dev/litepcie0 (default), sim, sim:key=value,...\n"
           "-c channels        Channels: 1 (default), 1,2, 1-4...\n"
           "-r samplerate      Sample rate per channel (default: maximum). Ex: 100M, 1e6.\n"
           "-n samples         Samples per channel (default: 0: until Ctrl-C).\n"
           "-m mode            sample (default), peak, hires.\n"
           "-f format          raw (default), csv, wav, sigmf (from the file extension when omitted).\n"
           "\n"
           "--range V          Full-scale (V peak-to-peak, default: 1).\n"
           "--offset V         Voltage at the center of the range (default: 0).\n"
           "--coupling dc|ac   Coupling (default: dc).\n"
           "--bw MHz           Bandwidth limit: 20, 100, 200, 350, 650, 750 (default: full).\n"
           "--probe N          Probe attenuation (default: 1).\n"
           "\n"
           "-t type            Trigger: rising, falling, both, enter, exit (default: no trigger).\n"
           "--level V          Trigger level (default: 0).\n"
           "--level2 V         Upper bound of the window (enter/exit).\n"
           "--hysteresis V     Trigger hysteresis (default: 2%% of the range).\n"
           "--trigger-channel N (default: first channel)\n"
           "--pre samples      Samples before the trigger (default: 0).\n"
           "--auto ms          Auto trigger after this time (default: wait for the trigger).\n"
           "--source ramp|counter  Gateware test source instead of the ADC.\n");
    exit(1);
}

static void put_le(FILE *f, uint32_t v, int bytes)
{
    while (bytes--) {
        fputc(v & 0xff, f);
        v >>= 8;
    }
}

static void wav_header(FILE *f, const struct ts_capture_info *info, uint64_t data_bytes)
{
    int bits     = info->mode == TS_MODE_HIRES ? 16 : 8;
    int channels = info->channels * (info->mode == TS_MODE_PEAK ? 2 : 1);
    uint32_t rate = info->samplerate > 4e9 ? 4000000000u : (uint32_t)info->samplerate;
    uint32_t size = data_bytes > 0xffffffd0ull ? 0xffffffd0u : (uint32_t)data_bytes;
    fwrite("RIFF", 1, 4, f); put_le(f, 36 + size, 4);
    fwrite("WAVEfmt ", 1, 8, f); put_le(f, 16, 4);
    put_le(f, 1, 2); put_le(f, channels, 2); put_le(f, rate, 4);
    put_le(f, rate * channels * bits / 8, 4); put_le(f, channels * bits / 8, 2); put_le(f, bits, 2);
    fwrite("data", 1, 4, f); put_le(f, size, 4);
}

int main(int argc, char **argv)
{
    enum { OPT_RANGE = 256, OPT_OFFSET, OPT_COUPLING, OPT_BW, OPT_PROBE, OPT_LEVEL, OPT_LEVEL2, OPT_HYST,
           OPT_TRIG_CH, OPT_PRE, OPT_AUTO, OPT_SOURCE };
    static const struct option options[] = {
        {"range", 1, 0, OPT_RANGE}, {"offset", 1, 0, OPT_OFFSET}, {"coupling", 1, 0, OPT_COUPLING},
        {"bw", 1, 0, OPT_BW}, {"probe", 1, 0, OPT_PROBE}, {"level", 1, 0, OPT_LEVEL}, {"level2", 1, 0, OPT_LEVEL2},
        {"hysteresis", 1, 0, OPT_HYST}, {"trigger-channel", 1, 0, OPT_TRIG_CH}, {"pre", 1, 0, OPT_PRE},
        {"auto", 1, 0, OPT_AUTO}, {"source", 1, 0, OPT_SOURCE}, {"help", 0, 0, 'h'}, {0, 0, 0, 0},
    };
    static uint8_t buf[1 << 20];
    static float   volts[TS_CHANNELS][2 * (1 << 20) / 2];
    const char *device = NULL, *file = "-", *format = NULL;
    struct ts_channel channel = {.enable = 1, .range = 1.0, .probe = 1.0};
    struct ts_config  config;
    struct ts_capture_info info;
    struct ts_status status;
    struct ts_dev *dev;
    char data_name[1024];
    FILE *out;
    int mask = 1, trigger_channel = -1, c, i, ret;
    uint64_t total = 0;
    time_t start;

    memset(&config, 0, sizeof(config));
    config.samplerate = 1e9;
    while ((c = getopt_long(argc, argv, "hd:c:r:n:m:f:t:", options, NULL)) != -1) {
        switch (c) {
        case 'd': device = optarg; break;
        case 'c': mask = ts_parse_channels(optarg); if (mask < 0) help(); break;
        case 'r': config.samplerate = ts_parse_value(optarg); break;
        case 'n': config.samples = (uint64_t)ts_parse_value(optarg); break;
        case 'm': config.mode = ts_parse_mode(optarg); if (config.mode < 0) help(); break;
        case 'f': format = optarg; break;
        case 't':
            config.trigger.type = ts_parse_trigger_type(optarg);
            if (config.trigger.type < 0)
                help();
            if (config.trigger.mode == TS_TRIGGER_OFF)
                config.trigger.mode = TS_TRIGGER_NORMAL;
            break;
        case OPT_RANGE:    channel.range  = ts_parse_value(optarg); break;
        case OPT_OFFSET:   channel.offset = ts_parse_value(optarg); break;
        case OPT_COUPLING: channel.coupling = !strcasecmp(optarg, "ac") ? TS_COUPLING_AC : TS_COUPLING_DC; break;
        case OPT_BW:       channel.bandwidth_mhz = atoi(optarg); break;
        case OPT_PROBE:    channel.probe = atof(optarg); break;
        case OPT_LEVEL:    config.trigger.level  = ts_parse_value(optarg); break;
        case OPT_LEVEL2:   config.trigger.level2 = ts_parse_value(optarg); break;
        case OPT_HYST:     config.trigger.hysteresis = ts_parse_value(optarg); break;
        case OPT_TRIG_CH:  trigger_channel = atoi(optarg) - 1; break;
        case OPT_PRE:      config.pretrigger = (uint64_t)ts_parse_value(optarg); break;
        case OPT_AUTO:
            config.trigger.mode = TS_TRIGGER_AUTO;
            config.trigger.auto_timeout_ms = atoi(optarg);
            break;
        case OPT_SOURCE:
            config.source = !strcmp(optarg, "ramp") ? TS_SOURCE_RAMP : (!strcmp(optarg, "counter") ? TS_SOURCE_COUNTER : -1);
            if (config.source < 0)
                help();
            break;
        default: help();
        }
    }
    if (optind < argc)
        file = argv[optind];
    if (!format) {
        const char *ext = strrchr(file, '.');
        format = "raw";
        if (ext && (!strcmp(ext, ".csv") || !strcmp(ext, ".wav")))
            format = ext + 1;
        if (ext && !strncmp(ext, ".sigmf", 6))
            format = "sigmf";
    }
    if (strcmp(format, "raw") && strcmp(format, "csv") && strcmp(format, "wav") && strcmp(format, "sigmf"))
        help();
    if (config.trigger.mode == TS_TRIGGER_AUTO && config.trigger.type < 0)
        config.trigger.type = TS_TRIGGER_RISING;

    ret = ts_open(device, &dev);
    if (ret < 0) {
        fprintf(stderr, "Could not open the device: %s.\n", ts_strerror(ret));
        return 1;
    }
    for (i = 0; i < TS_CHANNELS; i++) {
        struct ts_channel ch = channel;
        ch.enable = (mask >> i) & 1;
        ret = ts_channel_set(dev, i, &ch);
        if (ret < 0) {
            fprintf(stderr, "Invalid channel configuration: %s.\n", ts_strerror(ret));
            return 1;
        }
        if (ch.enable && trigger_channel < 0)
            trigger_channel = i;
    }
    config.trigger.channel = trigger_channel;

    /* Output. */
    snprintf(data_name, sizeof(data_name), "%s", file);
    if (!strcmp(format, "sigmf")) {
        char *ext = strstr(data_name, ".sigmf");
        if (ext)
            *ext = 0;
        strncat(data_name, ".sigmf-data", sizeof(data_name) - strlen(data_name) - 1);
    }
    out = !strcmp(file, "-") ? stdout : fopen(data_name, "wb");
    if (!out) {
        perror(data_name);
        return 1;
    }

    ret = ts_capture_start(dev, &config);
    if (ret < 0) {
        fprintf(stderr, "Could not start the capture: %s.\n", ts_strerror(ret));
        return 1;
    }
    ts_capture_get_info(dev, &info);
    fprintf(stderr, "%d channel(s), %.6g S/s (decimation %u), %s%s\n", info.channels, info.samplerate, info.decimation,
        info.mode == TS_MODE_PEAK ? "peak" : (info.mode == TS_MODE_HIRES ? "hires" : "sample"),
        config.trigger.mode != TS_TRIGGER_OFF ? ", waiting for the trigger..." : "");

    if (!strcmp(format, "wav"))
        wav_header(out, &info, config.samples * info.frame_bytes);
    if (!strcmp(format, "csv")) {
        fprintf(out, "time");
        for (i = 0; i < info.channels; i++) {
            if (!((mask >> info.channel_map[i]) & 1))
                continue;
            if (info.mode == TS_MODE_PEAK)
                fprintf(out, ",ch%d_min,ch%d_max", info.channel_map[i] + 1, info.channel_map[i] + 1);
            else
                fprintf(out, ",ch%d", info.channel_map[i] + 1);
        }
        fprintf(out, "\n");
    }

    signal(SIGINT,  on_signal);
    signal(SIGTERM, on_signal);
    signal(SIGPIPE, on_signal);
    start = time(NULL);
    while (!stop) {
        size_t frames, k;
        ret = ts_capture_read(dev, buf, sizeof(buf), 200);
        if (ret == TS_ERR_EOF)
            break;
        if (ret < 0) {
            fprintf(stderr, "Capture error: %s.\n", ts_strerror(ret));
            break;
        }
        if (ret == 0)
            continue;
        frames = ret / info.frame_bytes;
        if (!strcmp(format, "csv")) {
            ts_capture_status(dev, &status);
            for (i = 0; i < info.channels; i++)
                ts_to_volts(dev, &info, buf, frames, i, volts[i]);
            for (k = 0; k < frames; k++) {
                /* Time relative to the trigger. */
                fprintf(out, "%.9e", ((double)(total + k) - (double)status.trigger_frame + status.trigger_fraction) / info.samplerate);
                for (i = 0; i < info.channels; i++) {
                    if (!((mask >> info.channel_map[i]) & 1))
                        continue;
                    if (info.mode == TS_MODE_PEAK)
                        fprintf(out, ",%.6g,%.6g", volts[i][2 * k], volts[i][2 * k + 1]);
                    else
                        fprintf(out, ",%.6g", volts[i][k]);
                }
                fprintf(out, "\n");
            }
        } else if (!strcmp(format, "wav") && info.mode != TS_MODE_HIRES) {
            for (k = 0; k < (size_t)ret; k++)
                buf[k] ^= 0x80; /* 8-bit WAV is unsigned. */
            fwrite(buf, 1, ret, out);
        } else {
            fwrite(buf, 1, ret, out);
        }
        if (ferror(out))
            break;
        total += frames;
    }
    ts_capture_status(dev, &status);
    ts_capture_stop(dev);

    if (!strcmp(format, "wav") && out != stdout && fseek(out, 0, SEEK_SET) == 0)
        wav_header(out, &info, total * info.frame_bytes);
    if (out != stdout)
        fclose(out);

    if (!strcmp(format, "sigmf") && strcmp(file, "-")) {
        char meta_name[1024];
        char date[32];
        FILE *meta;
        snprintf(meta_name, sizeof(meta_name), "%s", data_name);
        strcpy(strstr(meta_name, ".sigmf-data"), ".sigmf-meta");
        strftime(date, sizeof(date), "%Y-%m-%dT%H:%M:%SZ", gmtime(&start));
        meta = fopen(meta_name, "w");
        if (!meta) {
            perror(meta_name);
            return 1;
        }
        fprintf(meta, "{\n  \"global\": {\n    \"core:datatype\": \"%s\",\n    \"core:sample_rate\": %.9g,\n"
            "    \"core:num_channels\": %d,\n    \"core:version\": \"1.0.0\",\n    \"core:hw\": \"Thunderscope (LiteX)\",\n"
            "    \"core:recorder\": \"thunderscope_record\",\n    \"thunderscope:mode\": \"%s\",\n    \"thunderscope:volts_per_lsb\": [",
            info.mode == TS_MODE_HIRES ? "ri16_le" : "ri8", info.samplerate,
            info.channels * (info.mode == TS_MODE_PEAK ? 2 : 1),
            info.mode == TS_MODE_PEAK ? "peak" : (info.mode == TS_MODE_HIRES ? "hires" : "sample"));
        for (i = 0; i < info.channels; i++) {
            struct ts_channel_info ci;
            ts_channel_get(dev, info.channel_map[i], NULL, &ci);
            fprintf(meta, "%s%.9g", i ? ", " : "", ci.volts_per_lsb / (info.mode == TS_MODE_HIRES ? 256 : 1));
        }
        fprintf(meta, "],\n    \"thunderscope:volts_offset\": [");
        for (i = 0; i < info.channels; i++) {
            struct ts_channel_info ci;
            ts_channel_get(dev, info.channel_map[i], NULL, &ci);
            fprintf(meta, "%s%.9g", i ? ", " : "", ci.volts_offset);
        }
        fprintf(meta, "]\n  },\n  \"captures\": [\n    {\"core:sample_start\": 0, \"core:datetime\": \"%s\"}\n  ],\n"
            "  \"annotations\": [", date);
        if (status.triggered && config.trigger.mode != TS_TRIGGER_OFF)
            fprintf(meta, "\n    {\"core:sample_start\": %llu, \"core:sample_count\": 1, \"core:label\": \"trigger\"}\n  ",
                (unsigned long long)status.trigger_frame);
        fprintf(meta, "]\n}\n");
        fclose(meta);
    }

    fprintf(stderr, "%llu samples per channel", (unsigned long long)total);
    if (config.trigger.mode != TS_TRIGGER_OFF && status.triggered)
        fprintf(stderr, ", trigger%s at sample %llu", status.forced ? " (forced)" : "", (unsigned long long)status.trigger_frame);
    fprintf(stderr, ".\n");
    ts_close(dev);
    return (ret < 0 && ret != TS_ERR_EOF) ? 1 : 0;
}
