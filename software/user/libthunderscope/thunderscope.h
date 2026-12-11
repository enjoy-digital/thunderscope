/* SPDX-License-Identifier: BSD-2-Clause
 *
 * libthunderscope: Thunderscope-LiteX host library.
 *
 * This file is part of Thunderscope-LiteX project.
 *
 * Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
 *
 * One API for the real board (LitePCIe) and for a simulated device:
 *
 *   ts_open("pcie:/dev/litepcie0", &dev);      // or "/dev/litepcie0"
 *   ts_open("sim", &dev);                      // or "sim:signal=square,freq=1e6,amp=0.3,noise=0.01"
 *
 *   ts_channel_set(dev, 0, &channel);          // Volts: range, offset, coupling, bandwidth.
 *   ts_capture_start(dev, &config);            // Sample rate, mode, trigger, length.
 *   ts_capture_read(dev, buf, len, timeout);   // Stream of frames (see ts_capture_info).
 *   ts_capture_stop(dev);
 */

#ifndef THUNDERSCOPE_H
#define THUNDERSCOPE_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TS_CHANNELS 4

/* Errors (negative return values). */
#define TS_OK             0
#define TS_ERR_IO        -1  /* Device access failed. */
#define TS_ERR_ARG       -2  /* Invalid argument/configuration. */
#define TS_ERR_STATE     -3  /* Not allowed in the current state. */
#define TS_ERR_OVERFLOW  -4  /* Host too slow: capture stopped by the gateware. */
#define TS_ERR_EOF       -5  /* Capture complete (all the requested samples were read). */
#define TS_ERR_NODEV     -6  /* No (or not a Thunderscope) device. */
#define TS_ERR_UNSUP     -7  /* Not supported by this device/backend. */
#define TS_ERR_ALIGN     -8  /* ADC lanes alignment failed. */

enum ts_coupling     { TS_COUPLING_DC = 0, TS_COUPLING_AC = 1 };
enum ts_mode         { TS_MODE_SAMPLE = 0, TS_MODE_PEAK = 1, TS_MODE_HIRES = 2 };
enum ts_source       { TS_SOURCE_ADC = 0, TS_SOURCE_RAMP = 1, TS_SOURCE_COUNTER = 2 };
enum ts_trigger_mode { TS_TRIGGER_OFF = 0, TS_TRIGGER_NORMAL = 1, TS_TRIGGER_AUTO = 2 };
enum ts_trigger_type {
    TS_TRIGGER_RISING  = 0,
    TS_TRIGGER_FALLING = 1,
    TS_TRIGGER_BOTH    = 2,
    TS_TRIGGER_ENTER   = 3, /* Enters the [level, level2[ window. */
    TS_TRIGGER_EXIT    = 4, /* Leaves the [level, level2[ window. */
};
enum ts_state { TS_STATE_IDLE = 0, TS_STATE_ARMED = 1, TS_STATE_RUN = 2, TS_STATE_DONE = 3 };

struct ts_dev;

struct ts_info {
    char     ident[256];     /* Gateware identifier. */
    char     backend[16];    /* "pcie" or "sim". */
    uint64_t dna;            /* FPGA DNA (unique ID). */
    double   temperature;    /* FPGA temperature (C). */
    double   vccint, vccaux, vccbram;
    double   adc_rate;       /* ADC sample rate (S/s, all channels). */
    uint32_t capture_depth;  /* Capture FIFO depth (bytes): maximum pre-trigger. */
    int      frontend_power_good, adc_power_good;
};

struct ts_channel {
    int    enable;
    int    coupling;       /* enum ts_coupling. */
    double range;          /* Requested full-scale (V peak-to-peak, at the input of the probe). */
    double offset;         /* Voltage (at the input of the probe) shown at the center of the range. */
    int    bandwidth_mhz;  /* 20, 100, 200, 350, 650, 750 or 0 (full). */
    double probe;          /* Probe attenuation (1, 10...). */
};

/* Actual settings of a channel: volts = code * volts_per_lsb + volts_offset (code: signed 8-bit). */
struct ts_channel_info {
    double range;          /* Actual full-scale (V peak-to-peak). */
    double volts_per_lsb;
    double volts_offset;
    int    attenuation;    /* Frontend attenuator: 1 or 10. */
    int    preamp_db;      /* PGA preamp: 10 or 30dB. */
    int    ladder_db;      /* PGA ladder attenuation: 0 to 20dB. */
    int    dac;            /* Offset DAC code. */
};

struct ts_trigger {
    int    mode;            /* enum ts_trigger_mode. */
    int    type;            /* enum ts_trigger_type. */
    int    channel;
    double level;           /* V. */
    double level2;          /* V (ENTER/EXIT: upper bound of the window). */
    double hysteresis;      /* V (edges; 0: default, 2% of the range). */
    int    auto_timeout_ms; /* AUTO: forced after this time without trigger (0: 100ms). */
};

struct ts_config {
    double   samplerate;    /* Requested (per channel); see ts_capture_info for the actual one. */
    int      mode;          /* enum ts_mode. */
    int      source;        /* enum ts_source (test sources: raw bytes, no trigger). */
    uint64_t samples;       /* Frames to capture (0: continuous). */
    uint64_t pretrigger;    /* Frames before the trigger. */
    struct ts_trigger trigger;
};

/* Stream format of the running capture.
 *
 * The stream is a sequence of frames; a frame has one value per stream channel (`channels`, in
 * `channel_map` order):
 * - SAMPLE: 1 signed byte per channel.
 * - PEAK  : 2 signed bytes per channel (min, max).
 * - HIRES : 1 signed 16-bit (little-endian) per channel, in 1/256 of LSB.
 */
struct ts_capture_info {
    double   samplerate;           /* Frames per second. */
    uint32_t decimation;
    int      mode;
    int      channels;             /* Stream channels: 1, 2 or 4. */
    int      channel_map[TS_CHANNELS]; /* Input of each stream channel. */
    int      frame_bytes;
    uint64_t samples;
    uint64_t pretrigger;
};

struct ts_status {
    int      state;            /* enum ts_state. */
    int      triggered;
    int      forced;           /* Triggered by ts_capture_force()/AUTO timeout. */
    int      overflow;
    uint64_t trigger_frame;    /* Frame of the trigger in the stream (valid once triggered). */
    double   trigger_fraction; /* Trigger position before that frame (0 to 1 frame). */
    uint64_t frames_read;
};

/* Device. */
int  ts_open(const char *path, struct ts_dev **dev);
void ts_close(struct ts_dev *dev);
int  ts_get_info(struct ts_dev *dev, struct ts_info *info);
const char *ts_strerror(int err);

/* Channels (applied directly; not while a capture is running). */
int  ts_channel_set(struct ts_dev *dev, int channel, const struct ts_channel *config);
int  ts_channel_get(struct ts_dev *dev, int channel, struct ts_channel *config, struct ts_channel_info *info);
int  ts_ranges(struct ts_dev *dev, double *ranges, int max);  /* Available full-scales (V, 1X probe). */

/* Sample rates available with `channels` enabled channels (decreasing; returns the count). */
int  ts_samplerates(struct ts_dev *dev, int channels, int mode, double *rates, int max);

/* Capture. */
int  ts_capture_start(struct ts_dev *dev, const struct ts_config *config);
int  ts_capture_get_info(struct ts_dev *dev, struct ts_capture_info *info);
int  ts_capture_read(struct ts_dev *dev, void *buf, size_t len, int timeout_ms); /* Bytes (whole frames), 0: timeout, < 0: error. */
int  ts_capture_status(struct ts_dev *dev, struct ts_status *status);
int  ts_capture_force(struct ts_dev *dev);
int  ts_capture_stop(struct ts_dev *dev);
int  ts_capture_abort(struct ts_dev *dev); /* From another thread: makes the ts_acquire() in progress return. */

/* Single-shot helper: starts, reads `config->samples` frames to buf (samples * frame_bytes) and stops.
 * Returns the number of frames read; 0 when not triggered within timeout_ms (NORMAL mode) or aborted.
 * timeout_ms (and the AUTO timeout) count from the end of the pre-trigger part: a trigger cannot
 * come before it is recorded. */
int64_t ts_acquire(struct ts_dev *dev, const struct ts_config *config, void *buf, size_t len,
    struct ts_capture_info *info, struct ts_status *status, int timeout_ms);

/* Conversion of one stream channel of `frames` frames to volts (PEAK: 2 values per frame: min, max). */
int  ts_to_volts(struct ts_dev *dev, const struct ts_capture_info *info, const void *buf, size_t frames,
    int stream_channel, float *volts);

/* Maintenance. */
int  ts_reg_read(struct ts_dev *dev, uint32_t addr, uint32_t *value);
int  ts_reg_write(struct ts_dev *dev, uint32_t addr, uint32_t value);
int  ts_adc_align(struct ts_dev *dev, int verbose);          /* LVDS lanes eye scan/centering. */
int  ts_adc_reg_write(struct ts_dev *dev, uint8_t reg, uint16_t value); /* Debug: raw ADC register (SPI). */
int  ts_adc_measure_rate(struct ts_dev *dev, double *rate);  /* Measured ADC sample rate (S/s). */
int  ts_ranges_stats(struct ts_dev *dev, int8_t min[TS_CHANNELS], int8_t max[TS_CHANNELS], int duration_ms);
int  ts_calibrate(struct ts_dev *dev, int verbose);          /* Offset self-calibration (inputs open/grounded). */
int  ts_calibration_save(struct ts_dev *dev, const char *path); /* path NULL: default per-device file. */
int  ts_calibration_load(struct ts_dev *dev, const char *path);

#ifdef __cplusplus
}
#endif

#endif /* THUNDERSCOPE_H */
