/* SPDX-License-Identifier: BSD-2-Clause
 *
 * libthunderscope: internal definitions.
 *
 * Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
 */

#ifndef TS_PRIV_H
#define TS_PRIV_H

#include <stdbool.h>
#include "thunderscope.h"

#define TS_ADC_RATE         1e9     /* HMCAD1511 sample rate (LMK61E2 configuration). */
#define TS_WORD_BYTES       16      /* Gateware stream word (128-bit). */
#define TS_MAX_DECIMATION   ((1 << 24) - 1)

/* Gateware capture configuration (CSRs of gateware/capture.py). */
struct ts_hw_config {
    int      source;
    int      sh;              /* log2(stream channels). */
    int      mode;
    uint32_t decimation;
    int      hires_shift;
    int      trigger_enable;
    int      trigger_type;
    int      trigger_channel; /* Stream channel. */
    int      trigger_lo, trigger_hi;
    uint32_t pre_words;
    uint32_t limit_words;     /* 0: continuous. */
};

struct ts_hw_status {
    int      state;           /* Gateware: 0: Idle, 1: Flush, 2: Armed, 3: Run, 4: Done. */
    int      triggered, forced, overflow;
    uint32_t pre_words;
    int      trigger_offset;
    uint32_t trigger_phase;
};

/* Calibration of a channel. */
struct ts_cal {
    double gain;        /* Correction of the nominal gain. */
    /* Offset DAC, per range (attenuation/preamp/ladder): the output offsets of the PGA/ADC and
     * the trim network make them differ a lot between ranges. */
    double dac_zero[2][2][11]; /* DAC code giving code 0 with 0V on the input. */
    double dac_gain[2][2][11]; /* ADC LSB per DAC LSB. */
};

struct ts_backend {
    const char *name;
    int  (*open)(struct ts_dev *dev, const char *args);
    void (*close)(struct ts_dev *dev);
    int  (*get_info)(struct ts_dev *dev, struct ts_info *info);
    int  (*apply_channels)(struct ts_dev *dev);
    int  (*start)(struct ts_dev *dev);
    int  (*stop)(struct ts_dev *dev);
    int  (*force)(struct ts_dev *dev);
    int  (*read)(struct ts_dev *dev, uint8_t *buf, size_t len, int timeout_ms);
    int  (*status)(struct ts_dev *dev, struct ts_hw_status *status);
    int  (*reg_read)(struct ts_dev *dev, uint32_t addr, uint32_t *value);
    int  (*reg_write)(struct ts_dev *dev, uint32_t addr, uint32_t value);
    int  (*adc_align)(struct ts_dev *dev, int verbose);
    int  (*adc_reg_write)(struct ts_dev *dev, uint8_t reg, uint16_t value);
    int  (*measure_rate)(struct ts_dev *dev, double *rate);
    int  (*ranges_stats)(struct ts_dev *dev, int8_t *min, int8_t *max, int duration_ms);
};

struct ts_dev {
    const struct ts_backend *backend;
    void *priv;

    /* Channels. */
    struct ts_channel      chan[TS_CHANNELS];
    struct ts_channel_info chan_info[TS_CHANNELS];
    struct ts_cal          cal[TS_CHANNELS];
    int                    stream_channels;           /* 1, 2 or 4. */
    int                    channel_map[TS_CHANNELS];
    uint32_t               capture_depth_words;
    int                    attenuation;               /* Input attenuator factor (10, 50...). */
    double                 dac_lsb;                   /* Nominal offset (V, at the PGA input) per DAC LSB. */
    uint64_t               dna;

    /* Capture. */
    bool                   running;
    struct ts_config       config;
    struct ts_capture_info info;
    struct ts_hw_config    hw;
    bool                   positioned;   /* Trigger known: stream start computed. */
    volatile int           abort;        /* ts_capture_abort(): ts_acquire() returns. */
    uint64_t               skip;         /* Bytes to drop at the start of the gateware stream. */
    uint64_t               remaining;    /* Bytes still to deliver (limited captures). */
    uint64_t               bytes_read;
    uint64_t               trigger_frame;
    double                 trigger_fraction;
    int                    forced;
    int64_t                start_ms;
    uint8_t                carry[16];    /* Partial frame kept between reads. */
    int                    carry_len;
};

extern const struct ts_backend ts_backend_pcie;
extern const struct ts_backend ts_backend_sim;

int64_t ts_time_ms(void);
void    ts_cal_default(struct ts_cal *cal, double dac_lsb);

/* Frontend model: gain (dB) from the probe input to the ADC, with nominal values. */
#define TS_ADC_FS_VPP       2.0     /* HMCAD1511 full-scale (V peak-to-peak) at coarse gain 1. */
#define TS_ADC_GAIN         2.0     /* HMCAD1511 coarse gain. */
#define TS_PGA_OUTPUT_DB    8.86    /* LMH6518 output amplifier. */
double  ts_frontend_gain_db(int attenuation, int preamp_db, int ladder_db);
int     ts_channel_set_raw(struct ts_dev *dev, int channel, int attenuation, int preamp_db, int ladder_db, int dac);

#endif /* TS_PRIV_H */
