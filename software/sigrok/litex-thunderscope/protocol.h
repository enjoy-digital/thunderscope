/*
 * This file is part of the libsigrok project.
 *
 * Copyright (C) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#ifndef LIBSIGROK_HARDWARE_LITEX_THUNDERSCOPE_PROTOCOL_H
#define LIBSIGROK_HARDWARE_LITEX_THUNDERSCOPE_PROTOCOL_H

#include <stdint.h>
#include <glib.h>
#include <libsigrok/libsigrok.h>
#include "libsigrok-internal.h"
#include <thunderscope.h>

#define LOG_PREFIX "litex-thunderscope"

#define NUM_CHANNELS		TS_CHANNELS

/*
 * The full-scale range of a channel (ADC: 8-bit) is shown on 8 vertical
 * divisions: range = 8 * vdiv. The frontend only has a discrete set of
 * ranges, libthunderscope selects the smallest one that covers the request.
 */
#define NUM_VDIV		8

/* Available with 1, 2 and 4 channels. */
#define DEFAULT_SAMPLERATE	SR_MHZ(50)
#define DEFAULT_VDIV		6 /* 100mV/div. */
#define DEFAULT_LIMIT_FRAMES	1

/* Raw data read per call (bytes, multiple of all the frame sizes). */
#define RAW_BUFFER_SIZE		(1024 * 1024)
/* Maximum time spent in a read (ms). */
#define READ_TIMEOUT_MS		10

#define MAX_SAMPLERATES		64

enum {
	TRIGGER_SOURCE_OFF = 0,
	/* Then CH1..CH4. */
};

struct dev_context {
	/* Device. */
	char *conn;
	struct ts_dev *dev;
	double range_min;
	double range_max;

	/* Settings. */
	uint64_t samplerate;
	uint64_t limit_samples;
	uint64_t limit_msec;
	uint64_t limit_frames;
	uint64_t capture_ratio;
	gboolean peak_detection;
	gboolean averaging;
	int trigger_source;
	int trigger_slope;
	double trigger_level;
	int vdiv[NUM_CHANNELS];
	int coupling[NUM_CHANNELS];
	double offset[NUM_CHANNELS];
	uint64_t probe_factor[NUM_CHANNELS];

	/* Acquisition. */
	gboolean acquiring;
	gboolean in_frame;
	gboolean trigger_sent;
	struct ts_config config;
	struct ts_capture_info info;
	struct sr_channel *channels[NUM_CHANNELS];
	int digits[NUM_CHANNELS];
	unsigned int values_per_frame;
	uint64_t frame_samples;
	uint64_t samples_sent;
	uint64_t num_frames;
	uint8_t *raw;
	float *volts;
};

SR_PRIV extern const uint64_t litex_thunderscope_vdivs[16][2];

SR_PRIV int litex_thunderscope_mode(const struct dev_context *devc);
SR_PRIV int litex_thunderscope_samplerates(const struct sr_dev_inst *sdi,
		uint64_t *rates, unsigned int max);
SR_PRIV int litex_thunderscope_start(const struct sr_dev_inst *sdi);
SR_PRIV int litex_thunderscope_stop(struct sr_dev_inst *sdi);
SR_PRIV int litex_thunderscope_receive_data(int fd, int revents, void *cb_data);

#endif
