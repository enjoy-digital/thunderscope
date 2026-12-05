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

#include <config.h>
#include <math.h>
#include <string.h>
#include "protocol.h"

SR_PRIV const uint64_t litex_thunderscope_vdivs[16][2] = {
	/* millivolts */
	{ 1, 1000 },
	{ 2, 1000 },
	{ 5, 1000 },
	{ 10, 1000 },
	{ 20, 1000 },
	{ 50, 1000 },
	{ 100, 1000 },
	{ 200, 1000 },
	{ 500, 1000 },
	/* volts */
	{ 1, 1 },
	{ 2, 1 },
	{ 5, 1 },
	{ 10, 1 },
	{ 20, 1 },
	{ 50, 1 },
	{ 100, 1 },
};

SR_PRIV int litex_thunderscope_mode(const struct dev_context *devc)
{
	if (devc->peak_detection)
		return TS_MODE_PEAK;
	if (devc->averaging)
		return TS_MODE_HIRES;

	return TS_MODE_SAMPLE;
}

/*
 * Sample rates (ascending) for the enabled channels and the current mode.
 *
 * In peak detection mode the device produces a (min, max) pair per sample
 * period; both values are sent as samples, the sample rate seen by the
 * frontends is thus twice the rate of the pairs.
 */
SR_PRIV int litex_thunderscope_samplerates(const struct sr_dev_inst *sdi,
		uint64_t *rates, unsigned int max)
{
	struct dev_context *devc;
	struct sr_channel *ch;
	GSList *l;
	double ts_rates[MAX_SAMPLERATES], value;
	uint64_t rate;
	unsigned int num_rates;
	int num_channels, mode, count, i;

	devc = sdi->priv;
	if (!devc->dev)
		return SR_ERR_DEV_CLOSED;

	num_channels = 0;
	for (l = sdi->channels; l; l = l->next) {
		ch = l->data;
		if (ch->enabled)
			num_channels++;
	}
	if (num_channels == 0)
		num_channels = 1;

	mode = litex_thunderscope_mode(devc);
	count = ts_samplerates(devc->dev, num_channels, mode, ts_rates,
			MAX_SAMPLERATES);
	if (count <= 0)
		return SR_ERR;

	num_rates = 0;
	for (i = count - 1; i >= 0 && num_rates < max; i--) {
		value = ts_rates[i] * (mode == TS_MODE_PEAK ? 2 : 1);
		rate = (uint64_t)llround(value);
		/*
		 * Only the rates that are a whole number of Hz, except with
		 * averaging: its rates (power of 2 divisions) are rounded.
		 */
		if (mode != TS_MODE_HIRES && fabs(value - rate) > 1e-6)
			continue;
		if (rate == 0 || (num_rates && rates[num_rates - 1] == rate))
			continue;
		rates[num_rates++] = rate;
	}

	return num_rates;
}

/* Sample rate of the device the closest to the requested one. */
static uint64_t closest_samplerate(const struct sr_dev_inst *sdi,
		uint64_t samplerate)
{
	uint64_t rates[MAX_SAMPLERATES], best;
	double ratio, best_ratio;
	int count, i;

	count = litex_thunderscope_samplerates(sdi, rates, MAX_SAMPLERATES);
	if (count <= 0)
		return samplerate;

	best = rates[0];
	best_ratio = 0;
	for (i = 0; i < count; i++) {
		ratio = fabs(log((double)rates[i] / (double)samplerate));
		if (i == 0 || ratio < best_ratio) {
			best = rates[i];
			best_ratio = ratio;
		}
	}

	return best;
}

static void send_packet(const struct sr_dev_inst *sdi, uint16_t type)
{
	struct sr_datafeed_packet packet;

	packet.type = type;
	packet.payload = NULL;
	sr_session_send(sdi, &packet);
}

static int configure_channels(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	struct sr_channel *ch;
	struct ts_channel config;
	struct ts_channel_info info;
	const uint64_t *vdiv;
	GSList *l;
	double lsb;
	int num_enabled, i, ret;

	devc = sdi->priv;

	memset(devc->channels, 0, sizeof(devc->channels));
	num_enabled = 0;
	for (l = sdi->channels; l; l = l->next) {
		ch = l->data;
		if (ch->index < 0 || ch->index >= NUM_CHANNELS || !ch->enabled)
			continue;
		devc->channels[ch->index] = ch;
		num_enabled++;
	}
	if (num_enabled == 0) {
		sr_err("No channel enabled.");
		return SR_ERR_ARG;
	}

	for (i = 0; i < NUM_CHANNELS; i++) {
		vdiv = litex_thunderscope_vdivs[devc->vdiv[i]];
		memset(&config, 0, sizeof(config));
		config.enable = devc->channels[i] != NULL;
		config.coupling = devc->coupling[i];
		config.range = NUM_VDIV * (double)vdiv[0] / (double)vdiv[1];
		config.offset = devc->offset[i];
		config.bandwidth_mhz = 0;
		config.probe = devc->probe_factor[i];
		ret = ts_channel_set(devc->dev, i, &config);
		if (ret < 0) {
			sr_err("Failed to configure CH%d: %s.", i + 1,
				ts_strerror(ret));
			return SR_ERR;
		}
		ts_channel_get(devc->dev, i, NULL, &info);
		sr_dbg("CH%d: %s, range %gV (requested %gV), offset %gV.",
			i + 1, config.enable ? "on" : "off", info.range,
			config.range, config.offset);

		/* Significant digits: from the size of the LSB. */
		lsb = info.volts_per_lsb;
		if (litex_thunderscope_mode(devc) == TS_MODE_HIRES)
			lsb /= 256;
		devc->digits[i] = MAX(0, (int)ceil(-log10(lsb)));
	}

	return SR_OK;
}

/* Starts the capture of a frame (or of the stream when there is no limit). */
static int start_capture(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	int ret;

	devc = sdi->priv;

	ret = ts_capture_start(devc->dev, &devc->config);
	if (ret < 0) {
		sr_err("Failed to start the capture: %s.", ts_strerror(ret));
		return SR_ERR;
	}
	ts_capture_get_info(devc->dev, &devc->info);

	devc->samples_sent = 0;
	devc->trigger_sent = FALSE;

	return SR_OK;
}

SR_PRIV int litex_thunderscope_start(const struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	struct ts_config *config;
	uint64_t limit, samplerate, frames, pretrigger;
	int ret;

	devc = sdi->priv;
	config = &devc->config;

	if ((ret = configure_channels(sdi)) != SR_OK)
		return ret;

	memset(config, 0, sizeof(*config));
	config->mode = litex_thunderscope_mode(devc);
	config->source = TS_SOURCE_ADC;
	devc->values_per_frame = (config->mode == TS_MODE_PEAK) ? 2 : 1;

	/* Sample rate: the closest one for these channels/this mode. */
	samplerate = closest_samplerate(sdi, devc->samplerate);
	if (samplerate != devc->samplerate)
		sr_warn("Sample rate %" PRIu64 " not available, using %" PRIu64 ".",
			devc->samplerate, samplerate);
	devc->samplerate = samplerate;
	config->samplerate = (double)samplerate / devc->values_per_frame;

	/* Limits (in samples; 0: continuous). */
	limit = devc->limit_samples;
	if (devc->limit_msec) {
		frames = (uint64_t)ceil((double)samplerate * devc->limit_msec / 1000.0);
		if (frames == 0)
			frames = 1;
		if (limit == 0 || frames < limit)
			limit = frames;
	}
	devc->frame_samples = limit;
	frames = (limit + devc->values_per_frame - 1) / devc->values_per_frame;
	config->samples = frames;

	/* Trigger. */
	if (devc->trigger_source != TRIGGER_SOURCE_OFF) {
		if (!devc->channels[devc->trigger_source - 1]) {
			sr_err("Trigger source CH%d is not enabled.",
				devc->trigger_source);
			return SR_ERR_ARG;
		}
		config->trigger.mode = TS_TRIGGER_NORMAL;
		config->trigger.type = devc->trigger_slope;
		config->trigger.channel = devc->trigger_source - 1;
		config->trigger.level = devc->trigger_level;
		pretrigger = frames * devc->capture_ratio / 100;
		if (frames && pretrigger >= frames)
			pretrigger = frames - 1;
		config->pretrigger = pretrigger;
	} else {
		config->trigger.mode = TS_TRIGGER_OFF;
	}

	devc->raw = g_try_malloc(RAW_BUFFER_SIZE);
	devc->volts = g_try_malloc(RAW_BUFFER_SIZE * sizeof(float));
	if (!devc->raw || !devc->volts) {
		sr_err("Sample buffer malloc failed.");
		goto err;
	}

	if (start_capture(sdi) != SR_OK)
		goto err;
	if (config->trigger.mode != TS_TRIGGER_OFF &&
			devc->info.pretrigger != config->pretrigger)
		sr_warn("Pre-trigger limited to %" PRIu64 " samples by the "
			"capture memory.",
			devc->info.pretrigger * devc->values_per_frame);

	devc->num_frames = 0;
	devc->acquiring = TRUE;

	std_session_send_df_header(sdi);

	/* Actual sample rate. */
	devc->samplerate = (uint64_t)llround(devc->info.samplerate *
			devc->values_per_frame);
	sr_session_send_meta(sdi, SR_CONF_SAMPLERATE,
			g_variant_new_uint64(devc->samplerate));

	devc->in_frame = (devc->frame_samples != 0);
	if (devc->in_frame)
		send_packet(sdi, SR_DF_FRAME_BEGIN);

	sr_session_source_add(sdi->session, -1, 0, 0,
			litex_thunderscope_receive_data, (struct sr_dev_inst *)sdi);

	return SR_OK;

err:
	g_free(devc->raw);
	g_free(devc->volts);
	devc->raw = NULL;
	devc->volts = NULL;

	return SR_ERR;
}

SR_PRIV int litex_thunderscope_stop(struct sr_dev_inst *sdi)
{
	struct dev_context *devc;

	devc = sdi->priv;
	if (!devc->acquiring)
		return SR_OK;
	devc->acquiring = FALSE;

	sr_session_source_remove(sdi->session, -1);
	ts_capture_stop(devc->dev);

	if (devc->in_frame)
		send_packet(sdi, SR_DF_FRAME_END);
	devc->in_frame = FALSE;
	std_session_send_df_end(sdi);

	g_free(devc->raw);
	g_free(devc->volts);
	devc->raw = NULL;
	devc->volts = NULL;

	return SR_OK;
}

/* Sends `frames` frames of the stream (at most `max_samples` samples). */
static void send_frames(const struct sr_dev_inst *sdi, const uint8_t *buf,
		size_t frames, uint64_t max_samples)
{
	struct dev_context *devc;
	struct sr_datafeed_packet packet;
	struct sr_datafeed_analog analog;
	struct sr_analog_encoding encoding;
	struct sr_analog_meaning meaning;
	struct sr_analog_spec spec;
	uint64_t num_samples;
	int i, input;

	devc = sdi->priv;

	num_samples = frames * devc->values_per_frame;
	if (num_samples > max_samples)
		num_samples = max_samples;
	if (num_samples == 0)
		return;

	for (i = 0; i < devc->info.channels; i++) {
		input = devc->info.channel_map[i];
		if (!devc->channels[input])
			continue;
		if (ts_to_volts(devc->dev, &devc->info, buf, frames, i,
				devc->volts) < 0)
			continue;

		sr_analog_init(&analog, &encoding, &meaning, &spec,
			devc->digits[input]);
		analog.meaning->mq = SR_MQ_VOLTAGE;
		analog.meaning->unit = SR_UNIT_VOLT;
		analog.meaning->mqflags = 0;
		analog.meaning->channels = g_slist_append(NULL,
			devc->channels[input]);
		analog.num_samples = num_samples;
		analog.data = devc->volts;

		packet.type = SR_DF_ANALOG;
		packet.payload = &analog;
		sr_session_send(sdi, &packet);
		g_slist_free(analog.meaning->channels);
	}

	devc->samples_sent += num_samples;
}

SR_PRIV int litex_thunderscope_receive_data(int fd, int revents, void *cb_data)
{
	struct sr_dev_inst *sdi;
	struct dev_context *devc;
	struct ts_status status;
	uint64_t remaining, trigger_sample;
	size_t frames, before;
	int ret;

	(void)fd;
	(void)revents;

	sdi = cb_data;
	devc = sdi->priv;
	if (!devc->acquiring)
		return TRUE;

	/* Returns 0 while waiting for the trigger/for data. */
	ret = ts_capture_read(devc->dev, devc->raw, RAW_BUFFER_SIZE,
			READ_TIMEOUT_MS);
	if (ret == 0)
		return TRUE;
	if (ret < 0 && ret != TS_ERR_EOF) {
		sr_err("Capture failed: %s.", ts_strerror(ret));
		sr_dev_acquisition_stop(sdi);
		return TRUE;
	}

	if (ret > 0) {
		frames = ret / devc->info.frame_bytes;
		remaining = devc->frame_samples ?
			devc->frame_samples - devc->samples_sent : UINT64_MAX;
		before = 0;

		/* Trigger marker: between the pre and post-trigger samples. */
		if (devc->config.trigger.mode != TS_TRIGGER_OFF &&
				!devc->trigger_sent &&
				ts_capture_status(devc->dev, &status) == TS_OK &&
				status.triggered) {
			trigger_sample = status.trigger_frame *
				devc->values_per_frame;
			if (trigger_sample < devc->samples_sent + frames *
					devc->values_per_frame) {
				if (trigger_sample > devc->samples_sent)
					before = (trigger_sample - devc->samples_sent) /
						devc->values_per_frame;
				send_frames(sdi, devc->raw, before, remaining);
				remaining -= MIN(remaining,
					before * devc->values_per_frame);
				send_packet(sdi, SR_DF_TRIGGER);
				devc->trigger_sent = TRUE;
			}
		}
		send_frames(sdi, devc->raw + before * devc->info.frame_bytes,
			frames - before, remaining);
	}

	if (!devc->frame_samples)
		return TRUE;
	if (ret != TS_ERR_EOF && devc->samples_sent < devc->frame_samples)
		return TRUE;

	/* End of the frame: next one or end of the acquisition. */
	devc->num_frames++;
	if (devc->limit_frames && devc->num_frames >= devc->limit_frames) {
		sr_dev_acquisition_stop(sdi);
		return TRUE;
	}
	send_packet(sdi, SR_DF_FRAME_END);
	devc->in_frame = FALSE;
	ts_capture_stop(devc->dev);
	if (start_capture(sdi) != SR_OK) {
		sr_dev_acquisition_stop(sdi);
		return TRUE;
	}
	send_packet(sdi, SR_DF_FRAME_BEGIN);
	devc->in_frame = TRUE;

	return TRUE;
}
