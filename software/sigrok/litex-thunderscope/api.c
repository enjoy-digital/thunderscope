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
#include <string.h>
#include "protocol.h"

/*
 * Device (libthunderscope device string) opened when no conn= option is
 * given: the THUNDERSCOPE_DEVICE environment variable when set (frontends
 * without a way to enter a conn= option), else the first board.
 */
#define DEFAULT_CONN	"pcie:/dev/litepcie0"
#define CONN_ENV	"THUNDERSCOPE_DEVICE"

static const uint32_t scanopts[] = {
	SR_CONF_CONN,
};

static const uint32_t drvopts[] = {
	SR_CONF_OSCILLOSCOPE,
};

static const uint32_t devopts[] = {
	SR_CONF_CONTINUOUS,
	SR_CONF_CONN | SR_CONF_GET,
	SR_CONF_SAMPLERATE | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_LIMIT_SAMPLES | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_LIMIT_MSEC | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_LIMIT_FRAMES | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_TRIGGER_SOURCE | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_TRIGGER_SLOPE | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_TRIGGER_LEVEL | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_CAPTURE_RATIO | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_PEAK_DETECTION | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_AVERAGING | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_NUM_VDIV | SR_CONF_GET,
};

static const uint32_t devopts_cg[] = {
	SR_CONF_VDIV | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_COUPLING | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
	SR_CONF_OFFSET | SR_CONF_GET | SR_CONF_SET,
	SR_CONF_PROBE_FACTOR | SR_CONF_GET | SR_CONF_SET | SR_CONF_LIST,
};

static const char *channel_names[] = {
	"CH1", "CH2", "CH3", "CH4",
};

/* Index: TRIGGER_SOURCE_OFF, then the channels. */
static const char *trigger_sources[] = {
	"OFF", "CH1", "CH2", "CH3", "CH4",
};

/* Index: enum ts_trigger_type (rising, falling, either). */
static const char *trigger_slopes[] = {
	"r", "f", "e",
};

/* Index: enum ts_coupling. */
static const char *coupling[] = {
	"DC", "AC",
};

static const uint64_t probe_factors[] = {
	1, 10, 100,
};

static void clear_helper(struct dev_context *devc)
{
	if (devc->dev)
		ts_close(devc->dev);
	g_free(devc->conn);
}

static int dev_clear(const struct sr_dev_driver *di)
{
	return std_dev_clear_with_callback(di,
		(std_dev_clear_callback)clear_helper);
}

/*
 * libthunderscope device string of a conn= option.
 *
 * sigrok-cli splits the driver specification on ':', "sim/..." and
 * "pcie/..." are thus accepted for "sim:..." and "pcie:...".
 */
static char *conn_to_device(const char *conn)
{
	char *device;

	if (!conn || !*conn)
		conn = g_getenv(CONN_ENV);
	if (!conn || !*conn)
		conn = DEFAULT_CONN;

	device = g_strdup(conn);
	if (g_str_has_prefix(device, "sim/"))
		device[3] = ':';
	else if (g_str_has_prefix(device, "pcie/"))
		device[4] = ':';

	return device;
}

static GSList *scan(struct sr_dev_driver *di, GSList *options)
{
	struct dev_context *devc;
	struct sr_dev_inst *sdi;
	struct sr_channel *ch;
	struct sr_channel_group *cg;
	struct sr_config *src;
	struct ts_dev *dev;
	struct ts_info info;
	double ranges[64];
	const char *conn;
	char *device;
	GSList *l;
	int num_ranges, ret;
	unsigned int i;

	conn = NULL;
	for (l = options; l; l = l->next) {
		src = l->data;
		if (src->key == SR_CONF_CONN)
			conn = g_variant_get_string(src->data, NULL);
	}
	device = conn_to_device(conn);

	/* No auto-detection: the device is there when it can be opened. */
	ret = ts_open(device, &dev);
	if (ret < 0) {
		sr_dbg("Could not open %s: %s.", device, ts_strerror(ret));
		g_free(device);
		return NULL;
	}
	memset(&info, 0, sizeof(info));
	ts_get_info(dev, &info);
	num_ranges = ts_ranges(dev, ranges, ARRAY_SIZE(ranges));
	ts_close(dev);
	if (num_ranges <= 0) {
		g_free(device);
		return NULL;
	}

	sdi = g_malloc0(sizeof(struct sr_dev_inst));
	sdi->status = SR_ST_INACTIVE;
	sdi->vendor = g_strdup("LiteX");
	sdi->model = g_strdup("Thunderscope");
	sdi->version = g_strdup(info.ident);
	sdi->serial_num = g_strdup_printf("%016" PRIx64, info.dna);
	sdi->connection_id = g_strdup(device);

	devc = g_malloc0(sizeof(struct dev_context));
	devc->conn = device;
	devc->range_min = ranges[0];
	devc->range_max = ranges[num_ranges - 1];
	devc->samplerate = DEFAULT_SAMPLERATE;
	devc->limit_frames = DEFAULT_LIMIT_FRAMES;
	devc->trigger_source = TRIGGER_SOURCE_OFF;
	devc->trigger_slope = TS_TRIGGER_RISING;
	sdi->priv = devc;

	for (i = 0; i < ARRAY_SIZE(channel_names); i++) {
		ch = sr_channel_new(sdi, i, SR_CHANNEL_ANALOG, TRUE,
			channel_names[i]);
		cg = g_malloc0(sizeof(struct sr_channel_group));
		cg->name = g_strdup(channel_names[i]);
		cg->channels = g_slist_append(cg->channels, ch);
		sdi->channel_groups = g_slist_append(sdi->channel_groups, cg);
		devc->vdiv[i] = DEFAULT_VDIV;
		devc->coupling[i] = TS_COUPLING_DC;
		devc->probe_factor[i] = 1;
	}

	return std_scan_complete(di, g_slist_append(NULL, sdi));
}

static int dev_open(struct sr_dev_inst *sdi)
{
	struct dev_context *devc;
	int ret;

	devc = sdi->priv;

	ret = ts_open(devc->conn, &devc->dev);
	if (ret < 0) {
		sr_err("Could not open %s: %s.", devc->conn, ts_strerror(ret));
		devc->dev = NULL;
		return SR_ERR;
	}

	return SR_OK;
}

static int dev_close(struct sr_dev_inst *sdi)
{
	struct dev_context *devc;

	devc = sdi->priv;

	if (devc->dev)
		ts_close(devc->dev);
	devc->dev = NULL;

	return SR_OK;
}

static int cg_channel_idx(const struct sr_channel_group *cg)
{
	struct sr_channel *ch;

	if (!cg->channels)
		return -1;
	ch = cg->channels->data;
	if (ch->index < 0 || ch->index >= NUM_CHANNELS)
		return -1;

	return ch->index;
}

static int config_get(uint32_t key, GVariant **data,
	const struct sr_dev_inst *sdi, const struct sr_channel_group *cg)
{
	struct dev_context *devc;
	const uint64_t *vdiv;
	int idx;

	if (!sdi)
		return SR_ERR_ARG;

	devc = sdi->priv;

	if (!cg) {
		switch (key) {
		case SR_CONF_CONN:
			*data = g_variant_new_string(devc->conn);
			break;
		case SR_CONF_SAMPLERATE:
			*data = g_variant_new_uint64(devc->samplerate);
			break;
		case SR_CONF_LIMIT_SAMPLES:
			*data = g_variant_new_uint64(devc->limit_samples);
			break;
		case SR_CONF_LIMIT_MSEC:
			*data = g_variant_new_uint64(devc->limit_msec);
			break;
		case SR_CONF_LIMIT_FRAMES:
			*data = g_variant_new_uint64(devc->limit_frames);
			break;
		case SR_CONF_TRIGGER_SOURCE:
			*data = g_variant_new_string(
				trigger_sources[devc->trigger_source]);
			break;
		case SR_CONF_TRIGGER_SLOPE:
			*data = g_variant_new_string(
				trigger_slopes[devc->trigger_slope]);
			break;
		case SR_CONF_TRIGGER_LEVEL:
			*data = g_variant_new_double(devc->trigger_level);
			break;
		case SR_CONF_CAPTURE_RATIO:
			*data = g_variant_new_uint64(devc->capture_ratio);
			break;
		case SR_CONF_PEAK_DETECTION:
			*data = g_variant_new_boolean(devc->peak_detection);
			break;
		case SR_CONF_AVERAGING:
			*data = g_variant_new_boolean(devc->averaging);
			break;
		case SR_CONF_NUM_VDIV:
			*data = g_variant_new_int32(NUM_VDIV);
			break;
		default:
			return SR_ERR_NA;
		}
	} else {
		if ((idx = cg_channel_idx(cg)) < 0)
			return SR_ERR_ARG;
		switch (key) {
		case SR_CONF_VDIV:
			vdiv = litex_thunderscope_vdivs[devc->vdiv[idx]];
			*data = g_variant_new("(tt)", vdiv[0], vdiv[1]);
			break;
		case SR_CONF_COUPLING:
			*data = g_variant_new_string(coupling[devc->coupling[idx]]);
			break;
		case SR_CONF_OFFSET:
			*data = g_variant_new_double(devc->offset[idx]);
			break;
		case SR_CONF_PROBE_FACTOR:
			*data = g_variant_new_uint64(devc->probe_factor[idx]);
			break;
		default:
			return SR_ERR_NA;
		}
	}

	return SR_OK;
}

static int config_set(uint32_t key, GVariant *data,
	const struct sr_dev_inst *sdi, const struct sr_channel_group *cg)
{
	struct dev_context *devc;
	uint64_t value;
	int idx, ch_idx;

	devc = sdi->priv;

	/* The settings are applied at the start of the acquisition. */
	if (!cg) {
		switch (key) {
		case SR_CONF_SAMPLERATE:
			value = g_variant_get_uint64(data);
			if (value == 0)
				return SR_ERR_ARG;
			devc->samplerate = value;
			break;
		case SR_CONF_LIMIT_SAMPLES:
			devc->limit_samples = g_variant_get_uint64(data);
			break;
		case SR_CONF_LIMIT_MSEC:
			devc->limit_msec = g_variant_get_uint64(data);
			break;
		case SR_CONF_LIMIT_FRAMES:
			devc->limit_frames = g_variant_get_uint64(data);
			break;
		case SR_CONF_TRIGGER_SOURCE:
			if ((idx = std_str_idx(data, ARRAY_AND_SIZE(trigger_sources))) < 0)
				return SR_ERR_ARG;
			devc->trigger_source = idx;
			break;
		case SR_CONF_TRIGGER_SLOPE:
			if ((idx = std_str_idx(data, ARRAY_AND_SIZE(trigger_slopes))) < 0)
				return SR_ERR_ARG;
			devc->trigger_slope = idx;
			break;
		case SR_CONF_TRIGGER_LEVEL:
			devc->trigger_level = g_variant_get_double(data);
			break;
		case SR_CONF_CAPTURE_RATIO:
			value = g_variant_get_uint64(data);
			if (value > 100)
				return SR_ERR_ARG;
			devc->capture_ratio = value;
			break;
		case SR_CONF_PEAK_DETECTION:
			/* Peak detection and averaging are exclusive. */
			devc->peak_detection = g_variant_get_boolean(data);
			if (devc->peak_detection)
				devc->averaging = FALSE;
			break;
		case SR_CONF_AVERAGING:
			devc->averaging = g_variant_get_boolean(data);
			if (devc->averaging)
				devc->peak_detection = FALSE;
			break;
		default:
			return SR_ERR_NA;
		}
	} else {
		if ((ch_idx = cg_channel_idx(cg)) < 0)
			return SR_ERR_ARG;
		switch (key) {
		case SR_CONF_VDIV:
			if ((idx = std_u64_tuple_idx(data,
					ARRAY_AND_SIZE(litex_thunderscope_vdivs))) < 0)
				return SR_ERR_ARG;
			devc->vdiv[ch_idx] = idx;
			break;
		case SR_CONF_COUPLING:
			if ((idx = std_str_idx(data, ARRAY_AND_SIZE(coupling))) < 0)
				return SR_ERR_ARG;
			devc->coupling[ch_idx] = idx;
			break;
		case SR_CONF_OFFSET:
			devc->offset[ch_idx] = g_variant_get_double(data);
			break;
		case SR_CONF_PROBE_FACTOR:
			value = g_variant_get_uint64(data);
			if (value == 0)
				return SR_ERR_ARG;
			devc->probe_factor[ch_idx] = value;
			break;
		default:
			return SR_ERR_NA;
		}
	}

	return SR_OK;
}

/* V/div settings covered by the ranges of the frontend (with the probe). */
static GVariant *vdiv_list(const struct dev_context *devc, int ch_idx)
{
	uint64_t vdivs[ARRAY_SIZE(litex_thunderscope_vdivs)][2];
	double range, probe;
	unsigned int i, n;

	probe = devc->probe_factor[ch_idx];
	n = 0;
	for (i = 0; i < ARRAY_SIZE(litex_thunderscope_vdivs); i++) {
		range = NUM_VDIV * (double)litex_thunderscope_vdivs[i][0] /
			(double)litex_thunderscope_vdivs[i][1];
		if (range < 0.5 * devc->range_min * probe ||
				range > devc->range_max * probe)
			continue;
		vdivs[n][0] = litex_thunderscope_vdivs[i][0];
		vdivs[n][1] = litex_thunderscope_vdivs[i][1];
		n++;
	}

	return std_gvar_tuple_array(vdivs, n);
}

static int config_list(uint32_t key, GVariant **data,
	const struct sr_dev_inst *sdi, const struct sr_channel_group *cg)
{
	struct dev_context *devc;
	uint64_t samplerates[MAX_SAMPLERATES];
	int idx, count;

	devc = (sdi) ? sdi->priv : NULL;

	if (!cg) {
		switch (key) {
		case SR_CONF_SCAN_OPTIONS:
		case SR_CONF_DEVICE_OPTIONS:
			return STD_CONFIG_LIST(key, data, sdi, cg, scanopts,
				drvopts, devopts);
		case SR_CONF_SAMPLERATE:
			if (!devc)
				return SR_ERR_ARG;
			/* Depends on the number of enabled channels and on the mode. */
			count = litex_thunderscope_samplerates(sdi, samplerates,
				MAX_SAMPLERATES);
			if (count < 0)
				return count;
			*data = std_gvar_samplerates(samplerates, count);
			break;
		case SR_CONF_TRIGGER_SOURCE:
			*data = g_variant_new_strv(ARRAY_AND_SIZE(trigger_sources));
			break;
		case SR_CONF_TRIGGER_SLOPE:
			*data = g_variant_new_strv(ARRAY_AND_SIZE(trigger_slopes));
			break;
		default:
			return SR_ERR_NA;
		}
	} else {
		switch (key) {
		case SR_CONF_DEVICE_OPTIONS:
			*data = std_gvar_array_u32(ARRAY_AND_SIZE(devopts_cg));
			break;
		case SR_CONF_VDIV:
			if (!devc || (idx = cg_channel_idx(cg)) < 0)
				return SR_ERR_ARG;
			*data = vdiv_list(devc, idx);
			break;
		case SR_CONF_COUPLING:
			*data = g_variant_new_strv(ARRAY_AND_SIZE(coupling));
			break;
		case SR_CONF_PROBE_FACTOR:
			*data = std_gvar_array_u64(ARRAY_AND_SIZE(probe_factors));
			break;
		default:
			return SR_ERR_NA;
		}
	}

	return SR_OK;
}

static int dev_acquisition_start(const struct sr_dev_inst *sdi)
{
	return litex_thunderscope_start(sdi);
}

static int dev_acquisition_stop(struct sr_dev_inst *sdi)
{
	return litex_thunderscope_stop(sdi);
}

static struct sr_dev_driver litex_thunderscope_driver_info = {
	.name = "litex-thunderscope",
	.longname = "LiteX Thunderscope",
	.api_version = 1,
	.init = std_init,
	.cleanup = std_cleanup,
	.scan = scan,
	.dev_list = std_dev_list,
	.dev_clear = dev_clear,
	.config_get = config_get,
	.config_set = config_set,
	.config_list = config_list,
	.dev_open = dev_open,
	.dev_close = dev_close,
	.dev_acquisition_start = dev_acquisition_start,
	.dev_acquisition_stop = dev_acquisition_stop,
	.context = NULL,
};
SR_REGISTER_DEV_DRIVER(litex_thunderscope_driver_info);
