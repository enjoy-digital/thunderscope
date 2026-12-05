/* SPDX-License-Identifier: BSD-2-Clause
 *
 * SoapySDR module for the Thunderscope: RX stream (continuous, untriggered capture).
 *
 * This file is part of Thunderscope-LiteX project.
 *
 * Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
 */

#include <algorithm>
#include <climits>
#include <complex>
#include <cstring>
#include <stdexcept>
#include <thread>

#include "ThunderscopeDevice.hpp"

#define STREAM_MTU (1 << 16) /* Frames per readStream. */

/* Formats ---------------------------------------------------------------------------------------*/

std::vector<std::string> SoapyThunderscope::getStreamFormats(const int direction, const size_t channel) const
{
    if (direction != SOAPY_SDR_RX || channel >= TS_CHANNELS)
        return {};
    /* Real formats (native: S8) and complex formats with Q = 0. */
    return {SOAPY_SDR_S8, SOAPY_SDR_S16, SOAPY_SDR_F32, SOAPY_SDR_CS8, SOAPY_SDR_CS16, SOAPY_SDR_CF32};
}

std::string SoapyThunderscope::getNativeStreamFormat(const int, const size_t, double &fullScale) const
{
    fullScale = 128.0;
    return SOAPY_SDR_S8;
}

SoapySDR::ArgInfoList SoapyThunderscope::getStreamArgsInfo(const int direction, const size_t channel) const
{
    SoapySDR::ArgInfoList list;
    SoapySDR::ArgInfo info;
    if (direction != SOAPY_SDR_RX || channel >= TS_CHANNELS)
        return list;
    info.key         = "scale";
    info.name        = "Float scale";
    info.description = "F32/CF32 samples in volts (at the input of the probe) or relative to the full-scale (+/-1.0)";
    info.type        = SoapySDR::ArgInfo::STRING;
    info.value       = "volts";
    info.options     = {"volts", "fullscale"};
    list.push_back(info);
    return list;
}

/* Capture (lock held) ---------------------------------------------------------------------------*/

int SoapyThunderscope::startCapture(void)
{
    struct ts_config config;
    int ret;

    memset(&config, 0, sizeof(config));
    config.samplerate   = actualSampleRate();
    config.mode         = TS_MODE_SAMPLE;
    config.source       = TS_SOURCE_ADC;
    config.samples      = 0; /* Continuous. */
    config.trigger.mode = TS_TRIGGER_OFF;
    ret = ts_capture_start(_dev, &config);
    if (ret < 0)
        return ret;
    ret = ts_capture_get_info(_dev, &_stream.info);
    if (ret < 0) {
        ts_capture_stop(_dev);
        return ret;
    }

    /* Stream channel and conversion of each Soapy channel. */
    _stream.slots.clear();
    _stream.scale.clear();
    _stream.offset.clear();
    for (size_t channel : _stream.channels) {
        struct ts_channel_info info;
        int slot = -1;
        for (int i = 0; i < _stream.info.channels; i++)
            if (_stream.info.channel_map[i] == (int)channel)
                slot = i;
        if (slot < 0 || _stream.info.frame_bytes != _stream.info.channels) {
            ts_capture_stop(_dev);
            return TS_ERR_STATE;
        }
        getChannel(channel, nullptr, &info);
        _stream.slots.push_back(slot);
        _stream.scale.push_back(_stream.fullscale ? 1.0f / 128.0f : (float)info.volts_per_lsb);
        _stream.offset.push_back(_stream.fullscale ? 0.0f : (float)info.volts_offset);
    }
    _stream.active = true;
    return TS_OK;
}

void SoapyThunderscope::stopCapture(void)
{
    ts_capture_stop(_dev);
    _stream.active = false;
}

/* Stream ----------------------------------------------------------------------------------------*/

SoapySDR::Stream *SoapyThunderscope::setupStream(const int direction, const std::string &format,
    const std::vector<size_t> &channels, const SoapySDR::Kwargs &args)
{
    Lock lock(this);
    std::vector<size_t> list = channels.empty() ? std::vector<size_t>{0} : channels;
    const std::vector<std::string> formats = getStreamFormats(SOAPY_SDR_RX, 0);
    bool fullscale = false;

    if (direction != SOAPY_SDR_RX)
        throw std::runtime_error("Thunderscope: RX only");
    if (_stream.open)
        throw std::runtime_error("Thunderscope: stream already opened (a single RX stream is supported)");
    if (std::find(formats.begin(), formats.end(), format) == formats.end())
        throw std::runtime_error("Thunderscope: unsupported stream format " + format);
    if (list.size() > TS_CHANNELS)
        throw std::runtime_error("Thunderscope: too many channels");
    for (size_t i = 0; i < list.size(); i++) {
        if (list[i] >= TS_CHANNELS)
            throw std::runtime_error("Thunderscope: invalid channel " + std::to_string(list[i]));
        if (std::count(list.begin(), list.end(), list[i]) != 1)
            throw std::runtime_error("Thunderscope: duplicated channel " + std::to_string(list[i]));
    }
    if (args.count("scale")) {
        const std::string &scale = args.at("scale");
        if (scale != "volts" && scale != "fullscale")
            throw std::runtime_error("Thunderscope: invalid scale " + scale + " (volts or fullscale)");
        fullscale = (scale == "fullscale");
    }

    /* Enables exactly the channels of the stream: 1, 2 or 4 (with 3 or 4) channels are streamed. */
    for (size_t channel = 0; channel < TS_CHANNELS; channel++) {
        int enable = std::count(list.begin(), list.end(), channel) ? 1 : 0;
        modifyChannel(channel, [&](struct ts_channel &c) { c.enable = enable; });
    }

    _stream.open      = true;
    _stream.active    = false;
    _stream.format    = format;
    _stream.fullscale = fullscale;
    _stream.channels  = list;
    return reinterpret_cast<SoapySDR::Stream *>(&_stream);
}

void SoapyThunderscope::closeStream(SoapySDR::Stream *stream)
{
    Lock lock(this);
    if (stream != reinterpret_cast<SoapySDR::Stream *>(&_stream) || !_stream.open)
        return;
    stopCapture();
    _stream.open = false;
}

size_t SoapyThunderscope::getStreamMTU(SoapySDR::Stream *) const
{
    return STREAM_MTU;
}

int SoapyThunderscope::activateStream(SoapySDR::Stream *stream, const int flags, const long long, const size_t)
{
    Lock lock(this);
    int ret;
    if (stream != reinterpret_cast<SoapySDR::Stream *>(&_stream) || !_stream.open)
        return SOAPY_SDR_STREAM_ERROR;
    if (flags != 0)
        return SOAPY_SDR_NOT_SUPPORTED; /* No timed/burst streaming. */
    if (_stream.active)
        return 0;
    ret = startCapture();
    if (ret < 0) {
        SoapySDR::logf(SOAPY_SDR_ERROR, "Thunderscope: ts_capture_start failed: %s", ts_strerror(ret));
        return SOAPY_SDR_STREAM_ERROR;
    }
    SoapySDR::logf(SOAPY_SDR_INFO, "Thunderscope: capture started, %d stream channel(s), %g S/s per channel",
        _stream.info.channels, _stream.info.samplerate);
    return 0;
}

int SoapyThunderscope::deactivateStream(SoapySDR::Stream *stream, const int flags, const long long)
{
    Lock lock(this);
    if (stream != reinterpret_cast<SoapySDR::Stream *>(&_stream) || !_stream.open)
        return SOAPY_SDR_STREAM_ERROR;
    if (flags != 0)
        return SOAPY_SDR_NOT_SUPPORTED;
    stopCapture();
    return 0;
}

/* De-interleaves a stream channel (signed 8-bit codes) to a buffer of the stream format. */
static void convert(const std::string &format, const int8_t *src, size_t stride, size_t frames, void *buff,
    float scale, float offset)
{
    size_t i;
    if (format == SOAPY_SDR_S8) {
        int8_t *dst = static_cast<int8_t *>(buff);
        for (i = 0; i < frames; i++)
            dst[i] = src[i * stride];
    } else if (format == SOAPY_SDR_S16) {
        int16_t *dst = static_cast<int16_t *>(buff);
        for (i = 0; i < frames; i++)
            dst[i] = (int16_t)(src[i * stride] * 256);
    } else if (format == SOAPY_SDR_F32) {
        float *dst = static_cast<float *>(buff);
        for (i = 0; i < frames; i++)
            dst[i] = src[i * stride] * scale + offset;
    } else if (format == SOAPY_SDR_CS8) {
        int8_t *dst = static_cast<int8_t *>(buff);
        for (i = 0; i < frames; i++) {
            dst[2 * i + 0] = src[i * stride];
            dst[2 * i + 1] = 0;
        }
    } else if (format == SOAPY_SDR_CS16) {
        int16_t *dst = static_cast<int16_t *>(buff);
        for (i = 0; i < frames; i++) {
            dst[2 * i + 0] = (int16_t)(src[i * stride] * 256);
            dst[2 * i + 1] = 0;
        }
    } else { /* CF32. */
        float *dst = static_cast<float *>(buff);
        for (i = 0; i < frames; i++) {
            dst[2 * i + 0] = src[i * stride] * scale + offset;
            dst[2 * i + 1] = 0.0f;
        }
    }
}

int SoapyThunderscope::readStream(SoapySDR::Stream *stream, void * const *buffs, const size_t numElems, int &flags,
    long long &timeNs, const long timeoutUs)
{
    /* Lets the pending control calls (gain, sample rate...) take the lock first. */
    while (_pending.load() > 0)
        std::this_thread::yield();
    std::lock_guard<std::mutex> lock(_mutex);

    size_t frames = std::min<size_t>(numElems, STREAM_MTU), stride;
    long   timeout_ms = timeoutUs <= 0 ? 0 : std::min<long>((timeoutUs + 999) / 1000, INT_MAX);
    int    ret;

    flags  = 0;
    timeNs = 0;
    if (stream != reinterpret_cast<SoapySDR::Stream *>(&_stream) || !_stream.open || !_stream.active)
        return SOAPY_SDR_STREAM_ERROR;
    if (frames == 0)
        return 0;
    stride = _stream.info.frame_bytes; /* SAMPLE mode: 1 byte per stream channel. */

    if (stride == 1 && _stream.format == SOAPY_SDR_S8) {
        /* Native format, single channel: no copy. */
        ret = ts_capture_read(_dev, buffs[0], frames, (int)timeout_ms);
    } else {
        _stream.raw.resize((size_t)STREAM_MTU * TS_CHANNELS);
        ret = ts_capture_read(_dev, _stream.raw.data(), frames * stride, (int)timeout_ms);
        for (size_t i = 0; ret > 0 && i < _stream.channels.size(); i++)
            convert(_stream.format, _stream.raw.data() + _stream.slots[i], stride, ret / stride, buffs[i],
                _stream.scale[i], _stream.offset[i]);
    }
    if (ret > 0)
        return (int)(ret / stride);
    if (ret == 0)
        return SOAPY_SDR_TIMEOUT;
    if (ret == TS_ERR_OVERFLOW) {
        /* The capture is stopped by the gateware (host too slow): restarted for the next read. */
        stopCapture();
        ret = startCapture();
        if (ret < 0) {
            SoapySDR::logf(SOAPY_SDR_ERROR, "Thunderscope: unable to restart the capture: %s", ts_strerror(ret));
            return SOAPY_SDR_STREAM_ERROR;
        }
        return SOAPY_SDR_OVERFLOW;
    }
    SoapySDR::logf(SOAPY_SDR_ERROR, "Thunderscope: ts_capture_read failed: %s", ts_strerror(ret));
    return SOAPY_SDR_STREAM_ERROR;
}
