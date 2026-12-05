/* SPDX-License-Identifier: BSD-2-Clause
 *
 * SoapySDR module for the Thunderscope: 4 x real 8-bit baseband RX channels (libthunderscope).
 *
 * This file is part of Thunderscope-LiteX project.
 *
 * Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
 */

#pragma once

#include <atomic>
#include <functional>
#include <mutex>
#include <string>
#include <vector>

#include <SoapySDR/Device.hpp>
#include <SoapySDR/Formats.hpp>
#include <SoapySDR/Logger.hpp>

#include "thunderscope.h"

#define THUNDERSCOPE_DEFAULT_DEVICE "pcie:/dev/litepcie0"

/* Registration helpers (ThunderscopeRegistration.cpp). */
std::string thunderscopeNormalizePath(const std::string &path);
std::string thunderscopeOpenPath(const std::string &path);
SoapySDR::Kwargs thunderscopeDeviceKwargs(const std::string &path, const struct ts_info &info);
void thunderscopeRegisterOpen(const std::string &path, const SoapySDR::Kwargs &kwargs);
void thunderscopeUnregisterOpen(const std::string &path);

class SoapyThunderscope : public SoapySDR::Device {
public:
    SoapyThunderscope(const SoapySDR::Kwargs &args);
    ~SoapyThunderscope(void);

    /* Identification. */
    std::string getDriverKey(void) const override { return "thunderscope"; }
    std::string getHardwareKey(void) const override { return "Thunderscope"; }
    SoapySDR::Kwargs getHardwareInfo(void) const override;

    /* Channels. */
    size_t getNumChannels(const int direction) const override { return direction == SOAPY_SDR_RX ? TS_CHANNELS : 0; }
    SoapySDR::Kwargs getChannelInfo(const int direction, const size_t channel) const override;
    bool getFullDuplex(const int, const size_t) const override { return false; }

    /* Stream. */
    std::vector<std::string> getStreamFormats(const int direction, const size_t channel) const override;
    std::string getNativeStreamFormat(const int direction, const size_t channel, double &fullScale) const override;
    SoapySDR::ArgInfoList getStreamArgsInfo(const int direction, const size_t channel) const override;
    SoapySDR::Stream *setupStream(const int direction, const std::string &format,
        const std::vector<size_t> &channels = std::vector<size_t>(),
        const SoapySDR::Kwargs &args = SoapySDR::Kwargs()) override;
    void closeStream(SoapySDR::Stream *stream) override;
    size_t getStreamMTU(SoapySDR::Stream *stream) const override;
    int activateStream(SoapySDR::Stream *stream, const int flags = 0, const long long timeNs = 0,
        const size_t numElems = 0) override;
    int deactivateStream(SoapySDR::Stream *stream, const int flags = 0, const long long timeNs = 0) override;
    int readStream(SoapySDR::Stream *stream, void * const *buffs, const size_t numElems, int &flags,
        long long &timeNs, const long timeoutUs = 100000) override;

    /* Antenna: input coupling ("DC"/"AC"). */
    std::vector<std::string> listAntennas(const int direction, const size_t channel) const override;
    void setAntenna(const int direction, const size_t channel, const std::string &name) override;
    std::string getAntenna(const int direction, const size_t channel) const override;

    /* Gain: input range (0dB: largest full-scale). */
    std::vector<std::string> listGains(const int direction, const size_t channel) const override;
    bool hasGainMode(const int, const size_t) const override { return false; }
    void setGain(const int direction, const size_t channel, const double value) override;
    void setGain(const int direction, const size_t channel, const std::string &name, const double value) override;
    double getGain(const int direction, const size_t channel) const override;
    double getGain(const int direction, const size_t channel, const std::string &name) const override;
    SoapySDR::Range getGainRange(const int direction, const size_t channel) const override;
    SoapySDR::Range getGainRange(const int direction, const size_t channel, const std::string &name) const override;

    /* Frequency: baseband, fixed 0Hz. */
    void setFrequency(const int direction, const size_t channel, const double frequency,
        const SoapySDR::Kwargs &args = SoapySDR::Kwargs()) override;
    void setFrequency(const int direction, const size_t channel, const std::string &name, const double frequency,
        const SoapySDR::Kwargs &args = SoapySDR::Kwargs()) override;
    double getFrequency(const int, const size_t) const override { return 0.0; }
    double getFrequency(const int, const size_t, const std::string &) const override { return 0.0; }
    std::vector<std::string> listFrequencies(const int direction, const size_t channel) const override;
    SoapySDR::RangeList getFrequencyRange(const int direction, const size_t channel) const override;
    SoapySDR::RangeList getFrequencyRange(const int direction, const size_t channel, const std::string &name) const override;

    /* Sample rate (per channel; common to the channels). */
    void setSampleRate(const int direction, const size_t channel, const double rate) override;
    double getSampleRate(const int direction, const size_t channel) const override;
    std::vector<double> listSampleRates(const int direction, const size_t channel) const override;
    SoapySDR::RangeList getSampleRateRange(const int direction, const size_t channel) const override;

    /* Bandwidth: frontend bandwidth limit. */
    void setBandwidth(const int direction, const size_t channel, const double bw) override;
    double getBandwidth(const int direction, const size_t channel) const override;
    std::vector<double> listBandwidths(const int direction, const size_t channel) const override;
    SoapySDR::RangeList getBandwidthRange(const int direction, const size_t channel) const override;

    /* Sensors. */
    std::vector<std::string> listSensors(void) const override;
    SoapySDR::ArgInfo getSensorInfo(const std::string &key) const override;
    std::string readSensor(const std::string &key) const override;

    /* Settings. */
    SoapySDR::ArgInfoList getSettingInfo(void) const override;
    void writeSetting(const std::string &key, const std::string &value) override;
    std::string readSetting(const std::string &key) const override;
    SoapySDR::ArgInfoList getSettingInfo(const int direction, const size_t channel) const override;
    void writeSetting(const int direction, const size_t channel, const std::string &key, const std::string &value) override;
    std::string readSetting(const int direction, const size_t channel, const std::string &key) const override;

private:
    /* Serializes the accesses to the library; the control calls have priority over readStream. */
    class Lock {
    public:
        explicit Lock(const SoapyThunderscope *d) : _d(d) { _d->_pending++; _d->_mutex.lock(); _d->_pending--; }
        ~Lock(void) { _d->_mutex.unlock(); }
    private:
        const SoapyThunderscope *_d;
    };

    struct Stream {
        bool                open      = false;
        bool                active    = false;
        std::string         format;
        bool                fullscale = false;   /* Floats: +/-1.0 full-scale instead of volts. */
        std::vector<size_t> channels;
        /* Running capture. */
        struct ts_capture_info info{};
        std::vector<int>    slots;               /* Stream channel of each Soapy channel. */
        std::vector<float>  scale, offset;       /* Floats: value = code * scale + offset. */
        std::vector<int8_t> raw;
    };

    /* The functions below are called with the lock held. */
    void   checkChannel(const int direction, const size_t channel) const;
    void   getChannel(const size_t channel, struct ts_channel *config, struct ts_channel_info *info) const;
    void   modifyChannel(const size_t channel, const std::function<void(struct ts_channel &)> &modify);
    int    enabledChannels(void) const;
    std::vector<double> sampleRates(void) const;
    double actualSampleRate(void) const;
    std::vector<double> ranges(void) const;
    int    startCapture(void);
    void   stopCapture(void);

    struct ts_dev      *_dev = nullptr;
    std::string         _path;
    double              _requestedRate = 1e9;
    Stream              _stream;
    mutable std::mutex  _mutex;
    mutable std::atomic<int> _pending{0};
};
