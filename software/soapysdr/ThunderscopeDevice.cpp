/* SPDX-License-Identifier: BSD-2-Clause
 *
 * SoapySDR module for the Thunderscope: device, channels configuration, sensors and settings.
 *
 * This file is part of Thunderscope-LiteX project.
 *
 * Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
 */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>

#include "ThunderscopeDevice.hpp"

#define GAIN_NAME          "RANGE"
#define FULL_BANDWIDTH_HZ  900e6 /* No bandwidth limit: bandwidth of the LMH6518 PGA. */

static const int bandwidths_mhz[] = {20, 100, 200, 350, 650, 750};

static std::string fmt(const char *format, double value)
{
    char s[64];
    snprintf(s, sizeof(s), format, value);
    return s;
}

static double parseDouble(const std::string &key, const std::string &value)
{
    char *end = nullptr;
    double v = strtod(value.c_str(), &end);
    if (value.empty() || !end || *end != 0 || !std::isfinite(v))
        throw std::invalid_argument("Thunderscope: invalid value '" + value + "' for " + key);
    return v;
}

static int parseCoupling(const std::string &value)
{
    if (value == "DC" || value == "dc")
        return TS_COUPLING_DC;
    if (value == "AC" || value == "ac")
        return TS_COUPLING_AC;
    throw std::invalid_argument("Thunderscope: invalid coupling '" + value + "' (DC or AC)");
}

/* Device ----------------------------------------------------------------------------------------*/

SoapyThunderscope::SoapyThunderscope(const SoapySDR::Kwargs &args)
{
    struct ts_info info;
    int ret;

    _path = thunderscopeNormalizePath(args.count("device") ? args.at("device") : "");
    ret = ts_open(thunderscopeOpenPath(_path).c_str(), &_dev);
    if (ret < 0)
        throw std::runtime_error("Thunderscope: unable to open " + _path + ": " + ts_strerror(ret));
    ts_get_info(_dev, &info);
    thunderscopeRegisterOpen(_path, thunderscopeDeviceKwargs(_path, info));
    SoapySDR::logf(SOAPY_SDR_INFO, "Thunderscope: %s opened (%s)", _path.c_str(), info.ident);

    /* Optional initial configuration of the channels. */
    try {
        for (const char *key : {"probe", "range", "offset", "coupling"})
            if (args.count(key))
                writeSetting(key, args.at(key));
        if (args.count("bandwidth"))
            for (size_t ch = 0; ch < TS_CHANNELS; ch++)
                setBandwidth(SOAPY_SDR_RX, ch, parseDouble("bandwidth", args.at("bandwidth")));
    } catch (...) {
        thunderscopeUnregisterOpen(_path);
        ts_close(_dev);
        throw;
    }
}

SoapyThunderscope::~SoapyThunderscope(void)
{
    thunderscopeUnregisterOpen(_path);
    ts_close(_dev); /* Stops the capture. */
}

SoapySDR::Kwargs SoapyThunderscope::getHardwareInfo(void) const
{
    Lock lock(this);
    struct ts_info info;
    SoapySDR::Kwargs kwargs;
    char dna[32];
    int ret = ts_get_info(_dev, &info);
    if (ret < 0)
        throw std::runtime_error(std::string("Thunderscope: ts_get_info failed: ") + ts_strerror(ret));
    snprintf(dna, sizeof(dna), "%016llx", (unsigned long long)info.dna);
    kwargs["ident"]         = info.ident;
    kwargs["dna"]           = dna;
    kwargs["backend"]       = info.backend;
    kwargs["device"]        = _path;
    kwargs["adc_rate"]      = fmt("%.0f", info.adc_rate);
    kwargs["capture_depth"] = std::to_string(info.capture_depth);
    return kwargs;
}

/* Channels --------------------------------------------------------------------------------------*/

void SoapyThunderscope::checkChannel(const int direction, const size_t channel) const
{
    if (direction != SOAPY_SDR_RX)
        throw std::invalid_argument("Thunderscope: RX only");
    if (channel >= TS_CHANNELS)
        throw std::invalid_argument("Thunderscope: invalid channel " + std::to_string(channel));
}

void SoapyThunderscope::getChannel(const size_t channel, struct ts_channel *config, struct ts_channel_info *info) const
{
    int ret = ts_channel_get(_dev, (int)channel, config, info);
    if (ret < 0)
        throw std::runtime_error(std::string("Thunderscope: ts_channel_get failed: ") + ts_strerror(ret));
}

/* Channels can't be configured while a capture is running: the capture is restarted. */
void SoapyThunderscope::modifyChannel(const size_t channel, const std::function<void(struct ts_channel &)> &modify)
{
    struct ts_channel before, c;
    bool restart = _stream.active;
    int ret;

    getChannel(channel, &before, nullptr);
    c = before;
    modify(c);
    if (c.enable == before.enable && c.coupling == before.coupling && c.range == before.range &&
        c.offset == before.offset && c.bandwidth_mhz == before.bandwidth_mhz && c.probe == before.probe)
        return;
    if (restart)
        stopCapture();
    ret = ts_channel_set(_dev, (int)channel, &c);
    if (ret < 0)
        ts_channel_set(_dev, (int)channel, &before);
    if (restart) {
        int start = startCapture();
        if (start < 0)
            throw std::runtime_error(std::string("Thunderscope: unable to restart the capture: ") + ts_strerror(start));
    }
    if (ret < 0)
        throw std::runtime_error(std::string("Thunderscope: ts_channel_set failed: ") + ts_strerror(ret));
}

int SoapyThunderscope::enabledChannels(void) const
{
    int count = 0;
    for (int ch = 0; ch < TS_CHANNELS; ch++) {
        struct ts_channel c;
        getChannel(ch, &c, nullptr);
        count += c.enable ? 1 : 0;
    }
    return count;
}

SoapySDR::Kwargs SoapyThunderscope::getChannelInfo(const int direction, const size_t channel) const
{
    Lock lock(this);
    struct ts_channel c;
    struct ts_channel_info info;
    SoapySDR::Kwargs kwargs;
    checkChannel(direction, channel);
    getChannel(channel, &c, &info);
    kwargs["name"]          = "CH" + std::to_string(channel + 1);
    kwargs["range"]         = fmt("%g", info.range);
    kwargs["volts_per_lsb"] = fmt("%.9g", info.volts_per_lsb);
    kwargs["volts_offset"]  = fmt("%.9g", info.volts_offset);
    kwargs["attenuation"]   = std::to_string(info.attenuation);
    kwargs["preamp_db"]     = std::to_string(info.preamp_db);
    kwargs["ladder_db"]     = std::to_string(info.ladder_db);
    return kwargs;
}

/* Antenna (coupling) ----------------------------------------------------------------------------*/

std::vector<std::string> SoapyThunderscope::listAntennas(const int direction, const size_t channel) const
{
    if (direction != SOAPY_SDR_RX || channel >= TS_CHANNELS)
        return {};
    return {"DC", "AC"};
}

void SoapyThunderscope::setAntenna(const int direction, const size_t channel, const std::string &name)
{
    writeSetting(direction, channel, "coupling", name);
}

std::string SoapyThunderscope::getAntenna(const int direction, const size_t channel) const
{
    return readSetting(direction, channel, "coupling");
}

/* Gain (range) ----------------------------------------------------------------------------------*/

/* Full-scales of the frontend (V peak-to-peak, 1X probe, increasing). */
std::vector<double> SoapyThunderscope::ranges(void) const
{
    std::vector<double> r(64);
    int n = ts_ranges(_dev, r.data(), (int)r.size());
    if (n <= 0)
        throw std::runtime_error("Thunderscope: ts_ranges failed");
    r.resize(n);
    return r;
}

std::vector<std::string> SoapyThunderscope::listGains(const int direction, const size_t channel) const
{
    if (direction != SOAPY_SDR_RX || channel >= TS_CHANNELS)
        return {};
    return {GAIN_NAME};
}

/* Gain (dB) = 20.log10(largest full-scale / full-scale): closest range of the frontend. */
void SoapyThunderscope::setGain(const int direction, const size_t channel, const double value)
{
    Lock lock(this);
    checkChannel(direction, channel);
    const std::vector<double> r = ranges();
    double best = r.back(), best_error = 1e9;
    for (double range : r) {
        double error = std::fabs(20.0 * std::log10(r.back() / range) - value);
        if (error < best_error) {
            best_error = error;
            best       = range;
        }
    }
    /* Unchanged when it is already the range of the channel. The request has a margin: the ranges of
     * a channel can slightly differ from the listed ones (gain calibration). */
    struct ts_channel c;
    struct ts_channel_info info;
    getChannel(channel, &c, &info);
    const double probe = c.probe > 0 ? c.probe : 1.0;
    if (std::fabs(info.range / probe / best - 1.0) < 0.05)
        return;
    modifyChannel(channel, [&](struct ts_channel &config) { config.range = best * probe * 0.9; });
}

void SoapyThunderscope::setGain(const int direction, const size_t channel, const std::string &name, const double value)
{
    if (name != GAIN_NAME)
        throw std::invalid_argument("Thunderscope: unknown gain " + name);
    setGain(direction, channel, value);
}

double SoapyThunderscope::getGain(const int direction, const size_t channel) const
{
    Lock lock(this);
    struct ts_channel c;
    struct ts_channel_info info;
    checkChannel(direction, channel);
    getChannel(channel, &c, &info);
    return 20.0 * std::log10(ranges().back() / (info.range / (c.probe > 0 ? c.probe : 1.0)));
}

double SoapyThunderscope::getGain(const int direction, const size_t channel, const std::string &name) const
{
    if (name != GAIN_NAME)
        throw std::invalid_argument("Thunderscope: unknown gain " + name);
    return getGain(direction, channel);
}

SoapySDR::Range SoapyThunderscope::getGainRange(const int direction, const size_t channel) const
{
    Lock lock(this);
    checkChannel(direction, channel);
    const std::vector<double> r = ranges();
    return SoapySDR::Range(0.0, 20.0 * std::log10(r.back() / r.front()));
}

SoapySDR::Range SoapyThunderscope::getGainRange(const int direction, const size_t channel, const std::string &name) const
{
    if (name != GAIN_NAME)
        throw std::invalid_argument("Thunderscope: unknown gain " + name);
    return getGainRange(direction, channel);
}

/* Frequency -------------------------------------------------------------------------------------*/

void SoapyThunderscope::setFrequency(const int direction, const size_t channel, const double frequency,
    const SoapySDR::Kwargs &)
{
    checkChannel(direction, channel);
    if (frequency != 0.0)
        SoapySDR::logf(SOAPY_SDR_WARNING,
            "Thunderscope: baseband receiver, center frequency fixed to 0Hz (%gHz ignored)", frequency);
}

void SoapyThunderscope::setFrequency(const int direction, const size_t channel, const std::string &,
    const double frequency, const SoapySDR::Kwargs &args)
{
    setFrequency(direction, channel, frequency, args);
}

std::vector<std::string> SoapyThunderscope::listFrequencies(const int direction, const size_t channel) const
{
    if (direction != SOAPY_SDR_RX || channel >= TS_CHANNELS)
        return {};
    return {"BB"};
}

SoapySDR::RangeList SoapyThunderscope::getFrequencyRange(const int, const size_t) const
{
    return {SoapySDR::Range(0.0, 0.0)};
}

SoapySDR::RangeList SoapyThunderscope::getFrequencyRange(const int, const size_t, const std::string &) const
{
    return {SoapySDR::Range(0.0, 0.0)};
}

/* Sample rate -----------------------------------------------------------------------------------*/

/* Standard sample rates (1-2-4-5 decimations) with the enabled channels (decreasing). */
std::vector<double> SoapyThunderscope::sampleRates(void) const
{
    std::vector<double> rates(64);
    int n = ts_samplerates(_dev, enabledChannels(), TS_MODE_SAMPLE, rates.data(), (int)rates.size());
    if (n <= 0)
        throw std::runtime_error("Thunderscope: ts_samplerates failed");
    rates.resize(n);
    return rates;
}

/* Sample rate the closest to the requested one, with the enabled channels: the gateware decimates
 * the maximum sample rate by an integer (as ts_capture_start, which gives the actual sample rate of
 * a running capture). */
double SoapyThunderscope::actualSampleRate(void) const
{
    const std::vector<double> rates = sampleRates();
    const double max = rates.front(), min = rates.back();
    const double rate = std::min(std::max(_requestedRate, min), max);
    return max / std::round(max / rate);
}

void SoapyThunderscope::setSampleRate(const int direction, const size_t channel, const double rate)
{
    Lock lock(this);
    checkChannel(direction, channel);
    if (!(rate > 0))
        throw std::invalid_argument("Thunderscope: invalid sample rate");
    _requestedRate = rate;
    if (_stream.active && actualSampleRate() != _stream.info.samplerate) {
        stopCapture();
        int ret = startCapture();
        if (ret < 0)
            throw std::runtime_error(std::string("Thunderscope: unable to restart the capture: ") + ts_strerror(ret));
    }
}

double SoapyThunderscope::getSampleRate(const int direction, const size_t channel) const
{
    Lock lock(this);
    checkChannel(direction, channel);
    return _stream.active ? _stream.info.samplerate : actualSampleRate();
}

std::vector<double> SoapyThunderscope::listSampleRates(const int direction, const size_t channel) const
{
    Lock lock(this);
    checkChannel(direction, channel);
    std::vector<double> rates = sampleRates();
    std::reverse(rates.begin(), rates.end());
    return rates;
}

SoapySDR::RangeList SoapyThunderscope::getSampleRateRange(const int direction, const size_t channel) const
{
    /* Continuous: any integer decimation of the maximum sample rate. */
    const std::vector<double> rates = listSampleRates(direction, channel);
    return {SoapySDR::Range(rates.front(), rates.back())};
}

/* Bandwidth -------------------------------------------------------------------------------------*/

/* Smallest bandwidth limit covering the request; no limit above 750MHz (or with 0). */
void SoapyThunderscope::setBandwidth(const int direction, const size_t channel, const double bw)
{
    Lock lock(this);
    int mhz = 0;
    checkChannel(direction, channel);
    if (bw > 0) {
        for (int limit : bandwidths_mhz) {
            if (bw <= limit * 1e6) {
                mhz = limit;
                break;
            }
        }
    }
    modifyChannel(channel, [&](struct ts_channel &c) { c.bandwidth_mhz = mhz; });
}

double SoapyThunderscope::getBandwidth(const int direction, const size_t channel) const
{
    Lock lock(this);
    struct ts_channel c;
    checkChannel(direction, channel);
    getChannel(channel, &c, nullptr);
    return c.bandwidth_mhz ? c.bandwidth_mhz * 1e6 : FULL_BANDWIDTH_HZ;
}

std::vector<double> SoapyThunderscope::listBandwidths(const int direction, const size_t channel) const
{
    std::vector<double> list;
    if (direction != SOAPY_SDR_RX || channel >= TS_CHANNELS)
        return list;
    for (int limit : bandwidths_mhz)
        list.push_back(limit * 1e6);
    list.push_back(FULL_BANDWIDTH_HZ);
    return list;
}

SoapySDR::RangeList SoapyThunderscope::getBandwidthRange(const int direction, const size_t channel) const
{
    SoapySDR::RangeList list;
    for (double bw : listBandwidths(direction, channel))
        list.push_back(SoapySDR::Range(bw, bw));
    return list;
}

/* Sensors ---------------------------------------------------------------------------------------*/

struct sensor_desc {
    const char *key, *name, *description, *units;
    SoapySDR::ArgInfo::Type type;
};

static const struct sensor_desc sensors[] = {
    {"fpga_temp",           "FPGA temperature",    "FPGA die temperature (XADC)",          "C", SoapySDR::ArgInfo::FLOAT},
    {"fpga_vccint",         "FPGA VCCINT",         "FPGA internal supply (XADC)",          "V", SoapySDR::ArgInfo::FLOAT},
    {"fpga_vccaux",         "FPGA VCCAUX",         "FPGA auxiliary supply (XADC)",         "V", SoapySDR::ArgInfo::FLOAT},
    {"fpga_vccbram",        "FPGA VCCBRAM",        "FPGA block RAM supply (XADC)",         "V", SoapySDR::ArgInfo::FLOAT},
    {"frontend_power_good", "Frontend power good", "Power good of the frontend supplies",  "",  SoapySDR::ArgInfo::BOOL},
    {"adc_power_good",      "ADC power good",      "Power good of the ADC supplies",       "",  SoapySDR::ArgInfo::BOOL},
};

std::vector<std::string> SoapyThunderscope::listSensors(void) const
{
    std::vector<std::string> list;
    for (const auto &s : sensors)
        list.push_back(s.key);
    return list;
}

SoapySDR::ArgInfo SoapyThunderscope::getSensorInfo(const std::string &key) const
{
    SoapySDR::ArgInfo info;
    for (const auto &s : sensors) {
        if (key == s.key) {
            info.key         = s.key;
            info.name        = s.name;
            info.description = s.description;
            info.units       = s.units;
            info.type        = s.type;
            info.value       = readSensor(key);
            return info;
        }
    }
    throw std::invalid_argument("Thunderscope: unknown sensor " + key);
}

std::string SoapyThunderscope::readSensor(const std::string &key) const
{
    Lock lock(this);
    struct ts_info info;
    int ret = ts_get_info(_dev, &info);
    if (ret < 0)
        throw std::runtime_error(std::string("Thunderscope: ts_get_info failed: ") + ts_strerror(ret));
    if (key == "fpga_temp")           return fmt("%.2f", info.temperature);
    if (key == "fpga_vccint")         return fmt("%.3f", info.vccint);
    if (key == "fpga_vccaux")         return fmt("%.3f", info.vccaux);
    if (key == "fpga_vccbram")        return fmt("%.3f", info.vccbram);
    if (key == "frontend_power_good") return info.frontend_power_good ? "true" : "false";
    if (key == "adc_power_good")      return info.adc_power_good ? "true" : "false";
    throw std::invalid_argument("Thunderscope: unknown sensor " + key);
}

/* Settings --------------------------------------------------------------------------------------*/

static SoapySDR::ArgInfo settingInfo(const std::string &key, const std::string &name, const std::string &description,
    const std::string &units, SoapySDR::ArgInfo::Type type, const std::string &value)
{
    SoapySDR::ArgInfo info;
    info.key         = key;
    info.name        = name;
    info.description = description;
    info.units       = units;
    info.type        = type;
    info.value       = value;
    return info;
}

SoapySDR::ArgInfoList SoapyThunderscope::getSettingInfo(const int direction, const size_t channel) const
{
    SoapySDR::ArgInfoList list;
    SoapySDR::ArgInfo info;
    if (direction != SOAPY_SDR_RX || channel >= TS_CHANNELS)
        return list;

    info = settingInfo("range", "Range", "Full-scale at the input of the probe (smallest range covering the request)",
        "Vpp", SoapySDR::ArgInfo::FLOAT, readSetting(direction, channel, "range"));
    {
        Lock lock(this);
        struct ts_channel c;
        const std::vector<double> r = ranges();
        getChannel(channel, &c, nullptr);
        info.range = SoapySDR::Range(r.front() * c.probe, r.back() * c.probe);
    }
    list.push_back(info);

    list.push_back(settingInfo("offset", "Offset", "Voltage (at the input of the probe) at the center of the range",
        "V", SoapySDR::ArgInfo::FLOAT, readSetting(direction, channel, "offset")));

    info = settingInfo("coupling", "Coupling", "Input coupling", "", SoapySDR::ArgInfo::STRING,
        readSetting(direction, channel, "coupling"));
    info.options = {"DC", "AC"};
    list.push_back(info);

    list.push_back(settingInfo("probe", "Probe", "Probe attenuation (1, 10...): scales range, offset and volts",
        "X", SoapySDR::ArgInfo::FLOAT, readSetting(direction, channel, "probe")));

    list.push_back(settingInfo("volts_per_lsb", "Volts per LSB", "Read-only: volts = code * volts_per_lsb + volts_offset",
        "V", SoapySDR::ArgInfo::FLOAT, readSetting(direction, channel, "volts_per_lsb")));
    list.push_back(settingInfo("volts_offset", "Volts offset", "Read-only: volts = code * volts_per_lsb + volts_offset",
        "V", SoapySDR::ArgInfo::FLOAT, readSetting(direction, channel, "volts_offset")));
    return list;
}

void SoapyThunderscope::writeSetting(const int direction, const size_t channel, const std::string &key,
    const std::string &value)
{
    Lock lock(this);
    checkChannel(direction, channel);
    if (key == "range") {
        double range = parseDouble(key, value);
        if (!(range > 0))
            throw std::invalid_argument("Thunderscope: invalid range " + value);
        modifyChannel(channel, [&](struct ts_channel &c) { c.range = range; });
    } else if (key == "offset") {
        double offset = parseDouble(key, value);
        modifyChannel(channel, [&](struct ts_channel &c) { c.offset = offset; });
    } else if (key == "coupling") {
        int coupling = parseCoupling(value);
        modifyChannel(channel, [&](struct ts_channel &c) { c.coupling = coupling; });
    } else if (key == "probe") {
        double probe = parseDouble(key, value);
        if (!(probe > 0))
            throw std::invalid_argument("Thunderscope: invalid probe attenuation " + value);
        modifyChannel(channel, [&](struct ts_channel &c) { c.probe = probe; });
    } else {
        throw std::invalid_argument("Thunderscope: unknown (or read-only) channel setting " + key);
    }
}

std::string SoapyThunderscope::readSetting(const int direction, const size_t channel, const std::string &key) const
{
    Lock lock(this);
    struct ts_channel c;
    struct ts_channel_info info;
    checkChannel(direction, channel);
    getChannel(channel, &c, &info);
    if (key == "range")         return fmt("%.9g", info.range); /* Actual range. */
    if (key == "offset")        return fmt("%.9g", c.offset);
    if (key == "coupling")      return c.coupling == TS_COUPLING_AC ? "AC" : "DC";
    if (key == "probe")         return fmt("%.9g", c.probe);
    if (key == "volts_per_lsb") return fmt("%.9g", info.volts_per_lsb);
    if (key == "volts_offset")  return fmt("%.9g", info.volts_offset);
    throw std::invalid_argument("Thunderscope: unknown channel setting " + key);
}

/* Global settings: `<key>` (all the channels; read: channel 0) or `ch<N>_<key>` (Soapy channel N: 0 to 3),
 * for the applications that only give access to the global settings. */
static bool splitGlobalKey(const std::string &key, size_t &channel, std::string &name)
{
    if (key.size() > 4 && key.compare(0, 2, "ch") == 0 && key[2] >= '0' && key[2] < '0' + TS_CHANNELS && key[3] == '_') {
        channel = key[2] - '0';
        name    = key.substr(4);
        return true;
    }
    name = key;
    return false;
}

SoapySDR::ArgInfoList SoapyThunderscope::getSettingInfo(void) const
{
    SoapySDR::ArgInfoList list;
    for (SoapySDR::ArgInfo info : getSettingInfo(SOAPY_SDR_RX, 0)) {
        if (info.key == "volts_per_lsb" || info.key == "volts_offset")
            continue;
        info.name        += " (all channels)";
        info.description += "; ch<N>_" + info.key + " (N: 0 to 3) for a single channel";
        list.push_back(info);
    }
    return list;
}

void SoapyThunderscope::writeSetting(const std::string &key, const std::string &value)
{
    size_t channel = 0;
    std::string name;
    if (splitGlobalKey(key, channel, name)) {
        writeSetting(SOAPY_SDR_RX, channel, name, value);
        return;
    }
    for (channel = 0; channel < TS_CHANNELS; channel++)
        writeSetting(SOAPY_SDR_RX, channel, name, value);
}

std::string SoapyThunderscope::readSetting(const std::string &key) const
{
    size_t channel = 0;
    std::string name;
    splitGlobalKey(key, channel, name);
    return readSetting(SOAPY_SDR_RX, channel, name);
}
