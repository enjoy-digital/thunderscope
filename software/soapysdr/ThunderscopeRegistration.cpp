/* SPDX-License-Identifier: BSD-2-Clause
 *
 * SoapySDR module for the Thunderscope: discovery and registration.
 *
 * This file is part of Thunderscope-LiteX project.
 *
 * Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
 */

#include <cstdio>
#include <map>
#include <mutex>

#include <unistd.h>

#include <SoapySDR/Registry.hpp>

#include "ThunderscopeDevice.hpp"

#define THUNDERSCOPE_SCAN_DEVICES 4 /* /dev/litepcie0 to 3 scanned without device argument. */

/* Devices opened by this process: opening a board initializes it and stops its capture, they are
 * reported by the discovery without being opened again. */
static std::mutex &openMutex(void)
{
    static std::mutex mutex;
    return mutex;
}

static std::map<std::string, SoapySDR::Kwargs> &openDevices(void)
{
    static std::map<std::string, SoapySDR::Kwargs> devices;
    return devices;
}

static bool isSim(const std::string &path)
{
    return path.compare(0, 3, "sim") == 0 && (path.size() == 3 || path[3] == ':');
}

/* `device` argument: "sim[:options]", "pcie:/dev/litepcieN" (default; "pcie:" optional). */
std::string thunderscopeNormalizePath(const std::string &path)
{
    if (path.empty())
        return THUNDERSCOPE_DEFAULT_DEVICE;
    if (isSim(path) || path.compare(0, 5, "pcie:") == 0)
        return path;
    return "pcie:" + path;
}

/* SoapySDR arguments are separated by commas: the options of the simulated device are separated by
 * semicolons in the `device` argument (device=sim:signal=square;freq=2e6). */
std::string thunderscopeOpenPath(const std::string &path)
{
    std::string open_path = path;
    if (isSim(open_path))
        for (char &c : open_path)
            if (c == ';')
                c = ',';
    return open_path;
}

SoapySDR::Kwargs thunderscopeDeviceKwargs(const std::string &path, const struct ts_info &info)
{
    SoapySDR::Kwargs kwargs;
    char dna[32];
    snprintf(dna, sizeof(dna), "%016llx", (unsigned long long)info.dna);
    kwargs["driver"] = "thunderscope";
    kwargs["device"] = path;
    kwargs["serial"] = dna;
    kwargs["ident"]  = info.ident;
    kwargs["label"]  = "Thunderscope " + path + " " + dna;
    return kwargs;
}

void thunderscopeRegisterOpen(const std::string &path, const SoapySDR::Kwargs &kwargs)
{
    std::lock_guard<std::mutex> lock(openMutex());
    if (!isSim(path))
        openDevices()[path] = kwargs;
}

void thunderscopeUnregisterOpen(const std::string &path)
{
    std::lock_guard<std::mutex> lock(openMutex());
    openDevices().erase(path);
}

/* Only the devices that can be opened are reported. The simulated device is only reported when
 * explicitly requested (device=sim...). */
static SoapySDR::KwargsList findThunderscope(const SoapySDR::Kwargs &args)
{
    SoapySDR::KwargsList results;
    std::vector<std::string> candidates;

    if (args.count("device") && !args.at("device").empty()) {
        candidates.push_back(thunderscopeNormalizePath(args.at("device")));
    } else {
        for (int i = 0; i < THUNDERSCOPE_SCAN_DEVICES; i++) {
            const std::string node = "/dev/litepcie" + std::to_string(i);
            if (access(node.c_str(), F_OK) == 0)
                candidates.push_back("pcie:" + node);
        }
    }

    for (const std::string &path : candidates) {
        struct ts_dev *dev = nullptr;
        struct ts_info info;
        {
            std::lock_guard<std::mutex> lock(openMutex());
            auto it = openDevices().find(path);
            if (it != openDevices().end()) {
                results.push_back(it->second);
                continue;
            }
        }
        if (ts_open(thunderscopeOpenPath(path).c_str(), &dev) != TS_OK)
            continue;
        if (ts_get_info(dev, &info) == TS_OK)
            results.push_back(thunderscopeDeviceKwargs(path, info));
        ts_close(dev);
    }

    /* Serial filter. */
    if (args.count("serial")) {
        SoapySDR::KwargsList filtered;
        for (const auto &result : results)
            if (result.at("serial") == args.at("serial"))
                filtered.push_back(result);
        return filtered;
    }
    return results;
}

static SoapySDR::Device *makeThunderscope(const SoapySDR::Kwargs &args)
{
    return new SoapyThunderscope(args);
}

static SoapySDR::Registry registerThunderscope("thunderscope", &findThunderscope, &makeThunderscope,
    SOAPY_SDR_ABI_VERSION);
