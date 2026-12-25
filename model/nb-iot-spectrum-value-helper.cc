/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "nb-iot-spectrum-value-helper.h"

#include "ns3/assert.h"
#include "ns3/log.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <utility>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NbIotSpectrumValueHelper");

namespace
{

/// Key is (rounded center frequency in Hz, SCS enum value).
std::map<std::pair<uint64_t, uint8_t>, Ptr<SpectrumModel>> g_nbIotSpectrumModels;

} // namespace

Ptr<SpectrumModel>
NbIotSpectrumValueHelper::GetSpectrumModel(double centerFreqHz, NbIotSubcarrierSpacing scs)
{
    NS_ASSERT_MSG(centerFreqHz > NB_IOT_CARRIER_BANDWIDTH_HZ,
                  "Center frequency must exceed 180 kHz");

    const uint64_t roundedFreq = static_cast<uint64_t>(std::llround(centerFreqHz));
    const auto key = std::make_pair(roundedFreq, static_cast<uint8_t>(scs));

    auto it = g_nbIotSpectrumModels.find(key);
    if (it != g_nbIotSpectrumModels.end())
    {
        return it->second;
    }

    const uint8_t numSubcarriers = NbIotSpec::GetNumSubcarriers(scs);
    const double scsHz = NbIotSpec::GetScsHz(scs);
    const double startFreqHz = centerFreqHz - 0.5 * NB_IOT_CARRIER_BANDWIDTH_HZ;

    Bands bands;
    bands.reserve(numSubcarriers);
    for (uint16_t i = 0; i < numSubcarriers; ++i)
    {
        BandInfo bi;
        bi.fl = startFreqHz + static_cast<double>(i) * scsHz;
        bi.fh = startFreqHz + static_cast<double>(i + 1) * scsHz;
        bi.fc = 0.5 * (bi.fl + bi.fh);
        bands.push_back(bi);
    }

    Ptr<SpectrumModel> model = Create<SpectrumModel>(std::move(bands));
    g_nbIotSpectrumModels.emplace(key, model);
    return model;
}

Ptr<SpectrumValue>
NbIotSpectrumValueHelper::CreateTxPowerSpectralDensity(double centerFreqHz,
                                                       NbIotSubcarrierSpacing scs,
                                                       double txPowerDbm,
                                                       uint8_t startTone,
                                                       uint8_t numTones)
{
    Ptr<SpectrumModel> model = GetSpectrumModel(centerFreqHz, scs);
    Ptr<SpectrumValue> psd = Create<SpectrumValue>(model);

    const uint8_t maxTones = static_cast<uint8_t>(model->GetNumBands());
    const uint8_t clampedStart = std::min<uint8_t>(startTone, maxTones - 1);
    const uint8_t clampedNum =
        std::clamp<uint8_t>(numTones, 1, static_cast<uint8_t>(maxTones - clampedStart));

    const double totalPowerWatts = NbIotSpec::DbmToWatts(txPowerDbm);
    const double activeBwHz = NbIotSpec::GetBandwidthHz(scs, clampedNum);
    const double psdWPerHz = totalPowerWatts / activeBwHz;

    const uint16_t endTone = static_cast<uint16_t>(clampedStart) + clampedNum;
    for (uint16_t i = clampedStart; i < endTone; ++i)
    {
        (*psd)[i] = psdWPerHz;
    }

    return psd;
}

Ptr<SpectrumValue>
NbIotSpectrumValueHelper::CreateNoisePowerSpectralDensity(double centerFreqHz,
                                                          NbIotSubcarrierSpacing scs,
                                                          double noiseFigureDb)
{
    Ptr<SpectrumModel> model = GetSpectrumModel(centerFreqHz, scs);
    Ptr<SpectrumValue> noisePsd = Create<SpectrumValue>(model);

    // kT (-174 dBm/Hz) + NF -> W/Hz
    const double noisePsdDbmPerHz = NB_IOT_THERMAL_NOISE_DBM_HZ + noiseFigureDb;
    const double noisePsdWPerHz = NbIotSpec::DbmToWatts(noisePsdDbmPerHz);

    (*noisePsd) = noisePsdWPerHz;
    return noisePsd;
}

double
NbIotSpectrumValueHelper::IntegratePowerWatts(Ptr<const SpectrumValue> psd,
                                              uint8_t startTone,
                                              uint8_t numTones)
{
    if (!psd)
    {
        return 0.0;
    }
    const auto numBands = static_cast<uint8_t>(psd->GetValuesN());
    if (numBands == 0)
    {
        return 0.0;
    }

    const uint16_t begin = std::min<uint16_t>(startTone, numBands);
    const uint16_t end =
        (numTones == 0)
            ? static_cast<uint16_t>(numBands)
            : std::min<uint16_t>(static_cast<uint16_t>(begin + numTones), numBands);

    double totalWatts = 0.0;
    auto bandIt = psd->ConstBandsBegin();
    auto valIt = psd->ConstValuesBegin();
    for (uint16_t i = 0; i < end; ++i, ++bandIt, ++valIt)
    {
        if (i >= begin)
        {
            totalWatts += (*valIt) * (bandIt->fh - bandIt->fl);
        }
    }
    return totalWatts;
}

void
NbIotSpectrumValueHelper::ClearCache()
{
    g_nbIotSpectrumModels.clear();
}

} // namespace ns3
