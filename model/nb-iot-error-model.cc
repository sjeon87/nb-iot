/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "nb-iot-error-model.h"

#include "ns3/boolean.h"
#include "ns3/double.h"
#include "ns3/log.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NbIotErrorModel");
NS_OBJECT_ENSURE_REGISTERED(NbIotErrorModel);

namespace
{

constexpr double kPi = 3.14159265358979323846;

/// 50%-BLER SNR points (dB) for NPDSCH MCS 0..13 (single transmission, R=1).
/// Calibrated so 10%-BLER points align with 3GPP TR 36.824 / TR 36.763 link evaluations.
constexpr std::array<double, 14> kNpdschSinr50Db = {
    -7.4, // MCS 0
    -6.1, // MCS 1
    -4.8, // MCS 2
    -3.6, // MCS 3
    -2.4, // MCS 4
    -1.2, // MCS 5
    0.0,  // MCS 6
    1.1,  // MCS 7
    2.2,  // MCS 8
    3.4,  // MCS 9
    4.6,  // MCS 10
    5.8,  // MCS 11
    7.0,  // MCS 12
    8.3   // MCS 13
};

/// 50%-BLER SNR points (dB) for NPUSCH Format 1 MCS 0..13 (Turbo code, R=1).
constexpr std::array<double, 14> kNpuschSinr50Db = {
    -8.0, // MCS 0 (BPSK)
    -6.7, // MCS 1 (BPSK)
    -5.4, // MCS 2 (BPSK/QPSK)
    -4.1, // MCS 3
    -2.9, // MCS 4
    -1.7, // MCS 5
    -0.5, // MCS 6
    0.6,  // MCS 7
    1.7,  // MCS 8
    2.9,  // MCS 9
    4.1,  // MCS 10
    5.3,  // MCS 11
    6.5,  // MCS 12
    7.8   // MCS 13
};

} // namespace

TypeId
NbIotErrorModel::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NbIotErrorModel")
            .SetParent<Object>()
            .SetGroupName("NbIot")
            .AddConstructor<NbIotErrorModel>()
            .AddAttribute("RepetitionCombiningExponent",
                          "Combining efficiency exponent beta in gain = R^beta (1.0 = ideal MRC, "
                          "0.90 = realistic NB-IoT channel estimation loss).",
                          DoubleValue(0.90),
                          MakeDoubleAccessor(&NbIotErrorModel::m_repetitionCombiningExp),
                          MakeDoubleChecker<double>(0.5, 1.0))
            .AddAttribute("CfoDegradationEnabled",
                          "If true, apply OFDM ICI SINR degradation from residual CFO.",
                          BooleanValue(true),
                          MakeBooleanAccessor(&NbIotErrorModel::m_cfoDegradationEnabled),
                          MakeBooleanChecker())
            .AddAttribute("TimingErrorDegradationEnabled",
                          "If true, apply ISI degradation when residual TA error exceeds CP.",
                          BooleanValue(true),
                          MakeBooleanAccessor(&NbIotErrorModel::m_timingErrorDegradationEnabled),
                          MakeBooleanChecker());
    return tid;
}

NbIotErrorModel::NbIotErrorModel()
    : m_repetitionCombiningExp(0.90),
      m_cfoDegradationEnabled(true),
      m_timingErrorDegradationEnabled(true),
      m_rng(CreateObject<UniformRandomVariable>())
{
    NS_LOG_FUNCTION(this);
}

NbIotErrorModel::~NbIotErrorModel()
{
    NS_LOG_FUNCTION(this);
}

double
NbIotErrorModel::ApplyCfoDegradation(double sinrLinear, double residualCfoHz, double scsHz) const
{
    if (!m_cfoDegradationEnabled || sinrLinear <= 0.0 || scsHz <= 0.0)
    {
        return std::max(sinrLinear, 0.0);
    }

    const double eps = std::abs(residualCfoHz) / scsHz;
    if (eps < 1e-6)
    {
        return sinrLinear;
    }
    if (eps >= 0.85)
    {
        // Severe loss of subcarrier orthogonality -> receiver cannot track symbol timing/phase
        return 1e-6;
    }

    const double piEps = kPi * eps;
    const double sincVal = std::sin(piEps) / piEps;
    const double sincSq = std::clamp(sincVal * sincVal, 0.0, 1.0);
    const double iciFactor = 1.0 - sincSq;

    return (sinrLinear * sincSq) / (1.0 + sinrLinear * iciFactor);
}

double
NbIotErrorModel::ApplyTimingErrorDegradation(double sinrLinear,
                                             double residualTimingErrorUs,
                                             double cpDurationUs,
                                             double scsHz) const
{
    if (!m_timingErrorDegradationEnabled || sinrLinear <= 0.0 || scsHz <= 0.0)
    {
        return std::max(sinrLinear, 0.0);
    }

    const double absErrUs = std::abs(residualTimingErrorUs);
    if (absErrUs <= cpDurationUs)
    {
        return sinrLinear;
    }

    const double symbolDurationUs = 1e6 / scsHz;
    const double excessUs = absErrUs - cpDurationUs;
    const double alpha = std::clamp(excessUs / symbolDurationUs, 0.0, 1.0);
    const double usefulFraction = (1.0 - alpha) * (1.0 - alpha);
    const double isiFraction = 1.0 - usefulFraction;

    if (usefulFraction <= 1e-6)
    {
        return 1e-6;
    }

    return (sinrLinear * usefulFraction) / (1.0 + sinrLinear * isiFraction);
}

double
NbIotErrorModel::CombineRepetitionsAndHarq(double singleRepSinrLinear,
                                           uint16_t repetitions,
                                           double priorHarqSinrLinear) const
{
    const double repGain =
        std::pow(static_cast<double>(std::max<uint16_t>(1, repetitions)), m_repetitionCombiningExp);
    return std::max(0.0, priorHarqSinrLinear) + std::max(0.0, singleRepSinrLinear) * repGain;
}

double
NbIotErrorModel::LogisticBler(double sinrDb, double sinr50Db, double slope)
{
    const double x = slope * (sinrDb - sinr50Db);
    if (x > 40.0)
    {
        return 0.0;
    }
    if (x < -40.0)
    {
        return 1.0;
    }
    return 1.0 / (1.0 + std::exp(x));
}

double
NbIotErrorModel::GetNpdschBler(double combinedSinrDb, uint8_t mcs) const
{
    const uint8_t clampedMcs = std::min<uint8_t>(mcs, 13);
    // Slope k = 1.6 -> transition from 90% to 10% BLER spans ~2.75 dB
    return LogisticBler(combinedSinrDb, kNpdschSinr50Db[clampedMcs], 1.6);
}

double
NbIotErrorModel::GetNpuschF1Bler(double combinedSinrDb, uint8_t mcs) const
{
    const uint8_t clampedMcs = std::min<uint8_t>(mcs, 13);
    return LogisticBler(combinedSinrDb, kNpuschSinr50Db[clampedMcs], 1.7);
}

double
NbIotErrorModel::GetNpdcchBler(double combinedSinrDb) const
{
    // Robust control channel (AL=2 QPSK TBCC): 1% BLER around -1.5 dB
    return LogisticBler(combinedSinrDb, -4.6, 1.5);
}

double
NbIotErrorModel::GetNpuschF2ErrorProb(double combinedSinrDb) const
{
    // 1-bit HARQ-ACK with repetition coding: 1% error around -4.5 dB
    return LogisticBler(combinedSinrDb, -7.5, 1.5);
}

double
NbIotErrorModel::GetNprachMissProb(double combinedSinrDb,
                                   NbIotNprachFormat format,
                                   double residualTimingErrorUs) const
{
    if (m_timingErrorDegradationEnabled)
    {
        const double cpUs = NbIotSpec::GetNprachCpDurationUs(format);
        // If timing residual exceeds NPRACH CP + small detector margin, preamble falls outside
        // correlation window
        if (std::abs(residualTimingErrorUs) > cpUs * 1.25)
        {
            return 1.0;
        }
    }

    // Format 2 (1.25 kHz SCS, longer symbol groups) yields ~2 dB better detection threshold
    const double sinr50Db = (format == NbIotNprachFormat::NPRACH_FORMAT_2) ? -10.0 : -8.0;
    return LogisticBler(combinedSinrDb, sinr50Db, 1.5);
}

double
NbIotErrorModel::ComputeErrorProbability(NbIotChannelType channelType,
                                         double singleRepSinrLinear,
                                         uint8_t mcs,
                                         uint16_t repetitions,
                                         NbIotSubcarrierSpacing scs,
                                         double residualCfoHz,
                                         double residualTimingErrorUs,
                                         NbIotNprachFormat nprachFormat,
                                         double priorHarqSinrLinear,
                                         double* outCombinedSinrLinear) const
{
    double scsHz = NbIotSpec::GetScsHz(scs);
    double cpUs = NbIotSpec::GetDataCpDurationUs(scs);
    if (channelType == NbIotChannelType::NPRACH)
    {
        scsHz = (nprachFormat == NbIotNprachFormat::NPRACH_FORMAT_2) ? 1250.0 : 3750.0;
        cpUs = NbIotSpec::GetNprachCpDurationUs(nprachFormat);
    }

    double effSinrLin = ApplyCfoDegradation(singleRepSinrLinear, residualCfoHz, scsHz);
    if (channelType != NbIotChannelType::NPRACH)
    {
        effSinrLin =
            ApplyTimingErrorDegradation(effSinrLin, residualTimingErrorUs, cpUs, scsHz);
    }

    const double combinedSinrLin =
        CombineRepetitionsAndHarq(effSinrLin, repetitions, priorHarqSinrLinear);
    if (outCombinedSinrLinear)
    {
        *outCombinedSinrLinear = combinedSinrLin;
    }

    const double combinedSinrDb = NbIotSpec::LinearToDb(combinedSinrLin);

    switch (channelType)
    {
    case NbIotChannelType::NPDSCH:
        return GetNpdschBler(combinedSinrDb, mcs);
    case NbIotChannelType::NPUSCH_F1:
        return GetNpuschF1Bler(combinedSinrDb, mcs);
    case NbIotChannelType::NPDCCH:
    case NbIotChannelType::NPBCH:
    case NbIotChannelType::NPSS_NSSS:
        return GetNpdcchBler(combinedSinrDb);
    case NbIotChannelType::NPUSCH_F2:
        return GetNpuschF2ErrorProb(combinedSinrDb);
    case NbIotChannelType::NPRACH:
        return GetNprachMissProb(combinedSinrDb, nprachFormat, residualTimingErrorUs);
    }
    return 1.0;
}

bool
NbIotErrorModel::IsDecodingSuccessful(double errorProbability)
{
    if (errorProbability <= 0.0)
    {
        return true;
    }
    if (errorProbability >= 1.0)
    {
        return false;
    }
    return m_rng->GetValue(0.0, 1.0) >= errorProbability;
}

int64_t
NbIotErrorModel::AssignStreams(int64_t stream)
{
    m_rng->SetStream(stream);
    return 1;
}

} // namespace ns3
