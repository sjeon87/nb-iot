/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "nb-iot-common.h"

#include "ns3/abort.h"

#include <algorithm>
#include <cmath>

namespace ns3
{

namespace
{

/// Mapping from I_SF / I_RU (0..7) to N_SF / N_RU per 3GPP TS 36.213 Tables 16.4.1.3-2 & 16.5.1.1-2.
constexpr std::array<uint8_t, 8> kNumSfOrRuTable = {1, 2, 3, 4, 5, 6, 8, 10};

/**
 * 3GPP TS 36.213 Table 16.4.1.5.1-1: DL Transport Block Size (bits)
 * Rows: I_TBS = 0..13 (Rel-13 + Rel-14 extensions)
 * Cols: I_SF = 0..7 (N_SF = 1, 2, 3, 4, 5, 6, 8, 10)
 */
constexpr std::array<std::array<uint32_t, 8>, 14> kDlTbsTable = {{
    {16, 32, 56, 88, 120, 152, 208, 256},      // I_TBS = 0
    {24, 56, 88, 144, 176, 208, 256, 344},     // I_TBS = 1
    {32, 72, 144, 176, 208, 256, 328, 424},    // I_TBS = 2
    {40, 104, 176, 208, 256, 328, 440, 568},   // I_TBS = 3
    {56, 120, 208, 256, 328, 408, 552, 680},   // I_TBS = 4
    {72, 144, 224, 328, 424, 504, 680, 872},   // I_TBS = 5
    {88, 176, 256, 392, 504, 600, 808, 1032},  // I_TBS = 6
    {104, 224, 328, 472, 584, 680, 968, 1224}, // I_TBS = 7
    {120, 256, 392, 536, 680, 808, 1096, 1352}, // I_TBS = 8
    {136, 296, 456, 616, 776, 936, 1256, 1544}, // I_TBS = 9
    {144, 328, 504, 680, 872, 1032, 1384, 1736}, // I_TBS = 10
    {176, 376, 584, 776, 1000, 1192, 1608, 2024}, // I_TBS = 11
    {208, 440, 680, 904, 1128, 1352, 1800, 2280}, // I_TBS = 12
    {224, 488, 744, 1032, 1256, 1544, 2024, 2536} // I_TBS = 13 (Rel-14 max 2536)
}};

/**
 * 3GPP TS 36.213 Table 16.5.1.2-2: UL Transport Block Size (bits)
 * Rows: I_TBS = 0..13 (Rel-13 + Rel-14 extensions)
 * Cols: I_RU = 0..7 (N_RU = 1, 2, 3, 4, 5, 6, 8, 10)
 */
constexpr std::array<std::array<uint32_t, 8>, 14> kUlTbsTable = {{
    {16, 32, 56, 88, 120, 152, 208, 256},      // I_TBS = 0
    {24, 56, 88, 144, 176, 208, 256, 344},     // I_TBS = 1
    {32, 72, 144, 176, 208, 256, 328, 424},    // I_TBS = 2
    {40, 104, 176, 208, 256, 328, 440, 568},   // I_TBS = 3
    {56, 120, 208, 256, 328, 408, 552, 680},   // I_TBS = 4
    {72, 144, 224, 328, 424, 504, 680, 872},   // I_TBS = 5
    {88, 176, 256, 392, 504, 600, 808, 1000},  // I_TBS = 6
    {104, 224, 328, 472, 584, 712, 1000, 1224}, // I_TBS = 7
    {120, 256, 392, 536, 680, 808, 1096, 1352}, // I_TBS = 8
    {136, 296, 456, 616, 776, 936, 1256, 1544}, // I_TBS = 9
    {144, 328, 504, 680, 872, 1000, 1384, 1736}, // I_TBS = 10
    {176, 376, 584, 776, 1000, 1192, 1608, 2024}, // I_TBS = 11
    {208, 440, 680, 904, 1128, 1352, 1800, 2280}, // I_TBS = 12
    {224, 488, 744, 1032, 1256, 1544, 2024, 2536} // I_TBS = 13 (Rel-14 max 2536)
}};

} // namespace

uint32_t
NbIotSpec::GetDlTbsBits(uint8_t iTbs, uint8_t iSf)
{
    uint8_t clampedTbs = std::min<uint8_t>(iTbs, 13);
    uint8_t clampedSf = std::min<uint8_t>(iSf, 7);
    return kDlTbsTable[clampedTbs][clampedSf];
}

uint32_t
NbIotSpec::GetUlTbsBits(uint8_t iTbs, uint8_t iRu)
{
    uint8_t clampedTbs = std::min<uint8_t>(iTbs, 13);
    uint8_t clampedRu = std::min<uint8_t>(iRu, 7);
    return kUlTbsTable[clampedTbs][clampedRu];
}

uint8_t
NbIotSpec::GetDlNumSubframes(uint8_t iSf)
{
    return kNumSfOrRuTable[std::min<uint8_t>(iSf, 7)];
}

uint8_t
NbIotSpec::GetUlNumRus(uint8_t iRu)
{
    return kNumSfOrRuTable[std::min<uint8_t>(iRu, 7)];
}

double
NbIotSpec::GetUlRuDurationMs(NbIotSubcarrierSpacing scs, uint8_t numTones)
{
    if (scs == NbIotSubcarrierSpacing::SCS_3_75_KHZ)
    {
        return 32.0; // Single-tone 3.75 kHz: 16 slots * 2 ms = 32 ms
    }
    if (scs != NbIotSubcarrierSpacing::SCS_15_KHZ)
    {
        NS_ABORT_MSG("Unsupported NPUSCH Format 1 subcarrier spacing: " << scs);
    }
    switch (numTones)
    {
    case 1:
        return 8.0; // 16 slots * 0.5 ms
    case 3:
        return 4.0; // 8 slots * 0.5 ms
    case 6:
        return 2.0; // 4 slots * 0.5 ms
    case 12:
        return 1.0; // 2 slots * 0.5 ms
    default:
        NS_ABORT_MSG("Unsupported NB-IoT 15 kHz UL tone allocation: " << static_cast<int>(numTones));
    }
}

double
NbIotSpec::GetNpuschF2DurationMs(NbIotSubcarrierSpacing scs)
{
    switch (scs)
    {
    case NbIotSubcarrierSpacing::SCS_15_KHZ:
        return 2.0;
    case NbIotSubcarrierSpacing::SCS_3_75_KHZ:
        return 8.0;
    default:
        NS_ABORT_MSG("Unsupported NPUSCH Format 2 subcarrier spacing: " << scs);
    }
}

double
NbIotSpec::GetNprachRepetitionDurationMs(NbIotNprachFormat format)
{
    switch (format)
    {
    case NbIotNprachFormat::NPRACH_FORMAT_0:
        return 5.6; // 4 symbol groups * 1.4 ms (3.75 kHz SCS)
    case NbIotNprachFormat::NPRACH_FORMAT_1:
        return 6.4; // 4 symbol groups * 1.6 ms (3.75 kHz SCS)
    case NbIotNprachFormat::NPRACH_FORMAT_2:
        return 19.2; // 6 symbol groups * 3.2 ms (1.25 kHz SCS, TS 36.211 Table 10.1.6.1-1)
    default:
        return 5.6;
    }
}

NbIotSubcarrierSpacing
NbIotSpec::GetNprachScs(NbIotNprachFormat format)
{
    return (format == NbIotNprachFormat::NPRACH_FORMAT_2) ? NbIotSubcarrierSpacing::SCS_1_25_KHZ
                                                          : NbIotSubcarrierSpacing::SCS_3_75_KHZ;
}

uint8_t
NbIotSpec::GetNumSubcarriers(NbIotSubcarrierSpacing scs)
{
    switch (scs)
    {
    case NbIotSubcarrierSpacing::SCS_15_KHZ:
        return NB_IOT_NUM_SUBCARRIERS_15KHZ;
    case NbIotSubcarrierSpacing::SCS_3_75_KHZ:
        return NB_IOT_NUM_SUBCARRIERS_3_75KHZ;
    case NbIotSubcarrierSpacing::SCS_1_25_KHZ:
        return NB_IOT_NUM_SUBCARRIERS_1_25KHZ;
    }
    NS_ABORT_MSG("Unsupported NB-IoT subcarrier spacing: " << static_cast<int>(scs));
}

double
NbIotSpec::GetNprachCpDurationUs(NbIotNprachFormat format)
{
    switch (format)
    {
    case NbIotNprachFormat::NPRACH_FORMAT_0:
        return 66.67;
    case NbIotNprachFormat::NPRACH_FORMAT_1:
        return 266.67;
    case NbIotNprachFormat::NPRACH_FORMAT_2:
        return 800.0;
    default:
        return 66.67;
    }
}

double
NbIotSpec::GetDataCpDurationUs(NbIotSubcarrierSpacing scs)
{
    // 15 kHz normal CP ~ 4.7 us; 3.75 kHz CP = 8.33 us (TS 36.211 Sec. 10.1.5);
    // 1.25 kHz (NPRACH Format 2) CP = 800.0 us (TS 36.211 Table 10.1.6.1-1).
    switch (scs)
    {
    case NbIotSubcarrierSpacing::SCS_15_KHZ:
        return 4.7;
    case NbIotSubcarrierSpacing::SCS_3_75_KHZ:
        return 8.33;
    case NbIotSubcarrierSpacing::SCS_1_25_KHZ:
        return 800.0;
    }
    NS_ABORT_MSG("Unsupported NB-IoT subcarrier spacing: " << static_cast<int>(scs));
}

double
NbIotSpec::GetScsHz(NbIotSubcarrierSpacing scs)
{
    switch (scs)
    {
    case NbIotSubcarrierSpacing::SCS_15_KHZ:
        return 15000.0;
    case NbIotSubcarrierSpacing::SCS_3_75_KHZ:
        return 3750.0;
    case NbIotSubcarrierSpacing::SCS_1_25_KHZ:
        return 1250.0;
    }
    NS_ABORT_MSG("Unsupported NB-IoT subcarrier spacing: " << static_cast<int>(scs));
}

double
NbIotSpec::GetBandwidthHz(NbIotSubcarrierSpacing scs, uint8_t numTones)
{
    return GetScsHz(scs) * static_cast<double>(std::max<uint8_t>(1, numTones));
}

double
NbIotSpec::ComputeCodeRate(uint32_t tbsBits, uint32_t numRe, uint8_t modulationOrder)
{
    const double totalCodedBits = static_cast<double>(std::max<uint32_t>(1, numRe)) *
                                  static_cast<double>(std::max<uint8_t>(1, modulationOrder));
    const double cr = static_cast<double>(tbsBits + 24) / totalCodedBits; // +24 bit CRC
    return std::clamp(cr, 0.01, 0.99);
}

double
NbIotSpec::GetNpdschDurationMs(uint8_t iSf, uint16_t repetitions)
{
    return static_cast<double>(GetDlNumSubframes(iSf)) *
           static_cast<double>(std::max<uint16_t>(1, repetitions)) * NB_IOT_SUBFRAME_MS;
}

double
NbIotSpec::GetNpuschF1DurationMs(NbIotSubcarrierSpacing scs,
                                 uint8_t numTones,
                                 uint8_t iRu,
                                 uint16_t repetitions)
{
    return GetUlRuDurationMs(scs, numTones) * static_cast<double>(GetUlNumRus(iRu)) *
           static_cast<double>(std::max<uint16_t>(1, repetitions));
}

std::array<NbIotCeConfig, 3>
NbIotSpec::GetDefaultTerrestrialCeConfigs()
{
    std::array<NbIotCeConfig, 3> cfgs{};

    // CE0: Normal coverage (RSRP >= -110 dBm)
    cfgs[0].level = NbIotCoverageLevel::CE0;
    cfgs[0].rsrpThresholdDbm = -110.0;
    cfgs[0].nprachSubcarrierOffset = 0;
    cfgs[0].nprachNumSubcarriers = 16;
    cfgs[0].nprachPeriodicityMs = 80;
    cfgs[0].nprachRepetitions = 1;
    cfgs[0].nprachFormat = NbIotNprachFormat::NPRACH_FORMAT_0;
    cfgs[0].maxPreambleAttempts = 5;
    cfgs[0].npdcchRepetitions = 1;
    cfgs[0].npdschRepetitions = 1;
    cfgs[0].npuschRepetitions = 1;
    cfgs[0].defaultDlMcs = 8;
    cfgs[0].defaultUlMcs = 8;
    cfgs[0].defaultUlTones = 12;
    cfgs[0].ulScs = NbIotSubcarrierSpacing::SCS_15_KHZ;
    cfgs[0].defaultDlSfIndex = 4; // 5 SF -> 680 bits
    cfgs[0].defaultUlRuIndex = 4; // 5 RU -> 680 bits

    // CE1: Robust coverage (-122 dBm <= RSRP < -110 dBm)
    cfgs[1].level = NbIotCoverageLevel::CE1;
    cfgs[1].rsrpThresholdDbm = -122.0;
    cfgs[1].nprachSubcarrierOffset = 16;
    cfgs[1].nprachNumSubcarriers = 16;
    cfgs[1].nprachPeriodicityMs = 160;
    cfgs[1].nprachRepetitions = 4;
    cfgs[1].nprachFormat = NbIotNprachFormat::NPRACH_FORMAT_0;
    cfgs[1].maxPreambleAttempts = 5;
    cfgs[1].npdcchRepetitions = 4;
    cfgs[1].npdschRepetitions = 8;
    cfgs[1].npuschRepetitions = 8;
    cfgs[1].defaultDlMcs = 4;
    cfgs[1].defaultUlMcs = 3;
    cfgs[1].defaultUlTones = 1;
    cfgs[1].ulScs = NbIotSubcarrierSpacing::SCS_15_KHZ;
    cfgs[1].defaultDlSfIndex = 3; // 4 SF -> 256 bits
    cfgs[1].defaultUlRuIndex = 3; // 4 RU -> 208 bits

    // CE2: Extreme coverage (RSRP < -122 dBm, up to 164 dB MCL)
    cfgs[2].level = NbIotCoverageLevel::CE2;
    cfgs[2].rsrpThresholdDbm = -150.0;
    cfgs[2].nprachSubcarrierOffset = 32;
    cfgs[2].nprachNumSubcarriers = 16;
    cfgs[2].nprachPeriodicityMs = 320;
    cfgs[2].nprachRepetitions = 16;
    cfgs[2].nprachFormat = NbIotNprachFormat::NPRACH_FORMAT_1;
    cfgs[2].maxPreambleAttempts = 5;
    cfgs[2].npdcchRepetitions = 16;
    cfgs[2].npdschRepetitions = 32;
    cfgs[2].npuschRepetitions = 16;
    cfgs[2].defaultDlMcs = 2;
    cfgs[2].defaultUlMcs = 2;
    cfgs[2].defaultUlTones = 1;
    cfgs[2].ulScs = NbIotSubcarrierSpacing::SCS_3_75_KHZ;
    cfgs[2].defaultDlSfIndex = 3; // 4 SF -> 176 bits
    cfgs[2].defaultUlRuIndex = 2; // 3 RU -> 144 bits

    return cfgs;
}

std::array<NbIotCeConfig, 3>
NbIotSpec::GetDefaultNtnCeConfigs(NbIotNtnOrbitType orbitType)
{
    auto cfgs = GetDefaultTerrestrialCeConfigs();

    const bool isGeo = (orbitType == NbIotNtnOrbitType::GEO);

    // CE0 for NTN: uses larger CP NPRACH Format 1 (LEO) or Format 2 (GEO)
    cfgs[0].rsrpThresholdDbm = isGeo ? -120.0 : -114.0;
    cfgs[0].nprachFormat =
        isGeo ? NbIotNprachFormat::NPRACH_FORMAT_2 : NbIotNprachFormat::NPRACH_FORMAT_1;
    cfgs[0].nprachSubcarrierOffset = 0;
    cfgs[0].nprachNumSubcarriers = isGeo ? 48 : 16;
    cfgs[0].nprachPeriodicityMs = isGeo ? 320 : 160;
    cfgs[0].nprachRepetitions = isGeo ? 4 : 2;
    cfgs[0].npdcchRepetitions = isGeo ? 4 : 2;
    cfgs[0].npdschRepetitions = isGeo ? 8 : 2;
    cfgs[0].npuschRepetitions = isGeo ? 4 : 2;
    cfgs[0].defaultDlMcs = isGeo ? 4 : 6;
    cfgs[0].defaultUlMcs = isGeo ? 4 : 6;
    cfgs[0].defaultUlTones = isGeo ? 1 : 6;
    cfgs[0].ulScs = NbIotSubcarrierSpacing::SCS_15_KHZ;

    // CE1 for NTN
    cfgs[1].rsrpThresholdDbm = isGeo ? -128.0 : -124.0;
    cfgs[1].nprachFormat =
        isGeo ? NbIotNprachFormat::NPRACH_FORMAT_2 : NbIotNprachFormat::NPRACH_FORMAT_1;
    cfgs[1].nprachSubcarrierOffset = isGeo ? 48 : 16;
    cfgs[1].nprachNumSubcarriers = isGeo ? 48 : 16;
    cfgs[1].nprachPeriodicityMs = isGeo ? 640 : 320;
    cfgs[1].nprachRepetitions = isGeo ? 8 : 4;
    cfgs[1].npdcchRepetitions = isGeo ? 8 : 4;
    cfgs[1].npdschRepetitions = isGeo ? 16 : 8;
    cfgs[1].npuschRepetitions = isGeo ? 8 : 4;
    cfgs[1].defaultDlMcs = 2;
    cfgs[1].defaultUlMcs = 2;
    cfgs[1].defaultUlTones = 1;
    cfgs[1].ulScs = NbIotSubcarrierSpacing::SCS_15_KHZ;

    // CE2 for NTN: deep margin with single-tone 3.75 kHz (GEO) or 15 kHz (LEO)
    cfgs[2].rsrpThresholdDbm = -155.0;
    cfgs[2].nprachFormat = NbIotNprachFormat::NPRACH_FORMAT_2;
    cfgs[2].nprachSubcarrierOffset = 96;
    cfgs[2].nprachNumSubcarriers = 48;
    cfgs[2].nprachPeriodicityMs = 640;
    cfgs[2].nprachRepetitions = 16;
    cfgs[2].npdcchRepetitions = 16;
    cfgs[2].npdschRepetitions = 32;
    cfgs[2].npuschRepetitions = 16;
    cfgs[2].defaultDlMcs = 0;
    cfgs[2].defaultUlMcs = 0;
    cfgs[2].defaultUlTones = 1;
    // LEO prefers 15 kHz SCS for stronger Doppler robustness; GEO can leverage 3.75 kHz
    cfgs[2].ulScs =
        isGeo ? NbIotSubcarrierSpacing::SCS_3_75_KHZ : NbIotSubcarrierSpacing::SCS_15_KHZ;

    return cfgs;
}

double
NbIotSpec::LinearToDb(double linear)
{
    return 10.0 * std::log10(std::max(linear, 1e-30));
}

double
NbIotSpec::DbToLinear(double db)
{
    return std::pow(10.0, db / 10.0);
}

double
NbIotSpec::DbmToWatts(double dbm)
{
    return std::pow(10.0, (dbm - 30.0) / 10.0);
}

double
NbIotSpec::WattsToDbm(double watts)
{
    return 10.0 * std::log10(std::max(watts, 1e-30)) + 30.0;
}

std::ostream&
operator<<(std::ostream& os, NbIotDeploymentMode mode)
{
    switch (mode)
    {
    case NbIotDeploymentMode::STANDALONE:
        return os << "STANDALONE";
    case NbIotDeploymentMode::GUARD_BAND:
        return os << "GUARD_BAND";
    case NbIotDeploymentMode::IN_BAND:
        return os << "IN_BAND";
    }
    return os << "UNKNOWN";
}

std::ostream&
operator<<(std::ostream& os, NbIotSubcarrierSpacing scs)
{
    switch (scs)
    {
    case NbIotSubcarrierSpacing::SCS_15_KHZ:
        return os << "15kHz";
    case NbIotSubcarrierSpacing::SCS_3_75_KHZ:
        return os << "3.75kHz";
    case NbIotSubcarrierSpacing::SCS_1_25_KHZ:
        return os << "1.25kHz";
    }
    return os << "UNKNOWN";
}

std::ostream&
operator<<(std::ostream& os, NbIotCoverageLevel ce)
{
    switch (ce)
    {
    case NbIotCoverageLevel::CE0:
        return os << "CE0";
    case NbIotCoverageLevel::CE1:
        return os << "CE1";
    case NbIotCoverageLevel::CE2:
        return os << "CE2";
    }
    return os << "UNKNOWN";
}

std::ostream&
operator<<(std::ostream& os, NbIotChannelType ch)
{
    switch (ch)
    {
    case NbIotChannelType::NPSS_NSSS:
        return os << "NPSS_NSSS";
    case NbIotChannelType::NPBCH:
        return os << "NPBCH";
    case NbIotChannelType::NPDCCH:
        return os << "NPDCCH";
    case NbIotChannelType::NPDSCH:
        return os << "NPDSCH";
    case NbIotChannelType::NPRACH:
        return os << "NPRACH";
    case NbIotChannelType::NPUSCH_F1:
        return os << "NPUSCH_F1";
    case NbIotChannelType::NPUSCH_F2:
        return os << "NPUSCH_F2";
    }
    return os << "UNKNOWN";
}

std::ostream&
operator<<(std::ostream& os, NbIotNprachFormat fmt)
{
    switch (fmt)
    {
    case NbIotNprachFormat::NPRACH_FORMAT_0:
        return os << "FORMAT_0";
    case NbIotNprachFormat::NPRACH_FORMAT_1:
        return os << "FORMAT_1";
    case NbIotNprachFormat::NPRACH_FORMAT_2:
        return os << "FORMAT_2";
    }
    return os << "UNKNOWN";
}

std::ostream&
operator<<(std::ostream& os, NbIotNtnPayloadMode mode)
{
    switch (mode)
    {
    case NbIotNtnPayloadMode::TERRESTRIAL:
        return os << "TERRESTRIAL";
    case NbIotNtnPayloadMode::NTN_TRANSPARENT:
        return os << "NTN_TRANSPARENT";
    case NbIotNtnPayloadMode::NTN_REGENERATIVE:
        return os << "NTN_REGENERATIVE";
    }
    return os << "UNKNOWN";
}

std::ostream&
operator<<(std::ostream& os, NbIotNtnOrbitType orbit)
{
    switch (orbit)
    {
    case NbIotNtnOrbitType::NONE:
        return os << "NONE";
    case NbIotNtnOrbitType::LEO:
        return os << "LEO";
    case NbIotNtnOrbitType::MEO:
        return os << "MEO";
    case NbIotNtnOrbitType::GEO:
        return os << "GEO";
    }
    return os << "UNKNOWN";
}

std::ostream&
operator<<(std::ostream& os, NbIotPhyState state)
{
    switch (state)
    {
    case NbIotPhyState::IDLE:
        return os << "IDLE";
    case NbIotPhyState::TX:
        return os << "TX";
    case NbIotPhyState::RX:
        return os << "RX";
    case NbIotPhyState::SWITCHING:
        return os << "SWITCHING";
    case NbIotPhyState::EDRX_SLEEP:
        return os << "EDRX_SLEEP";
    case NbIotPhyState::PSM_SLEEP:
        return os << "PSM_SLEEP";
    }
    return os << "UNKNOWN";
}

std::ostream&
operator<<(std::ostream& os, NbIotRrcState state)
{
    switch (state)
    {
    case NbIotRrcState::RRC_IDLE:
        return os << "RRC_IDLE";
    case NbIotRrcState::RRC_RA_IN_PROGRESS:
        return os << "RRC_RA_IN_PROGRESS";
    case NbIotRrcState::RRC_CONNECTED:
        return os << "RRC_CONNECTED";
    case NbIotRrcState::RRC_SUSPENDED:
        return os << "RRC_SUSPENDED";
    }
    return os << "UNKNOWN";
}

} // namespace ns3
