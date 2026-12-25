/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef NB_IOT_COMMON_H
#define NB_IOT_COMMON_H

#include "ns3/nstime.h"
#include "ns3/vector.h"

#include <array>
#include <cstdint>
#include <ostream>
#include <vector>

/**
 * @defgroup nb-iot NB-IoT and NB-IoT NTN Models
 *
 * 3GPP Rel-13/14 Terrestrial NB-IoT and Rel-17 IoT-NTN module for ns-3.
 */

namespace ns3
{

/// Speed of light in vacuum (m/s).
constexpr double NB_IOT_SPEED_OF_LIGHT = 299792458.0;

/// NB-IoT carrier bandwidth (1 PRB = 180 kHz).
constexpr double NB_IOT_CARRIER_BANDWIDTH_HZ = 180000.0;

/// Number of 15 kHz subcarriers in 1 NB-IoT PRB.
constexpr uint8_t NB_IOT_NUM_SUBCARRIERS_15KHZ = 12;

/// Number of 3.75 kHz subcarriers in 1 NB-IoT PRB.
constexpr uint8_t NB_IOT_NUM_SUBCARRIERS_3_75KHZ = 48;

/// Number of 1.25 kHz subcarriers in 1 NB-IoT PRB (NPRACH Format 2).
constexpr uint8_t NB_IOT_NUM_SUBCARRIERS_1_25KHZ = 144;

/// Thermal noise spectral density kT at 290 K in dBm/Hz.
constexpr double NB_IOT_THERMAL_NOISE_DBM_HZ = -174.0;

/// LTE/NB-IoT subframe duration in ms.
constexpr double NB_IOT_SUBFRAME_MS = 1.0;

/// HD-FDD Type B TX/RX switching guard time in ms.
constexpr double NB_IOT_HD_FDD_SWITCH_MS = 1.0;

/// SI-RNTI for System Information broadcast on NPDSCH per 3GPP TS 36.321 Table 7.1-1.
constexpr uint16_t NB_IOT_SI_RNTI = 0xFFFF;

/**
 * @ingroup nb-iot
 * @brief NB-IoT deployment mode per 3GPP TS 36.104 / TS 36.211.
 */
enum class NbIotDeploymentMode : uint8_t
{
    STANDALONE = 0, ///< Standalone 200 kHz GSM refarming / dedicated carrier
    GUARD_BAND = 1, ///< LTE guard-band deployment
    IN_BAND = 2     ///< LTE in-band deployment (1 PRB inside LTE carrier)
};

/**
 * @ingroup nb-iot
 * @brief NB-IoT subcarrier spacing (SCS).
 */
enum class NbIotSubcarrierSpacing : uint8_t
{
    SCS_15_KHZ = 0,   ///< 15 kHz SCS (DL and UL multi-tone / single-tone)
    SCS_3_75_KHZ = 1, ///< 3.75 kHz SCS (UL single-tone and NPRACH Format 0/1)
    SCS_1_25_KHZ = 2  ///< 1.25 kHz SCS (NPRACH Format 2 per 3GPP TS 36.211 Table 10.1.6.1-1)
};

/**
 * @ingroup nb-iot
 * @brief NB-IoT Coverage Enhancement (CE) levels per 3GPP TS 36.331.
 */
enum class NbIotCoverageLevel : uint8_t
{
    CE0 = 0, ///< Normal coverage (up to ~144 dB MCL)
    CE1 = 1, ///< Robust coverage (up to ~154 dB MCL)
    CE2 = 2  ///< Extreme coverage (up to ~164 dB MCL)
};

/**
 * @ingroup nb-iot
 * @brief NB-IoT physical channel type.
 */
enum class NbIotChannelType : uint8_t
{
    NPSS_NSSS = 0, ///< Narrowband synchronization signals
    NPBCH = 1,     ///< Narrowband physical broadcast channel (MIB-NB)
    NPDCCH = 2,    ///< Narrowband physical downlink control channel
    NPDSCH = 3,    ///< Narrowband physical downlink shared channel (DL-SCH / SI)
    NPRACH = 4,    ///< Narrowband physical random access channel
    NPUSCH_F1 = 5, ///< NPUSCH Format 1 (uplink data)
    NPUSCH_F2 = 6  ///< NPUSCH Format 2 (downlink HARQ-ACK feedback)
};

/**
 * @ingroup nb-iot
 * @brief NPRACH preamble format per 3GPP TS 36.211 Section 10.1.6.
 */
enum class NbIotNprachFormat : uint8_t
{
    NPRACH_FORMAT_0 = 0, ///< 3.75 kHz SCS, 66.67 us CP, 5.6 ms per repetition (up to ~10 km)
    NPRACH_FORMAT_1 = 1, ///< 3.75 kHz SCS, 266.67 us CP, 6.4 ms per repetition (up to ~40 km)
    NPRACH_FORMAT_2 = 2  ///< 1.25 kHz SCS, 800 us CP, 19.2 ms per repetition (large cells / NTN)
};

/**
 * @ingroup nb-iot
 * @brief NTN payload architecture mode per 3GPP TR 38.821 / TR 36.763.
 */
enum class NbIotNtnPayloadMode : uint8_t
{
    TERRESTRIAL = 0,     ///< Standard terrestrial NB-IoT eNB
    NTN_TRANSPARENT = 1, ///< Bent-pipe satellite relay (Feeder + Service links)
    NTN_REGENERATIVE = 2 ///< On-board eNB satellite (Service link only)
};

/**
 * @ingroup nb-iot
 * @brief NTN orbit class.
 */
enum class NbIotNtnOrbitType : uint8_t
{
    NONE = 0, ///< Terrestrial (no orbit)
    LEO = 1,  ///< Low Earth Orbit (e.g., 600-1200 km)
    MEO = 2,  ///< Medium Earth Orbit (e.g., 8000-10000 km)
    GEO = 3   ///< Geostationary Earth Orbit (35786 km)
};

/**
 * @ingroup nb-iot
 * @brief UE/eNB PHY transceiver and power-saving operational state.
 */
enum class NbIotPhyState : uint8_t
{
    IDLE = 0,       ///< Active idle (awake, waiting for grants/occasions)
    TX = 1,         ///< Transmitting on UL (UE) or DL (eNB)
    RX = 2,         ///< Receiving on DL (UE) or UL (eNB)
    SWITCHING = 3,  ///< HD-FDD Type B TX<->RX switching guard period
    EDRX_SLEEP = 4, ///< Extended DRX sleep state (low power)
    PSM_SLEEP = 5   ///< Power Saving Mode deep sleep state (ultra-low power)
};

/**
 * @ingroup nb-iot
 * @brief NB-IoT RRC connection state.
 */
enum class NbIotRrcState : uint8_t
{
    RRC_IDLE = 0,           ///< Idle / camped on cell
    RRC_RA_IN_PROGRESS = 1, ///< Random access procedure ongoing
    RRC_CONNECTED = 2,      ///< RRC connected, active data transfer
    RRC_SUSPENDED = 3       ///< Suspended / PSM deep sleep
};

/**
 * @ingroup nb-iot
 * @brief NB-IoT DCI format per 3GPP TS 36.212 Section 6.4.3.
 */
enum class NbIotDciFormat : uint8_t
{
    DCI_N0 = 0, ///< Uplink grant (NPUSCH Format 1)
    DCI_N1 = 1, ///< Downlink assignment (NPDSCH + NPUSCH Format 2 ACK)
    DCI_N2 = 2  ///< Paging / direct indication
};

/**
 * @ingroup nb-iot
 * @brief NB-IoT Downlink Control Information (DCI) message carried on NPDCCH.
 */
struct NbIotDci
{
    NbIotDciFormat format{NbIotDciFormat::DCI_N1}; ///< DCI format (N0/N1/N2)
    uint16_t rnti{0};                              ///< Target C-RNTI or RA-RNTI
    uint8_t mcs{0};                                ///< I_MCS (0..13)
    uint8_t resourceIndex{0};                      ///< I_SF (DL) or I_RU (UL), 0..7
    uint8_t numTones{12};                          ///< Number of subcarriers (DL=12, UL=1/3/6/12)
    NbIotSubcarrierSpacing scs{NbIotSubcarrierSpacing::SCS_15_KHZ}; ///< Subcarrier spacing
    uint16_t repetitions{1};                       ///< Number of repetitions R
    uint32_t schedulingDelayMs{4};                 ///< k0 (DL) or k2 + K_offset (UL) in ms
    uint32_t harqAckDelayMs{12};                   ///< k1 (+ K_offset) for DL HARQ-ACK in ms
    uint8_t harqProcessId{0};                      ///< HARQ process index
    bool ndi{false};                               ///< New Data Indicator toggle
    bool harqFeedbackDisabled{false};              ///< Rel-17 NTN HARQ feedback disable flag
    uint8_t startSubcarrier{0};                    ///< Starting tone index within 180 kHz PRB
    uint32_t tbsBits{0};                           ///< Transport block size in bits
    bool isRar{false};                             ///< True if scheduling Msg2 RAR
    bool isMsg3{false};                            ///< True if scheduling Msg3 UL grant
    bool isMsg4{false};                            ///< True if scheduling Msg4 Contention Res
    uint32_t preambleId{0};                        ///< Associated NPRACH preamble for RAR
    Time scheduledTxTime{Seconds(0)};              ///< Absolute scheduled TX start time
};

/**
 * @ingroup nb-iot
 * @brief Per-Coverage-Enhancement (CE) level configuration parameters.
 */
struct NbIotCeConfig
{
    NbIotCoverageLevel level{NbIotCoverageLevel::CE0}; ///< CE level identifier
    double rsrpThresholdDbm{-115.0};                   ///< Min RSRP to select this CE level (dBm)
    uint8_t nprachSubcarrierOffset{0};                 ///< First NPRACH tone (0..47 or 0..143)
    uint8_t nprachNumSubcarriers{12};                  ///< Number of NPRACH preambles in this CE
    uint32_t nprachPeriodicityMs{160};                 ///< NPRACH periodicity (ms)
    uint16_t nprachRepetitions{1};                     ///< NPRACH preamble repetitions
    NbIotNprachFormat nprachFormat{NbIotNprachFormat::NPRACH_FORMAT_0}; ///< NPRACH format
    uint8_t maxPreambleAttempts{5};                    ///< Max Msg1 retries before CE escalation
    uint16_t npdcchRepetitions{1};                     ///< NPDCCH repetition factor
    uint16_t npdschRepetitions{1};                     ///< NPDSCH repetition factor
    uint16_t npuschRepetitions{1};                     ///< NPUSCH repetition factor
    uint8_t defaultDlMcs{6};                           ///< Default DL MCS (0..13)
    uint8_t defaultUlMcs{6};                           ///< Default UL MCS (0..13)
    uint8_t defaultUlTones{12};                        ///< Default UL tones (1, 3, 6, 12)
    NbIotSubcarrierSpacing ulScs{NbIotSubcarrierSpacing::SCS_15_KHZ}; ///< UL subcarrier spacing
    uint8_t defaultDlSfIndex{3};                       ///< Default DL I_SF index (0..7)
    uint8_t defaultUlRuIndex{3};                       ///< Default UL I_RU index (0..7)
};

/**
 * @ingroup nb-iot
 * @brief 3GPP Rel-17 SIB31-NB satellite ephemeris and common TA assistance information.
 */
struct NbIotSib31Ntn
{
    bool valid{false};                                              ///< True if NTN SIB31 active
    NbIotNtnPayloadMode payloadMode{NbIotNtnPayloadMode::TERRESTRIAL}; ///< Payload mode
    NbIotNtnOrbitType orbitType{NbIotNtnOrbitType::NONE};           ///< Orbit class
    Time epochTime{Seconds(0)};                                     ///< Ephemeris epoch time t0
    Vector satPositionEcef{0.0, 0.0, 0.0};                          ///< Satellite ECEF pos (m)
    Vector satVelocityEcef{0.0, 0.0, 0.0};                          ///< Satellite ECEF vel (m/s)
    Vector satAccelEcef{0.0, 0.0, 0.0};                             ///< Satellite ECEF acc (m/s^2)
    double commonTaMs{0.0};                                         ///< N_TA_common (ms)
    double commonTaDriftMsPerS{0.0};                                ///< Common TA drift (ms/s)
    double commonTaDriftRateMsPerS2{0.0};                           ///< Common TA drift rate (ms/s^2)
    uint32_t kCellOffsetMs{0};                                      ///< Cell-specific K_offset (ms)
    uint32_t kMacMs{0};                                             ///< K_mac offset (ms)
    Time ulSyncValidityDuration{Seconds(10.0)};                     ///< ul-SyncValidityDuration
    double minElevationDeg{10.0};                                   ///< Min elevation angle (deg)
    bool harqFeedbackDisabledDefault{false};                        ///< Default HARQ FB disable
};

/**
 * @ingroup nb-iot
 * @brief Instantaneous NTN link geometry, delay, Doppler, and TA metrics.
 */
struct NbIotNtnLinkMetrics
{
    double serviceElevationDeg{90.0};    ///< Service link elevation angle at UE (deg)
    double feederElevationDeg{90.0};     ///< Feeder link elevation angle at GW (deg)
    double serviceSlantRangeM{0.0};      ///< Distance between satellite and UE (m)
    double feederSlantRangeM{0.0};       ///< Distance between gateway and satellite (m)
    Time serviceOneWayDelay{Seconds(0)}; ///< One-way service link propagation delay
    Time feederOneWayDelay{Seconds(0)};  ///< One-way feeder link propagation delay
    Time totalOneWayDelay{Seconds(0)};   ///< Total one-way delay (service + feeder)
    Time totalRtt{Seconds(0)};           ///< Total round-trip propagation delay
    double serviceDopplerHz{0.0};        ///< Uncompensated service link Doppler shift (Hz)
    double feederDopplerHz{0.0};         ///< Feeder link Doppler shift (Hz)
    double preCompensatedDopplerHz{0.0}; ///< Compensated Doppler (UL open-loop or DL AFC, Hz)
    double residualCfoHz{0.0};           ///< Residual CFO after UL pre-comp or DL AFC (Hz)
    double trueTaMs{0.0};                ///< True required UL Timing Advance (ms)
    double estimatedTaMs{0.0};           ///< UE GNSS+ephemeris estimated UL TA (ms; 0 on DL)
    double residualTimingErrorUs{0.0};   ///< Residual UL TA error |true - est| (us; 0 on DL)
    bool visible{true};                  ///< True if service & feeder links >= min elevation
};

/**
 * @ingroup nb-iot
 * @brief 3GPP TS 36.213 / TS 36.211 NB-IoT parameter lookup utilities.
 */
class NbIotSpec
{
  public:
    /**
     * @brief Get downlink Transport Block Size (TBS) in bits per 3GPP TS 36.213 Table 16.4.1.5.1-1.
     *
     * @param iTbs TBS index (0..13).
     * @param iSf Subframe index I_SF (0..7).
     * @return TBS in bits.
     */
    static uint32_t GetDlTbsBits(uint8_t iTbs, uint8_t iSf);

    /**
     * @brief Get uplink Transport Block Size (TBS) in bits per 3GPP TS 36.213 Table 16.5.1.2-2.
     *
     * @param iTbs TBS index (0..13).
     * @param iRu Resource unit index I_RU (0..7).
     * @return TBS in bits.
     */
    static uint32_t GetUlTbsBits(uint8_t iTbs, uint8_t iRu);

    /**
     * @brief Map DL I_SF index (0..7) to number of subframes N_SF.
     *
     * @param iSf Subframe index (0..7).
     * @return Number of subframes in {1, 2, 3, 4, 5, 6, 8, 10}.
     */
    static uint8_t GetDlNumSubframes(uint8_t iSf);

    /**
     * @brief Map UL I_RU index (0..7) to number of Resource Units N_RU.
     *
     * @param iRu Resource unit index (0..7).
     * @return Number of RUs in {1, 2, 3, 4, 5, 6, 8, 10}.
     */
    static uint8_t GetUlNumRus(uint8_t iRu);

    /**
     * @brief Get duration of one NPUSCH Format 1 Resource Unit (RU) in ms per TS 36.211
     * Table 10.1.2.3-1.
     *
     * @param scs Subcarrier spacing (15 kHz or 3.75 kHz).
     * @param numTones Number of tones (1 for 3.75 kHz; 1, 3, 6, or 12 for 15 kHz).
     * @return RU duration in milliseconds.
     */
    static double GetUlRuDurationMs(NbIotSubcarrierSpacing scs, uint8_t numTones);

    /**
     * @brief Get duration of one NPUSCH Format 2 (HARQ-ACK) repetition in ms.
     *
     * @param scs Subcarrier spacing (15 kHz -> 2 ms, 3.75 kHz -> 8 ms).
     * @return Single-repetition duration in ms.
     */
    static double GetNpuschF2DurationMs(NbIotSubcarrierSpacing scs);

    /**
     * @brief Get NPRACH single-repetition duration in ms per 3GPP TS 36.211 Table 10.1.6.1-1
     * (4 symbol groups for Format 0/1, 6 symbol groups for Format 2).
     *
     * @param format NPRACH format (0, 1, or 2).
     * @return Duration of one NPRACH repetition in ms.
     */
    static double GetNprachRepetitionDurationMs(NbIotNprachFormat format);

    /**
     * @brief Get NPRACH subcarrier spacing per 3GPP TS 36.211 Table 10.1.6.1-1.
     *
     * @param format NPRACH format (0, 1, or 2).
     * @return 3.75 kHz SCS for Format 0/1, 1.25 kHz SCS for Format 2.
     */
    static NbIotSubcarrierSpacing GetNprachScs(NbIotNprachFormat format);

    /**
     * @brief Get total number of subcarriers in a 180 kHz NB-IoT PRB for a given SCS.
     *
     * @param scs Subcarrier spacing enum.
     * @return 12 (15 kHz), 48 (3.75 kHz), or 144 (1.25 kHz).
     */
    static uint8_t GetNumSubcarriers(NbIotSubcarrierSpacing scs);

    /**
     * @brief Get NPRACH cyclic prefix duration in microseconds.
     *
     * @param format NPRACH format (0, 1, or 2).
     * @return Cyclic prefix duration in microseconds.
     */
    static double GetNprachCpDurationUs(NbIotNprachFormat format);

    /**
     * @brief Get OFDM normal cyclic prefix duration in microseconds for a given SCS.
     *
     * @param scs Subcarrier spacing.
     * @return Cyclic prefix duration in microseconds.
     */
    static double GetDataCpDurationUs(NbIotSubcarrierSpacing scs);

    /**
     * @brief Get subcarrier spacing in Hz.
     *
     * @param scs Subcarrier spacing enum.
     * @return 15000.0, 3750.0, or 1250.0 Hz.
     */
    static double GetScsHz(NbIotSubcarrierSpacing scs);

    /**
     * @brief Get occupied bandwidth in Hz for the given SCS and tone count.
     *
     * @param scs Subcarrier spacing.
     * @param numTones Number of tones.
     * @return Bandwidth in Hz.
     */
    static double GetBandwidthHz(NbIotSubcarrierSpacing scs, uint8_t numTones);

    /**
     * @brief Compute effective code rate for a DL/UL transport block.
     *
     * @param tbsBits Transport block size in bits.
     * @param numRe Number of resource elements per transmission.
     * @param modulationOrder Modulation order Qm (1 for BPSK/pi/2-BPSK, 2 for QPSK).
     * @return Code rate in (0, 1].
     */
    static double ComputeCodeRate(uint32_t tbsBits, uint32_t numRe, uint8_t modulationOrder);

    /**
     * @brief Compute total NPDSCH transmission duration in ms.
     *
     * @param iSf Subframe index I_SF (0..7).
     * @param repetitions Number of repetitions R.
     * @return Total duration in ms.
     */
    static double GetNpdschDurationMs(uint8_t iSf, uint16_t repetitions);

    /**
     * @brief Compute total NPUSCH Format 1 transmission duration in ms.
     *
     * @param scs Subcarrier spacing.
     * @param numTones Number of tones.
     * @param iRu Resource unit index I_RU (0..7).
     * @param repetitions Number of repetitions R.
     * @return Total duration in ms.
     */
    static double GetNpuschF1DurationMs(NbIotSubcarrierSpacing scs,
                                        uint8_t numTones,
                                        uint8_t iRu,
                                        uint16_t repetitions);

    /**
     * @brief Compute default CE0/CE1/CE2 configurations for Terrestrial NB-IoT.
     *
     * @return Array of 3 CE configurations indexed by CE level.
     */
    static std::array<NbIotCeConfig, 3> GetDefaultTerrestrialCeConfigs();

    /**
     * @brief Compute default CE0/CE1/CE2 configurations tuned for Rel-17 NB-IoT NTN.
     *
     * @param orbitType NTN orbit class (LEO, MEO, GEO).
     * @return Array of 3 CE configurations indexed by CE level.
     */
    static std::array<NbIotCeConfig, 3> GetDefaultNtnCeConfigs(NbIotNtnOrbitType orbitType);

    /**
     * @brief Convert linear power ratio to dB.
     *
     * @param linear Linear ratio (> 0).
     * @return Value in dB.
     */
    static double LinearToDb(double linear);

    /**
     * @brief Convert dB value to linear ratio.
     *
     * @param db Value in dB.
     * @return Linear ratio.
     */
    static double DbToLinear(double db);

    /**
     * @brief Convert dBm to Watts.
     *
     * @param dbm Power in dBm.
     * @return Power in Watts.
     */
    static double DbmToWatts(double dbm);

    /**
     * @brief Convert Watts to dBm.
     *
     * @param watts Power in Watts (> 0).
     * @return Power in dBm.
     */
    static double WattsToDbm(double watts);
};

std::ostream& operator<<(std::ostream& os, NbIotDeploymentMode mode);
std::ostream& operator<<(std::ostream& os, NbIotSubcarrierSpacing scs);
std::ostream& operator<<(std::ostream& os, NbIotCoverageLevel ce);
std::ostream& operator<<(std::ostream& os, NbIotChannelType ch);
std::ostream& operator<<(std::ostream& os, NbIotNprachFormat fmt);
std::ostream& operator<<(std::ostream& os, NbIotNtnPayloadMode mode);
std::ostream& operator<<(std::ostream& os, NbIotNtnOrbitType orbit);
std::ostream& operator<<(std::ostream& os, NbIotPhyState state);
std::ostream& operator<<(std::ostream& os, NbIotRrcState state);

} // namespace ns3

#endif /* NB_IOT_COMMON_H */
