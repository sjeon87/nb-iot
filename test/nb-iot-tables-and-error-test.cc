/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "ns3/boolean.h"
#include "ns3/constant-position-mobility-model.h"
#include "ns3/double.h"
#include "ns3/multi-model-spectrum-channel.h"
#include "ns3/nb-iot-common.h"
#include "ns3/nb-iot-error-model.h"
#include "ns3/nb-iot-helper.h"
#include "ns3/nb-iot-mac-header.h"
#include "ns3/nb-iot-mac.h"
#include "ns3/nb-iot-ntn-model.h"
#include "ns3/nb-iot-phy.h"
#include "ns3/nb-iot-spectrum-signal-parameters.h"
#include "ns3/nb-iot-spectrum-value-helper.h"
#include "ns3/node.h"
#include "ns3/propagation-delay-model.h"
#include "ns3/propagation-loss-model.h"
#include "ns3/simulator.h"
#include "ns3/test.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <sstream>
#include <string>
#include <vector>

using namespace ns3;

namespace
{

/**
 * @brief Captured over-the-air NPDSCH / NPUSCH Format 1 transport block metadata.
 */
struct TbObservation
{
    NbIotChannelType channelType; ///< Physical channel (NPDSCH or NPUSCH_F1)
    NbIotMacPduType pduType;      ///< MAC PDU type decoded from NbIotMacHeader
    uint8_t mcs;                  ///< Signaled MCS index
    uint8_t resourceIndex;        ///< Signaled I_SF (DL) or I_RU (UL)
    uint32_t dciTbsBits;          ///< Signaled DCI TBS in bits (0 if unset)
    uint32_t specTbsBits;         ///< 3GPP TS 36.213 TBS in bits for (mcs, resourceIndex)
    uint32_t pduBytes;            ///< Total transmitted MAC PDU size in bytes
    uint32_t hdrBytes;            ///< Serialized MAC header size in bytes
};

/**
 * @brief Passive SpectrumChannel TxSigParams observer recording NPDSCH and NPUSCH_F1 TBs.
 */
struct TbRecorder
{
    std::vector<TbObservation> observations; ///< Recorded TB observations

    /**
     * @brief Record a transmitted spectrum signal if it carries a MAC PDU on NPDSCH or NPUSCH_F1.
     * @param params Transmitted SpectrumSignalParameters.
     */
    void OnTx(Ptr<SpectrumSignalParameters> params)
    {
        auto nb = DynamicCast<NbIotSpectrumSignalParameters>(params);
        if (!nb || !nb->packet)
        {
            return;
        }
        if (nb->channelType != NbIotChannelType::NPDSCH &&
            nb->channelType != NbIotChannelType::NPUSCH_F1)
        {
            return;
        }

        Ptr<Packet> pktCopy = nb->packet->Copy();
        NbIotMacHeader hdr;
        const uint32_t hdrBytes = pktCopy->RemoveHeader(hdr);
        const uint32_t specTbsBits =
            (nb->channelType == NbIotChannelType::NPDSCH)
                ? NbIotSpec::GetDlTbsBits(nb->mcs, nb->resourceIndex)
                : NbIotSpec::GetUlTbsBits(nb->mcs, nb->resourceIndex);

        observations.push_back({nb->channelType,
                                hdr.GetPduType(),
                                nb->mcs,
                                nb->resourceIndex,
                                nb->tbsBits,
                                specTbsBits,
                                nb->packet->GetSize(),
                                hdrBytes});
    }
};

/**
 * @brief Helper tracking MAC SDU reassembly at eNB and UE.
 */
struct MacSduRxTracker
{
    uint32_t rxPackets{0};     ///< Number of reassembled SDUs received
    uint32_t rxBytes{0};       ///< Total reassembled SDU bytes received
    Ptr<NbIotEnbMac> enbMac{}; ///< Optional eNB MAC for triggering a DL reply after UL SDU RX
    uint32_t dlReplyBytes{0};  ///< Size of DL reply SDU to enqueue after UL SDU arrival

    /**
     * @brief Handle reassembled UL SDU delivered by NbIotEnbMac.
     * @param imsi Source UE IMSI.
     * @param rnti Source UE C-RNTI.
     * @param pkt Reassembled UL SDU packet.
     */
    void HandleUlSdu(uint64_t imsi, uint16_t /* rnti */, Ptr<Packet> pkt)
    {
        if (!pkt)
        {
            return;
        }
        rxPackets++;
        rxBytes += pkt->GetSize();
        if (enbMac && dlReplyBytes > 0)
        {
            Simulator::Schedule(MilliSeconds(50),
                                &NbIotEnbMac::EnqueueDlSdu,
                                enbMac,
                                imsi,
                                Create<Packet>(dlReplyBytes));
        }
    }

    /**
     * @brief Handle reassembled DL SDU delivered by NbIotUeMac.
     * @param pkt Reassembled DL SDU packet.
     */
    void HandleDlSdu(Ptr<Packet> pkt)
    {
        if (!pkt)
        {
            return;
        }
        rxPackets++;
        rxBytes += pkt->GetSize();
    }
};

/**
 * @brief RAII guard that disposes tracked ns-3 objects and calls Simulator::Destroy() before
 * stack-allocated trace observers leave scope.
 */
struct SimulatorCleanupGuard
{
    std::vector<Ptr<Object>> objects; ///< ns-3 objects to dispose on scope exit

    /**
     * @brief Register an ns-3 object to be disposed before Simulator::Destroy().
     *
     * @param obj Object pointer to track.
     */
    void Track(Ptr<Object> obj)
    {
        if (obj)
        {
            objects.push_back(obj);
        }
    }

    ~SimulatorCleanupGuard()
    {
        for (auto it = objects.rbegin(); it != objects.rend(); ++it)
        {
            if (*it)
            {
                (*it)->Dispose();
            }
        }
        objects.clear();
        Simulator::Destroy();
    }
};

/**
 * @brief Captured over-the-air NPRACH transmission spectrum and timing metadata.
 */
struct NprachTxObservation
{
    NbIotNprachFormat format{NbIotNprachFormat::NPRACH_FORMAT_0};    ///< NPRACH preamble format
    NbIotSubcarrierSpacing scs{NbIotSubcarrierSpacing::SCS_3_75_KHZ}; ///< Signaled SCS enum
    uint32_t preambleId{0};                                          ///< Preamble index
    uint8_t startTone{0};                                            ///< Active start tone
    uint8_t numTones{0};                                             ///< Active tone count
    uint16_t repetitions{0};                                         ///< Repetition count R
    Time duration{Seconds(0)};                                       ///< Burst air duration
    uint32_t numBands{0};                                            ///< SpectrumModel band count
    double firstBandFl{0.0};                                         ///< Lowest band fl (Hz)
    double lastBandFh{0.0};                                          ///< Highest band fh (Hz)
    double minBandWidthHz{0.0};                                      ///< Minimum band width (Hz)
    double maxBandWidthHz{0.0};                                      ///< Maximum band width (Hz)
    bool bandsContiguous{true};                                      ///< Contiguous band edges
    uint32_t nonZeroBandCount{0};                                    ///< Active PSD bin count
    uint32_t onlyNonZeroBandIndex{0};                                ///< Index of active PSD bin
    double activeBandPsdWPerHz{0.0};                                 ///< Active PSD level (W/Hz)
    double totalIntegratedPowerW{0.0};                               ///< Integrated TX power (W)
};

/**
 * @brief Passive UL SpectrumChannel TxSigParams observer recording NPRACH transmissions.
 */
struct NprachTxRecorder
{
    std::vector<NprachTxObservation> observations; ///< Recorded NPRACH TX bursts

    /**
     * @brief Record spectrum metadata for each transmitted NPRACH burst.
     *
     * @param params Transmitted SpectrumSignalParameters.
     */
    void OnTx(Ptr<SpectrumSignalParameters> params)
    {
        auto nb = DynamicCast<NbIotSpectrumSignalParameters>(params);
        if (!nb || nb->channelType != NbIotChannelType::NPRACH)
        {
            return;
        }

        NprachTxObservation obs;
        obs.format = nb->nprachFormat;
        obs.scs = nb->scs;
        obs.preambleId = nb->preambleId;
        obs.startTone = nb->startTone;
        obs.numTones = nb->numTones;
        obs.repetitions = nb->repetitions;
        obs.duration = nb->duration;

        if (nb->psd)
        {
            auto model = nb->psd->GetSpectrumModel();
            obs.numBands = static_cast<uint32_t>(model->GetNumBands());
            auto bandIt = nb->psd->ConstBandsBegin();
            auto valIt = nb->psd->ConstValuesBegin();
            double prevFh = 0.0;
            for (uint32_t i = 0; i < obs.numBands; ++i, ++bandIt, ++valIt)
            {
                const double bw = bandIt->fh - bandIt->fl;
                if (i == 0)
                {
                    obs.firstBandFl = bandIt->fl;
                    obs.minBandWidthHz = bw;
                    obs.maxBandWidthHz = bw;
                }
                else
                {
                    if (std::abs(bandIt->fl - prevFh) > 1e-6)
                    {
                        obs.bandsContiguous = false;
                    }
                    obs.minBandWidthHz = std::min(obs.minBandWidthHz, bw);
                    obs.maxBandWidthHz = std::max(obs.maxBandWidthHz, bw);
                }
                prevFh = bandIt->fh;
                if (i + 1 == obs.numBands)
                {
                    obs.lastBandFh = bandIt->fh;
                }
                if (*valIt > 0.0)
                {
                    obs.nonZeroBandCount++;
                    obs.onlyNonZeroBandIndex = i;
                    obs.activeBandPsdWPerHz = *valIt;
                }
            }
            obs.totalIntegratedPowerW = NbIotSpectrumValueHelper::IntegratePowerWatts(nb->psd);
        }

        observations.push_back(obs);
    }
};

/**
 * @brief Recorded NbIotEnbPhy NPRACH detection callback event.
 */
struct NprachRxEvent
{
    uint64_t imsi{0};                                  ///< Detected UE IMSI
    uint32_t preambleId{0};                            ///< Detected NPRACH preamble ID
    NbIotCoverageLevel ceLevel{NbIotCoverageLevel::CE0}; ///< Reported CE level
    double sinrDb{0.0};                                ///< Combined SINR in dB
    double timingErrUs{0.0};                           ///< Residual timing error in us
};

/**
 * @brief Passive observer for NbIotEnbPhy NprachRxCallback deliveries.
 */
struct NprachRxObserver
{
    std::vector<NprachRxEvent> events; ///< Chronological NPRACH detection callbacks

    /**
     * @brief Record a detected NPRACH preamble delivered by NbIotEnbPhy.
     *
     * @param imsi Sender UE IMSI.
     * @param preambleId Detected preamble ID.
     * @param ceLevel Coverage enhancement level.
     * @param sinrDb Combined SINR in dB.
     * @param timingErrUs Residual timing error in us.
     */
    void OnNprachRx(uint64_t imsi,
                    uint32_t preambleId,
                    NbIotCoverageLevel ceLevel,
                    double sinrDb,
                    double timingErrUs)
    {
        events.push_back({imsi, preambleId, ceLevel, sinrDb, timingErrUs});
    }
};

/**
 * @brief Recorded NbIotEnbPhy RxTrace outcome.
 */
struct UlPhyRxOutcome
{
    uint16_t rnti{0};                                     ///< Source RNTI
    NbIotChannelType channelType{NbIotChannelType::NPRACH}; ///< Physical UL channel type
    double combinedSinrDb{0.0};                           ///< Combined SINR in dB
    double bler{0.0};                                     ///< Computed error/miss probability
    bool success{false};                                  ///< Decoding outcome
};

/**
 * @brief Passive observer for NbIotEnbPhy RxTrace events.
 */
struct UlPhyRxObserver
{
    std::vector<UlPhyRxOutcome> outcomes; ///< Chronological RxTrace records

    /**
     * @brief Record an eNB PHY reception trace outcome.
     *
     * @param cellId Cell identifier.
     * @param rnti Source RNTI.
     * @param ch Physical channel type.
     * @param sinrDb Effective combined SINR in dB.
     * @param bler Computed error or missed-detection probability.
     * @param success True if decoded or detected successfully.
     */
    void OnRx(uint16_t /* cellId */,
              uint16_t rnti,
              NbIotChannelType ch,
              double sinrDb,
              double bler,
              bool success)
    {
        outcomes.push_back({rnti, ch, sinrDb, bler, success});
    }
};

/**
 * @brief Recorded NbIotUePhy BeaconRxCallback notification.
 */
struct BeaconRxEvent
{
    uint16_t cellId{0};     ///< Source cell ID
    double rsrpDbm{0.0};    ///< Reported per-RE NRSRP in dBm
    NbIotSib31Ntn sib31{};  ///< Received SIB31-NB payload
    bool visible{false};    ///< Reported satellite visibility flag
};

/**
 * @brief Passive observer for NbIotUePhy BeaconRxCallback notifications.
 */
struct BeaconRxObserver
{
    std::vector<BeaconRxEvent> events; ///< Chronological beacon callback events

    /**
     * @brief Record a decoded NPBCH beacon notification from NbIotUePhy.
     *
     * @param cellId Source cell ID.
     * @param rsrpDbm Reported NRSRP in dBm.
     * @param sib31 Received SIB31-NB ephemeris payload.
     * @param visible True if serving/neighbor satellite is visible.
     */
    void OnBeaconRx(uint16_t cellId, double rsrpDbm, NbIotSib31Ntn sib31, bool visible)
    {
        events.push_back({cellId, rsrpDbm, sib31, visible});
    }
};

} // namespace

/**
 * @ingroup nb-iot
 * @defgroup nb-iot-tests NB-IoT module tests
 */

/**
 * @ingroup nb-iot-tests
 * @brief Verify 3GPP TS 36.213 TBS/RU/NPRACH lookup tables and SpectrumValueHelper power math.
 */
class NbIotTablesAndSpectrumTestCase : public TestCase
{
  public:
    NbIotTablesAndSpectrumTestCase()
        : TestCase("NB-IoT 3GPP tables and 180 kHz SpectrumValueHelper verification")
    {
    }

  private:
    void DoRun() override
    {
        // Verify 3GPP TS 36.213 Table 16.4.1.5.1-1 DL TBS entries
        NS_TEST_ASSERT_MSG_EQ(NbIotSpec::GetDlTbsBits(0, 0), 16, "DL TBS(0,0) must be 16 bits");
        NS_TEST_ASSERT_MSG_EQ(NbIotSpec::GetDlTbsBits(10, 3), 680, "DL TBS(10,3) must be 680 bits");
        NS_TEST_ASSERT_MSG_EQ(NbIotSpec::GetDlTbsBits(13, 7),
                              2536,
                              "DL Rel-14 max TBS(13,7) must be 2536 bits");

        // Verify 3GPP TS 36.213 Table 16.5.1.2-2 UL TBS entries
        NS_TEST_ASSERT_MSG_EQ(NbIotSpec::GetUlTbsBits(6, 7),
                              1000,
                              "UL Rel-13 max TBS(6,7) must be 1000 bits");
        NS_TEST_ASSERT_MSG_EQ(NbIotSpec::GetUlTbsBits(13, 7),
                              2536,
                              "UL Rel-14 max TBS(13,7) must be 2536 bits");

        // Verify UL RU durations per 3GPP TS 36.211 Table 10.1.2.3-1
        NS_TEST_ASSERT_MSG_EQ_TOL(
            NbIotSpec::GetUlRuDurationMs(NbIotSubcarrierSpacing::SCS_3_75_KHZ, 1),
            32.0,
            1e-9,
            "3.75 kHz 1-tone RU must be 32 ms");
        NS_TEST_ASSERT_MSG_EQ_TOL(
            NbIotSpec::GetUlRuDurationMs(NbIotSubcarrierSpacing::SCS_15_KHZ, 1),
            8.0,
            1e-9,
            "15 kHz 1-tone RU must be 8 ms");
        NS_TEST_ASSERT_MSG_EQ_TOL(
            NbIotSpec::GetUlRuDurationMs(NbIotSubcarrierSpacing::SCS_15_KHZ, 3),
            4.0,
            1e-9,
            "15 kHz 3-tone RU must be 4 ms");
        NS_TEST_ASSERT_MSG_EQ_TOL(
            NbIotSpec::GetUlRuDurationMs(NbIotSubcarrierSpacing::SCS_15_KHZ, 6),
            2.0,
            1e-9,
            "15 kHz 6-tone RU must be 2 ms");
        NS_TEST_ASSERT_MSG_EQ_TOL(
            NbIotSpec::GetUlRuDurationMs(NbIotSubcarrierSpacing::SCS_15_KHZ, 12),
            1.0,
            1e-9,
            "15 kHz 12-tone RU must be 1 ms");

        // Verify NPRACH formats
        NS_TEST_ASSERT_MSG_EQ_TOL(
            NbIotSpec::GetNprachRepetitionDurationMs(NbIotNprachFormat::NPRACH_FORMAT_0),
            5.6,
            1e-9,
            "NPRACH Format 0 rep duration must be 5.6 ms");
        NS_TEST_ASSERT_MSG_EQ_TOL(
            NbIotSpec::GetNprachRepetitionDurationMs(NbIotNprachFormat::NPRACH_FORMAT_2),
            19.2,
            1e-9,
            "NPRACH Format 2 rep duration must be 19.2 ms");
        NS_TEST_ASSERT_MSG_EQ_TOL(
            NbIotSpec::GetNprachCpDurationUs(NbIotNprachFormat::NPRACH_FORMAT_2),
            800.0,
            1e-9,
            "NPRACH Format 2 CP must be 800 us");

        // Verify 180 kHz SpectrumModels (12 x 15 kHz and 48 x 3.75 kHz)
        auto m15 =
            NbIotSpectrumValueHelper::GetSpectrumModel(2170.0e6, NbIotSubcarrierSpacing::SCS_15_KHZ);
        auto m375 = NbIotSpectrumValueHelper::GetSpectrumModel(
            1980.0e6,
            NbIotSubcarrierSpacing::SCS_3_75_KHZ);
        NS_TEST_ASSERT_MSG_EQ(m15->GetNumBands(), 12, "15 kHz PRB must have 12 subcarriers");
        NS_TEST_ASSERT_MSG_EQ(m375->GetNumBands(), 48, "3.75 kHz PRB must have 48 subcarriers");

        // Verify TX power conservation (23 dBm = 0.199526 W) for both single-tone and 12-tone
        auto txPsd12 = NbIotSpectrumValueHelper::CreateTxPowerSpectralDensity(
            1980.0e6,
            NbIotSubcarrierSpacing::SCS_15_KHZ,
            23.0,
            0,
            12);
        auto txPsd1 = NbIotSpectrumValueHelper::CreateTxPowerSpectralDensity(
            1980.0e6,
            NbIotSubcarrierSpacing::SCS_3_75_KHZ,
            23.0,
            5,
            1);
        const double expectedW = NbIotSpec::DbmToWatts(23.0);
        NS_TEST_ASSERT_MSG_EQ_TOL(NbIotSpectrumValueHelper::IntegratePowerWatts(txPsd12, 0, 12),
                                  expectedW,
                                  1e-6,
                                  "12-tone TX power must integrate to 23 dBm");
        NS_TEST_ASSERT_MSG_EQ_TOL(NbIotSpectrumValueHelper::IntegratePowerWatts(txPsd1, 5, 1),
                                  expectedW,
                                  1e-6,
                                  "Single-tone 3.75 kHz TX power must integrate to 23 dBm");

        // Verify thermal noise floor over 180 kHz with 7 dB NF: -174 + 7 + 52.5527 = -114.447 dBm
        auto noisePsd = NbIotSpectrumValueHelper::CreateNoisePowerSpectralDensity(
            2170.0e6,
            NbIotSubcarrierSpacing::SCS_15_KHZ,
            7.0);
        const double noiseDbm =
            NbIotSpec::WattsToDbm(NbIotSpectrumValueHelper::IntegratePowerWatts(noisePsd));
        NS_TEST_ASSERT_MSG_EQ_TOL(noiseDbm,
                                  -174.0 + 7.0 + 10.0 * std::log10(180000.0),
                                  1e-3,
                                  "180 kHz noise floor with 7 dB NF mismatch");
    }
};

/**
 * @ingroup nb-iot-tests
 * @brief Verify L2S NbIotErrorModel repetition combining, CFO/ICI degradation, and timing error.
 */
class NbIotErrorModelTestCase : public TestCase
{
  public:
    NbIotErrorModelTestCase()
        : TestCase("NB-IoT ErrorModel repetition combining, CFO degradation, and BLER curves")
    {
    }

  private:
    void DoRun() override
    {
        Ptr<NbIotErrorModel> err = CreateObject<NbIotErrorModel>();

        // 1. BLER monotonically decreases with increasing SINR
        double bLow = err->GetNpdschBler(-10.0, 4);
        double bMid = err->GetNpdschBler(-2.4, 4);
        double bHigh = err->GetNpdschBler(10.0, 4);
        NS_TEST_ASSERT_MSG_GT(bLow, bMid, "BLER must decrease as SINR increases");
        NS_TEST_ASSERT_MSG_GT(bMid, bHigh, "BLER must decrease as SINR increases");
        NS_TEST_ASSERT_MSG_LT(bHigh, 1e-4, "High SINR BLER should approach zero");

        // 2. Repetition combining improves BLER at negative SNR (-10 dB)
        const double negSinrLin = NbIotSpec::DbToLinear(-10.0);
        double blerR1 = err->ComputeErrorProbability(NbIotChannelType::NPDSCH,
                                                     negSinrLin,
                                                     0,
                                                     1,
                                                     NbIotSubcarrierSpacing::SCS_15_KHZ);
        double blerR32 = err->ComputeErrorProbability(NbIotChannelType::NPDSCH,
                                                      negSinrLin,
                                                      0,
                                                      32,
                                                      NbIotSubcarrierSpacing::SCS_15_KHZ);
        NS_TEST_ASSERT_MSG_GT(blerR1, 0.9, "MCS 0 R=1 at -10 dB should have high BLER");
        NS_TEST_ASSERT_MSG_LT(blerR32, 0.01, "MCS 0 R=32 at -10 dB should combine to low BLER");

        // 3. Residual CFO degrades 3.75 kHz SCS much more severely than 15 kHz SCS
        const double highSinrLin = NbIotSpec::DbToLinear(15.0);
        double sinr15k = err->ApplyCfoDegradation(highSinrLin, 1500.0, 15000.0);
        double sinr375 = err->ApplyCfoDegradation(highSinrLin, 1500.0, 3750.0);
        NS_TEST_ASSERT_MSG_GT(sinr15k,
                              sinr375,
                              "3.75 kHz SCS must suffer stronger ICI than 15 kHz at 1500 Hz CFO");

        // Severe uncompensated LEO Doppler (35 kHz) must collapse SINR
        double sinrUncomp = err->ApplyCfoDegradation(highSinrLin, 35000.0, 15000.0);
        NS_TEST_ASSERT_MSG_LT(NbIotSpec::LinearToDb(sinrUncomp),
                              -20.0,
                              "Uncompensated 35 kHz Doppler must collapse effective SINR");

        // 4. Residual timing error inside CP causes zero penalty; beyond CP causes ISI
        double sinrWithinCp = err->ApplyTimingErrorDegradation(highSinrLin, 3.0, 4.7, 15000.0);
        double sinrBeyondCp = err->ApplyTimingErrorDegradation(highSinrLin, 40.0, 4.7, 15000.0);
        NS_TEST_ASSERT_MSG_EQ_TOL(sinrWithinCp,
                                  highSinrLin,
                                  1e-9,
                                  "Timing error inside CP must have zero penalty");
        NS_TEST_ASSERT_MSG_LT(sinrBeyondCp,
                              highSinrLin * 0.5,
                              "Timing error far beyond CP must significantly degrade SINR");

        // 5. NPRACH Format 2 tolerates 600 us residual error whereas Format 0 (66.7 us CP) rejects
        double missFmt0 =
            err->GetNprachMissProb(10.0, NbIotNprachFormat::NPRACH_FORMAT_0, 600.0);
        double missFmt2 =
            err->GetNprachMissProb(10.0, NbIotNprachFormat::NPRACH_FORMAT_2, 600.0);
        NS_TEST_ASSERT_MSG_EQ_TOL(missFmt0, 1.0, 1e-9, "Format 0 must miss at 600 us TA error");
        NS_TEST_ASSERT_MSG_LT(missFmt2, 0.01, "Format 2 (800 us CP) must detect at 600 us TA error");
    }
};

/**
 * @ingroup nb-iot-tests
 * @brief Verify 3GPP TS 36.321 / TS 36.213 MAC TBS byte budget and compact MAC subheader overhead.
 *
 * Ensures that NbIotMacHeader uses compact standard MAC subheader overhead, that
 * NbIotSarBuffer::SegmentSdu does not clamp small TB budgets up to 16 bytes, and that every
 * transmitted NPDSCH and NPUSCH Format 1 MAC PDU (data and control) fits within its signaled
 * 3GPP TS 36.213 TBS byte budget across both CE0 (680-bit TB) and NTN CE2 (56-bit UL / 88-bit DL
 * TB) configurations.
 */
class NbIotMacTbsBudgetTestCase : public TestCase
{
  public:
    NbIotMacTbsBudgetTestCase()
        : TestCase("NB-IoT 3GPP TS 36.321 and TS 36.213 MAC TBS byte budget and compact subheader")
    {
    }

  private:
    /**
     * @brief Run a deterministic single-UE UL+DL transfer and verify every TB obeys its TBS budget.
     *
     * @param ceConfigs Cell CE0-CE2 configurations.
     * @param forcedCe Forced UE CE level.
     * @param ulSduBytes Uplink SDU payload size in bytes.
     * @param dlSduBytes Downlink SDU payload size in bytes.
     * @param expectedUlDataTbsBits Expected 3GPP TS 36.213 UL data TBS in bits.
     * @param expectedDlDataTbsBits Expected 3GPP TS 36.213 DL data TBS in bits.
     */
    void VerifyLiveTbsBudget(const std::array<NbIotCeConfig, 3>& ceConfigs,
                             NbIotCoverageLevel forcedCe,
                             uint32_t ulSduBytes,
                             uint32_t dlSduBytes,
                             uint32_t expectedUlDataTbsBits,
                             uint32_t expectedDlDataTbsBits)
    {
        NodeContainer enbNodes;
        enbNodes.Create(1);
        NodeContainer ueNodes;
        ueNodes.Create(1);

        auto enbMob = CreateObject<ConstantPositionMobilityModel>();
        enbMob->SetPosition(Vector(0.0, 0.0, 30.0));
        enbNodes.Get(0)->AggregateObject(enbMob);

        auto ueMob = CreateObject<ConstantPositionMobilityModel>();
        ueMob->SetPosition(Vector(200.0, 0.0, 1.5));
        ueNodes.Get(0)->AggregateObject(ueMob);

        Ptr<NbIotHelper> helper = CreateObject<NbIotHelper>();
        helper->ConfigureTerrestrial(925.0e6, 880.0e6, NbIotDeploymentMode::STANDALONE);
        helper->SetCeConfigs(ceConfigs);

        NetDeviceContainer enbDevs = helper->InstallEnbDevice(enbNodes);
        NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
        helper->Attach(ueDevs, enbDevs.Get(0));
        helper->AssignStreams(enbDevs, ueDevs, 700);

        auto enbDev = DynamicCast<NbIotEnbNetDevice>(enbDevs.Get(0));
        auto ueDev = DynamicCast<NbIotUeNetDevice>(ueDevs.Get(0));
        ueDev->GetMac()->SetForcedCeLevel(forcedCe);

        TbRecorder recorder;
        helper->GetDownlinkChannel()->TraceConnectWithoutContext(
            "TxSigParams",
            MakeCallback(&TbRecorder::OnTx, &recorder));
        helper->GetUplinkChannel()->TraceConnectWithoutContext(
            "TxSigParams",
            MakeCallback(&TbRecorder::OnTx, &recorder));

        MacSduRxTracker ulTracker;
        ulTracker.enbMac = enbDev->GetMac();
        ulTracker.dlReplyBytes = dlSduBytes;
        enbDev->GetMac()->SetUlSduRxCallback(
            MakeCallback(&MacSduRxTracker::HandleUlSdu, &ulTracker));

        MacSduRxTracker dlTracker;
        ueDev->GetMac()->SetDlSduRxCallback(
            MakeCallback(&MacSduRxTracker::HandleDlSdu, &dlTracker));

        Simulator::Schedule(MilliSeconds(100),
                            &NbIotUeMac::EnqueueUlSdu,
                            ueDev->GetMac(),
                            Create<Packet>(ulSduBytes));

        Simulator::Stop(Seconds(12.0));
        Simulator::Run();
        ulTracker.enbMac = nullptr;
        Simulator::Destroy();

        NS_TEST_EXPECT_MSG_EQ(ulTracker.rxPackets, 1u, "eNB must receive reassembled UL SDU");
        NS_TEST_EXPECT_MSG_EQ(ulTracker.rxBytes,
                              ulSduBytes,
                              "Reassembled UL SDU byte count must match transmitted SDU");
        NS_TEST_EXPECT_MSG_EQ(dlTracker.rxPackets, 1u, "UE must receive reassembled DL SDU");
        NS_TEST_EXPECT_MSG_EQ(dlTracker.rxBytes,
                              dlSduBytes,
                              "Reassembled DL SDU byte count must match transmitted SDU");

        uint32_t ulDataTbCount = 0;
        uint32_t dlDataTbCount = 0;
        for (const auto& obs : recorder.observations)
        {
            NS_TEST_EXPECT_MSG_GT_OR_EQ(obs.hdrBytes,
                                        1u,
                                        "Every MAC PDU must include >= 1 byte standard subheader");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                obs.pduBytes * 8,
                obs.specTbsBits,
                "Transmitted MAC PDU size (including header) must fit within 3GPP TS 36.213 TBS");
            if (obs.dciTbsBits > 0)
            {
                NS_TEST_EXPECT_MSG_LT_OR_EQ(
                    obs.pduBytes * 8,
                    obs.dciTbsBits,
                    "Transmitted MAC PDU size must fit within signaled DCI TBS");
            }

            if (obs.channelType == NbIotChannelType::NPUSCH_F1 &&
                obs.pduType == NbIotMacPduType::DATA_SEGMENT)
            {
                ulDataTbCount++;
                NS_TEST_EXPECT_MSG_EQ(obs.specTbsBits,
                                      expectedUlDataTbsBits,
                                      "UL data TB must use the configured TS 36.213 TBS");
            }
            else if (obs.channelType == NbIotChannelType::NPDSCH &&
                     obs.pduType == NbIotMacPduType::DATA_SEGMENT)
            {
                dlDataTbCount++;
                NS_TEST_EXPECT_MSG_EQ(obs.specTbsBits,
                                      expectedDlDataTbsBits,
                                      "DL data TB must use the configured TS 36.213 TBS");
            }
        }

        // Since each TB must carry >= 1 byte of MAC subheader inside its TBS byte budget,
        // max SDU payload per TB is at most (tbsBytes - 1).
        const uint32_t maxUlPayloadPerTb = (expectedUlDataTbsBits / 8) - 1;
        const uint32_t minUlDataTbs = (ulSduBytes + maxUlPayloadPerTb - 1) / maxUlPayloadPerTb;
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            ulDataTbCount,
            minUlDataTbs,
            "UL segmentation must account for MAC subheader overhead within TBS byte budget");

        const uint32_t maxDlPayloadPerTb = (expectedDlDataTbsBits / 8) - 1;
        const uint32_t minDlDataTbs = (dlSduBytes + maxDlPayloadPerTb - 1) / maxDlPayloadPerTb;
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            dlDataTbCount,
            minDlDataTbs,
            "DL segmentation must account for MAC subheader overhead within TBS byte budget");
    }

    void DoRun() override
    {
        // 1. Compact standard MAC subheader overhead for DATA_SEGMENT (TS 36.321 Sec. 6.1.2/6.2.1).
        //    Header size must be >= 1 byte and strictly smaller than the 56-bit (7-byte) NTN CE2
        //    UL TB both with and without piggybacked Short BSR so payload fits in every TB.
        const uint32_t minCe2UlTbsBytes = NbIotSpec::GetUlTbsBits(0, 2) / 8; // 56 bits = 7 bytes
        NbIotMacHeader dataHdr;
        dataHdr.SetPduType(NbIotMacPduType::DATA_SEGMENT);
        dataHdr.SetRnti(1001);
        dataHdr.SetSduId(1);
        dataHdr.SetSegmentIndex(0);
        dataHdr.SetTotalSegments(5);
        dataHdr.SetPayloadBytes(4);
        dataHdr.SetBsrBytes(0);
        const uint32_t hdrSizeNoBsr = dataHdr.GetSerializedSize();
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            hdrSizeNoBsr,
            1u,
            "DATA_SEGMENT MAC header must serialize >= 1 byte standard MAC subheader");
        NS_TEST_EXPECT_MSG_LT(
            hdrSizeNoBsr,
            minCe2UlTbsBytes,
            "DATA_SEGMENT MAC header without BSR must fit with payload in a 56-bit (7-byte) TB");

        dataHdr.SetBsrBytes(24);
        const uint32_t hdrSizeWithBsr = dataHdr.GetSerializedSize();
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            hdrSizeWithBsr,
            1u,
            "DATA_SEGMENT MAC header with BSR must serialize >= 1 byte");
        NS_TEST_EXPECT_MSG_LT(
            hdrSizeWithBsr,
            minCe2UlTbsBytes,
            "DATA_SEGMENT MAC header with piggybacked BSR must fit with payload in a 7-byte TB");

        // 2. NbIotSarBuffer::SegmentSdu must not clamp small budgets up to 16 bytes.
        constexpr uint32_t sduBytes = 28;
        Ptr<Packet> sdu = Create<Packet>(sduBytes);
        auto segs = NbIotSarBuffer::SegmentSdu(sdu,
                                               1,
                                               1001,
                                               1,
                                               NbIotCoverageLevel::CE2,
                                               minCe2UlTbsBytes);
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            segs.size(),
            4u,
            "28-byte SDU with 7-byte budget must produce >= 4 segments (no 16-byte floor)");

        NbIotSarBuffer rxSar;
        Ptr<Packet> reassembled = nullptr;
        for (const auto& seg : segs)
        {
            Ptr<Packet> copy = seg->Copy();
            NbIotMacHeader hdr;
            const uint32_t hdrBytes = copy->RemoveHeader(hdr);
            const uint32_t payloadBytes = copy->GetSize();
            NS_TEST_EXPECT_MSG_GT_OR_EQ(hdrBytes, 1u, "Segment must include >= 1 byte MAC header");
            NS_TEST_EXPECT_MSG_GT(payloadBytes, 0u, "Segment must carry >= 1 payload byte");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(payloadBytes,
                                        minCe2UlTbsBytes,
                                        "Segment payload must not be clamped up to 16 bytes");
            reassembled = rxSar.AddSegment(hdr, copy);
        }
        NS_TEST_ASSERT_MSG_NE(reassembled, nullptr, "All segments must reassemble into full SDU");
        NS_TEST_EXPECT_MSG_EQ(reassembled->GetSize(),
                              sduBytes,
                              "Reassembled SDU size must match 28 bytes");

        // 3a. Live MAC+PHY check under CE0 (680-bit = 85-byte DL/UL TBS) with 170-byte (2*85) SDUs.
        auto ce0Configs = NbIotSpec::GetDefaultTerrestrialCeConfigs();
        ce0Configs[0].defaultDlMcs = 8;
        ce0Configs[0].defaultDlSfIndex = 4; // 680 bits = 85 bytes
        ce0Configs[0].defaultUlMcs = 8;
        ce0Configs[0].defaultUlRuIndex = 4; // 680 bits = 85 bytes
        ce0Configs[0].defaultUlTones = 12;
        ce0Configs[0].ulScs = NbIotSubcarrierSpacing::SCS_15_KHZ;
        VerifyLiveTbsBudget(ce0Configs, NbIotCoverageLevel::CE0, 170, 170, 680, 680);

        // 3b. Live MAC+PHY check under NTN CE2 TBS budget (56-bit = 7-byte UL, 88-bit = 11-byte DL)
        //     reproducing the 7.14x overpacking violation (50 B packed into 7 B TB).
        auto ce2Configs = NbIotSpec::GetDefaultTerrestrialCeConfigs();
        ce2Configs[2].nprachFormat = ce2Configs[0].nprachFormat;
        ce2Configs[2].nprachPeriodicityMs = 80;
        ce2Configs[2].nprachRepetitions = 1;
        ce2Configs[2].npdcchRepetitions = 1;
        ce2Configs[2].npdschRepetitions = 1;
        ce2Configs[2].npuschRepetitions = 1;
        ce2Configs[2].defaultDlMcs = 0;
        ce2Configs[2].defaultDlSfIndex = 3; // 88 bits = 11 bytes
        ce2Configs[2].defaultUlMcs = 0;
        ce2Configs[2].defaultUlRuIndex = 2; // 56 bits = 7 bytes
        ce2Configs[2].defaultUlTones = 1;
        ce2Configs[2].ulScs = NbIotSubcarrierSpacing::SCS_15_KHZ;
        VerifyLiveTbsBudget(ce2Configs, NbIotCoverageLevel::CE2, 28, 33, 56, 88);
    }
};

/**
 * @ingroup nb-iot-tests
 * @brief Verify 3GPP TS 36.211 Table 10.1.6.1-1 NPRACH Format 2 1.25 kHz SCS (144 tones, 19.2 ms),
 * +4.77 dB noise-bandwidth SNR accuracy, and 144-subcarrier collision pool orthogonality.
 */
class NbIotNprachFormat2SpectrumAndSinrTestCase : public TestCase
{
  public:
    NbIotNprachFormat2SpectrumAndSinrTestCase()
        : TestCase("NB-IoT TS 36.211 Table 10.1.6.1-1 NPRACH Format 2 1.25 kHz SCS (144 tones, "
                   "19.2 ms), SNR, and collision pool")
    {
    }

  private:
    /**
     * @brief Verify NPRACH Format 0/1/2 timing constants, Format 2 144-band 1.25 kHz TX PSD
     * across preambles 0..143 without modulo-48 aliasing, and SpectrumValueHelper 1.25 kHz math.
     */
    void VerifyNprachFormat2TxSpectrumAndHelper()
    {
        // 3GPP TS 36.211 Table 10.1.6.1-1 static format timing verification:
        // Format 0: 4 symbol groups * 1.4 ms = 5.6 ms, CP = 66.67 us (3.75 kHz SCS)
        // Format 1: 4 symbol groups * 1.6 ms = 6.4 ms, CP = 266.67 us (3.75 kHz SCS)
        // Format 2: 6 symbol groups * 3.2 ms = 19.2 ms, CP = 800.0 us (1.25 kHz SCS)
        NS_TEST_EXPECT_MSG_EQ_TOL(
            NbIotSpec::GetNprachRepetitionDurationMs(NbIotNprachFormat::NPRACH_FORMAT_0),
            5.6,
            1e-9,
            "NPRACH Format 0 repetition duration must be 5.6 ms (4 * 1.4 ms)");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            NbIotSpec::GetNprachCpDurationUs(NbIotNprachFormat::NPRACH_FORMAT_0),
            66.67,
            1e-9,
            "NPRACH Format 0 CP must be 66.67 us");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            NbIotSpec::GetNprachRepetitionDurationMs(NbIotNprachFormat::NPRACH_FORMAT_1),
            6.4,
            1e-9,
            "NPRACH Format 1 repetition duration must be 6.4 ms (4 * 1.6 ms)");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            NbIotSpec::GetNprachCpDurationUs(NbIotNprachFormat::NPRACH_FORMAT_1),
            266.67,
            1e-9,
            "NPRACH Format 1 CP must be 266.67 us");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            NbIotSpec::GetNprachRepetitionDurationMs(NbIotNprachFormat::NPRACH_FORMAT_2),
            19.2,
            1e-9,
            "NPRACH Format 2 repetition duration must be 19.2 ms (6 * 3.2 ms)");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            NbIotSpec::GetNprachCpDurationUs(NbIotNprachFormat::NPRACH_FORMAT_2),
            800.0,
            1e-9,
            "NPRACH Format 2 CP must be 800.0 us");

        NprachTxRecorder recorder;

        constexpr double ulFreqHz = 1980.0e6;
        constexpr double txPowerDbm = 23.0;
        const double expectedPowerW = NbIotSpec::DbmToWatts(txPowerDbm);
        const double expectedPsd375WPerHz = expectedPowerW / 3750.0;
        const double expectedPsd125WPerHz = expectedPowerW / 1250.0;

        auto ueNode = CreateObject<Node>();
        auto ueMob = CreateObject<ConstantPositionMobilityModel>();
        ueMob->SetPosition(Vector(300.0, 0.0, 0.0));
        ueNode->AggregateObject(ueMob);

        auto ulChannel = CreateObject<MultiModelSpectrumChannel>();
        ulChannel->SetPropagationDelayModel(CreateObject<ConstantSpeedPropagationDelayModel>());
        auto uePhy = CreateObject<NbIotUePhy>();
        uePhy->SetCellId(1);
        uePhy->SetImsi(1);
        uePhy->SetRaRnti(1);
        uePhy->SetUlCenterFrequencyHz(ulFreqHz);
        uePhy->SetTxPowerDbm(txPowerDbm);
        uePhy->SetMobility(ueMob);
        uePhy->SetTxChannel(ulChannel);

        SimulatorCleanupGuard cleanup;
        cleanup.Track(uePhy);
        cleanup.Track(ulChannel);

        ulChannel->TraceConnectWithoutContext("TxSigParams",
                                              MakeCallback(&NprachTxRecorder::OnTx, &recorder));

        struct TxSpec
        {
            NbIotNprachFormat format;
            uint32_t preambleId;
            uint16_t repetitions;
            uint64_t startMs;
        };

        const std::array<TxSpec, 10> plan = {{
            {NbIotNprachFormat::NPRACH_FORMAT_0, 5, 1, 10},
            {NbIotNprachFormat::NPRACH_FORMAT_1, 12, 1, 40},
            {NbIotNprachFormat::NPRACH_FORMAT_2, 0, 1, 70},
            {NbIotNprachFormat::NPRACH_FORMAT_2, 1, 1, 100},
            {NbIotNprachFormat::NPRACH_FORMAT_2, 47, 1, 130},
            {NbIotNprachFormat::NPRACH_FORMAT_2, 48, 1, 160},
            {NbIotNprachFormat::NPRACH_FORMAT_2, 95, 1, 190},
            {NbIotNprachFormat::NPRACH_FORMAT_2, 100, 1, 220},
            {NbIotNprachFormat::NPRACH_FORMAT_2, 143, 1, 250},
            {NbIotNprachFormat::NPRACH_FORMAT_2, 73, 4, 280},
        }};

        std::array<bool, 10> txStarted{};
        for (size_t i = 0; i < plan.size(); ++i)
        {
            Simulator::Schedule(MilliSeconds(plan[i].startMs), [&, i]() {
                txStarted[i] = uePhy->SendNprachPreamble(plan[i].preambleId,
                                                         NbIotCoverageLevel::CE0,
                                                         plan[i].format,
                                                         plan[i].repetitions,
                                                         static_cast<uint32_t>(i + 1));
            });
        }

        Simulator::Stop(MilliSeconds(400));
        Simulator::Run();

        for (size_t i = 0; i < plan.size(); ++i)
        {
            NS_TEST_ASSERT_MSG_EQ(txStarted[i], true, "Scheduled NPRACH burst must start TX");
        }
        NS_TEST_ASSERT_MSG_EQ(recorder.observations.size(),
                              plan.size(),
                              "All 10 scheduled NPRACH bursts must be observed on UL channel");

        for (size_t i = 0; i < plan.size(); ++i)
        {
            const auto& spec = plan[i];
            const auto& obs = recorder.observations[i];
            const bool isFmt2 = (spec.format == NbIotNprachFormat::NPRACH_FORMAT_2);
            const double expectedScsHz = isFmt2 ? 1250.0 : 3750.0;
            const uint32_t expectedBands = isFmt2 ? 144u : 48u;
            const double expectedDurMs =
                NbIotSpec::GetNprachRepetitionDurationMs(spec.format) * spec.repetitions;
            const double expectedPsdWPerHz =
                isFmt2 ? expectedPsd125WPerHz : expectedPsd375WPerHz;

            NS_TEST_EXPECT_MSG_EQ(obs.format, spec.format, "Observed NPRACH format mismatch");
            NS_TEST_EXPECT_MSG_EQ(obs.preambleId,
                                  spec.preambleId,
                                  "Observed NPRACH preambleId mismatch");
            NS_TEST_EXPECT_MSG_EQ(obs.numTones, 1u, "NPRACH preamble must occupy 1 tone");
            NS_TEST_EXPECT_MSG_EQ_TOL(obs.duration.GetSeconds() * 1000.0,
                                      expectedDurMs,
                                      1e-6,
                                      "NPRACH burst duration mismatch");
            NS_TEST_EXPECT_MSG_EQ_TOL(NbIotSpec::GetScsHz(obs.scs),
                                      expectedScsHz,
                                      1e-9,
                                      "NPRACH signaled SCS must be 1250 Hz for Format 2 and "
                                      "3750 Hz for Format 0/1");
            NS_TEST_EXPECT_MSG_EQ_TOL(NbIotSpec::GetBandwidthHz(obs.scs, obs.numTones),
                                      expectedScsHz,
                                      1e-9,
                                      "NPRACH occupied bandwidth must equal 1 * SCS");
            NS_TEST_EXPECT_MSG_EQ(obs.numBands,
                                  expectedBands,
                                  "NPRACH TX SpectrumModel must have 144 bands for Format 2 "
                                  "and 48 bands for Format 0/1");
            NS_TEST_EXPECT_MSG_EQ(obs.bandsContiguous,
                                  true,
                                  "NPRACH TX SpectrumModel subbands must be contiguous");
            NS_TEST_EXPECT_MSG_EQ_TOL(obs.firstBandFl,
                                      ulFreqHz - 0.5 * NB_IOT_CARRIER_BANDWIDTH_HZ,
                                      1e-3,
                                      "NPRACH TX SpectrumModel lower edge must align to PRB");
            NS_TEST_EXPECT_MSG_EQ_TOL(obs.lastBandFh,
                                      ulFreqHz + 0.5 * NB_IOT_CARRIER_BANDWIDTH_HZ,
                                      1e-3,
                                      "NPRACH TX SpectrumModel upper edge must align to PRB");
            NS_TEST_EXPECT_MSG_EQ_TOL(obs.minBandWidthHz,
                                      expectedScsHz,
                                      1e-6,
                                      "NPRACH TX SpectrumModel min subband width mismatch");
            NS_TEST_EXPECT_MSG_EQ_TOL(obs.maxBandWidthHz,
                                      expectedScsHz,
                                      1e-6,
                                      "NPRACH TX SpectrumModel max subband width mismatch");
            NS_TEST_EXPECT_MSG_EQ(static_cast<uint32_t>(obs.startTone),
                                  spec.preambleId,
                                  "NPRACH Format 2 startTone must map directly across 0..143 "
                                  "without modulo-48 aliasing");
            NS_TEST_EXPECT_MSG_EQ(obs.nonZeroBandCount,
                                  1u,
                                  "Single-tone NPRACH TX PSD must excite exactly 1 subband");
            NS_TEST_EXPECT_MSG_EQ(obs.onlyNonZeroBandIndex,
                                  spec.preambleId,
                                  "Active PSD subband index must equal preambleId across 0..143");
            NS_TEST_EXPECT_MSG_EQ_TOL(
                obs.activeBandPsdWPerHz,
                expectedPsdWPerHz,
                expectedPsdWPerHz * 1e-6,
                "Format 2 PSD density must be P_tx / 1250 Hz (3x Format 0/1)");
            NS_TEST_EXPECT_MSG_EQ_TOL(obs.totalIntegratedPowerW,
                                      expectedPowerW,
                                      1e-6,
                                      "Total NPRACH TX power must conserve 23 dBm");
        }

        // Direct NbIotSpectrumValueHelper and NbIotSpec verification using observed Format 2 SCS
        const NbIotSubcarrierSpacing fmt2Scs = recorder.observations[2].scs;
        std::ostringstream scsStream;
        scsStream << fmt2Scs;
        NS_TEST_EXPECT_MSG_NE(scsStream.str(),
                              "UNKNOWN",
                              "Format 2 SCS stream formatting must not return UNKNOWN");
        NS_TEST_EXPECT_MSG_NE(scsStream.str(),
                              "3.75kHz",
                              "Format 2 SCS must not map to 3.75kHz");
        NS_TEST_EXPECT_MSG_NE(scsStream.str(),
                              "15kHz",
                              "Format 2 SCS must not map to 15kHz");

        NS_TEST_EXPECT_MSG_EQ_TOL(NbIotSpec::GetBandwidthHz(fmt2Scs, 144),
                                  NB_IOT_CARRIER_BANDWIDTH_HZ,
                                  1e-6,
                                  "144 tones of 1.25 kHz SCS must span 180 kHz PRB");

        auto m125 = NbIotSpectrumValueHelper::GetSpectrumModel(ulFreqHz, fmt2Scs);
        NS_TEST_ASSERT_MSG_NE(m125, nullptr, "Format 2 SpectrumModel must not be null");
        NS_TEST_EXPECT_MSG_EQ(m125->GetNumBands(),
                              144u,
                              "1.25 kHz PRB SpectrumModel must have 144 subcarriers");

        auto txPsd100 =
            NbIotSpectrumValueHelper::CreateTxPowerSpectralDensity(ulFreqHz, fmt2Scs, 23.0, 100, 1);
        NS_TEST_EXPECT_MSG_EQ(txPsd100->GetValuesN(),
                              144u,
                              "Format 2 TX PSD must have 144 subcarriers");
        NS_TEST_EXPECT_MSG_EQ_TOL(NbIotSpectrumValueHelper::IntegratePowerWatts(txPsd100, 100, 1),
                                  expectedPowerW,
                                  1e-6,
                                  "Format 2 TX PSD tone 100 must integrate to 23 dBm");
        NS_TEST_EXPECT_MSG_EQ_TOL(NbIotSpectrumValueHelper::IntegratePowerWatts(txPsd100),
                                  expectedPowerW,
                                  1e-6,
                                  "Format 2 TX PSD total power must integrate to 23 dBm");

        auto noise125 =
            NbIotSpectrumValueHelper::CreateNoisePowerSpectralDensity(ulFreqHz, fmt2Scs, 5.0);
        auto noise375 = NbIotSpectrumValueHelper::CreateNoisePowerSpectralDensity(
            ulFreqHz,
            NbIotSubcarrierSpacing::SCS_3_75_KHZ,
            5.0);
        NS_TEST_EXPECT_MSG_EQ(noise125->GetValuesN(),
                              144u,
                              "Format 2 noise PSD must have 144 subcarriers");

        const double expectedNoise125Dbm = -174.0 + 5.0 + 10.0 * std::log10(1250.0);
        const double expectedNoise180kDbm = -174.0 + 5.0 + 10.0 * std::log10(180000.0);
        const double tone0NoiseW = NbIotSpectrumValueHelper::IntegratePowerWatts(noise125, 0, 1);
        const double tone100NoiseW =
            NbIotSpectrumValueHelper::IntegratePowerWatts(noise125, 100, 1);
        const double tone143NoiseW =
            NbIotSpectrumValueHelper::IntegratePowerWatts(noise125, 143, 1);
        const double tone0Noise375W = NbIotSpectrumValueHelper::IntegratePowerWatts(noise375, 0, 1);

        NS_TEST_EXPECT_MSG_EQ_TOL(
            NbIotSpec::WattsToDbm(tone0NoiseW),
            expectedNoise125Dbm,
            1e-3,
            "Format 2 single-tone noise (tone 0) must integrate over 1.25 kHz");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            NbIotSpec::WattsToDbm(tone100NoiseW),
            expectedNoise125Dbm,
            1e-3,
            "Format 2 single-tone noise (tone 100) must integrate over 1.25 kHz");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            NbIotSpec::WattsToDbm(tone143NoiseW),
            expectedNoise125Dbm,
            1e-3,
            "Format 2 single-tone noise (tone 143) must integrate over 1.25 kHz");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            NbIotSpec::WattsToDbm(NbIotSpectrumValueHelper::IntegratePowerWatts(noise125)),
            expectedNoise180kDbm,
            1e-3,
            "Full-PRB 1.25 kHz noise PSD must still integrate to 180 kHz thermal noise");
        NS_TEST_EXPECT_MSG_EQ_TOL(tone0Noise375W / std::max(tone0NoiseW, 1e-30),
                                  3.0,
                                  1e-6,
                                  "3.75 kHz single-tone noise power must be exactly 3x 1.25 kHz "
                                  "(4.7712 dB)");
    }

    /**
     * @brief Verify NbIotEnbPhy receives NPRACH Format 2 with 1.25 kHz noise integration
     * (+4.7712 dB higher SNR than Format 0/1), handles dynamic NoiseFigureDb updates across all
     * 144 tones, preserves NPUSCH F1/F2 UL SNR, and avoids the -4.77 dB missed-detection penalty.
     */
    void VerifyNprachFormat2EnbRxSnrAndUlRegression()
    {
        UlPhyRxObserver rxTraceObs;
        NprachRxObserver nprachObs;

        constexpr double ulFreqHz = 1980.0e6;
        constexpr double txPowerDbm = 23.0;
        constexpr double baseNfDb = 5.0;
        constexpr double updatedNfDb = 8.0;
        constexpr double targetFmt0SinrDb = 5.0;
        const double scsGainDb = 10.0 * std::log10(3.0); // +4.7712125 dB
        const double targetFmt2SinrDb = targetFmt0SinrDb + scsGainDb;

        const double noise375Dbm =
            NB_IOT_THERMAL_NOISE_DBM_HZ + baseNfDb + 10.0 * std::log10(3750.0);
        const double highSnrLossDb = txPowerDbm - (noise375Dbm + targetFmt0SinrDb);
        // Low-SNR regime: Format 0/1 = -12.0 dB (95.3% miss), Format 2 = -7.23 dB (1.5% miss)
        const double lowSnrLossDb = txPowerDbm - (noise375Dbm - 12.0);

        auto enbNode = CreateObject<Node>();
        auto ueNode = CreateObject<Node>();
        auto enbMob = CreateObject<ConstantPositionMobilityModel>();
        auto ueMob = CreateObject<ConstantPositionMobilityModel>();
        enbMob->SetPosition(Vector(0.0, 0.0, 0.0));
        ueMob->SetPosition(Vector(300.0, 0.0, 0.0));
        enbNode->AggregateObject(enbMob);
        ueNode->AggregateObject(ueMob);

        auto ulChannel = CreateObject<MultiModelSpectrumChannel>();
        auto delayModel = CreateObject<ConstantSpeedPropagationDelayModel>();
        auto lossModel = CreateObject<MatrixPropagationLossModel>();
        lossModel->SetDefaultLoss(highSnrLossDb);
        ulChannel->SetPropagationDelayModel(delayModel);
        ulChannel->AddPropagationLossModel(lossModel);

        auto enbPhy = CreateObject<NbIotEnbPhy>();
        enbPhy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
        enbPhy->SetCellId(1);
        enbPhy->SetUlCenterFrequencyHz(ulFreqHz);
        enbPhy->SetNoiseFigureDb(baseNfDb);
        enbPhy->SetMobility(enbMob);
        enbPhy->SetChannel(ulChannel);
        enbPhy->GetErrorModel()->AssignStreams(950);
        enbPhy->StartOperation();

        auto uePhy = CreateObject<NbIotUePhy>();
        uePhy->SetCellId(1);
        uePhy->SetImsi(1);
        uePhy->SetRnti(1001);
        uePhy->SetRaRnti(1);
        uePhy->SetUlCenterFrequencyHz(ulFreqHz);
        uePhy->SetTxPowerDbm(txPowerDbm);
        uePhy->SetMobility(ueMob);
        uePhy->SetTxChannel(ulChannel);

        SimulatorCleanupGuard cleanup;
        cleanup.Track(enbPhy);
        cleanup.Track(uePhy);
        cleanup.Track(ulChannel);

        enbPhy->TraceConnectWithoutContext("RxTrace",
                                           MakeCallback(&UlPhyRxObserver::OnRx, &rxTraceObs));
        enbPhy->SetNprachRxCallback(MakeCallback(&NprachRxObserver::OnNprachRx, &nprachObs));

        // Verify eNB UL RX SpectrumModel resolves the 1.25 kHz (144-subcarrier) grid
        auto enbRxModel = enbPhy->GetRxSpectrumModel();
        NS_TEST_ASSERT_MSG_NE(enbRxModel, nullptr, "eNB RX SpectrumModel must be initialized");
        NS_TEST_EXPECT_MSG_EQ(enbRxModel->GetNumBands(),
                              144u,
                              "eNB UL RX SpectrumModel must resolve 144 subcarriers (1.25 kHz)");

        std::array<bool, 14> txOk{};

        // 0: NPRACH Format 0 (3.75 kHz, R=1) -> +5.00 dB
        Simulator::Schedule(MilliSeconds(10), [&]() {
            txOk[0] = uePhy->SendNprachPreamble(5,
                                                NbIotCoverageLevel::CE0,
                                                NbIotNprachFormat::NPRACH_FORMAT_0,
                                                1,
                                                1);
        });
        // 1: NPRACH Format 1 (3.75 kHz, R=1) -> +5.00 dB
        Simulator::Schedule(MilliSeconds(40), [&]() {
            txOk[1] = uePhy->SendNprachPreamble(12,
                                                NbIotCoverageLevel::CE0,
                                                NbIotNprachFormat::NPRACH_FORMAT_1,
                                                1,
                                                2);
        });
        // 2: NPRACH Format 2 (1.25 kHz, tone 0, R=1) -> +9.7712 dB
        Simulator::Schedule(MilliSeconds(70), [&]() {
            txOk[2] = uePhy->SendNprachPreamble(0,
                                                NbIotCoverageLevel::CE0,
                                                NbIotNprachFormat::NPRACH_FORMAT_2,
                                                1,
                                                3);
        });
        // 3: NPRACH Format 2 (1.25 kHz, tone 100, R=1) -> +9.7712 dB
        Simulator::Schedule(MilliSeconds(100), [&]() {
            txOk[3] = uePhy->SendNprachPreamble(100,
                                                NbIotCoverageLevel::CE0,
                                                NbIotNprachFormat::NPRACH_FORMAT_2,
                                                1,
                                                4);
        });
        // 4: NPRACH Format 2 (1.25 kHz, tone 143, R=1) -> +9.7712 dB
        Simulator::Schedule(MilliSeconds(130), [&]() {
            txOk[4] = uePhy->SendNprachPreamble(143,
                                                NbIotCoverageLevel::CE0,
                                                NbIotNprachFormat::NPRACH_FORMAT_2,
                                                1,
                                                5);
        });
        // 5: NPRACH Format 2 (1.25 kHz, tone 73, R=4) -> +9.7712 + 10*log10(4^0.90) dB
        Simulator::Schedule(MilliSeconds(160), [&]() {
            txOk[5] = uePhy->SendNprachPreamble(73,
                                                NbIotCoverageLevel::CE0,
                                                NbIotNprachFormat::NPRACH_FORMAT_2,
                                                4,
                                                6);
        });

        // Dynamic NoiseFigureDb update (5.0 -> 8.0 dB): verifies NbIotPhy::SetNoiseFigureDb
        // preserves the 144-band 1.25 kHz UL noise PSD for both low (0) and high (100) tones.
        Simulator::Schedule(MilliSeconds(260),
                            &NbIotPhy::SetNoiseFigureDb,
                            enbPhy,
                            updatedNfDb);
        // 6: NPRACH Format 2 (tone 0, R=1, NF=8 dB) -> +6.7712 dB
        Simulator::Schedule(MilliSeconds(270), [&]() {
            txOk[6] = uePhy->SendNprachPreamble(0,
                                                NbIotCoverageLevel::CE0,
                                                NbIotNprachFormat::NPRACH_FORMAT_2,
                                                1,
                                                7);
        });
        // 7: NPRACH Format 2 (tone 100, R=1, NF=8 dB) -> +6.7712 dB
        Simulator::Schedule(MilliSeconds(300), [&]() {
            txOk[7] = uePhy->SendNprachPreamble(100,
                                                NbIotCoverageLevel::CE0,
                                                NbIotNprachFormat::NPRACH_FORMAT_2,
                                                1,
                                                8);
        });

        // Restore NF=5.0 dB and verify NPUSCH Format 1/2 UL SNR regression on 144-band RX grid
        Simulator::Schedule(MilliSeconds(330), &NbIotPhy::SetNoiseFigureDb, enbPhy, baseNfDb);

        auto makeUlDci = [](NbIotSubcarrierSpacing scs, uint8_t startTone, uint8_t numTones) {
            NbIotDci dci;
            dci.format = NbIotDciFormat::DCI_N0;
            dci.rnti = 1001;
            dci.mcs = 0;
            dci.resourceIndex = 0;
            dci.scs = scs;
            dci.startSubcarrier = startTone;
            dci.numTones = numTones;
            dci.repetitions = 1;
            dci.isMsg3 = false;
            dci.tbsBits = NbIotSpec::GetUlTbsBits(0, 0);
            return dci;
        };

        // 8: NPUSCH F1 3.75 kHz 1-tone (32 ms) -> +5.00 dB
        Simulator::Schedule(MilliSeconds(340), [&]() {
            txOk[8] = uePhy->SendNpuschF1(makeUlDci(NbIotSubcarrierSpacing::SCS_3_75_KHZ, 20, 1),
                                          Create<Packet>(2));
        });
        // 9: NPUSCH F1 15 kHz 1-tone (8 ms) -> 5.0 - 10*log10(4) = -1.0206 dB
        Simulator::Schedule(MilliSeconds(390), [&]() {
            txOk[9] = uePhy->SendNpuschF1(makeUlDci(NbIotSubcarrierSpacing::SCS_15_KHZ, 5, 1),
                                          Create<Packet>(2));
        });
        // 10: NPUSCH F1 15 kHz 12-tone (1 ms) -> 5.0 - 10*log10(48) = -11.8124 dB
        Simulator::Schedule(MilliSeconds(420), [&]() {
            txOk[10] = uePhy->SendNpuschF1(makeUlDci(NbIotSubcarrierSpacing::SCS_15_KHZ, 0, 12),
                                           Create<Packet>(2));
        });
        // 11: NPUSCH F2 3.75 kHz 1-tone (8 ms) -> +5.00 dB
        Simulator::Schedule(MilliSeconds(450), [&]() {
            txOk[11] =
                uePhy->SendNpuschF2(0, true, 1, NbIotSubcarrierSpacing::SCS_3_75_KHZ, 10);
        });
        // 12: NPUSCH F2 15 kHz 1-tone (2 ms) -> -1.0206 dB
        Simulator::Schedule(MilliSeconds(480), [&]() {
            txOk[12] = uePhy->SendNpuschF2(0, true, 1, NbIotSubcarrierSpacing::SCS_15_KHZ, 3);
        });

        // 13: Low-SNR detection-regime check (-12 dB at 3.75 kHz -> -7.23 dB at 1.25 kHz)
        Simulator::Schedule(MilliSeconds(500),
                            &MatrixPropagationLossModel::SetDefaultLoss,
                            lossModel,
                            lowSnrLossDb);
        Simulator::Schedule(MilliSeconds(510), [&]() {
            txOk[13] = uePhy->SendNprachPreamble(60,
                                                 NbIotCoverageLevel::CE2,
                                                 NbIotNprachFormat::NPRACH_FORMAT_2,
                                                 1,
                                                 9);
        });

        Simulator::Stop(MilliSeconds(560));
        Simulator::Run();

        for (size_t i = 0; i < txOk.size(); ++i)
        {
            NS_TEST_ASSERT_MSG_EQ(txOk[i], true, "Scheduled UL burst must transmit cleanly");
        }
        NS_TEST_ASSERT_MSG_EQ(rxTraceObs.outcomes.size(),
                              14u,
                              "eNB PHY must record RxTrace outcomes for all 14 UL bursts");

        // NPRACH Format 0 and Format 1 baseline at 3.75 kHz
        NS_TEST_EXPECT_MSG_EQ_TOL(rxTraceObs.outcomes[0].combinedSinrDb,
                                  targetFmt0SinrDb,
                                  0.05,
                                  "NPRACH Format 0 SNR must match 3.75 kHz thermal noise");
        NS_TEST_EXPECT_MSG_EQ_TOL(rxTraceObs.outcomes[1].combinedSinrDb,
                                  targetFmt0SinrDb,
                                  0.05,
                                  "NPRACH Format 1 SNR must match 3.75 kHz thermal noise");

        // NPRACH Format 2 at tones 0, 100, 143: exact +4.7712 dB gain over Format 0/1
        NS_TEST_EXPECT_MSG_EQ_TOL(rxTraceObs.outcomes[2].combinedSinrDb,
                                  targetFmt2SinrDb,
                                  0.05,
                                  "NPRACH Format 2 (tone 0) SNR must integrate 1.25 kHz noise");
        NS_TEST_EXPECT_MSG_EQ_TOL(rxTraceObs.outcomes[2].combinedSinrDb -
                                      rxTraceObs.outcomes[0].combinedSinrDb,
                                  scsGainDb,
                                  0.05,
                                  "Format 2 must achieve +4.7712 dB higher SNR than Format 0");
        NS_TEST_EXPECT_MSG_EQ_TOL(rxTraceObs.outcomes[2].combinedSinrDb -
                                      rxTraceObs.outcomes[1].combinedSinrDb,
                                  scsGainDb,
                                  0.05,
                                  "Format 2 must achieve +4.7712 dB higher SNR than Format 1");
        NS_TEST_EXPECT_MSG_EQ_TOL(rxTraceObs.outcomes[3].combinedSinrDb,
                                  targetFmt2SinrDb,
                                  0.05,
                                  "NPRACH Format 2 (tone 100) SNR must integrate 1.25 kHz noise");
        NS_TEST_EXPECT_MSG_EQ_TOL(rxTraceObs.outcomes[4].combinedSinrDb,
                                  targetFmt2SinrDb,
                                  0.05,
                                  "NPRACH Format 2 (tone 143) SNR must integrate 1.25 kHz noise");

        const double expectedFmt2R4SinrDb =
            targetFmt2SinrDb + 10.0 * std::log10(std::pow(4.0, 0.90));
        NS_TEST_EXPECT_MSG_EQ_TOL(rxTraceObs.outcomes[5].combinedSinrDb,
                                  expectedFmt2R4SinrDb,
                                  0.05,
                                  "NPRACH Format 2 R=4 combined SNR must stack on 1.25 kHz SNR");

        // Dynamic SetNoiseFigureDb(8.0) check (-3.0 dB SNR shift on tones 0 and 100)
        const double expectedUpdatedNfSinrDb = targetFmt2SinrDb - (updatedNfDb - baseNfDb);
        NS_TEST_EXPECT_MSG_EQ_TOL(
            rxTraceObs.outcomes[6].combinedSinrDb,
            expectedUpdatedNfSinrDb,
            0.05,
            "Format 2 (tone 0) SNR must reflect updated 8 dB NF on 1.25 kHz grid");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            rxTraceObs.outcomes[7].combinedSinrDb,
            expectedUpdatedNfSinrDb,
            0.05,
            "Format 2 (tone 100) SNR must reflect updated 8 dB NF on 1.25 kHz grid");

        // UL NPUSCH Format 1 and Format 2 regression checks on 144-band eNB RX grid
        NS_TEST_EXPECT_MSG_EQ_TOL(rxTraceObs.outcomes[8].combinedSinrDb,
                                  targetFmt0SinrDb,
                                  0.05,
                                  "NPUSCH F1 3.75 kHz 1-tone SNR must remain exact");
        NS_TEST_EXPECT_MSG_EQ_TOL(rxTraceObs.outcomes[9].combinedSinrDb,
                                  targetFmt0SinrDb - 10.0 * std::log10(4.0),
                                  0.05,
                                  "NPUSCH F1 15 kHz 1-tone SNR must remain exact");
        NS_TEST_EXPECT_MSG_EQ_TOL(rxTraceObs.outcomes[10].combinedSinrDb,
                                  targetFmt0SinrDb - 10.0 * std::log10(48.0),
                                  0.05,
                                  "NPUSCH F1 15 kHz 12-tone SNR must remain exact");
        NS_TEST_EXPECT_MSG_EQ_TOL(rxTraceObs.outcomes[11].combinedSinrDb,
                                  targetFmt0SinrDb,
                                  0.05,
                                  "NPUSCH F2 3.75 kHz 1-tone SNR must remain exact");
        NS_TEST_EXPECT_MSG_EQ_TOL(rxTraceObs.outcomes[12].combinedSinrDb,
                                  targetFmt0SinrDb - 10.0 * std::log10(4.0),
                                  0.05,
                                  "NPUSCH F2 15 kHz 1-tone SNR must remain exact");

        // Low-SNR detection-regime check: -12 dB at 3.75 kHz is -7.23 dB at 1.25 kHz (<2% miss)
        const double expectedLowSnrFmt2Db = -12.0 + scsGainDb;
        NS_TEST_EXPECT_MSG_EQ_TOL(
            rxTraceObs.outcomes[13].combinedSinrDb,
            expectedLowSnrFmt2Db,
            0.05,
            "Low-SNR Format 2 must not suffer -4.77 dB distortion from 3.75 kHz noise");
        NS_TEST_EXPECT_MSG_LT(
            rxTraceObs.outcomes[13].bler,
            0.02,
            "Low-SNR Format 2 miss probability at -7.23 dB must be < 2% (not 95% from -12 dB)");

        // Verify high-SNR NPRACH callbacks delivered intact preamble IDs across 0..143
        NS_TEST_ASSERT_MSG_GT_OR_EQ(nprachObs.events.size(),
                                    8u,
                                    "All 8 high-SNR NPRACH preambles must trigger callback");
        NS_TEST_EXPECT_MSG_EQ(nprachObs.events[0].preambleId, 5u, "Callback 0 preambleId");
        NS_TEST_EXPECT_MSG_EQ(nprachObs.events[1].preambleId, 12u, "Callback 1 preambleId");
        NS_TEST_EXPECT_MSG_EQ(nprachObs.events[2].preambleId, 0u, "Callback 2 preambleId");
        NS_TEST_EXPECT_MSG_EQ(nprachObs.events[3].preambleId, 100u, "Callback 3 preambleId");
        NS_TEST_EXPECT_MSG_EQ(nprachObs.events[4].preambleId, 143u, "Callback 4 preambleId");
        NS_TEST_EXPECT_MSG_EQ(nprachObs.events[5].preambleId, 73u, "Callback 5 preambleId");
    }

    /**
     * @brief Verify the full 144-subcarrier NPRACH Format 2 collision pool at NbIotEnbPhy:
     * adjacent 1.25 kHz tones within a 3.75 kHz bin, modulo-48 congruent tones, and top-of-band
     * tones are mutually orthogonal with zero interference, while duplicate high tones collide.
     */
    void VerifyNprachFormat2Full144ToneCollisionPool()
    {
        NprachRxObserver nprachObs;

        constexpr double ulFreqHz = 1980.0e6;
        constexpr double txPowerDbm = 23.0;
        constexpr double enbNfDb = 5.0;
        constexpr double targetFmt2SinrDb = 15.0;
        const double noise125Dbm =
            NB_IOT_THERMAL_NOISE_DBM_HZ + enbNfDb + 10.0 * std::log10(1250.0);
        const double lossDb = txPowerDbm - (noise125Dbm + targetFmt2SinrDb);

        auto enbNode = CreateObject<Node>();
        auto enbMob = CreateObject<ConstantPositionMobilityModel>();
        enbMob->SetPosition(Vector(0.0, 0.0, 0.0));
        enbNode->AggregateObject(enbMob);

        auto ulChannel = CreateObject<MultiModelSpectrumChannel>();
        auto delayModel = CreateObject<ConstantSpeedPropagationDelayModel>();
        auto lossModel = CreateObject<MatrixPropagationLossModel>();
        lossModel->SetDefaultLoss(lossDb);
        ulChannel->SetPropagationDelayModel(delayModel);
        ulChannel->AddPropagationLossModel(lossModel);

        auto enbPhy = CreateObject<NbIotEnbPhy>();
        enbPhy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
        enbPhy->SetAttribute("NprachCaptureEnabled", BooleanValue(false));
        enbPhy->SetCellId(1);
        enbPhy->SetUlCenterFrequencyHz(ulFreqHz);
        enbPhy->SetNoiseFigureDb(enbNfDb);
        enbPhy->SetMobility(enbMob);
        enbPhy->SetChannel(ulChannel);
        enbPhy->GetErrorModel()->AssignStreams(960);
        enbPhy->StartOperation();

        std::array<Ptr<Node>, 3> ueNodes;
        std::array<Ptr<NbIotUePhy>, 3> uePhys;

        SimulatorCleanupGuard cleanup;
        cleanup.Track(enbPhy);
        cleanup.Track(ulChannel);

        for (uint32_t i = 0; i < 3; ++i)
        {
            ueNodes[i] = CreateObject<Node>();
            auto ueMob = CreateObject<ConstantPositionMobilityModel>();
            ueMob->SetPosition(Vector(300.0, 0.0, 0.0));
            ueNodes[i]->AggregateObject(ueMob);

            uePhys[i] = CreateObject<NbIotUePhy>();
            uePhys[i]->SetCellId(1);
            uePhys[i]->SetImsi(i + 1);
            uePhys[i]->SetRaRnti(static_cast<uint16_t>(i + 1));
            uePhys[i]->SetUlCenterFrequencyHz(ulFreqHz);
            uePhys[i]->SetTxPowerDbm(txPowerDbm);
            uePhys[i]->SetMobility(ueMob);
            uePhys[i]->SetTxChannel(ulChannel);
            cleanup.Track(uePhys[i]);
        }

        enbPhy->SetNprachRxCallback(MakeCallback(&NprachRxObserver::OnNprachRx, &nprachObs));

        size_t rxCountP1 = 0;
        uint64_t collP1 = 0;
        size_t rxCountP2 = 0;
        uint64_t collP2 = 0;
        size_t rxCountP3 = 0;
        uint64_t collP3 = 0;
        size_t rxCountP4 = 0;
        uint64_t collP4 = 0;
        size_t rxCountP5 = 0;
        uint64_t collP5 = 0;

        // Phase 1 (t=10 ms): Adjacent 1.25 kHz tones inside a single 3.75 kHz bin (0, 1, 2)
        Simulator::Schedule(MilliSeconds(10), [&]() {
            uePhys[0]->SendNprachPreamble(0,
                                          NbIotCoverageLevel::CE0,
                                          NbIotNprachFormat::NPRACH_FORMAT_2,
                                          1,
                                          1);
            uePhys[1]->SendNprachPreamble(1,
                                          NbIotCoverageLevel::CE0,
                                          NbIotNprachFormat::NPRACH_FORMAT_2,
                                          1,
                                          1);
            uePhys[2]->SendNprachPreamble(2,
                                          NbIotCoverageLevel::CE0,
                                          NbIotNprachFormat::NPRACH_FORMAT_2,
                                          1,
                                          1);
        });
        Simulator::Schedule(MilliSeconds(45), [&]() {
            rxCountP1 = nprachObs.events.size();
            collP1 = enbPhy->GetNprachCollisionCount();
        });

        // Phase 2 (t=60 ms): Modulo-48 congruent tones (10, 58=10+48, 106=10+96)
        Simulator::Schedule(MilliSeconds(60), [&]() {
            uePhys[0]->SendNprachPreamble(10,
                                          NbIotCoverageLevel::CE0,
                                          NbIotNprachFormat::NPRACH_FORMAT_2,
                                          1,
                                          2);
            uePhys[1]->SendNprachPreamble(58,
                                          NbIotCoverageLevel::CE0,
                                          NbIotNprachFormat::NPRACH_FORMAT_2,
                                          1,
                                          2);
            uePhys[2]->SendNprachPreamble(106,
                                          NbIotCoverageLevel::CE0,
                                          NbIotNprachFormat::NPRACH_FORMAT_2,
                                          1,
                                          2);
        });
        Simulator::Schedule(MilliSeconds(95), [&]() {
            rxCountP2 = nprachObs.events.size();
            collP2 = enbPhy->GetNprachCollisionCount();
        });

        // Phase 3 (t=110 ms): Top-of-band tones (141, 142, 143)
        Simulator::Schedule(MilliSeconds(110), [&]() {
            uePhys[0]->SendNprachPreamble(141,
                                          NbIotCoverageLevel::CE0,
                                          NbIotNprachFormat::NPRACH_FORMAT_2,
                                          1,
                                          3);
            uePhys[1]->SendNprachPreamble(142,
                                          NbIotCoverageLevel::CE0,
                                          NbIotNprachFormat::NPRACH_FORMAT_2,
                                          1,
                                          3);
            uePhys[2]->SendNprachPreamble(143,
                                          NbIotCoverageLevel::CE0,
                                          NbIotNprachFormat::NPRACH_FORMAT_2,
                                          1,
                                          3);
        });
        Simulator::Schedule(MilliSeconds(145), [&]() {
            rxCountP3 = nprachObs.events.size();
            collP3 = enbPhy->GetNprachCollisionCount();
        });

        // Phase 4 (t=160 ms): Same-preamble collision on tone 99 (UE0+UE1), while UE2 uses
        // adjacent tone 100 in the same 3.75 kHz bin (bin 33) without collision or interference
        Simulator::Schedule(MilliSeconds(160), [&]() {
            uePhys[0]->SendNprachPreamble(99,
                                          NbIotCoverageLevel::CE0,
                                          NbIotNprachFormat::NPRACH_FORMAT_2,
                                          1,
                                          4);
            uePhys[1]->SendNprachPreamble(99,
                                          NbIotCoverageLevel::CE0,
                                          NbIotNprachFormat::NPRACH_FORMAT_2,
                                          1,
                                          4);
            uePhys[2]->SendNprachPreamble(100,
                                          NbIotCoverageLevel::CE0,
                                          NbIotNprachFormat::NPRACH_FORMAT_2,
                                          1,
                                          4);
        });
        Simulator::Schedule(MilliSeconds(195), [&]() {
            rxCountP4 = nprachObs.events.size();
            collP4 = enbPhy->GetNprachCollisionCount();
        });

        // Phase 5 (t=210 ms): Same-preamble collision on highest Format 2 tone 143 (UE0+UE1)
        Simulator::Schedule(MilliSeconds(210), [&]() {
            uePhys[0]->SendNprachPreamble(143,
                                          NbIotCoverageLevel::CE0,
                                          NbIotNprachFormat::NPRACH_FORMAT_2,
                                          1,
                                          5);
            uePhys[1]->SendNprachPreamble(143,
                                          NbIotCoverageLevel::CE0,
                                          NbIotNprachFormat::NPRACH_FORMAT_2,
                                          1,
                                          5);
        });
        Simulator::Schedule(MilliSeconds(245), [&]() {
            rxCountP5 = nprachObs.events.size();
            collP5 = enbPhy->GetNprachCollisionCount();
        });

        Simulator::Stop(MilliSeconds(260));
        Simulator::Run();

        // Phase 1 assertions: tones 0, 1, 2 must all be detected cleanly with zero interference
        NS_TEST_EXPECT_MSG_EQ(collP1,
                              0u,
                              "Adjacent Format 2 tones (0, 1, 2) must not collide");
        NS_TEST_EXPECT_MSG_EQ(rxCountP1,
                              3u,
                              "All 3 adjacent Format 2 tones (0, 1, 2) must be detected");

        // Phase 2 assertions: tones 10, 58, 106 must not alias modulo 48
        NS_TEST_EXPECT_MSG_EQ(collP2,
                              0u,
                              "Modulo-48 congruent Format 2 tones (10, 58, 106) must not collide");
        NS_TEST_EXPECT_MSG_EQ(rxCountP2,
                              6u,
                              "All 3 modulo-48 congruent Format 2 tones must be detected");

        // Phase 3 assertions: top tones 141, 142, 143 must all be detected cleanly
        NS_TEST_EXPECT_MSG_EQ(collP3,
                              0u,
                              "Top Format 2 tones (141, 142, 143) must not collide");
        NS_TEST_EXPECT_MSG_EQ(rxCountP3,
                              9u,
                              "All 3 top Format 2 tones (141, 142, 143) must be detected");

        // Phase 4 assertions: duplicate tone 99 collides, adjacent tone 100 succeeds cleanly
        NS_TEST_EXPECT_MSG_EQ(collP4,
                              2u,
                              "Simultaneous duplicate Format 2 preamble 99 must collide");
        NS_TEST_EXPECT_MSG_EQ(rxCountP4,
                              10u,
                              "Adjacent Format 2 preamble 100 must succeed alongside colliding 99");

        // Phase 5 assertions: duplicate tone 143 collides cleanly
        NS_TEST_EXPECT_MSG_EQ(collP5,
                              4u,
                              "Simultaneous duplicate Format 2 preamble 143 must collide");
        NS_TEST_EXPECT_MSG_EQ(rxCountP5,
                              10u,
                              "Colliding Format 2 preamble 143 must not be delivered");

        // Every single non-colliding detection across Phases 1-4 must have exact +15.0 dB thermal
        // SNR, proving zero co-channel interference across adjacent and mod-48 congruent tones.
        NS_TEST_ASSERT_MSG_EQ(nprachObs.events.size(),
                              10u,
                              "Exactly 10 non-colliding Format 2 preambles must be detected");
        const std::array<uint32_t, 10> expectedPreambles =
            {0, 1, 2, 10, 58, 106, 141, 142, 143, 100};
        for (size_t i = 0; i < expectedPreambles.size(); ++i)
        {
            NS_TEST_EXPECT_MSG_EQ(nprachObs.events[i].preambleId,
                                  expectedPreambles[i],
                                  "Detected Format 2 preamble ID mismatch");
            NS_TEST_EXPECT_MSG_EQ_TOL(
                nprachObs.events[i].sinrDb,
                targetFmt2SinrDb,
                0.05,
                "Orthogonal Format 2 preamble must achieve exact +15.0 dB thermal SNR "
                "with zero adjacent-tone or modulo-48 interference");
        }
    }

    void DoRun() override
    {
        VerifyNprachFormat2TxSpectrumAndHelper();
        VerifyNprachFormat2EnbRxSnrAndUlRegression();
        VerifyNprachFormat2Full144ToneCollisionPool();
    }
};

/**
 * @ingroup nb-iot-tests
 * @brief Verify 3GPP TS 36.214 Sec. 5.1.28 per-RE NRSRP (-10.79 dB vs 12-tone sum),
 * CE0/CE1/CE2 threshold selection accuracy, and NbIotErrorModel evaluation on NPBCH decoding.
 */
class NbIotNrsrpAndNpbchErrorModelTestCase : public TestCase
{
  public:
    NbIotNrsrpAndNpbchErrorModelTestCase()
        : TestCase("NB-IoT TS 36.214 Sec. 5.1.28 per-RE NRSRP (-10.79 dB) and NPBCH "
                   "error-model decoding")
    {
    }

  private:
    /**
     * @brief Verify NbIotUePhy computes per-RE NRSRP (180 kHz power - 10*log10(12) = -10.7918 dB)
     * for both serving and neighbor cells without letting neighbor beacons overwrite serving
     * GetLastRsrpDbm(), and verify CE0/CE1/CE2 selection at the -110 / -122 dBm boundaries.
     */
    void VerifyPerReNrsrpAndCeLevelSelection()
    {
        const double reOffsetDb =
            10.0 * std::log10(static_cast<double>(NB_IOT_NUM_SUBCARRIERS_15KHZ)); // 10.7918 dB

        // Part A: Serving cell and neighbor cell per-RE NRSRP via SendBroadcastBeacon().
        {
            BeaconRxObserver beaconObs;

            constexpr double dlFreqHz = 925.0e6;
            constexpr double txPowerDbm = 43.0;
            constexpr double ueNfDb = 7.0;
            constexpr double rx180kServingHighDbm = -80.0;
            constexpr double rx180kServingMidDbm = -105.0;
            constexpr double rx180kNeighborDbm = -85.0;
            constexpr double rx180kNeighborWeakDbm = -190.0;

            auto enb1Node = CreateObject<Node>();
            auto enb2Node = CreateObject<Node>();
            auto ueNode = CreateObject<Node>();
            auto enb1Mob = CreateObject<ConstantPositionMobilityModel>();
            auto enb2Mob = CreateObject<ConstantPositionMobilityModel>();
            auto ueMob = CreateObject<ConstantPositionMobilityModel>();
            enb1Mob->SetPosition(Vector(0.0, 0.0, 0.0));
            enb2Mob->SetPosition(Vector(600.0, 0.0, 0.0));
            ueMob->SetPosition(Vector(300.0, 0.0, 0.0));
            enb1Node->AggregateObject(enb1Mob);
            enb2Node->AggregateObject(enb2Mob);
            ueNode->AggregateObject(ueMob);

            auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
            auto delayModel = CreateObject<ConstantSpeedPropagationDelayModel>();
            auto lossModel = CreateObject<MatrixPropagationLossModel>();
            lossModel->SetLoss(enb1Mob, ueMob, txPowerDbm - rx180kServingHighDbm, true);
            lossModel->SetLoss(enb2Mob, ueMob, txPowerDbm - rx180kNeighborDbm, true);
            dlChannel->SetPropagationDelayModel(delayModel);
            dlChannel->AddPropagationLossModel(lossModel);

            auto enb1Phy = CreateObject<NbIotEnbPhy>();
            enb1Phy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
            enb1Phy->SetCellId(1);
            enb1Phy->SetDlCenterFrequencyHz(dlFreqHz);
            enb1Phy->SetTxPowerDbm(txPowerDbm);
            enb1Phy->SetMobility(enb1Mob);
            enb1Phy->SetTxChannel(dlChannel);

            auto enb2Phy = CreateObject<NbIotEnbPhy>();
            enb2Phy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
            enb2Phy->SetCellId(2);
            enb2Phy->SetDlCenterFrequencyHz(dlFreqHz);
            enb2Phy->SetTxPowerDbm(txPowerDbm);
            enb2Phy->SetMobility(enb2Mob);
            enb2Phy->SetTxChannel(dlChannel);

            auto uePhy = CreateObject<NbIotUePhy>();
            uePhy->SetCellId(1);
            uePhy->SetImsi(1);
            uePhy->SetDlCenterFrequencyHz(dlFreqHz);
            uePhy->SetNoiseFigureDb(ueNfDb);
            uePhy->SetMobility(ueMob);
            uePhy->SetChannel(dlChannel);
            uePhy->GetErrorModel()->AssignStreams(961);
            uePhy->SetBeaconRxCallback(MakeCallback(&BeaconRxObserver::OnBeaconRx, &beaconObs));
            uePhy->StartOperation();

            SimulatorCleanupGuard cleanup;
            cleanup.Track(enb1Phy);
            cleanup.Track(enb2Phy);
            cleanup.Track(uePhy);
            cleanup.Track(dlChannel);

            double rsrpAfterServingHigh = 0.0;
            double rsrpAfterServingMid = 0.0;
            double rsrpAfterNeighborStrong = 0.0;
            size_t countBeforeNeighborWeak = 0;

            // t = 10 ms: Serving cell 1 beacon at -80 dBm total (180 kHz) -> NRSRP = -90.7918 dBm
            Simulator::Schedule(MilliSeconds(10), &NbIotEnbPhy::SendBroadcastBeacon, enb1Phy);
            Simulator::Schedule(MilliSeconds(20), [&]() {
                rsrpAfterServingHigh = uePhy->GetLastRsrpDbm();
            });

            // t = 30 ms: Serving cell 1 beacon at -105 dBm total (180 kHz) -> NRSRP = -115.7918 dBm
            Simulator::Schedule(MilliSeconds(25), [&]() {
                lossModel->SetLoss(enb1Mob, ueMob, txPowerDbm - rx180kServingMidDbm, true);
            });
            Simulator::Schedule(MilliSeconds(30), &NbIotEnbPhy::SendBroadcastBeacon, enb1Phy);
            Simulator::Schedule(MilliSeconds(40), [&]() {
                rsrpAfterServingMid = uePhy->GetLastRsrpDbm();
            });

            // t = 50 ms: Neighbor cell 2 strong beacon at -85 dBm total -> NRSRP = -95.7918 dBm
            Simulator::Schedule(MilliSeconds(50), &NbIotEnbPhy::SendBroadcastBeacon, enb2Phy);
            Simulator::Schedule(MilliSeconds(60), [&]() {
                rsrpAfterNeighborStrong = uePhy->GetLastRsrpDbm();
                countBeforeNeighborWeak = beaconObs.events.size();
            });

            // t = 70 ms: Neighbor cell 2 ultra-weak beacon at -190 dBm -> must fail NPBCH decode
            Simulator::Schedule(MilliSeconds(65), [&]() {
                lossModel->SetLoss(enb2Mob, ueMob, txPowerDbm - rx180kNeighborWeakDbm, true);
            });
            Simulator::Schedule(MilliSeconds(70), &NbIotEnbPhy::SendBroadcastBeacon, enb2Phy);

            Simulator::Stop(MilliSeconds(90));
            Simulator::Run();

            const double expectedServingHighNrsrp = rx180kServingHighDbm - reOffsetDb;
            const double expectedServingMidNrsrp = rx180kServingMidDbm - reOffsetDb;
            const double expectedNeighborNrsrp = rx180kNeighborDbm - reOffsetDb;

            NS_TEST_EXPECT_MSG_EQ_TOL(
                rsrpAfterServingHigh,
                expectedServingHighNrsrp,
                0.02,
                "Serving GetLastRsrpDbm() at -80 dBm total must equal per-RE NRSRP "
                "(-80 - 10*log10(12) = -90.79 dBm)");
            NS_TEST_EXPECT_MSG_EQ_TOL(
                rx180kServingHighDbm - rsrpAfterServingHigh,
                reOffsetDb,
                0.02,
                "Per-RE NRSRP must be 10.79 dB below 12-tone 180 kHz received power");
            NS_TEST_EXPECT_MSG_EQ_TOL(
                rsrpAfterServingMid,
                expectedServingMidNrsrp,
                0.02,
                "Serving GetLastRsrpDbm() at -105 dBm total must equal per-RE NRSRP "
                "(-115.79 dBm)");
            NS_TEST_EXPECT_MSG_EQ_TOL(
                rsrpAfterNeighborStrong,
                expectedServingMidNrsrp,
                0.02,
                "Non-serving neighbor beacon must not overwrite serving GetLastRsrpDbm()");

            NS_TEST_ASSERT_MSG_EQ(
                countBeforeNeighborWeak,
                3u,
                "Two high-SNR serving beacons and one strong neighbor beacon must decode");
            NS_TEST_EXPECT_MSG_EQ(
                beaconObs.events.size(),
                3u,
                "Ultra-weak (-190 dBm) neighbor cell NPBCH beacon must fail error model");
            if (beaconObs.events.size() >= 3u)
            {
                NS_TEST_EXPECT_MSG_EQ(beaconObs.events[0].cellId, 1u, "Event 0 cellId");
                NS_TEST_EXPECT_MSG_EQ_TOL(beaconObs.events[0].rsrpDbm,
                                          expectedServingHighNrsrp,
                                          0.02,
                                          "BeaconRxCallback event 0 must report per-RE NRSRP");
                NS_TEST_EXPECT_MSG_EQ(beaconObs.events[1].cellId, 1u, "Event 1 cellId");
                NS_TEST_EXPECT_MSG_EQ_TOL(beaconObs.events[1].rsrpDbm,
                                          expectedServingMidNrsrp,
                                          0.02,
                                          "BeaconRxCallback event 1 must report per-RE NRSRP");
                NS_TEST_EXPECT_MSG_EQ(beaconObs.events[2].cellId, 2u, "Event 2 cellId");
                NS_TEST_EXPECT_MSG_EQ_TOL(
                    beaconObs.events[2].rsrpDbm,
                    expectedNeighborNrsrp,
                    0.02,
                    "Neighbor BeaconRxCallback event must report per-RE NRSRP");
            }
        }

        // Part B: CE0/CE1/CE2 threshold selection accuracy in NbIotUeMac (-110 / -122 dBm).
        // With wideband (+10.79 dB) bug:
        //   -105.0 dBm total (true NRSRP -115.79 dBm) falsely selects CE0 instead of CE1
        //   -112.0 dBm total (true NRSRP -122.79 dBm) falsely selects CE1 instead of CE2
        {
            constexpr double dlFreqHz = 925.0e6;
            constexpr double txPowerDbm = 43.0;
            constexpr double ueNfDb = 7.0;
            // All three UEs have positive single-rep SNR (+19.45, +9.45, +2.45 dB) so NPBCH
            // decodes reliably while spanning CE0, CE1, and CE2 under true per-RE NRSRP.
            const std::array<double, 3> rx180kDbm = {-95.0, -105.0, -112.0};
            const std::array<NbIotCoverageLevel, 3> expectedCe = {
                NbIotCoverageLevel::CE0,
                NbIotCoverageLevel::CE1,
                NbIotCoverageLevel::CE2,
            };

            auto enbNode = CreateObject<Node>();
            auto enbMob = CreateObject<ConstantPositionMobilityModel>();
            enbMob->SetPosition(Vector(0.0, 0.0, 0.0));
            enbNode->AggregateObject(enbMob);

            auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
            auto delayModel = CreateObject<ConstantSpeedPropagationDelayModel>();
            auto lossModel = CreateObject<MatrixPropagationLossModel>();
            dlChannel->SetPropagationDelayModel(delayModel);
            dlChannel->AddPropagationLossModel(lossModel);

            auto enbPhy = CreateObject<NbIotEnbPhy>();
            enbPhy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
            enbPhy->SetCellId(1);
            enbPhy->SetDlCenterFrequencyHz(dlFreqHz);
            enbPhy->SetTxPowerDbm(txPowerDbm);
            enbPhy->SetMobility(enbMob);
            enbPhy->SetTxChannel(dlChannel);

            std::array<Ptr<Node>, 3> ueNodes;
            std::array<Ptr<ConstantPositionMobilityModel>, 3> ueMobs;
            std::array<Ptr<NbIotUePhy>, 3> uePhys;
            std::array<Ptr<NbIotUeMac>, 3> ueMacs;
            const auto defaultCeConfigs = NbIotSpec::GetDefaultTerrestrialCeConfigs();

            SimulatorCleanupGuard cleanup;
            cleanup.Track(enbPhy);
            cleanup.Track(dlChannel);

            for (size_t i = 0; i < 3; ++i)
            {
                ueNodes[i] = CreateObject<Node>();
                ueMobs[i] = CreateObject<ConstantPositionMobilityModel>();
                ueMobs[i]->SetPosition(Vector(300.0 + 10.0 * static_cast<double>(i), 0.0, 0.0));
                ueNodes[i]->AggregateObject(ueMobs[i]);
                lossModel->SetLoss(enbMob, ueMobs[i], txPowerDbm - rx180kDbm[i], true);

                uePhys[i] = CreateObject<NbIotUePhy>();
                uePhys[i]->SetCellId(1);
                uePhys[i]->SetImsi(static_cast<uint64_t>(i + 1));
                uePhys[i]->SetDlCenterFrequencyHz(dlFreqHz);
                uePhys[i]->SetNoiseFigureDb(ueNfDb);
                uePhys[i]->SetMobility(ueMobs[i]);
                uePhys[i]->SetChannel(dlChannel);
                uePhys[i]->GetErrorModel()->AssignStreams(962 + static_cast<int64_t>(i));

                ueMacs[i] = CreateObject<NbIotUeMac>();
                ueMacs[i]->SetImsi(static_cast<uint64_t>(i + 1));
                ueMacs[i]->SetCeConfigs(defaultCeConfigs);
                ueMacs[i]->SetPhy(uePhys[i]);
                uePhys[i]->StartOperation();

                cleanup.Track(ueMacs[i]);
                cleanup.Track(uePhys[i]);
            }

            std::array<NbIotCoverageLevel, 3> observedCePhase1{};
            std::array<double, 3> observedRsrpPhase1{};
            NbIotCoverageLevel ue2CeAfterRecovery = NbIotCoverageLevel::CE2;

            // Phase 1: Initial beacon at t = 10 ms exercises CE0, CE1, and CE2 simultaneously.
            Simulator::Schedule(MilliSeconds(10), &NbIotEnbPhy::SendBroadcastBeacon, enbPhy);
            Simulator::Schedule(MilliSeconds(20), [&]() {
                for (size_t i = 0; i < 3; ++i)
                {
                    observedCePhase1[i] = ueMacs[i]->GetCurrentCeLevel();
                    observedRsrpPhase1[i] = uePhys[i]->GetLastRsrpDbm();
                }
            });

            // Phase 2: Move UE2 from -112 dBm (CE2) to -95 dBm (CE0) and verify CE2 -> CE0.
            Simulator::Schedule(MilliSeconds(25), [&]() {
                lossModel->SetLoss(enbMob, ueMobs[2], txPowerDbm - (-95.0), true);
            });
            Simulator::Schedule(MilliSeconds(30), &NbIotEnbPhy::SendBroadcastBeacon, enbPhy);
            Simulator::Schedule(MilliSeconds(40), [&]() {
                ue2CeAfterRecovery = ueMacs[2]->GetCurrentCeLevel();
            });

            Simulator::Stop(MilliSeconds(50));
            Simulator::Run();

            for (size_t i = 0; i < 3; ++i)
            {
                NS_TEST_EXPECT_MSG_EQ_TOL(
                    observedRsrpPhase1[i],
                    rx180kDbm[i] - reOffsetDb,
                    0.02,
                    "UE PHY must measure per-RE NRSRP (180 kHz power - 10.79 dB)");
                NS_TEST_EXPECT_MSG_EQ(
                    observedCePhase1[i],
                    expectedCe[i],
                    "UE MAC must select exact CE0/CE1/CE2 level from per-RE NRSRP "
                    "without +10.79 dB wideband bias");
            }
            NS_TEST_EXPECT_MSG_EQ(
                ue2CeAfterRecovery,
                NbIotCoverageLevel::CE0,
                "UE2 must transition from CE2 to CE0 once per-RE NRSRP exceeds -110 dBm");
        }
    }

    /**
     * @brief Verify NTN SIB31-NB acquisition fails at -190 dBm even with a visible overhead
     * satellite, succeeds at good SNR, and does not refresh stale cached SIB31 when subsequent
     * beacons fail decoding.
     */
    void VerifyNtnSib31NpbchErrorModelGating()
    {
        BeaconRxObserver beaconObs;

        constexpr double dlFreqHz = 2170.0e6;
        constexpr double txPowerDbm = 30.0;
        constexpr double ueNfDb = 7.0;
        constexpr double weakRxDbm = -190.0;
        constexpr double strongRxDbm = -95.0;
        const double reOffsetDb =
            10.0 * std::log10(static_cast<double>(NB_IOT_NUM_SUBCARRIERS_15KHZ));

        auto satNode = CreateObject<Node>();
        auto ueNode = CreateObject<Node>();
        auto satMob = NbIotHelper::InstallLeoSatelliteMobility(satNode, 600.0, 53.0, 0.0, 0.0);
        auto ueMob = NbIotHelper::InstallGroundGeocentricMobility(ueNode, 0.0, 0.0, 0.0);

        auto ntnModel = CreateObject<NbIotNtnModel>();
        ntnModel->SetPayloadMode(NbIotNtnPayloadMode::NTN_REGENERATIVE);
        ntnModel->SetOrbitType(NbIotNtnOrbitType::LEO);
        ntnModel->SetSatelliteMobility(satMob);
        ntnModel->SetCarrierFrequencyHz(dlFreqHz);
        ntnModel->SetMinElevationDeg(10.0);
        ntnModel->SetGnssPreCompensationEnabled(true);
        ntnModel->SetAttribute("GnssPositionErrorStdM", DoubleValue(0.0));
        ntnModel->SetAttribute("OscillatorDriftPpm", DoubleValue(0.0));
        ntnModel->SetAttribute("UlSyncValidityDuration", TimeValue(Seconds(2.0)));

        auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
        auto delayModel = CreateObject<ConstantSpeedPropagationDelayModel>();
        auto lossModel = CreateObject<MatrixPropagationLossModel>();
        lossModel->SetDefaultLoss(txPowerDbm - weakRxDbm); // -190 dBm total RX power
        dlChannel->SetPropagationDelayModel(delayModel);
        dlChannel->AddPropagationLossModel(lossModel);

        auto enbPhy = CreateObject<NbIotEnbPhy>();
        enbPhy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
        enbPhy->SetCellId(1);
        enbPhy->SetDlCenterFrequencyHz(dlFreqHz);
        enbPhy->SetTxPowerDbm(txPowerDbm);
        enbPhy->SetMobility(satMob);
        enbPhy->SetNtnModel(ntnModel);
        enbPhy->SetTxChannel(dlChannel);

        auto uePhy = CreateObject<NbIotUePhy>();
        uePhy->SetCellId(1);
        uePhy->SetImsi(1);
        uePhy->SetDlCenterFrequencyHz(dlFreqHz);
        uePhy->SetNoiseFigureDb(ueNfDb);
        uePhy->SetMobility(ueMob);
        uePhy->SetNtnModel(ntnModel);
        uePhy->SetChannel(dlChannel);
        uePhy->GetErrorModel()->AssignStreams(970);
        uePhy->SetBeaconRxCallback(MakeCallback(&BeaconRxObserver::OnBeaconRx, &beaconObs));
        uePhy->StartOperation();

        SimulatorCleanupGuard cleanup;
        cleanup.Track(enbPhy);
        cleanup.Track(uePhy);
        cleanup.Track(ntnModel);
        cleanup.Track(dlChannel);

        bool visibleAtPhaseA = false;
        bool sibValidAfterPhaseA = true;
        bool isSibValidAfterPhaseA = true;
        size_t beaconCountAfterPhaseA = 0;

        bool sibValidAfterPhaseB = false;
        bool isSibValidAfterPhaseB = false;
        size_t beaconCountAfterPhaseB = 0;
        Time cachedEpochAfterPhaseB = Seconds(0);
        double rsrpAfterPhaseB = 0.0;

        bool isSibValidAfterPhaseC = true;
        size_t beaconCountAfterPhaseC = 0;
        Time cachedEpochAfterPhaseC = Seconds(0);

        // Phase A: Satellite is directly overhead (visible), but RX power is -190 dBm.
        // Send 5 NPBCH/SIB31-NB beacons; error model must reject all 5 (0% success).
        for (uint32_t k = 0; k < 5; ++k)
        {
            Simulator::Schedule(MilliSeconds(10 + 25 * k),
                                &NbIotEnbPhy::SendBroadcastBeacon,
                                enbPhy);
        }
        Simulator::Schedule(MilliSeconds(140), [&]() {
            visibleAtPhaseA = uePhy->IsSatelliteVisible();
            sibValidAfterPhaseA = uePhy->GetCachedSib31().valid;
            isSibValidAfterPhaseA = uePhy->IsSib31Valid();
            beaconCountAfterPhaseA = beaconObs.events.size();
        });

        // Phase B: Restore strong signal (-95 dBm, SNR = +19.45 dB) -> SIB31-NB must decode.
        Simulator::Schedule(MilliSeconds(150),
                            &MatrixPropagationLossModel::SetDefaultLoss,
                            lossModel,
                            txPowerDbm - strongRxDbm);
        Simulator::Schedule(MilliSeconds(160), &NbIotEnbPhy::SendBroadcastBeacon, enbPhy);
        Simulator::Schedule(MilliSeconds(200), [&]() {
            sibValidAfterPhaseB = uePhy->GetCachedSib31().valid;
            isSibValidAfterPhaseB = uePhy->IsSib31Valid();
            beaconCountAfterPhaseB = beaconObs.events.size();
            cachedEpochAfterPhaseB = uePhy->GetCachedSib31().epochTime;
            rsrpAfterPhaseB = uePhy->GetLastRsrpDbm();
        });

        // Phase C: Drop signal back to -190 dBm and send 3 beacons past UlSyncValidityDuration
        // (2.0 s); failed beacons must not renew the cached SIB31 epoch.
        Simulator::Schedule(MilliSeconds(250),
                            &MatrixPropagationLossModel::SetDefaultLoss,
                            lossModel,
                            txPowerDbm - weakRxDbm);
        Simulator::Schedule(MilliSeconds(500), &NbIotEnbPhy::SendBroadcastBeacon, enbPhy);
        Simulator::Schedule(MilliSeconds(1500), &NbIotEnbPhy::SendBroadcastBeacon, enbPhy);
        Simulator::Schedule(MilliSeconds(2300), &NbIotEnbPhy::SendBroadcastBeacon, enbPhy);
        Simulator::Schedule(MilliSeconds(2400), [&]() {
            isSibValidAfterPhaseC = uePhy->IsSib31Valid();
            beaconCountAfterPhaseC = beaconObs.events.size();
            cachedEpochAfterPhaseC = uePhy->GetCachedSib31().epochTime;
        });

        Simulator::Stop(MilliSeconds(2500));
        Simulator::Run();

        // Phase A assertions: visible satellite at -190 dBm must NOT decode SIB31-NB.
        NS_TEST_EXPECT_MSG_EQ(visibleAtPhaseA,
                              true,
                              "Overhead LEO satellite must remain visible during -190 dBm test");
        NS_TEST_EXPECT_MSG_EQ(sibValidAfterPhaseA,
                              false,
                              "SIB31-NB must not be cached when NPBCH is received at -190 dBm");
        NS_TEST_EXPECT_MSG_EQ(isSibValidAfterPhaseA,
                              false,
                              "IsSib31Valid() must remain false after failed -190 dBm NPBCH");
        NS_TEST_EXPECT_MSG_EQ(beaconCountAfterPhaseA,
                              0u,
                              "BeaconRxCallback must not fire on failed -190 dBm NPBCH decodes");

        // Phase B assertions: strong signal must decode SIB31-NB and report per-RE NRSRP.
        NS_TEST_ASSERT_MSG_EQ(beaconCountAfterPhaseB,
                              1u,
                              "Strong (-95 dBm) NPBCH/SIB31-NB beacon must decode cleanly");
        NS_TEST_EXPECT_MSG_EQ(sibValidAfterPhaseB,
                              true,
                              "Valid SIB31-NB must be cached after strong NPBCH decode");
        NS_TEST_EXPECT_MSG_EQ(isSibValidAfterPhaseB,
                              true,
                              "IsSib31Valid() must be true immediately after strong NPBCH decode");
        NS_TEST_EXPECT_MSG_EQ_TOL(rsrpAfterPhaseB,
                                  strongRxDbm - reOffsetDb,
                                  0.02,
                                  "NTN serving NRSRP must equal per-RE power (-95 - 10.79 dBm)");
        if (!beaconObs.events.empty())
        {
            NS_TEST_EXPECT_MSG_EQ(beaconObs.events[0].sib31.valid,
                                  false,
                                  "Per 3GPP TS 36.211 Sec. 10.2.4 / TS 36.331, NPBCH "
                                  "BeaconRxCallback carries MIB-NB/NRSRP only; SIB31-NB is "
                                  "delivered on NPDSCH");
            NS_TEST_EXPECT_MSG_EQ_TOL(beaconObs.events[0].rsrpDbm,
                                      strongRxDbm - reOffsetDb,
                                      0.02,
                                      "NTN BeaconRxCallback NRSRP must equal per-RE power");
        }

        // Phase C assertions: subsequent -190 dBm beacons must not refresh cached SIB31 epoch.
        NS_TEST_EXPECT_MSG_EQ(beaconCountAfterPhaseC,
                              1u,
                              "Subsequent -190 dBm beacons must not fire BeaconRxCallback");
        NS_TEST_EXPECT_MSG_EQ(cachedEpochAfterPhaseC,
                              cachedEpochAfterPhaseB,
                              "Failed -190 dBm NPBCH beacons must not overwrite cached SIB31 epoch");
        NS_TEST_EXPECT_MSG_EQ(isSibValidAfterPhaseC,
                              false,
                              "Cached SIB31 must expire once subsequent NPBCH decodes fail");
    }

    /**
     * @brief Verify NbIotUePhy invokes NbIotErrorModel on NPBCH across the full SINR waterfall:
     * +10 dB (100% decode), -4.6 dB (50% BLER midpoint), -15 dB (0% decode), inter-cell
     * co-channel interference at strong (-80 dBm) signal power (0% decode), and repetition
     * combining (R=1 fails vs R=64 succeeds at -12 dB SNR).
     */
    void VerifyNpbchSinrWaterfallInterferenceAndRepetitions()
    {
        BeaconRxObserver beaconObs;

        constexpr double dlFreqHz = 925.0e6;
        constexpr double txPowerDbm = 43.0;
        constexpr double ueNfDb = 7.0;
        const double noise180kDbm =
            NB_IOT_THERMAL_NOISE_DBM_HZ + ueNfDb + 10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double reOffsetDb =
            10.0 * std::log10(static_cast<double>(NB_IOT_NUM_SUBCARRIERS_15KHZ));

        auto enb1Node = CreateObject<Node>();
        auto enb2Node = CreateObject<Node>();
        auto ueNode = CreateObject<Node>();
        auto enb1Mob = CreateObject<ConstantPositionMobilityModel>();
        auto enb2Mob = CreateObject<ConstantPositionMobilityModel>();
        auto ueMob = CreateObject<ConstantPositionMobilityModel>();
        enb1Mob->SetPosition(Vector(0.0, 0.0, 0.0));
        enb2Mob->SetPosition(Vector(600.0, 0.0, 0.0));
        ueMob->SetPosition(Vector(300.0, 0.0, 0.0));
        enb1Node->AggregateObject(enb1Mob);
        enb2Node->AggregateObject(enb2Mob);
        ueNode->AggregateObject(ueMob);

        auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
        auto delayModel = CreateObject<ConstantSpeedPropagationDelayModel>();
        auto lossModel = CreateObject<MatrixPropagationLossModel>();
        dlChannel->SetPropagationDelayModel(delayModel);
        dlChannel->AddPropagationLossModel(lossModel);

        auto enb1Phy = CreateObject<NbIotEnbPhy>();
        enb1Phy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
        enb1Phy->SetCellId(1);
        enb1Phy->SetDlCenterFrequencyHz(dlFreqHz);
        enb1Phy->SetTxPowerDbm(txPowerDbm);
        enb1Phy->SetMobility(enb1Mob);
        enb1Phy->SetTxChannel(dlChannel);

        auto enb2Phy = CreateObject<NbIotEnbPhy>();
        enb2Phy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
        enb2Phy->SetCellId(2);
        enb2Phy->SetDlCenterFrequencyHz(dlFreqHz);
        enb2Phy->SetTxPowerDbm(txPowerDbm);
        enb2Phy->SetMobility(enb2Mob);
        enb2Phy->SetTxChannel(dlChannel);

        auto uePhy = CreateObject<NbIotUePhy>();
        uePhy->SetCellId(1);
        uePhy->SetImsi(1);
        uePhy->SetDlCenterFrequencyHz(dlFreqHz);
        uePhy->SetNoiseFigureDb(ueNfDb);
        uePhy->SetMobility(ueMob);
        uePhy->SetChannel(dlChannel);
        uePhy->GetErrorModel()->AssignStreams(971);
        uePhy->SetBeaconRxCallback(MakeCallback(&BeaconRxObserver::OnBeaconRx, &beaconObs));
        uePhy->StartOperation();

        SimulatorCleanupGuard cleanup;
        cleanup.Track(enb1Phy);
        cleanup.Track(enb2Phy);
        cleanup.Track(uePhy);
        cleanup.Track(dlChannel);

        auto sendNpbch = [&](Ptr<NbIotEnbPhy> srcEnb, uint16_t cellId, uint16_t repetitions) {
            auto params = Create<NbIotSpectrumSignalParameters>();
            params->cellId = cellId;
            params->rnti = 0;
            params->channelType = NbIotChannelType::NPBCH;
            params->scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
            params->startTone = 0;
            params->numTones = NB_IOT_NUM_SUBCARRIERS_15KHZ;
            params->repetitions = repetitions;
            params->duration = MilliSeconds(1);
            params->txPhy = srcEnb;
            params->txAntenna = DynamicCast<AntennaModel>(srcEnb->GetAntenna());
            params->psd = NbIotSpectrumValueHelper::CreateTxPowerSpectralDensity(
                dlFreqHz,
                NbIotSubcarrierSpacing::SCS_15_KHZ,
                txPowerDbm,
                0,
                NB_IOT_NUM_SUBCARRIERS_15KHZ);
            dlChannel->StartTx(params);
        };

        auto sendNeighborInterferer = [&]() {
            auto params = Create<NbIotSpectrumSignalParameters>();
            params->cellId = 2;
            params->rnti = 2001; // Non-serving unicast filtered at UE, creates co-channel ICI
            params->channelType = NbIotChannelType::NPDSCH;
            params->scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
            params->startTone = 0;
            params->numTones = NB_IOT_NUM_SUBCARRIERS_15KHZ;
            params->repetitions = 1;
            params->duration = MilliSeconds(3);
            params->txPhy = enb2Phy;
            params->txAntenna = DynamicCast<AntennaModel>(enb2Phy->GetAntenna());
            params->psd = NbIotSpectrumValueHelper::CreateTxPowerSpectralDensity(
                dlFreqHz,
                NbIotSubcarrierSpacing::SCS_15_KHZ,
                txPowerDbm,
                0,
                NB_IOT_NUM_SUBCARRIERS_15KHZ);
            dlChannel->StartTx(params);
        };

        size_t countAfterHighSnr = 0;
        size_t countAfterMidSnr = 0;
        size_t countAfterLowSnr = 0;
        size_t countAfterInterf = 0;
        size_t countAfterRep1 = 0;
        size_t countAfterRep64 = 0;
        double rsrpAfterRep64 = 0.0;

        uint64_t tMs = 10;

        // Stage 1: High SNR (+10.0 dB, R=1, 20 trials) -> BLER ~ 0 -> 20/20 decode.
        const double highSnrLossDb = txPowerDbm - (noise180kDbm + 10.0);
        Simulator::Schedule(MilliSeconds(tMs - 2), [&]() {
            lossModel->SetLoss(enb1Mob, ueMob, highSnrLossDb, true);
        });
        for (uint32_t i = 0; i < 20; ++i)
        {
            Simulator::Schedule(MilliSeconds(tMs), [&, sendNpbch]() { sendNpbch(enb1Phy, 1, 1); });
            tMs += 5;
        }
        Simulator::Schedule(MilliSeconds(tMs), [&]() { countAfterHighSnr = beaconObs.events.size(); });
        tMs += 10;

        // Stage 2: 50%-BLER midpoint (-4.6 dB, R=1, 60 trials) -> ~30/60 decode.
        // Rules out both 0%-BLER bypass (60/60) and any fixed power threshold (0/60 or 60/60).
        const double midSnrLossDb = txPowerDbm - (noise180kDbm - 4.6);
        Simulator::Schedule(MilliSeconds(tMs - 2), [&]() {
            lossModel->SetLoss(enb1Mob, ueMob, midSnrLossDb, true);
        });
        for (uint32_t i = 0; i < 60; ++i)
        {
            Simulator::Schedule(MilliSeconds(tMs), [&, sendNpbch]() { sendNpbch(enb1Phy, 1, 1); });
            tMs += 5;
        }
        Simulator::Schedule(MilliSeconds(tMs), [&]() { countAfterMidSnr = beaconObs.events.size(); });
        tMs += 10;

        // Stage 3: Low SNR (-15.0 dB, R=1, 20 trials) -> BLER ~ 1.0 -> 0/20 decode.
        const double lowSnrLossDb = txPowerDbm - (noise180kDbm - 15.0);
        Simulator::Schedule(MilliSeconds(tMs - 2), [&]() {
            lossModel->SetLoss(enb1Mob, ueMob, lowSnrLossDb, true);
        });
        for (uint32_t i = 0; i < 20; ++i)
        {
            Simulator::Schedule(MilliSeconds(tMs), [&, sendNpbch]() { sendNpbch(enb1Phy, 1, 1); });
            tMs += 5;
        }
        Simulator::Schedule(MilliSeconds(tMs), [&]() { countAfterLowSnr = beaconObs.events.size(); });
        tMs += 10;

        // Stage 4: Strong serving signal (-80 dBm) overlapped by -40 dBm neighbor cell 2
        // (SINR = -40 dB, 5 trials) -> BLER = 1.0 -> 0/5 decode.
        Simulator::Schedule(MilliSeconds(tMs - 2), [&]() {
            lossModel->SetLoss(enb1Mob, ueMob, txPowerDbm - (-80.0), true);
            lossModel->SetLoss(enb2Mob, ueMob, txPowerDbm - (-40.0), true);
        });
        for (uint32_t i = 0; i < 5; ++i)
        {
            Simulator::Schedule(MilliSeconds(tMs), sendNeighborInterferer);
            Simulator::Schedule(MilliSeconds(tMs + 1),
                                [&, sendNpbch]() { sendNpbch(enb1Phy, 1, 1); });
            tMs += 10;
        }
        Simulator::Schedule(MilliSeconds(tMs), [&]() { countAfterInterf = beaconObs.events.size(); });
        tMs += 10;

        // Stage 5: Repetition combining at -12.0 dB single-rep SNR (rxPower180k = -126.45 dBm):
        // R=1 (BLER = 0.999985) -> 0/10 decode; R=64 (+16.26 dB -> +4.26 dB, BLER ~ 2e-6) -> 10/10.
        const double repStageRxDbm = noise180kDbm - 12.0;
        const double repStageLossDb = txPowerDbm - repStageRxDbm;
        Simulator::Schedule(MilliSeconds(tMs - 2), [&]() {
            lossModel->SetLoss(enb1Mob, ueMob, repStageLossDb, true);
        });
        for (uint32_t i = 0; i < 10; ++i)
        {
            Simulator::Schedule(MilliSeconds(tMs), [&, sendNpbch]() { sendNpbch(enb1Phy, 1, 1); });
            tMs += 5;
        }
        Simulator::Schedule(MilliSeconds(tMs), [&]() { countAfterRep1 = beaconObs.events.size(); });
        tMs += 10;

        for (uint32_t i = 0; i < 10; ++i)
        {
            Simulator::Schedule(MilliSeconds(tMs), [&, sendNpbch]() { sendNpbch(enb1Phy, 1, 64); });
            tMs += 5;
        }
        Simulator::Schedule(MilliSeconds(tMs), [&]() {
            countAfterRep64 = beaconObs.events.size();
            rsrpAfterRep64 = uePhy->GetLastRsrpDbm();
        });

        Simulator::Stop(MilliSeconds(tMs + 20));
        Simulator::Run();

        const size_t highSnrSuccesses = countAfterHighSnr;
        const size_t midSnrSuccesses = countAfterMidSnr - countAfterHighSnr;
        const size_t lowSnrSuccesses = countAfterLowSnr - countAfterMidSnr;
        const size_t interfSuccesses = countAfterInterf - countAfterLowSnr;
        const size_t rep1Successes = countAfterRep1 - countAfterInterf;
        const size_t rep64Successes = countAfterRep64 - countAfterRep1;

        NS_TEST_EXPECT_MSG_EQ(highSnrSuccesses,
                              20u,
                              "High-SNR (+10 dB) NPBCH must decode all 20/20 bursts");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            midSnrSuccesses,
            15u,
            "At -4.6 dB (50% NPBCH BLER midpoint), successes must be >= 15/60");
        NS_TEST_EXPECT_MSG_LT_OR_EQ(
            midSnrSuccesses,
            45u,
            "At -4.6 dB (50% NPBCH BLER midpoint), successes must be <= 45/60 "
            "(proving NbIotErrorModel stochastic BLER rather than 0% BLER bypass)");
        NS_TEST_EXPECT_MSG_EQ(lowSnrSuccesses,
                              0u,
                              "Low-SNR (-15 dB, R=1) NPBCH must decode 0/20 bursts");
        NS_TEST_EXPECT_MSG_EQ(
            interfSuccesses,
            0u,
            "NPBCH under -40 dB inter-cell SINR must decode 0/5 bursts even at -80 dBm RX power");
        NS_TEST_EXPECT_MSG_EQ(rep1Successes,
                              0u,
                              "NPBCH at -12 dB SNR with R=1 must decode 0/10 bursts");
        NS_TEST_EXPECT_MSG_EQ(rep64Successes,
                              10u,
                              "NPBCH at -12 dB SNR with R=64 repetition combining must decode "
                              "10/10 bursts");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            rsrpAfterRep64,
            repStageRxDbm - reOffsetDb,
            0.02,
            "Per-RE NRSRP must remain exact after repeated NPBCH reception");
    }

    void DoRun() override
    {
        VerifyPerReNrsrpAndCeLevelSelection();
        VerifyNtnSib31NpbchErrorModelGating();
        VerifyNpbchSinrWaterfallInterferenceAndRepetitions();
    }
};

/**
 * @ingroup nb-iot-tests
 * @brief Test suite for NB-IoT 3GPP tables, spectrum helper, and PHY error model.
 */
class NbIotTablesAndErrorTestSuite : public TestSuite
{
  public:
    NbIotTablesAndErrorTestSuite()
        : TestSuite("nb-iot-tables-and-error", Type::UNIT)
    {
        AddTestCase(new NbIotTablesAndSpectrumTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new NbIotErrorModelTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new NbIotMacTbsBudgetTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new NbIotNprachFormat2SpectrumAndSinrTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new NbIotNrsrpAndNpbchErrorModelTestCase(), TestCase::Duration::QUICK);
    }
};

static NbIotTablesAndErrorTestSuite g_nbIotTablesAndErrorTestSuite;
