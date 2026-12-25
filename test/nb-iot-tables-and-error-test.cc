/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "ns3/constant-position-mobility-model.h"
#include "ns3/nb-iot-common.h"
#include "ns3/nb-iot-error-model.h"
#include "ns3/nb-iot-helper.h"
#include "ns3/nb-iot-mac-header.h"
#include "ns3/nb-iot-mac.h"
#include "ns3/nb-iot-spectrum-signal-parameters.h"
#include "ns3/nb-iot-spectrum-value-helper.h"
#include "ns3/simulator.h"
#include "ns3/test.h"

#include <cmath>
#include <cstdint>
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
    }
};

static NbIotTablesAndErrorTestSuite g_nbIotTablesAndErrorTestSuite;
