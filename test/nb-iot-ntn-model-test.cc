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
#include "ns3/nb-iot-harq.h"
#include "ns3/nb-iot-helper.h"
#include "ns3/nb-iot-mac-header.h"
#include "ns3/nb-iot-mac.h"
#include "ns3/nb-iot-net-device.h"
#include "ns3/nb-iot-ntn-model.h"
#include "ns3/nb-iot-phy.h"
#include "ns3/nb-iot-spectrum-signal-parameters.h"
#include "ns3/nb-iot-spectrum-value-helper.h"
#include "ns3/node.h"
#include "ns3/packet.h"
#include "ns3/propagation-delay-model.h"
#include "ns3/propagation-loss-model.h"
#include "ns3/simulator.h"
#include "ns3/test.h"
#include "ns3/uinteger.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

using namespace ns3;

namespace
{

/**
 * @brief RAII guard that disposes tracked ns-3 objects and calls Simulator::Destroy() before
 * stack-allocated test observers leave scope.
 */
struct NtnTestCleanupGuard
{
    std::vector<Ptr<Object>> objects; ///< Tracked ns-3 objects to dispose on scope exit

    /**
     * @brief Register an ns-3 object for disposal before Simulator::Destroy().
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

    ~NtnTestCleanupGuard()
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
 * @brief Recorded NbIotUePhy BeaconRxCallback event.
 */
struct DlBeaconEvent
{
    uint16_t cellId{0};    ///< Source cell ID
    double rsrpDbm{0.0};   ///< Measured per-RE NRSRP in dBm
    NbIotSib31Ntn sib31{}; ///< Received SIB31-NB payload
    bool visible{false};   ///< Reported satellite visibility
};

/**
 * @brief Passive observer for NbIotUePhy NPBCH/SIB31-NB beacon notifications.
 */
struct DlBeaconObserver
{
    std::vector<DlBeaconEvent> events; ///< Chronological beacon callback events

    /**
     * @brief Record a decoded beacon callback from NbIotUePhy.
     *
     * @param cellId Source cell ID.
     * @param rsrpDbm Measured NRSRP in dBm.
     * @param sib31 Received SIB31-NB structure.
     * @param visible True if satellite is visible.
     */
    void OnBeaconRx(uint16_t cellId, double rsrpDbm, NbIotSib31Ntn sib31, bool visible)
    {
        events.push_back({cellId, rsrpDbm, sib31, visible});
    }
};

/**
 * @brief Passive observer for NbIotUePhy NPDCCH DCI reception notifications.
 */
struct DlDciObserver
{
    std::vector<NbIotDci> events; ///< Decoded DCI payloads

    /**
     * @brief Record a decoded NPDCCH DCI from NbIotUePhy.
     *
     * @param dci Decoded DCI structure.
     */
    void OnDciRx(NbIotDci dci)
    {
        events.push_back(dci);
    }
};

/**
 * @brief Passive observer for NbIotUePhy NPDSCH reception outcomes.
 */
struct DlNpdschObserver
{
    uint32_t totalCount{0};     ///< Total NPDSCH evaluation callbacks
    uint32_t successCount{0};   ///< Successful NPDSCH decodes
    double lastSinrDb{-1000.0}; ///< Combined SINR (dB) of last callback

    /**
     * @brief Record an NPDSCH reception evaluation from NbIotUePhy.
     *
     * @param harqId HARQ process ID.
     * @param ndi New Data Indicator bit.
     * @param pkt Decoded packet or nullptr on failure.
     * @param success True if TB decoded successfully.
     * @param sinrDb Combined SINR in dB.
     */
    void OnNpdschRx(uint8_t /* harqId */,
                    bool /* ndi */,
                    Ptr<Packet> /* pkt */,
                    bool success,
                    double sinrDb)
    {
        totalCount++;
        if (success)
        {
            successCount++;
        }
        lastSinrDb = sinrDb;
    }
};

/**
 * @brief Passive observer for NbIotEnbPhy NPRACH detections.
 */
struct UlNprachObserver
{
    uint32_t count{0}; ///< Total detected NPRACH preambles

    /**
     * @brief Record a detected NPRACH preamble from NbIotEnbPhy.
     *
     * @param imsi UE IMSI.
     * @param preambleId Preamble ID.
     * @param ceLevel CE level.
     * @param sinrDb Combined SINR in dB.
     * @param timingErrUs Residual timing error in us.
     */
    void OnNprachRx(uint64_t /* imsi */,
                    uint32_t /* preambleId */,
                    NbIotCoverageLevel /* ceLevel */,
                    double /* sinrDb */,
                    double /* timingErrUs */)
    {
        count++;
    }
};

/**
 * @brief Passive observer for NbIotEnbPhy NPUSCH Format 1 evaluations.
 */
struct UlNpuschF1Observer
{
    uint32_t totalCount{0};   ///< Total NPUSCH Format 1 evaluation callbacks
    uint32_t successCount{0}; ///< Successful NPUSCH Format 1 decodes

    /**
     * @brief Record an NPUSCH Format 1 reception evaluation from NbIotEnbPhy.
     *
     * @param rnti UE C-RNTI.
     * @param harqId HARQ process ID.
     * @param ndi New Data Indicator bit.
     * @param pkt Decoded packet or nullptr on failure.
     * @param success True if TB decoded successfully.
     * @param sinrDb Combined SINR in dB.
     */
    void OnNpuschF1Rx(uint16_t /* rnti */,
                      uint8_t /* harqId */,
                      bool /* ndi */,
                      Ptr<Packet> /* pkt */,
                      bool success,
                      double /* sinrDb */)
    {
        totalCount++;
        if (success)
        {
            successCount++;
        }
    }
};

/**
 * @brief Captured over-the-air DL burst metadata from SpectrumChannel TxSigParams trace.
 */
struct DlTxBurst
{
    Time txStart{Seconds(0)};                                        ///< Air TX start time
    Time txEnd{Seconds(0)};                                          ///< Air TX end time
    Time duration{Seconds(0)};                                       ///< Burst duration
    uint16_t cellId{0};                                              ///< Source cell ID
    uint16_t rnti{0};                                                ///< Broadcast or UE RNTI
    NbIotChannelType channelType{NbIotChannelType::NPDSCH};          ///< Physical channel type
    NbIotSubcarrierSpacing scs{NbIotSubcarrierSpacing::SCS_15_KHZ};  ///< Subcarrier spacing
    uint8_t startTone{0};                                            ///< Start tone index
    uint8_t numTones{0};                                             ///< Active tone count
    bool hasPsd{false};                                              ///< True if PSD is non-null
    bool sib31Valid{false};                                          ///< True if SIB31 is valid
    NbIotSib31Ntn sib31{};                                           ///< Attached SIB31 payload
};

/**
 * @brief Passive DL SpectrumChannel TxSigParams observer for channel and TDM overlap checks.
 */
struct DlTxRecorder
{
    std::vector<DlTxBurst> bursts; ///< Chronological transmitted DL bursts

    /**
     * @brief Record a transmitted DL burst from SpectrumChannel TxSigParams trace.
     *
     * @param params Transmitted spectrum signal parameters.
     */
    void OnTx(Ptr<SpectrumSignalParameters> params)
    {
        auto nb = DynamicCast<NbIotSpectrumSignalParameters>(params);
        if (!nb)
        {
            return;
        }
        const Time now = Simulator::Now();
        bursts.push_back({now,
                          now + nb->duration,
                          nb->duration,
                          nb->cellId,
                          nb->rnti,
                          nb->channelType,
                          nb->scs,
                          nb->startTone,
                          nb->numTones,
                          nb->psd != nullptr,
                          nb->sib31.valid,
                          nb->sib31});
    }

    /**
     * @brief Count pairwise temporal overlaps among DL bursts emitted by the specified cell.
     *
     * Back-to-back subframes (next.txStart >= prev.txEnd - 1 us) are not counted as overlaps.
     *
     * @param cellId Serving cell ID to inspect.
     * @return Number of overlapping burst pairs from cellId.
     */
    uint32_t CountSameCellOverlaps(uint16_t cellId) const
    {
        std::vector<DlTxBurst> cellBursts;
        for (const auto& b : bursts)
        {
            if (b.cellId == cellId)
            {
                cellBursts.push_back(b);
            }
        }
        std::sort(cellBursts.begin(),
                  cellBursts.end(),
                  [](const DlTxBurst& a, const DlTxBurst& b) {
                      if (a.txStart != b.txStart)
                      {
                          return a.txStart < b.txStart;
                      }
                      return a.txEnd < b.txEnd;
                  });

        uint32_t overlaps = 0;
        for (size_t i = 1; i < cellBursts.size(); ++i)
        {
            if (cellBursts[i].txStart + MicroSeconds(1) < cellBursts[i - 1].txEnd)
            {
                overlaps++;
            }
        }
        return overlaps;
    }
};

/**
 * @brief Recorded NbIotPhy RxTrace outcome.
 */
struct PhyRxRecord
{
    uint16_t cellId{0};                                      ///< Cell ID
    uint16_t rnti{0};                                        ///< Target or source RNTI
    NbIotChannelType channelType{NbIotChannelType::NPDSCH};  ///< Physical channel type
    double combinedSinrDb{0.0};                              ///< Effective combined SINR (dB)
    double bler{0.0};                                        ///< Computed error probability
    bool success{false};                                     ///< Decoding outcome
};

/**
 * @brief Passive observer for NbIotPhy RxTrace notifications.
 */
struct PhyRxTraceObserver
{
    std::vector<PhyRxRecord> records; ///< Chronological RxTrace records

    /**
     * @brief Record a PHY reception outcome from RxTrace.
     *
     * @param cellId Cell ID.
     * @param rnti Target or source RNTI.
     * @param ch Physical channel type.
     * @param sinrDb Effective combined SINR in dB.
     * @param bler Computed BLER.
     * @param success True if decoded successfully.
     */
    void OnRx(uint16_t cellId,
              uint16_t rnti,
              NbIotChannelType ch,
              double sinrDb,
              double bler,
              bool success)
    {
        records.push_back({cellId, rnti, ch, sinrDb, bler, success});
    }
};

/**
 * @brief Passive observer for reassembled DL SDUs delivered by NbIotUeMac.
 */
struct DlSduRxObserver
{
    uint32_t rxPackets{0}; ///< Reassembled DL SDU count
    uint32_t rxBytes{0};   ///< Cumulative reassembled DL SDU bytes

    /**
     * @brief Record a reassembled DL SDU delivered by NbIotUeMac.
     *
     * @param pkt Reassembled DL SDU packet.
     */
    void OnDlSdu(Ptr<Packet> pkt)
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
 * @ingroup nb-iot-tests
 * @brief Verify LEO Transparent vs Regenerative geometry, RTT, Doppler pre-comp, and visibility.
 */
class NbIotNtnLeoModelTestCase : public TestCase
{
  public:
    NbIotNtnLeoModelTestCase()
        : TestCase("NB-IoT NTN LEO 600 km Transparent vs Regenerative, Doppler, TA, and visibility")
    {
    }

  private:
    void DoRun() override
    {
        Ptr<Node> satNode = CreateObject<Node>();
        Ptr<Node> gwNode = CreateObject<Node>();
        Ptr<Node> ueNear = CreateObject<Node>();
        Ptr<Node> ueFar = CreateObject<Node>();

        // LEO 600 km at equatorial ascending node (lon 0 deg, argOfLat 0 deg -> directly over 0,0)
        auto satMob = NbIotHelper::InstallLeoSatelliteMobility(satNode, 600.0, 53.0, 0.0, 0.0);
        // Gateway near sub-satellite point (0 deg N, 0 deg E)
        auto gwMob = NbIotHelper::InstallGroundGeocentricMobility(gwNode, 0.0, 0.0, 0.0);
        // UE at ~4 deg offset (~445 km ground distance -> ~50 deg elevation, visible & moving Doppler)
        auto ueNearMob = NbIotHelper::InstallGroundGeocentricMobility(ueNear, 3.0, 3.0, 0.0);
        // UE on opposite hemisphere (45 deg N, 90 deg E -> below horizon, not visible)
        auto ueFarMob = NbIotHelper::InstallGroundGeocentricMobility(ueFar, 45.0, 90.0, 0.0);

        // 1. Regenerative mode
        Ptr<NbIotNtnModel> regen = CreateObject<NbIotNtnModel>();
        regen->SetPayloadMode(NbIotNtnPayloadMode::NTN_REGENERATIVE);
        regen->SetOrbitType(NbIotNtnOrbitType::LEO);
        regen->SetSatelliteMobility(satMob);
        regen->SetCarrierFrequencyHz(2.0e9);
        regen->SetAttribute("GnssPositionErrorStdM", DoubleValue(0.0));
        regen->SetAttribute("OscillatorDriftPpm", DoubleValue(0.0));
        regen->SetGnssPreCompensationEnabled(true);

        auto mRegen = regen->ComputeLinkMetrics(ueNearMob);
        NS_TEST_ASSERT_MSG_EQ(mRegen.visible, true, "Near UE must be visible to LEO satellite");
        NS_TEST_ASSERT_MSG_GT(mRegen.serviceElevationDeg, 30.0, "Near UE elevation > 30 deg");
        NS_TEST_ASSERT_MSG_EQ(mRegen.feederOneWayDelay,
                              Seconds(0),
                              "Regenerative mode must have zero feeder delay");
        NS_TEST_ASSERT_MSG_GT(std::abs(mRegen.serviceDopplerHz),
                              5000.0,
                              "LEO 600 km off-nadir UE must observe significant Doppler (> 5 kHz)");
        NS_TEST_ASSERT_MSG_LT(std::abs(mRegen.residualCfoHz),
                              1.0,
                              "Ideal GNSS+fresh ephemeris pre-comp must cancel LEO Doppler");
        NS_TEST_ASSERT_MSG_LT(mRegen.residualTimingErrorUs,
                              1.0,
                              "Ideal GNSS+fresh ephemeris TA must have < 1 us residual error");

        // Check visibility failure for far UE
        auto mFar = regen->ComputeLinkMetrics(ueFarMob);
        NS_TEST_ASSERT_MSG_EQ(mFar.visible, false, "Far hemisphere UE must not be visible");
        NS_TEST_ASSERT_MSG_LT(mFar.serviceElevationDeg, 0.0, "Far UE must be below horizon");

        // Check disabling GNSS pre-compensation exposes full LEO Doppler and TA error
        regen->SetGnssPreCompensationEnabled(false);
        auto mNoComp = regen->ComputeLinkMetrics(ueNearMob);
        NS_TEST_ASSERT_MSG_EQ_TOL(std::abs(mNoComp.residualCfoHz),
                                  std::abs(mNoComp.serviceDopplerHz),
                                  1e-3,
                                  "Without GNSS pre-comp, full Doppler remains as CFO");
        NS_TEST_ASSERT_MSG_GT(mNoComp.residualTimingErrorUs,
                              3000.0,
                              "Without GNSS pre-comp, full RTT TA error remains");

        // 2. Transparent mode (Feeder + Service link)
        Ptr<NbIotNtnModel> transp = CreateObject<NbIotNtnModel>();
        transp->SetPayloadMode(NbIotNtnPayloadMode::NTN_TRANSPARENT);
        transp->SetOrbitType(NbIotNtnOrbitType::LEO);
        transp->SetSatelliteMobility(satMob);
        transp->SetGatewayMobility(gwMob);
        transp->SetCarrierFrequencyHz(2.0e9);
        transp->SetAttribute("GnssPositionErrorStdM", DoubleValue(0.0));
        transp->SetAttribute("OscillatorDriftPpm", DoubleValue(0.0));

        auto mTransp = transp->ComputeLinkMetrics(ueNearMob);
        NS_TEST_ASSERT_MSG_EQ(mTransp.visible, true, "Transparent link must be visible");
        // Feeder at 600 km nadir -> ~2.0 ms one-way
        NS_TEST_ASSERT_MSG_EQ_TOL(mTransp.feederOneWayDelay.GetMilliSeconds(),
                                  2.0,
                                  0.2,
                                  "LEO 600 km nadir feeder delay must be ~2 ms");
        NS_TEST_ASSERT_MSG_GT(mTransp.totalRtt,
                              mRegen.totalRtt,
                              "Transparent RTT must exceed Regenerative RTT by 2x feeder delay");

        // SIB31 common TA must equal 2 * feeder delay in Transparent, 0 in Regenerative
        auto sibRegen = regen->GenerateSib31(ueNearMob);
        auto sibTransp = transp->GenerateSib31(ueNearMob);
        NS_TEST_ASSERT_MSG_EQ_TOL(sibRegen.commonTaMs,
                                  0.0,
                                  1e-6,
                                  "Regenerative SIB31 common TA must be 0");
        NS_TEST_ASSERT_MSG_EQ_TOL(sibTransp.commonTaMs,
                                  mTransp.feederOneWayDelay.GetSeconds() * 2000.0,
                                  1e-3,
                                  "Transparent SIB31 common TA must equal 2 * feeder delay");

        // 3. Stale ephemeris test: capture SIB31 at t=0, advance simulation to t=30 s
        NbIotSib31Ntn staleSib = transp->GenerateSib31(ueNearMob);
        Simulator::Stop(Seconds(30.0));
        Simulator::Run();
        auto mStale = transp->ComputeLinkMetrics(ueNearMob, &staleSib);
        auto mFresh = transp->ComputeLinkMetrics(ueNearMob, nullptr);
        NS_TEST_ASSERT_MSG_GT(mStale.residualTimingErrorUs,
                              mFresh.residualTimingErrorUs + 0.5,
                              "30 s stale LEO ephemeris must increase residual TA error");

        Simulator::Destroy();
    }
};

/**
 * @ingroup nb-iot-tests
 * @brief Verify GEO 35,786 km Transparent (~480 ms RTT) vs Regenerative (~240 ms RTT) & K_offset.
 */
class NbIotNtnGeoModelTestCase : public TestCase
{
  public:
    NbIotNtnGeoModelTestCase()
        : TestCase("NB-IoT NTN GEO 35786 km RTT, Transparent vs Regenerative, and K_offset")
    {
    }

  private:
    void DoRun() override
    {
        Ptr<Node> satNode = CreateObject<Node>();
        Ptr<Node> gwNode = CreateObject<Node>();
        Ptr<Node> ueNode = CreateObject<Node>();

        auto satMob = NbIotHelper::InstallGeoSatelliteMobility(satNode, 128.0, 35786.0);
        auto gwMob = NbIotHelper::InstallGroundGeocentricMobility(gwNode, 37.5, 127.0, 0.0);
        auto ueMob = NbIotHelper::InstallGroundGeocentricMobility(ueNode, 35.1, 129.0, 0.0);

        Ptr<NbIotNtnModel> geoRegen = CreateObject<NbIotNtnModel>();
        geoRegen->SetPayloadMode(NbIotNtnPayloadMode::NTN_REGENERATIVE);
        geoRegen->SetOrbitType(NbIotNtnOrbitType::GEO);
        geoRegen->SetSatelliteMobility(satMob);

        Ptr<NbIotNtnModel> geoTransp = CreateObject<NbIotNtnModel>();
        geoTransp->SetPayloadMode(NbIotNtnPayloadMode::NTN_TRANSPARENT);
        geoTransp->SetOrbitType(NbIotNtnOrbitType::GEO);
        geoTransp->SetSatelliteMobility(satMob);
        geoTransp->SetGatewayMobility(gwMob);

        auto mRegen = geoRegen->ComputeLinkMetrics(ueMob);
        auto mTransp = geoTransp->ComputeLinkMetrics(ueMob);

        NS_TEST_ASSERT_MSG_EQ(mRegen.visible, true, "Korea UE must see GEO sat at 128E");
        NS_TEST_ASSERT_MSG_EQ(mTransp.visible, true, "Korea GW+UE must see GEO sat at 128E");
        // GEO at ~46 deg elevation -> slant ~37,300 km -> one-way ~124.5 ms -> Regen RTT ~249 ms,
        // Transp RTT ~500 ms
        NS_TEST_ASSERT_MSG_GT(mRegen.totalRtt.GetMilliSeconds(), 235, "GEO Regen RTT > 235 ms");
        NS_TEST_ASSERT_MSG_LT(mRegen.totalRtt.GetMilliSeconds(), 280, "GEO Regen RTT < 280 ms");
        NS_TEST_ASSERT_MSG_GT(mTransp.totalRtt.GetMilliSeconds(), 475, "GEO Transp RTT > 475 ms");
        NS_TEST_ASSERT_MSG_LT(mTransp.totalRtt.GetMilliSeconds(), 560, "GEO Transp RTT < 560 ms");

        uint32_t kRegen = geoRegen->ComputeRecommendedKOffsetMs(ueMob);
        uint32_t kTransp = geoTransp->ComputeRecommendedKOffsetMs(ueMob);
        NS_TEST_ASSERT_MSG_GT(kTransp, kRegen + 200, "GEO Transp K_offset must exceed Regen by >200 ms");

        Simulator::Destroy();
    }
};

/**
 * @ingroup nb-iot-tests
 * @brief Verify 3GPP TR 36.763 Sec. 6.2.1 separation between DL closed-loop AFC and UL GNSS
 * open-loop pre-compensation across both NbIotNtnModel and NbIotUePhy/NbIotEnbPhy.
 */
class NbIotNtnDlAfcTestCase : public TestCase
{
  public:
    NbIotNtnDlAfcTestCase()
        : TestCase("NB-IoT NTN DL closed-loop AFC residual vs UL GNSS open-loop pre-compensation")
    {
    }

  private:
    /**
     * @brief Verify DL residual CFO uses closed-loop AFC (not uncompensated ~45 kHz LEO Doppler)
     * when GnssPreCompensationEnabled is false, while UL still exposes full Doppler and TA error.
     */
    void VerifyGnssDisabledDlVsUl()
    {
        NtnTestCleanupGuard cleanup;

        constexpr double dlFreqHz = 2170.0e6;
        constexpr double ulFreqHz = 1980.0e6;
        const double dlCpUs = NbIotSpec::GetDataCpDurationUs(NbIotSubcarrierSpacing::SCS_15_KHZ);

        Ptr<Node> satNode = CreateObject<Node>();
        Ptr<Node> gwNode = CreateObject<Node>();
        Ptr<Node> ueNode = CreateObject<Node>();

        // LEO 600 km satellite moving NE over (0, 0); UE at (8 deg N, 6 deg E) lies along the
        // satellite velocity vector (~22 deg elevation, ~46 kHz DL Doppler at 2.17 GHz).
        auto satMob = NbIotHelper::InstallLeoSatelliteMobility(satNode, 600.0, 53.0, 0.0, 0.0);
        auto gwMob = NbIotHelper::InstallGroundGeocentricMobility(gwNode, 0.0, 0.0, 0.0);
        auto ueMob = NbIotHelper::InstallGroundGeocentricMobility(ueNode, 8.0, 6.0, 0.0);

        Ptr<NbIotNtnModel> regen = CreateObject<NbIotNtnModel>();
        regen->SetPayloadMode(NbIotNtnPayloadMode::NTN_REGENERATIVE);
        regen->SetOrbitType(NbIotNtnOrbitType::LEO);
        regen->SetSatelliteMobility(satMob);
        regen->SetCarrierFrequencyHz(dlFreqHz);
        regen->SetMinElevationDeg(10.0);
        regen->SetGnssPreCompensationEnabled(false);
        regen->SetAttribute("GnssPositionErrorStdM", DoubleValue(10.0));
        regen->SetAttribute("OscillatorDriftPpm", DoubleValue(0.05));
        regen->AssignStreams(501);
        cleanup.Track(regen);

        constexpr uint32_t numSamples = 64;
        double dlSumSqCfo = 0.0;
        double dlMaxAbsCfo = 0.0;
        double dlMaxTaErrUs = 0.0;
        double dlServiceDopplerHz = 0.0;

        double ulMinAbsCfo = 1e9;
        double ulMinTaErrUs = 1e9;
        double ulServiceDopplerHz = 0.0;

        for (uint32_t i = 0; i < numSamples; ++i)
        {
            auto mDl = regen->ComputeLinkMetrics(ueMob, nullptr, false, dlFreqHz);
            NS_TEST_ASSERT_MSG_EQ(mDl.visible,
                                  true,
                                  "UE at (8N, 6E) must be visible to LEO 600 km satellite");
            dlServiceDopplerHz = mDl.serviceDopplerHz;
            dlSumSqCfo += mDl.residualCfoHz * mDl.residualCfoHz;
            dlMaxAbsCfo = std::max(dlMaxAbsCfo, std::abs(mDl.residualCfoHz));
            dlMaxTaErrUs = std::max(dlMaxTaErrUs, mDl.residualTimingErrorUs);

            auto mUl = regen->ComputeLinkMetrics(ueMob, nullptr, true, ulFreqHz);
            NS_TEST_ASSERT_MSG_EQ(mUl.visible,
                                  true,
                                  "UL UE at (8N, 6E) must be visible to LEO 600 km satellite");
            ulServiceDopplerHz = mUl.serviceDopplerHz;
            ulMinAbsCfo = std::min(ulMinAbsCfo, std::abs(mUl.residualCfoHz));
            ulMinTaErrUs = std::min(ulMinTaErrUs, mUl.residualTimingErrorUs);
        }

        const double dlRmsCfoHz = std::sqrt(dlSumSqCfo / static_cast<double>(numSamples));

        NS_TEST_EXPECT_MSG_GT(std::abs(dlServiceDopplerHz),
                              35000.0,
                              "Geometry must produce large (~45 kHz) true LEO DL service Doppler");
        NS_TEST_EXPECT_MSG_GT(std::abs(ulServiceDopplerHz),
                              30000.0,
                              "Geometry must produce large (~42 kHz) true LEO UL service Doppler");
        NS_TEST_EXPECT_MSG_LT(dlMaxAbsCfo,
                              1000.0,
                              "DL closed-loop AFC (TR 36.763 Sec. 6.2.1) must track LEO Doppler "
                              "even when UL GnssPreCompensationEnabled is false");
        NS_TEST_EXPECT_MSG_LT(dlRmsCfoHz,
                              500.0,
                              "DL AFC residual RMS CFO must stay well below 15 kHz SCS");
        NS_TEST_EXPECT_MSG_GT(dlRmsCfoHz,
                              1.0,
                              "DL must model a non-zero AFC/oscillator residual when "
                              "OscillatorDriftPpm > 0");
        NS_TEST_EXPECT_MSG_LT(dlMaxTaErrUs,
                              dlCpUs,
                              "UL open-loop RTT timing advance error must not be applied to DL");
        NS_TEST_EXPECT_MSG_GT(ulMinAbsCfo,
                              30000.0,
                              "UL with GnssPreCompensationEnabled=false must still expose full "
                              "LEO Doppler");
        NS_TEST_EXPECT_MSG_GT(ulMinTaErrUs,
                              4000.0,
                              "UL with GnssPreCompensationEnabled=false must still expose full "
                              "RTT timing advance error");

        // Verify Transparent mode DL with GnssPreCompensationEnabled=false as well.
        Ptr<NbIotNtnModel> transp = CreateObject<NbIotNtnModel>();
        transp->SetPayloadMode(NbIotNtnPayloadMode::NTN_TRANSPARENT);
        transp->SetOrbitType(NbIotNtnOrbitType::LEO);
        transp->SetSatelliteMobility(satMob);
        transp->SetGatewayMobility(gwMob);
        transp->SetCarrierFrequencyHz(dlFreqHz);
        transp->SetMinElevationDeg(10.0);
        transp->SetGnssPreCompensationEnabled(false);
        transp->SetAttribute("OscillatorDriftPpm", DoubleValue(0.05));
        transp->AssignStreams(502);
        cleanup.Track(transp);

        double transpDlSumSqCfo = 0.0;
        double transpDlMaxAbsCfo = 0.0;
        double transpDlMaxTaErrUs = 0.0;
        for (uint32_t i = 0; i < 32; ++i)
        {
            auto mTranspDl = transp->ComputeLinkMetrics(ueMob, nullptr, false, dlFreqHz);
            NS_TEST_ASSERT_MSG_EQ(mTranspDl.visible,
                                  true,
                                  "Transparent LEO DL link must be visible");
            NS_TEST_EXPECT_MSG_GT(mTranspDl.feederOneWayDelay,
                                  Seconds(0),
                                  "Transparent mode must include feeder one-way delay");
            NS_TEST_EXPECT_MSG_GT(std::abs(mTranspDl.serviceDopplerHz),
                                  35000.0,
                                  "Transparent LEO DL true service Doppler must remain ~45 kHz");
            transpDlSumSqCfo += mTranspDl.residualCfoHz * mTranspDl.residualCfoHz;
            transpDlMaxAbsCfo = std::max(transpDlMaxAbsCfo, std::abs(mTranspDl.residualCfoHz));
            transpDlMaxTaErrUs = std::max(transpDlMaxTaErrUs, mTranspDl.residualTimingErrorUs);
        }
        const double transpDlRmsCfoHz = std::sqrt(transpDlSumSqCfo / 32.0);
        NS_TEST_EXPECT_MSG_LT(transpDlMaxAbsCfo,
                              1000.0,
                              "Transparent DL AFC must track LEO Doppler when GNSS pre-comp is "
                              "disabled");
        NS_TEST_EXPECT_MSG_LT(transpDlRmsCfoHz,
                              500.0,
                              "Transparent DL AFC residual RMS must remain small");
        NS_TEST_EXPECT_MSG_GT(transpDlRmsCfoHz,
                              1.0,
                              "Transparent DL must retain non-zero AFC/oscillator residual");
        NS_TEST_EXPECT_MSG_LT(transpDlMaxTaErrUs,
                              dlCpUs,
                              "Transparent DL must not inherit UL RTT timing advance error");
    }

    /**
     * @brief Verify DL closed-loop AFC is unaffected by large UL GNSS position errors when
     * GnssPreCompensationEnabled is true, while UL reflects the GNSS error.
     */
    void VerifyDlImmuneToUlGnssPositionError()
    {
        NtnTestCleanupGuard cleanup;

        constexpr double dlFreqHz = 2170.0e6;
        constexpr double ulFreqHz = 1980.0e6;
        const double dlCpUs = NbIotSpec::GetDataCpDurationUs(NbIotSubcarrierSpacing::SCS_15_KHZ);

        Ptr<Node> satNode = CreateObject<Node>();
        Ptr<Node> ueNode = CreateObject<Node>();
        auto satMob = NbIotHelper::InstallLeoSatelliteMobility(satNode, 600.0, 53.0, 0.0, 0.0);
        auto ueMob = NbIotHelper::InstallGroundGeocentricMobility(ueNode, 3.0, 3.0, 0.0);

        Ptr<NbIotNtnModel> model = CreateObject<NbIotNtnModel>();
        model->SetPayloadMode(NbIotNtnPayloadMode::NTN_REGENERATIVE);
        model->SetOrbitType(NbIotNtnOrbitType::LEO);
        model->SetSatelliteMobility(satMob);
        model->SetCarrierFrequencyHz(dlFreqHz);
        model->SetGnssPreCompensationEnabled(true);
        model->SetAttribute("GnssPositionErrorStdM", DoubleValue(50000.0));
        model->SetAttribute("OscillatorDriftPpm", DoubleValue(0.05));
        model->AssignStreams(503);
        cleanup.Track(model);

        constexpr uint32_t numSamples = 64;
        double dlSumSqCfo = 0.0;
        double dlMaxAbsCfo = 0.0;
        double dlMaxTaErrUs = 0.0;
        double ulSumSqCfo = 0.0;
        double ulSumTaErrUs = 0.0;

        for (uint32_t i = 0; i < numSamples; ++i)
        {
            auto mDl = model->ComputeLinkMetrics(ueMob, nullptr, false, dlFreqHz);
            dlSumSqCfo += mDl.residualCfoHz * mDl.residualCfoHz;
            dlMaxAbsCfo = std::max(dlMaxAbsCfo, std::abs(mDl.residualCfoHz));
            dlMaxTaErrUs = std::max(dlMaxTaErrUs, mDl.residualTimingErrorUs);

            auto mUl = model->ComputeLinkMetrics(ueMob, nullptr, true, ulFreqHz);
            ulSumSqCfo += mUl.residualCfoHz * mUl.residualCfoHz;
            ulSumTaErrUs += mUl.residualTimingErrorUs;
        }

        const double dlRmsCfoHz = std::sqrt(dlSumSqCfo / static_cast<double>(numSamples));
        const double ulRmsCfoHz = std::sqrt(ulSumSqCfo / static_cast<double>(numSamples));
        const double ulMeanTaErrUs = ulSumTaErrUs / static_cast<double>(numSamples);

        NS_TEST_EXPECT_MSG_LT(dlMaxAbsCfo,
                              1000.0,
                              "DL closed-loop AFC must not absorb 50 km UL GNSS position error");
        NS_TEST_EXPECT_MSG_LT(dlRmsCfoHz,
                              500.0,
                              "DL AFC RMS CFO must remain unaffected by UL GNSS position error");
        NS_TEST_EXPECT_MSG_LT(dlMaxTaErrUs,
                              dlCpUs,
                              "DL must not absorb UL GNSS open-loop TA error");
        NS_TEST_EXPECT_MSG_GT(ulRmsCfoHz,
                              1000.0,
                              "UL open-loop pre-comp must reflect 50 km GNSS position error");
        NS_TEST_EXPECT_MSG_GT(ulMeanTaErrUs,
                              50.0,
                              "UL open-loop TA must reflect 50 km GNSS position error");
    }

    /**
     * @brief Verify DL closed-loop AFC is unaffected by stale SIB31-NB ephemeris while UL
     * open-loop pre-compensation degrades with ephemeris age.
     */
    void VerifyDlImmuneToStaleSib31Ephemeris()
    {
        NtnTestCleanupGuard cleanup;

        constexpr double dlFreqHz = 2170.0e6;
        constexpr double ulFreqHz = 1980.0e6;
        const double dlCpUs = NbIotSpec::GetDataCpDurationUs(NbIotSubcarrierSpacing::SCS_15_KHZ);

        Ptr<Node> satNode = CreateObject<Node>();
        Ptr<Node> ueNode = CreateObject<Node>();
        // Start satellite 7.5 deg behind UE so it remains visible (~30 deg elevation) both at
        // t = 0 s and after 240 s of LEO travel (~14.9 deg along orbit).
        auto satMob = NbIotHelper::InstallLeoSatelliteMobility(satNode, 600.0, 53.0, 0.0, -7.5);
        auto ueMob = NbIotHelper::InstallGroundGeocentricMobility(ueNode, 0.0, 0.0, 0.0);

        Ptr<NbIotNtnModel> model = CreateObject<NbIotNtnModel>();
        model->SetPayloadMode(NbIotNtnPayloadMode::NTN_REGENERATIVE);
        model->SetOrbitType(NbIotNtnOrbitType::LEO);
        model->SetSatelliteMobility(satMob);
        model->SetCarrierFrequencyHz(dlFreqHz);
        model->SetMinElevationDeg(10.0);
        model->SetGnssPreCompensationEnabled(true);
        model->SetAttribute("GnssPositionErrorStdM", DoubleValue(0.0));
        model->SetAttribute("OscillatorDriftPpm", DoubleValue(0.05));
        model->AssignStreams(504);
        cleanup.Track(model);

        const NbIotSib31Ntn staleSib = model->GenerateSib31(ueMob);
        NS_TEST_ASSERT_MSG_EQ(staleSib.valid, true, "Initial SIB31 ephemeris must be valid");

        Simulator::Stop(Seconds(240.0));
        Simulator::Run();

        constexpr uint32_t numSamples = 32;
        double dlSumSqCfo = 0.0;
        double dlMaxAbsCfo = 0.0;
        double dlMaxTaErrUs = 0.0;
        double ulSumSqCfo = 0.0;
        double ulMinTaErrUs = 1e9;

        for (uint32_t i = 0; i < numSamples; ++i)
        {
            auto mDl = model->ComputeLinkMetrics(ueMob, &staleSib, false, dlFreqHz);
            NS_TEST_ASSERT_MSG_EQ(mDl.visible,
                                  true,
                                  "LEO satellite must remain visible after 240 s pass");
            dlSumSqCfo += mDl.residualCfoHz * mDl.residualCfoHz;
            dlMaxAbsCfo = std::max(dlMaxAbsCfo, std::abs(mDl.residualCfoHz));
            dlMaxTaErrUs = std::max(dlMaxTaErrUs, mDl.residualTimingErrorUs);

            auto mUl = model->ComputeLinkMetrics(ueMob, &staleSib, true, ulFreqHz);
            NS_TEST_ASSERT_MSG_EQ(mUl.visible,
                                  true,
                                  "UL LEO satellite must remain visible after 240 s pass");
            ulSumSqCfo += mUl.residualCfoHz * mUl.residualCfoHz;
            ulMinTaErrUs = std::min(ulMinTaErrUs, mUl.residualTimingErrorUs);
        }

        const double dlRmsCfoHz = std::sqrt(dlSumSqCfo / static_cast<double>(numSamples));
        const double ulRmsCfoHz = std::sqrt(ulSumSqCfo / static_cast<double>(numSamples));

        NS_TEST_EXPECT_MSG_LT(dlMaxAbsCfo,
                              1000.0,
                              "DL closed-loop AFC must not depend on 240 s stale SIB31 ephemeris");
        NS_TEST_EXPECT_MSG_LT(dlRmsCfoHz,
                              500.0,
                              "DL AFC RMS CFO must remain small with stale cached SIB31");
        NS_TEST_EXPECT_MSG_LT(dlMaxTaErrUs,
                              dlCpUs,
                              "DL must not inherit stale SIB31 UL timing drift");
        NS_TEST_EXPECT_MSG_GT(ulRmsCfoHz,
                              1000.0,
                              "UL open-loop Doppler pre-comp must degrade with 240 s stale SIB31");
        NS_TEST_EXPECT_MSG_GT(ulMinTaErrUs,
                              50.0,
                              "UL open-loop TA must drift with 240 s stale SIB31");
    }

    /**
     * @brief Verify Regenerative LEO PHY DL reception succeeds and UL fails when
     * GnssPreCompensationEnabled is false, visibility gating holds, and UL recovers once enabled.
     */
    void VerifyRegenerativeDlPassAndUlFailWithoutGnss()
    {
        DlBeaconObserver beaconObs;
        DlDciObserver dciObs;
        DlNpdschObserver npdschObs;
        DlBeaconObserver farBeaconObs;
        DlDciObserver farDciObs;
        DlNpdschObserver farNpdschObs;
        UlNprachObserver nprachObs;
        UlNpuschF1Observer npuschObs;
        NtnTestCleanupGuard cleanup;

        constexpr double dlFreqHz = 2170.0e6;
        constexpr double ulFreqHz = 1980.0e6;
        constexpr double enbTxPowerDbm = 43.0;
        constexpr double ueTxPowerDbm = 23.0;
        constexpr double targetRxPowerDbm = -95.0; // ~+19.45 dB DL SNR, ~+21.45 dB UL SNR
        constexpr uint16_t ueRnti = 101;

        Ptr<Node> satNode = CreateObject<Node>();
        Ptr<Node> ueNode = CreateObject<Node>();
        Ptr<Node> farUeNode = CreateObject<Node>();

        auto satMob = NbIotHelper::InstallLeoSatelliteMobility(satNode, 600.0, 53.0, 0.0, 0.0);
        auto ueMob = NbIotHelper::InstallGroundGeocentricMobility(ueNode, 8.0, 6.0, 0.0);
        auto farUeMob = NbIotHelper::InstallGroundGeocentricMobility(farUeNode, 45.0, 90.0, 0.0);

        Ptr<NbIotNtnModel> ntnModel = CreateObject<NbIotNtnModel>();
        ntnModel->SetPayloadMode(NbIotNtnPayloadMode::NTN_REGENERATIVE);
        ntnModel->SetOrbitType(NbIotNtnOrbitType::LEO);
        ntnModel->SetSatelliteMobility(satMob);
        ntnModel->SetCarrierFrequencyHz(dlFreqHz);
        ntnModel->SetMinElevationDeg(10.0);
        ntnModel->SetGnssPreCompensationEnabled(false);
        ntnModel->SetAttribute("GnssPositionErrorStdM", DoubleValue(10.0));
        ntnModel->SetAttribute("OscillatorDriftPpm", DoubleValue(0.05));
        ntnModel->AssignStreams(510);

        auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
        auto dlDelay = CreateObject<ConstantSpeedPropagationDelayModel>();
        auto dlLoss = CreateObject<MatrixPropagationLossModel>();
        dlLoss->SetDefaultLoss(enbTxPowerDbm - targetRxPowerDbm);
        dlChannel->SetPropagationDelayModel(dlDelay);
        dlChannel->AddPropagationLossModel(dlLoss);

        auto ulChannel = CreateObject<MultiModelSpectrumChannel>();
        auto ulDelay = CreateObject<ConstantSpeedPropagationDelayModel>();
        auto ulLoss = CreateObject<MatrixPropagationLossModel>();
        ulLoss->SetDefaultLoss(ueTxPowerDbm - targetRxPowerDbm);
        ulChannel->SetPropagationDelayModel(ulDelay);
        ulChannel->AddPropagationLossModel(ulLoss);

        Ptr<NbIotEnbPhy> enbPhy = CreateObject<NbIotEnbPhy>();
        enbPhy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
        enbPhy->SetCellId(1);
        enbPhy->SetDlCenterFrequencyHz(dlFreqHz);
        enbPhy->SetUlCenterFrequencyHz(ulFreqHz);
        enbPhy->SetTxPowerDbm(enbTxPowerDbm);
        enbPhy->SetNoiseFigureDb(5.0);
        enbPhy->SetMobility(satMob);
        enbPhy->SetNtnModel(ntnModel);
        enbPhy->SetTxChannel(dlChannel);
        enbPhy->SetChannel(ulChannel);
        enbPhy->GetErrorModel()->AssignStreams(511);
        enbPhy->SetNprachRxCallback(MakeCallback(&UlNprachObserver::OnNprachRx, &nprachObs));
        enbPhy->SetNpuschF1RxCallback(MakeCallback(&UlNpuschF1Observer::OnNpuschF1Rx, &npuschObs));

        Ptr<NbIotUePhy> uePhy = CreateObject<NbIotUePhy>();
        uePhy->SetCellId(1);
        uePhy->SetImsi(1);
        uePhy->SetRnti(ueRnti);
        uePhy->SetDlCenterFrequencyHz(dlFreqHz);
        uePhy->SetUlCenterFrequencyHz(ulFreqHz);
        uePhy->SetTxPowerDbm(ueTxPowerDbm);
        uePhy->SetNoiseFigureDb(7.0);
        uePhy->SetMobility(ueMob);
        uePhy->SetNtnModel(ntnModel);
        uePhy->SetChannel(dlChannel);
        uePhy->SetTxChannel(ulChannel);
        uePhy->GetErrorModel()->AssignStreams(512);
        uePhy->SetBeaconRxCallback(MakeCallback(&DlBeaconObserver::OnBeaconRx, &beaconObs));
        uePhy->SetDciRxCallback(MakeCallback(&DlDciObserver::OnDciRx, &dciObs));
        uePhy->SetNpdschRxCallback(MakeCallback(&DlNpdschObserver::OnNpdschRx, &npdschObs));

        Ptr<NbIotUePhy> farUePhy = CreateObject<NbIotUePhy>();
        farUePhy->SetCellId(1);
        farUePhy->SetImsi(2);
        farUePhy->SetRnti(ueRnti);
        farUePhy->SetDlCenterFrequencyHz(dlFreqHz);
        farUePhy->SetUlCenterFrequencyHz(ulFreqHz);
        farUePhy->SetTxPowerDbm(ueTxPowerDbm);
        farUePhy->SetNoiseFigureDb(7.0);
        farUePhy->SetMobility(farUeMob);
        farUePhy->SetNtnModel(ntnModel);
        farUePhy->SetChannel(dlChannel);
        farUePhy->SetTxChannel(ulChannel);
        farUePhy->GetErrorModel()->AssignStreams(513);
        farUePhy->SetBeaconRxCallback(MakeCallback(&DlBeaconObserver::OnBeaconRx, &farBeaconObs));
        farUePhy->SetDciRxCallback(MakeCallback(&DlDciObserver::OnDciRx, &farDciObs));
        farUePhy->SetNpdschRxCallback(MakeCallback(&DlNpdschObserver::OnNpdschRx, &farNpdschObs));

        cleanup.Track(enbPhy);
        cleanup.Track(uePhy);
        cleanup.Track(farUePhy);
        cleanup.Track(ntnModel);
        cleanup.Track(dlChannel);
        cleanup.Track(ulChannel);

        uePhy->StartOperation();
        farUePhy->StartOperation();
        // StartOperation schedules the single initial NPBCH/SIB31-NB beacon at t = 1 ms.
        enbPhy->StartOperation();

        NbIotDci dlDci;
        dlDci.format = NbIotDciFormat::DCI_N1;
        dlDci.rnti = ueRnti;
        dlDci.mcs = 6;
        dlDci.resourceIndex = 3;
        dlDci.numTones = NB_IOT_NUM_SUBCARRIERS_15KHZ;
        dlDci.scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
        dlDci.repetitions = 1;
        dlDci.harqProcessId = 0;
        dlDci.ndi = true;
        dlDci.tbsBits = NbIotSpec::GetDlTbsBits(dlDci.mcs, dlDci.resourceIndex);

        NbIotDci ulDciNoComp;
        ulDciNoComp.format = NbIotDciFormat::DCI_N0;
        ulDciNoComp.rnti = ueRnti;
        ulDciNoComp.mcs = 6;
        ulDciNoComp.resourceIndex = 3;
        ulDciNoComp.numTones = NB_IOT_NUM_SUBCARRIERS_15KHZ;
        ulDciNoComp.scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
        ulDciNoComp.repetitions = 1;
        ulDciNoComp.harqProcessId = 0;
        ulDciNoComp.ndi = true;
        ulDciNoComp.startSubcarrier = 0;
        ulDciNoComp.tbsBits = NbIotSpec::GetUlTbsBits(ulDciNoComp.mcs, ulDciNoComp.resourceIndex);

        NbIotDci ulDciWithComp = ulDciNoComp;
        ulDciWithComp.harqProcessId = 1;

        bool sibValidAfterBeacon = false;
        NbIotNtnLinkMetrics dlMetricsAfterBeacon{};
        NbIotNtnLinkMetrics dlMetricsAfterNpdsch{};
        bool nprachTxNoComp = false;
        bool npuschTxNoComp = false;
        uint32_t nprachBeforeComp = 0;
        uint32_t npuschTotalBeforeComp = 0;
        uint32_t npuschSuccessBeforeComp = 0;
        bool nprachTxWithComp = false;
        bool npuschTxWithComp = false;

        Simulator::Schedule(MilliSeconds(40), [&]() {
            sibValidAfterBeacon = uePhy->GetCachedSib31().valid;
            dlMetricsAfterBeacon = uePhy->GetLastNtnMetrics();
        });
        Simulator::Schedule(MilliSeconds(50), &NbIotEnbPhy::SendNpdcch, enbPhy, dlDci, 1);
        Simulator::Schedule(MilliSeconds(55),
                            &NbIotEnbPhy::SendNpdsch,
                            enbPhy,
                            dlDci,
                            Create<Packet>(32));
        Simulator::Schedule(MilliSeconds(120),
                            [&]() { dlMetricsAfterNpdsch = uePhy->GetLastNtnMetrics(); });

        // UL bursts while GnssPreCompensationEnabled is still false must fail at eNB.
        Simulator::Schedule(MilliSeconds(150), [&]() {
            nprachTxNoComp = uePhy->SendNprachPreamble(1,
                                                       NbIotCoverageLevel::CE0,
                                                       NbIotNprachFormat::NPRACH_FORMAT_0,
                                                       1,
                                                       1);
        });
        Simulator::Schedule(MilliSeconds(220), [&]() {
            npuschTxNoComp = uePhy->SendNpuschF1(ulDciNoComp, Create<Packet>(32));
        });
        Simulator::Schedule(MilliSeconds(280), [&]() {
            nprachBeforeComp = nprachObs.count;
            npuschTotalBeforeComp = npuschObs.totalCount;
            npuschSuccessBeforeComp = npuschObs.successCount;
        });

        // Re-enable UL GNSS open-loop pre-compensation; UL bursts must now decode cleanly.
        Simulator::Schedule(MilliSeconds(300),
                            &NbIotNtnModel::SetGnssPreCompensationEnabled,
                            ntnModel,
                            true);
        Simulator::Schedule(MilliSeconds(320), [&]() {
            nprachTxWithComp = uePhy->SendNprachPreamble(2,
                                                         NbIotCoverageLevel::CE0,
                                                         NbIotNprachFormat::NPRACH_FORMAT_0,
                                                         1,
                                                         2);
        });
        Simulator::Schedule(MilliSeconds(400), [&]() {
            npuschTxWithComp = uePhy->SendNpuschF1(ulDciWithComp, Create<Packet>(32));
        });

        Simulator::Stop(MilliSeconds(500));
        Simulator::Run();

        // 1. DL reception with GnssPreCompensationEnabled=false must succeed via closed-loop AFC.
        NS_TEST_EXPECT_MSG_EQ(beaconObs.events.size(),
                              1,
                              "NPBCH/SIB31-NB beacon must decode on DL despite ~46 kHz LEO "
                              "Doppler and GnssPreCompensationEnabled=false");
        if (!beaconObs.events.empty())
        {
            NS_TEST_EXPECT_MSG_EQ(beaconObs.events[0].visible,
                                  true,
                                  "Visible UE beacon callback must report visible=true");
        }
        NS_TEST_EXPECT_MSG_EQ(sibValidAfterBeacon,
                              true,
                              "UE must acquire and cache SIB31-NB on DL without GNSS pre-comp");
        NS_TEST_EXPECT_MSG_GT(std::abs(dlMetricsAfterBeacon.serviceDopplerHz),
                              35000.0,
                              "UE DL geometry must experience ~46 kHz LEO service Doppler");
        NS_TEST_EXPECT_MSG_LT(std::abs(dlMetricsAfterBeacon.residualCfoHz),
                              1000.0,
                              "UE DL EndRx must observe small DL AFC residual CFO on NPBCH");
        NS_TEST_EXPECT_MSG_EQ(dciObs.events.size(),
                              1,
                              "NPDCCH DCI must decode on DL with GnssPreCompensationEnabled=false");
        NS_TEST_EXPECT_MSG_EQ(npdschObs.totalCount,
                              1,
                              "NPDSCH burst must reach UE PHY reception evaluation");
        NS_TEST_EXPECT_MSG_EQ(npdschObs.successCount,
                              1,
                              "NPDSCH TB must decode on DL with GnssPreCompensationEnabled=false");
        NS_TEST_EXPECT_MSG_GT(npdschObs.lastSinrDb,
                              15.0,
                              "NPDSCH effective SINR must stay near +19.45 dB without -60 dB "
                              "CFO collapse");
        NS_TEST_EXPECT_MSG_LT(std::abs(dlMetricsAfterNpdsch.residualCfoHz),
                              1000.0,
                              "UE DL EndRx must observe small DL AFC residual CFO on NPDSCH");

        // 2. Below-horizon UE must still be gated out by NTN visibility check.
        NS_TEST_EXPECT_MSG_EQ(farBeaconObs.events.size(),
                              1,
                              "Below-horizon UE must receive non-visible beacon notification");
        if (!farBeaconObs.events.empty())
        {
            NS_TEST_EXPECT_MSG_EQ(farBeaconObs.events[0].visible,
                                  false,
                                  "Below-horizon UE beacon must report visible=false");
        }
        NS_TEST_EXPECT_MSG_EQ(farUePhy->IsSatelliteVisible(),
                              false,
                              "Below-horizon UE must remain invisible");
        NS_TEST_EXPECT_MSG_EQ(farUePhy->GetCachedSib31().valid,
                              false,
                              "Below-horizon UE must not cache SIB31-NB");
        NS_TEST_EXPECT_MSG_EQ(farDciObs.events.size(),
                              0,
                              "Below-horizon UE must not decode NPDCCH");
        NS_TEST_EXPECT_MSG_EQ(farNpdschObs.successCount,
                              0,
                              "Below-horizon UE must not decode NPDSCH");

        // 3. UL bursts without GNSS open-loop pre-compensation must still fail at eNB.
        NS_TEST_EXPECT_MSG_EQ(nprachTxNoComp,
                              true,
                              "Visible UE must be allowed to attempt UL NPRACH TX");
        NS_TEST_EXPECT_MSG_EQ(npuschTxNoComp,
                              true,
                              "Visible UE must be allowed to attempt UL NPUSCH_F1 TX");
        NS_TEST_EXPECT_MSG_EQ(nprachBeforeComp,
                              0,
                              "UL NPRACH must fail without GNSS open-loop TA/Doppler pre-comp");
        NS_TEST_EXPECT_MSG_EQ(npuschTotalBeforeComp,
                              1,
                              "UL NPUSCH_F1 burst must reach eNB PHY evaluation");
        NS_TEST_EXPECT_MSG_EQ(npuschSuccessBeforeComp,
                              0,
                              "UL NPUSCH_F1 must fail without GNSS open-loop TA/Doppler pre-comp");

        // 4. Re-enabling GNSS open-loop pre-compensation restores UL reception.
        NS_TEST_EXPECT_MSG_EQ(nprachTxWithComp, true, "UL NPRACH TX with GNSS pre-comp must start");
        NS_TEST_EXPECT_MSG_EQ(npuschTxWithComp,
                              true,
                              "UL NPUSCH_F1 TX with GNSS pre-comp must start");
        NS_TEST_EXPECT_MSG_EQ(nprachObs.count,
                              1,
                              "UL NPRACH must succeed once GNSS pre-compensation is enabled");
        NS_TEST_EXPECT_MSG_EQ(npuschObs.successCount,
                              1,
                              "UL NPUSCH_F1 must succeed once GNSS pre-compensation is enabled");
    }

    /**
     * @brief Verify Transparent LEO PHY DL reception succeeds with GnssPreCompensationEnabled=false
     * and that stale cached SIB31-NB does not degrade DL closed-loop AFC reception.
     */
    void VerifyTransparentAndStaleSib31DlReception()
    {
        // Phase A: Transparent LEO 600 km DL reception with GnssPreCompensationEnabled=false.
        {
            DlBeaconObserver beaconObs;
            DlDciObserver dciObs;
            DlNpdschObserver npdschObs;
            NtnTestCleanupGuard cleanup;

            constexpr double dlFreqHz = 2170.0e6;
            constexpr double enbTxPowerDbm = 43.0;
            constexpr double targetRxPowerDbm = -95.0;
            constexpr uint16_t ueRnti = 202;

            Ptr<Node> satNode = CreateObject<Node>();
            Ptr<Node> gwNode = CreateObject<Node>();
            Ptr<Node> ueNode = CreateObject<Node>();

            auto satMob = NbIotHelper::InstallLeoSatelliteMobility(satNode, 600.0, 53.0, 0.0, 0.0);
            auto gwMob = NbIotHelper::InstallGroundGeocentricMobility(gwNode, 0.0, 0.0, 0.0);
            auto ueMob = NbIotHelper::InstallGroundGeocentricMobility(ueNode, 8.0, 6.0, 0.0);

            Ptr<NbIotNtnModel> ntnModel = CreateObject<NbIotNtnModel>();
            ntnModel->SetPayloadMode(NbIotNtnPayloadMode::NTN_TRANSPARENT);
            ntnModel->SetOrbitType(NbIotNtnOrbitType::LEO);
            ntnModel->SetSatelliteMobility(satMob);
            ntnModel->SetGatewayMobility(gwMob);
            ntnModel->SetCarrierFrequencyHz(dlFreqHz);
            ntnModel->SetMinElevationDeg(10.0);
            ntnModel->SetGnssPreCompensationEnabled(false);
            ntnModel->SetAttribute("OscillatorDriftPpm", DoubleValue(0.05));
            ntnModel->AssignStreams(520);

            auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
            auto dlDelay = CreateObject<ConstantSpeedPropagationDelayModel>();
            auto dlLoss = CreateObject<MatrixPropagationLossModel>();
            dlLoss->SetDefaultLoss(enbTxPowerDbm - targetRxPowerDbm);
            dlChannel->SetPropagationDelayModel(dlDelay);
            dlChannel->AddPropagationLossModel(dlLoss);

            Ptr<NbIotEnbPhy> enbPhy = CreateObject<NbIotEnbPhy>();
            enbPhy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
            enbPhy->SetCellId(1);
            enbPhy->SetDlCenterFrequencyHz(dlFreqHz);
            enbPhy->SetTxPowerDbm(enbTxPowerDbm);
            enbPhy->SetMobility(gwMob);
            enbPhy->SetNtnModel(ntnModel);
            enbPhy->SetTxChannel(dlChannel);

            Ptr<NbIotUePhy> uePhy = CreateObject<NbIotUePhy>();
            uePhy->SetCellId(1);
            uePhy->SetImsi(1);
            uePhy->SetRnti(ueRnti);
            uePhy->SetDlCenterFrequencyHz(dlFreqHz);
            uePhy->SetNoiseFigureDb(7.0);
            uePhy->SetMobility(ueMob);
            uePhy->SetNtnModel(ntnModel);
            uePhy->SetChannel(dlChannel);
            uePhy->GetErrorModel()->AssignStreams(521);
            uePhy->SetBeaconRxCallback(MakeCallback(&DlBeaconObserver::OnBeaconRx, &beaconObs));
            uePhy->SetDciRxCallback(MakeCallback(&DlDciObserver::OnDciRx, &dciObs));
            uePhy->SetNpdschRxCallback(MakeCallback(&DlNpdschObserver::OnNpdschRx, &npdschObs));

            cleanup.Track(enbPhy);
            cleanup.Track(uePhy);
            cleanup.Track(ntnModel);
            cleanup.Track(dlChannel);

            uePhy->StartOperation();
            enbPhy->StartOperation();

            NbIotDci dlDci;
            dlDci.format = NbIotDciFormat::DCI_N1;
            dlDci.rnti = ueRnti;
            dlDci.mcs = 6;
            dlDci.resourceIndex = 3;
            dlDci.numTones = NB_IOT_NUM_SUBCARRIERS_15KHZ;
            dlDci.scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
            dlDci.repetitions = 1;
            dlDci.harqProcessId = 0;
            dlDci.ndi = true;
            dlDci.tbsBits = NbIotSpec::GetDlTbsBits(dlDci.mcs, dlDci.resourceIndex);

            Simulator::Schedule(MilliSeconds(50), &NbIotEnbPhy::SendNpdcch, enbPhy, dlDci, 1);
            Simulator::Schedule(MilliSeconds(55),
                                &NbIotEnbPhy::SendNpdsch,
                                enbPhy,
                                dlDci,
                                Create<Packet>(32));

            Simulator::Stop(MilliSeconds(150));
            Simulator::Run();

            const auto lastMetrics = uePhy->GetLastNtnMetrics();
            NS_TEST_EXPECT_MSG_EQ(beaconObs.events.size(),
                                  1,
                                  "Transparent LEO DL NPBCH must decode with GNSS pre-comp off");
            NS_TEST_EXPECT_MSG_EQ(uePhy->GetCachedSib31().valid,
                                  true,
                                  "Transparent LEO UE must cache SIB31-NB on DL");
            NS_TEST_EXPECT_MSG_EQ(dciObs.events.size(),
                                  1,
                                  "Transparent LEO DL NPDCCH must decode with GNSS pre-comp off");
            NS_TEST_EXPECT_MSG_EQ(npdschObs.successCount,
                                  1,
                                  "Transparent LEO DL NPDSCH must decode with GNSS pre-comp off");
            NS_TEST_EXPECT_MSG_GT(npdschObs.lastSinrDb,
                                  15.0,
                                  "Transparent LEO DL NPDSCH SINR must stay high via AFC");
            NS_TEST_EXPECT_MSG_GT(std::abs(lastMetrics.serviceDopplerHz),
                                  35000.0,
                                  "Transparent LEO DL geometry must preserve ~46 kHz Doppler");
            NS_TEST_EXPECT_MSG_LT(std::abs(lastMetrics.residualCfoHz),
                                  1000.0,
                                  "Transparent LEO DL residual CFO must stay within AFC residual");
        }

        // Phase B: UE holding 240 s stale cached SIB31-NB still decodes DL via closed-loop AFC.
        {
            DlBeaconObserver beaconObs;
            DlDciObserver dciObs;
            DlNpdschObserver npdschObs;
            NtnTestCleanupGuard cleanup;

            constexpr double dlFreqHz = 2170.0e6;
            constexpr double enbTxPowerDbm = 43.0;
            constexpr double targetRxPowerDbm = -95.0;
            constexpr uint16_t ueRnti = 303;

            Ptr<Node> satNode = CreateObject<Node>();
            Ptr<Node> ueNode = CreateObject<Node>();
            auto satMob = NbIotHelper::InstallLeoSatelliteMobility(satNode, 600.0, 53.0, 0.0, -7.5);
            auto ueMob = NbIotHelper::InstallGroundGeocentricMobility(ueNode, 0.0, 0.0, 0.0);

            Ptr<NbIotNtnModel> ntnModel = CreateObject<NbIotNtnModel>();
            ntnModel->SetPayloadMode(NbIotNtnPayloadMode::NTN_REGENERATIVE);
            ntnModel->SetOrbitType(NbIotNtnOrbitType::LEO);
            ntnModel->SetSatelliteMobility(satMob);
            ntnModel->SetCarrierFrequencyHz(dlFreqHz);
            ntnModel->SetMinElevationDeg(10.0);
            ntnModel->SetGnssPreCompensationEnabled(true);
            ntnModel->SetAttribute("GnssPositionErrorStdM", DoubleValue(0.0));
            ntnModel->SetAttribute("OscillatorDriftPpm", DoubleValue(0.05));
            ntnModel->SetAttribute("UlSyncValidityDuration", TimeValue(Seconds(10.0)));
            ntnModel->AssignStreams(525);

            auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
            auto dlDelay = CreateObject<ConstantSpeedPropagationDelayModel>();
            auto dlLoss = CreateObject<MatrixPropagationLossModel>();
            dlLoss->SetDefaultLoss(enbTxPowerDbm - targetRxPowerDbm);
            dlChannel->SetPropagationDelayModel(dlDelay);
            dlChannel->AddPropagationLossModel(dlLoss);

            Ptr<NbIotEnbPhy> enbPhy = CreateObject<NbIotEnbPhy>();
            enbPhy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
            enbPhy->SetCellId(1);
            enbPhy->SetDlCenterFrequencyHz(dlFreqHz);
            enbPhy->SetTxPowerDbm(enbTxPowerDbm);
            enbPhy->SetMobility(satMob);
            enbPhy->SetNtnModel(ntnModel);
            enbPhy->SetTxChannel(dlChannel);

            Ptr<NbIotUePhy> uePhy = CreateObject<NbIotUePhy>();
            uePhy->SetCellId(1);
            uePhy->SetImsi(1);
            uePhy->SetRnti(ueRnti);
            uePhy->SetDlCenterFrequencyHz(dlFreqHz);
            uePhy->SetNoiseFigureDb(7.0);
            uePhy->SetMobility(ueMob);
            uePhy->SetNtnModel(ntnModel);
            uePhy->SetChannel(dlChannel);
            uePhy->GetErrorModel()->AssignStreams(526);
            uePhy->SetBeaconRxCallback(MakeCallback(&DlBeaconObserver::OnBeaconRx, &beaconObs));
            uePhy->SetDciRxCallback(MakeCallback(&DlDciObserver::OnDciRx, &dciObs));
            uePhy->SetNpdschRxCallback(MakeCallback(&DlNpdschObserver::OnNpdschRx, &npdschObs));

            cleanup.Track(enbPhy);
            cleanup.Track(uePhy);
            cleanup.Track(ntnModel);
            cleanup.Track(dlChannel);

            uePhy->StartOperation();
            enbPhy->StartOperation(); // Caches initial SIB31-NB at t ~ 1 ms.

            NbIotDci dlDci;
            dlDci.format = NbIotDciFormat::DCI_N1;
            dlDci.rnti = ueRnti;
            dlDci.mcs = 6;
            dlDci.resourceIndex = 3;
            dlDci.numTones = NB_IOT_NUM_SUBCARRIERS_15KHZ;
            dlDci.scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
            dlDci.repetitions = 1;
            dlDci.harqProcessId = 0;
            dlDci.ndi = true;
            dlDci.tbsBits = NbIotSpec::GetDlTbsBits(dlDci.mcs, dlDci.resourceIndex);

            bool sibValidAt240s = true;
            Simulator::Schedule(Seconds(240.0), [&]() {
                sibValidAt240s = uePhy->IsSib31Valid();
                enbPhy->SendNpdcch(dlDci, 1);
            });
            Simulator::Schedule(Seconds(240.005),
                                &NbIotEnbPhy::SendNpdsch,
                                enbPhy,
                                dlDci,
                                Create<Packet>(32));

            Simulator::Stop(Seconds(240.2));
            Simulator::Run();

            const auto lastMetrics = uePhy->GetLastNtnMetrics();
            NS_TEST_EXPECT_MSG_EQ(beaconObs.events.size(),
                                  1,
                                  "Initial SIB31-NB beacon at t=1 ms must decode");
            NS_TEST_EXPECT_MSG_EQ(sibValidAt240s,
                                  false,
                                  "Cached SIB31-NB must be expired after 240 s");
            NS_TEST_EXPECT_MSG_EQ(dciObs.events.size(),
                                  1,
                                  "DL NPDCCH must still decode via AFC with 240 s stale SIB31");
            NS_TEST_EXPECT_MSG_EQ(npdschObs.successCount,
                                  1,
                                  "DL NPDSCH must still decode via AFC with 240 s stale SIB31");
            NS_TEST_EXPECT_MSG_GT(npdschObs.lastSinrDb,
                                  15.0,
                                  "DL NPDSCH SINR must not degrade from 240 s stale SIB31");
            NS_TEST_EXPECT_MSG_LT(std::abs(lastMetrics.residualCfoHz),
                                  1000.0,
                                  "DL EndRx residual CFO must not inherit 240 s stale SIB31 drift");
        }
    }

    void DoRun() override
    {
        VerifyGnssDisabledDlVsUl();
        VerifyDlImmuneToUlGnssPositionError();
        VerifyDlImmuneToStaleSib31Ephemeris();
        VerifyRegenerativeDlPassAndUlFailWithoutGnss();
        VerifyTransparentAndStaleSib31DlReception();
    }
};

/**
 * @ingroup nb-iot-tests
 * @brief Verify 3GPP TS 36.211 Sec. 10.2.4 and TS 36.331 separation of SIB31-NB onto broadcast
 * NPDSCH (off NPBCH), TDM non-overlapping DL scheduling, and elimination of serving-cell DL
 * self-interference while preserving inter-cell DL and intra-cell UL co-channel interference.
 */
class NbIotSib31NpdschAndDlSelfInterferenceTestCase : public TestCase
{
  public:
    NbIotSib31NpdschAndDlSelfInterferenceTestCase()
        : TestCase("NB-IoT TS 36.211 Sec. 10.2.4 and TS 36.331 SIB31-NB on NPDSCH and "
                   "serving-cell DL self-interference elimination")
    {
    }

  private:
    /**
     * @brief Verify NPBCH carries MIB-NB/NRSRP only (never SIB31-NB) while NTN SIB31-NB is
     * broadcast on non-overlapping NPDSCH across Regenerative, Transparent, and Terrestrial modes.
     */
    void VerifySib31OnNpdschAndNpbchClean()
    {
        constexpr double dlFreqHz = 2170.0e6;
        constexpr double enbTxPowerDbm = 43.0;
        constexpr double targetRxPowerDbm = -95.0; // +19.45 dB DL SNR over 180 kHz
        const double reOffsetDb =
            10.0 * std::log10(static_cast<double>(NB_IOT_NUM_SUBCARRIERS_15KHZ));

        // Phase A: NTN LEO 600 km Regenerative.
        {
            DlTxRecorder txRec;
            DlBeaconObserver beaconObs;
            DlNpdschObserver npdschObs;
            DlBeaconObserver farBeaconObs;
            NtnTestCleanupGuard cleanup;

            Ptr<Node> satNode = CreateObject<Node>();
            Ptr<Node> ueNode = CreateObject<Node>();
            Ptr<Node> farUeNode = CreateObject<Node>();

            auto satMob = NbIotHelper::InstallLeoSatelliteMobility(satNode, 600.0, 53.0, 0.0, 0.0);
            auto ueMob = NbIotHelper::InstallGroundGeocentricMobility(ueNode, 2.0, 2.0, 0.0);
            auto farUeMob =
                NbIotHelper::InstallGroundGeocentricMobility(farUeNode, 45.0, 90.0, 0.0);

            auto ntnModel = CreateObject<NbIotNtnModel>();
            ntnModel->SetPayloadMode(NbIotNtnPayloadMode::NTN_REGENERATIVE);
            ntnModel->SetOrbitType(NbIotNtnOrbitType::LEO);
            ntnModel->SetSatelliteMobility(satMob);
            ntnModel->SetCarrierFrequencyHz(dlFreqHz);
            ntnModel->SetMinElevationDeg(10.0);
            ntnModel->SetAttribute("OscillatorDriftPpm", DoubleValue(0.05));
            ntnModel->AssignStreams(601);

            auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
            auto dlDelay = CreateObject<ConstantSpeedPropagationDelayModel>();
            auto dlLoss = CreateObject<MatrixPropagationLossModel>();
            dlLoss->SetDefaultLoss(enbTxPowerDbm - targetRxPowerDbm);
            dlChannel->SetPropagationDelayModel(dlDelay);
            dlChannel->AddPropagationLossModel(dlLoss);

            auto enbPhy = CreateObject<NbIotEnbPhy>();
            enbPhy->SetCellId(1);
            enbPhy->SetDlCenterFrequencyHz(dlFreqHz);
            enbPhy->SetTxPowerDbm(enbTxPowerDbm);
            enbPhy->SetMobility(satMob);
            enbPhy->SetNtnModel(ntnModel);
            enbPhy->SetTxChannel(dlChannel);

            auto uePhy = CreateObject<NbIotUePhy>();
            uePhy->SetCellId(1);
            uePhy->SetImsi(1);
            uePhy->SetRnti(1001);
            uePhy->SetDlCenterFrequencyHz(dlFreqHz);
            uePhy->SetNoiseFigureDb(7.0);
            uePhy->SetMobility(ueMob);
            uePhy->SetNtnModel(ntnModel);
            uePhy->SetChannel(dlChannel);
            uePhy->GetErrorModel()->AssignStreams(602);
            uePhy->SetBeaconRxCallback(MakeCallback(&DlBeaconObserver::OnBeaconRx, &beaconObs));
            uePhy->SetNpdschRxCallback(MakeCallback(&DlNpdschObserver::OnNpdschRx, &npdschObs));

            auto farUePhy = CreateObject<NbIotUePhy>();
            farUePhy->SetCellId(1);
            farUePhy->SetImsi(2);
            farUePhy->SetDlCenterFrequencyHz(dlFreqHz);
            farUePhy->SetNoiseFigureDb(7.0);
            farUePhy->SetMobility(farUeMob);
            farUePhy->SetNtnModel(ntnModel);
            farUePhy->SetChannel(dlChannel);
            farUePhy->GetErrorModel()->AssignStreams(603);
            farUePhy->SetBeaconRxCallback(
                MakeCallback(&DlBeaconObserver::OnBeaconRx, &farBeaconObs));

            cleanup.Track(enbPhy);
            cleanup.Track(uePhy);
            cleanup.Track(farUePhy);
            cleanup.Track(ntnModel);
            cleanup.Track(dlChannel);

            dlChannel->TraceConnectWithoutContext("TxSigParams",
                                                  MakeCallback(&DlTxRecorder::OnTx, &txRec));

            uePhy->StartOperation();
            farUePhy->StartOperation();
            enbPhy->StartOperation();

            Simulator::Stop(MilliSeconds(1400));
            Simulator::Run();

            uint32_t npbchCount = 0;
            uint32_t npbchWithSib31 = 0;
            uint32_t npdschSib31Count = 0;
            for (const auto& b : txRec.bursts)
            {
                if (b.channelType == NbIotChannelType::NPBCH)
                {
                    npbchCount++;
                    if (b.sib31Valid)
                    {
                        npbchWithSib31++;
                    }
                }
                else if (b.channelType == NbIotChannelType::NPDSCH && b.sib31Valid)
                {
                    npdschSib31Count++;
                    NS_TEST_EXPECT_MSG_EQ(
                        b.rnti == 0u || b.rnti == 0xFFFFu,
                        true,
                        "Broadcast SIB31-NB NPDSCH must use broadcast RNTI (0 or SI-RNTI 0xFFFF)");
                    NS_TEST_EXPECT_MSG_EQ(b.scs,
                                          NbIotSubcarrierSpacing::SCS_15_KHZ,
                                          "SIB31-NB NPDSCH must use 15 kHz DL SCS");
                    NS_TEST_EXPECT_MSG_EQ(b.startTone,
                                          0u,
                                          "SIB31-NB NPDSCH must start at subcarrier 0");
                    NS_TEST_EXPECT_MSG_EQ(b.numTones,
                                          NB_IOT_NUM_SUBCARRIERS_15KHZ,
                                          "SIB31-NB NPDSCH must span all 12 DL subcarriers");
                    NS_TEST_EXPECT_MSG_GT_OR_EQ(b.duration,
                                                MilliSeconds(1),
                                                "SIB31-NB NPDSCH must have >= 1 ms air duration");
                    NS_TEST_EXPECT_MSG_EQ(b.hasPsd, true, "SIB31-NB NPDSCH must carry TX PSD");
                    NS_TEST_EXPECT_MSG_EQ(b.sib31.payloadMode,
                                          NbIotNtnPayloadMode::NTN_REGENERATIVE,
                                          "Regenerative SIB31-NB payloadMode mismatch");
                    NS_TEST_EXPECT_MSG_EQ(b.sib31.orbitType,
                                          NbIotNtnOrbitType::LEO,
                                          "Regenerative LEO SIB31-NB orbitType mismatch");
                    NS_TEST_EXPECT_MSG_GT(
                        b.sib31.satPositionEcef.GetLength(),
                        6.5e6,
                        "SIB31-NB must contain valid LEO ECEF satellite position");
                }
            }

            NS_TEST_EXPECT_MSG_GT_OR_EQ(npbchCount,
                                        1u,
                                        "Regenerative eNB must broadcast NPBCH");
            NS_TEST_EXPECT_MSG_EQ(npbchWithSib31,
                                  0u,
                                  "Per 3GPP TS 36.211 Sec. 10.2.4, NPBCH must carry MIB-NB only "
                                  "and never SIB31-NB");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(npdschSib31Count,
                                        1u,
                                        "Per 3GPP TS 36.331, NTN Regenerative SIB31-NB must be "
                                        "broadcast on NPDSCH");
            NS_TEST_EXPECT_MSG_EQ(
                txRec.CountSameCellOverlaps(1),
                0u,
                "Serving cell NPBCH and SIB31-NB NPDSCH must not overlap in time");

            NS_TEST_EXPECT_MSG_EQ(beaconObs.events.size(),
                                  npbchCount,
                                  "Visible UE must decode every NPBCH beacon at +19.45 dB SNR");
            for (const auto& ev : beaconObs.events)
            {
                NS_TEST_EXPECT_MSG_EQ(ev.sib31.valid,
                                      false,
                                      "NPBCH BeaconRxCallback must not carry SIB31-NB");
                NS_TEST_EXPECT_MSG_EQ(ev.visible,
                                      true,
                                      "Visible UE beacon callback must report visible=true");
                NS_TEST_EXPECT_MSG_EQ_TOL(ev.rsrpDbm,
                                          targetRxPowerDbm - reOffsetDb,
                                          0.05,
                                          "NPBCH per-RE NRSRP must remain exact");
            }

            NS_TEST_EXPECT_MSG_EQ(uePhy->GetCachedSib31().valid,
                                  true,
                                  "Visible UE must acquire and cache SIB31-NB from NPDSCH");
            NS_TEST_EXPECT_MSG_EQ(uePhy->IsSib31Valid(),
                                  true,
                                  "Cached SIB31-NB acquired via NPDSCH must be valid");
            NS_TEST_EXPECT_MSG_EQ(uePhy->GetCachedSib31().payloadMode,
                                  NbIotNtnPayloadMode::NTN_REGENERATIVE,
                                  "Cached SIB31-NB payloadMode must match Regenerative eNB");
            NS_TEST_EXPECT_MSG_EQ(npdschObs.totalCount,
                                  0u,
                                  "Broadcast SIB31-NB NPDSCH must not invoke unicast/MAC "
                                  "NpdschRxCallback");

            NS_TEST_EXPECT_MSG_EQ(farUePhy->IsSatelliteVisible(),
                                  false,
                                  "Below-horizon UE must remain invisible");
            NS_TEST_EXPECT_MSG_EQ(farUePhy->GetCachedSib31().valid,
                                  false,
                                  "Below-horizon UE must not cache SIB31-NB from NPDSCH");
        }

        // Phase B: NTN LEO 600 km Transparent (feeder + service link).
        {
            DlTxRecorder txRec;
            DlBeaconObserver beaconObs;
            DlNpdschObserver npdschObs;
            NtnTestCleanupGuard cleanup;

            Ptr<Node> satNode = CreateObject<Node>();
            Ptr<Node> gwNode = CreateObject<Node>();
            Ptr<Node> ueNode = CreateObject<Node>();

            auto satMob = NbIotHelper::InstallLeoSatelliteMobility(satNode, 600.0, 53.0, 0.0, 0.0);
            auto gwMob = NbIotHelper::InstallGroundGeocentricMobility(gwNode, 0.0, 0.0, 0.0);
            auto ueMob = NbIotHelper::InstallGroundGeocentricMobility(ueNode, 2.0, 2.0, 0.0);

            auto ntnModel = CreateObject<NbIotNtnModel>();
            ntnModel->SetPayloadMode(NbIotNtnPayloadMode::NTN_TRANSPARENT);
            ntnModel->SetOrbitType(NbIotNtnOrbitType::LEO);
            ntnModel->SetSatelliteMobility(satMob);
            ntnModel->SetGatewayMobility(gwMob);
            ntnModel->SetCarrierFrequencyHz(dlFreqHz);
            ntnModel->SetMinElevationDeg(10.0);
            ntnModel->SetAttribute("OscillatorDriftPpm", DoubleValue(0.05));
            ntnModel->AssignStreams(604);

            auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
            auto dlDelay = CreateObject<ConstantSpeedPropagationDelayModel>();
            auto dlLoss = CreateObject<MatrixPropagationLossModel>();
            dlLoss->SetDefaultLoss(enbTxPowerDbm - targetRxPowerDbm);
            dlChannel->SetPropagationDelayModel(dlDelay);
            dlChannel->AddPropagationLossModel(dlLoss);

            auto enbPhy = CreateObject<NbIotEnbPhy>();
            enbPhy->SetCellId(1);
            enbPhy->SetDlCenterFrequencyHz(dlFreqHz);
            enbPhy->SetTxPowerDbm(enbTxPowerDbm);
            enbPhy->SetMobility(gwMob);
            enbPhy->SetNtnModel(ntnModel);
            enbPhy->SetTxChannel(dlChannel);

            auto uePhy = CreateObject<NbIotUePhy>();
            uePhy->SetCellId(1);
            uePhy->SetImsi(1);
            uePhy->SetRnti(1001);
            uePhy->SetDlCenterFrequencyHz(dlFreqHz);
            uePhy->SetNoiseFigureDb(7.0);
            uePhy->SetMobility(ueMob);
            uePhy->SetNtnModel(ntnModel);
            uePhy->SetChannel(dlChannel);
            uePhy->GetErrorModel()->AssignStreams(605);
            uePhy->SetBeaconRxCallback(MakeCallback(&DlBeaconObserver::OnBeaconRx, &beaconObs));
            uePhy->SetNpdschRxCallback(MakeCallback(&DlNpdschObserver::OnNpdschRx, &npdschObs));

            cleanup.Track(enbPhy);
            cleanup.Track(uePhy);
            cleanup.Track(ntnModel);
            cleanup.Track(dlChannel);

            dlChannel->TraceConnectWithoutContext("TxSigParams",
                                                  MakeCallback(&DlTxRecorder::OnTx, &txRec));

            uePhy->StartOperation();
            enbPhy->StartOperation();

            Simulator::Stop(MilliSeconds(1400));
            Simulator::Run();

            uint32_t npbchCount = 0;
            uint32_t npbchWithSib31 = 0;
            uint32_t npdschSib31Count = 0;
            for (const auto& b : txRec.bursts)
            {
                if (b.channelType == NbIotChannelType::NPBCH)
                {
                    npbchCount++;
                    if (b.sib31Valid)
                    {
                        npbchWithSib31++;
                    }
                }
                else if (b.channelType == NbIotChannelType::NPDSCH && b.sib31Valid)
                {
                    npdschSib31Count++;
                    NS_TEST_EXPECT_MSG_EQ(b.sib31.payloadMode,
                                          NbIotNtnPayloadMode::NTN_TRANSPARENT,
                                          "Transparent SIB31-NB payloadMode mismatch");
                    NS_TEST_EXPECT_MSG_GT(b.sib31.commonTaMs,
                                          3.0,
                                          "Transparent LEO SIB31-NB must include 2x feeder TA");
                    NS_TEST_EXPECT_MSG_GT(
                        b.sib31.kCellOffsetMs,
                        0u,
                        "Transparent LEO SIB31-NB must include positive K_offset");
                }
            }

            NS_TEST_EXPECT_MSG_GT_OR_EQ(npbchCount,
                                        1u,
                                        "Transparent eNB must broadcast NPBCH");
            NS_TEST_EXPECT_MSG_EQ(npbchWithSib31,
                                  0u,
                                  "Transparent NPBCH must never carry SIB31-NB");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(npdschSib31Count,
                                        1u,
                                        "Transparent SIB31-NB must be broadcast on NPDSCH");
            NS_TEST_EXPECT_MSG_EQ(txRec.CountSameCellOverlaps(1),
                                  0u,
                                  "Transparent NPBCH and SIB31-NB NPDSCH must not overlap");
            NS_TEST_EXPECT_MSG_EQ(uePhy->GetCachedSib31().valid,
                                  true,
                                  "Transparent UE must cache SIB31-NB from NPDSCH");
            NS_TEST_EXPECT_MSG_GT(uePhy->GetCachedSib31().commonTaMs,
                                  3.0,
                                  "Cached Transparent SIB31-NB must retain common TA");
            NS_TEST_EXPECT_MSG_EQ(npdschObs.totalCount,
                                  0u,
                                  "Transparent SIB31-NB NPDSCH must not invoke NpdschRxCallback");
            for (const auto& ev : beaconObs.events)
            {
                NS_TEST_EXPECT_MSG_EQ(ev.sib31.valid,
                                      false,
                                      "Transparent NPBCH BeaconRxCallback must not carry SIB31-NB");
            }
        }

        // Phase C: Terrestrial mode (no NTN model) must emit NPBCH only and zero SIB31-NB NPDSCH.
        {
            DlTxRecorder txRec;
            DlBeaconObserver beaconObs;
            NtnTestCleanupGuard cleanup;

            auto enbNode = CreateObject<Node>();
            auto ueNode = CreateObject<Node>();
            auto enbMob = CreateObject<ConstantPositionMobilityModel>();
            auto ueMob = CreateObject<ConstantPositionMobilityModel>();
            enbMob->SetPosition(Vector(0.0, 0.0, 30.0));
            ueMob->SetPosition(Vector(300.0, 0.0, 1.5));
            enbNode->AggregateObject(enbMob);
            ueNode->AggregateObject(ueMob);

            auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
            auto dlDelay = CreateObject<ConstantSpeedPropagationDelayModel>();
            auto dlLoss = CreateObject<MatrixPropagationLossModel>();
            dlLoss->SetDefaultLoss(enbTxPowerDbm - targetRxPowerDbm);
            dlChannel->SetPropagationDelayModel(dlDelay);
            dlChannel->AddPropagationLossModel(dlLoss);

            auto enbPhy = CreateObject<NbIotEnbPhy>();
            enbPhy->SetCellId(1);
            enbPhy->SetDlCenterFrequencyHz(925.0e6);
            enbPhy->SetTxPowerDbm(enbTxPowerDbm);
            enbPhy->SetMobility(enbMob);
            enbPhy->SetTxChannel(dlChannel);

            auto uePhy = CreateObject<NbIotUePhy>();
            uePhy->SetCellId(1);
            uePhy->SetImsi(1);
            uePhy->SetDlCenterFrequencyHz(925.0e6);
            uePhy->SetNoiseFigureDb(7.0);
            uePhy->SetMobility(ueMob);
            uePhy->SetChannel(dlChannel);
            uePhy->GetErrorModel()->AssignStreams(606);
            uePhy->SetBeaconRxCallback(MakeCallback(&DlBeaconObserver::OnBeaconRx, &beaconObs));

            cleanup.Track(enbPhy);
            cleanup.Track(uePhy);
            cleanup.Track(dlChannel);

            dlChannel->TraceConnectWithoutContext("TxSigParams",
                                                  MakeCallback(&DlTxRecorder::OnTx, &txRec));

            uePhy->StartOperation();
            enbPhy->StartOperation();

            Simulator::Stop(MilliSeconds(1400));
            Simulator::Run();

            uint32_t npbchCount = 0;
            uint32_t sib31BurstCount = 0;
            for (const auto& b : txRec.bursts)
            {
                if (b.channelType == NbIotChannelType::NPBCH)
                {
                    npbchCount++;
                }
                if (b.sib31Valid)
                {
                    sib31BurstCount++;
                }
            }

            NS_TEST_EXPECT_MSG_GT_OR_EQ(npbchCount,
                                        1u,
                                        "Terrestrial eNB must broadcast NPBCH");
            NS_TEST_EXPECT_MSG_EQ(sib31BurstCount,
                                  0u,
                                  "Terrestrial eNB must never transmit NTN SIB31-NB");
            NS_TEST_EXPECT_MSG_EQ(beaconObs.events.size(),
                                  npbchCount,
                                  "Terrestrial UE must decode every NPBCH beacon");
        }
    }

    /**
     * @brief Verify UE PHY refuses to cache SIB31-NB from NPBCH, applies NbIotErrorModel to
     * SIB31-NB on NPDSCH (low SNR, inter-cell interference, non-serving cell), and isolates
     * broadcast SIB31-NB NPDSCH from NpdschRxCallback and DL data HARQ 0 soft-combining buffers.
     */
    void VerifyUePhySib31ChannelGatingErrorModelAndHarqIsolation()
    {
        constexpr double dlFreqHz = 2170.0e6;
        constexpr double enbTxPowerDbm = 43.0;
        constexpr double ueNfDb = 7.0;
        const double dlNoise180kDbm =
            NB_IOT_THERMAL_NOISE_DBM_HZ + ueNfDb + 10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double reOffsetDb =
            10.0 * std::log10(static_cast<double>(NB_IOT_NUM_SUBCARRIERS_15KHZ));

        // Step 1: Injected NPBCH carrying sib31.valid=true MUST NOT populate UE cached SIB31-NB.
        {
            DlBeaconObserver beaconObs;
            NtnTestCleanupGuard cleanup;

            auto satNode = CreateObject<Node>();
            auto ueNode = CreateObject<Node>();
            auto satMob = NbIotHelper::InstallLeoSatelliteMobility(satNode, 600.0, 53.0, 0.0, 0.0);
            auto ueMob = NbIotHelper::InstallGroundGeocentricMobility(ueNode, 0.0, 0.0, 0.0);

            auto ntnModel = CreateObject<NbIotNtnModel>();
            ntnModel->SetPayloadMode(NbIotNtnPayloadMode::NTN_REGENERATIVE);
            ntnModel->SetOrbitType(NbIotNtnOrbitType::LEO);
            ntnModel->SetSatelliteMobility(satMob);
            ntnModel->SetCarrierFrequencyHz(dlFreqHz);
            ntnModel->SetAttribute("OscillatorDriftPpm", DoubleValue(0.0));
            ntnModel->SetAttribute("DlAfcTrackingPeriod", TimeValue(Seconds(0)));

            constexpr double rxDbm = -90.0;
            auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
            auto dlDelay = CreateObject<ConstantSpeedPropagationDelayModel>();
            auto dlLoss = CreateObject<MatrixPropagationLossModel>();
            dlLoss->SetDefaultLoss(enbTxPowerDbm - rxDbm);
            dlChannel->SetPropagationDelayModel(dlDelay);
            dlChannel->AddPropagationLossModel(dlLoss);

            auto enbPhy = CreateObject<NbIotEnbPhy>();
            enbPhy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
            enbPhy->SetCellId(1);
            enbPhy->SetDlCenterFrequencyHz(dlFreqHz);
            enbPhy->SetTxPowerDbm(enbTxPowerDbm);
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
            uePhy->GetErrorModel()->AssignStreams(610);
            uePhy->SetBeaconRxCallback(MakeCallback(&DlBeaconObserver::OnBeaconRx, &beaconObs));

            cleanup.Track(enbPhy);
            cleanup.Track(uePhy);
            cleanup.Track(ntnModel);
            cleanup.Track(dlChannel);

            uePhy->StartOperation();

            Simulator::Schedule(MilliSeconds(10), [&]() {
                auto params = Create<NbIotSpectrumSignalParameters>();
                params->cellId = 1;
                params->rnti = 0;
                params->channelType = NbIotChannelType::NPBCH;
                params->scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
                params->startTone = 0;
                params->numTones = NB_IOT_NUM_SUBCARRIERS_15KHZ;
                params->repetitions = 64;
                params->duration = MilliSeconds(1);
                params->sib31 = ntnModel->GenerateSib31();
                params->txPhy = enbPhy;
                params->txAntenna = DynamicCast<AntennaModel>(enbPhy->GetAntenna());
                params->psd = NbIotSpectrumValueHelper::CreateTxPowerSpectralDensity(
                    dlFreqHz,
                    NbIotSubcarrierSpacing::SCS_15_KHZ,
                    enbTxPowerDbm,
                    0,
                    NB_IOT_NUM_SUBCARRIERS_15KHZ);
                dlChannel->StartTx(params);
            });

            Simulator::Stop(MilliSeconds(30));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(beaconObs.events.size(),
                                  1u,
                                  "Injected NPBCH at strong SNR must still decode for RSRP");
            if (!beaconObs.events.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(beaconObs.events[0].sib31.valid,
                                      false,
                                      "UE PHY must not deliver SIB31-NB from NPBCH callback");
            }
            NS_TEST_EXPECT_MSG_EQ_TOL(uePhy->GetLastRsrpDbm(),
                                      rxDbm - reOffsetDb,
                                      0.05,
                                      "UE PHY must still compute per-RE NRSRP on NPBCH");
            NS_TEST_EXPECT_MSG_EQ(uePhy->GetCachedSib31().valid,
                                  false,
                                  "Per 3GPP TS 36.211 Sec. 10.2.4 / TS 36.331, UE PHY must not "
                                  "cache SIB31-NB carried on NPBCH");
            NS_TEST_EXPECT_MSG_EQ(uePhy->IsSib31Valid(),
                                  false,
                                  "IsSib31Valid() must remain false when only NPBCH was received");
        }

        // Step 2: NPDSCH SIB31-NB error-model gating, cell filtering, inter-cell interference,
        // and DL data HARQ 0 Chase-combining soft-buffer isolation.
        {
            DlNpdschObserver npdschObs;
            PhyRxTraceObserver rxObs;
            NtnTestCleanupGuard cleanup;

            constexpr uint16_t ueRnti = 1001;
            constexpr double targetSinrDb = -3.0;
            const double singleRepSinrLin = NbIotSpec::DbToLinear(targetSinrDb);
            const double baseLossDb = enbTxPowerDbm - (dlNoise180kDbm + targetSinrDb);
            const double weakLossDb = enbTxPowerDbm - (dlNoise180kDbm - 25.0);
            const double strongLossDb = enbTxPowerDbm - (dlNoise180kDbm + 20.0);

            auto sat1Node = CreateObject<Node>();
            auto sat2Node = CreateObject<Node>();
            auto ueNode = CreateObject<Node>();
            auto sat1Mob =
                NbIotHelper::InstallLeoSatelliteMobility(sat1Node, 600.0, 53.0, 0.0, 0.0);
            auto sat2Mob =
                NbIotHelper::InstallLeoSatelliteMobility(sat2Node, 600.0, 53.0, 0.0, 0.001);
            auto ueMob = NbIotHelper::InstallGroundGeocentricMobility(ueNode, 0.0, 0.0, 0.0);

            auto ntnModel = CreateObject<NbIotNtnModel>();
            ntnModel->SetPayloadMode(NbIotNtnPayloadMode::NTN_REGENERATIVE);
            ntnModel->SetOrbitType(NbIotNtnOrbitType::LEO);
            ntnModel->SetSatelliteMobility(sat1Mob);
            ntnModel->SetCarrierFrequencyHz(dlFreqHz);
            ntnModel->SetMinElevationDeg(10.0);
            ntnModel->SetAttribute("OscillatorDriftPpm", DoubleValue(0.0));
            ntnModel->SetAttribute("DlAfcTrackingPeriod", TimeValue(Seconds(0)));
            ntnModel->SetAttribute("UlSyncValidityDuration", TimeValue(Seconds(10.0)));

            auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
            auto dlDelay = CreateObject<ConstantSpeedPropagationDelayModel>();
            auto dlLoss = CreateObject<MatrixPropagationLossModel>();
            dlLoss->SetLoss(sat1Mob, ueMob, baseLossDb, true);
            dlLoss->SetLoss(sat2Mob, ueMob, strongLossDb, true);
            dlChannel->SetPropagationDelayModel(dlDelay);
            dlChannel->AddPropagationLossModel(dlLoss);

            auto enb1Phy = CreateObject<NbIotEnbPhy>();
            enb1Phy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
            enb1Phy->SetCellId(1);
            enb1Phy->SetDlCenterFrequencyHz(dlFreqHz);
            enb1Phy->SetTxPowerDbm(enbTxPowerDbm);
            enb1Phy->SetMobility(sat1Mob);
            enb1Phy->SetNtnModel(ntnModel);
            enb1Phy->SetTxChannel(dlChannel);

            auto enb2Phy = CreateObject<NbIotEnbPhy>();
            enb2Phy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
            enb2Phy->SetCellId(2);
            enb2Phy->SetDlCenterFrequencyHz(dlFreqHz);
            enb2Phy->SetTxPowerDbm(enbTxPowerDbm);
            enb2Phy->SetMobility(sat2Mob);
            enb2Phy->SetTxChannel(dlChannel);

            auto dlHarq = CreateObject<NbIotHarqManager>();
            dlHarq->SetNumProcesses(2);

            auto uePhy = CreateObject<NbIotUePhy>();
            uePhy->SetCellId(1);
            uePhy->SetImsi(1);
            uePhy->SetRnti(ueRnti);
            uePhy->SetDlCenterFrequencyHz(dlFreqHz);
            uePhy->SetNoiseFigureDb(ueNfDb);
            uePhy->SetMobility(ueMob);
            uePhy->SetNtnModel(ntnModel);
            uePhy->SetChannel(dlChannel);
            uePhy->GetErrorModel()->AssignStreams(611);
            uePhy->SetNpdschRxCallback(MakeCallback(&DlNpdschObserver::OnNpdschRx, &npdschObs));
            uePhy->SetGetDlHarqPriorSinrCallback(
                MakeCallback(&NbIotHarqManager::GetRxPriorSinrLinear, dlHarq));
            uePhy->SetUpdateDlHarqSinrCallback(
                MakeCallback(&NbIotHarqManager::UpdateRxCombiningState, dlHarq));
            uePhy->TraceConnectWithoutContext("RxTrace",
                                              MakeCallback(&PhyRxTraceObserver::OnRx, &rxObs));

            cleanup.Track(enb1Phy);
            cleanup.Track(enb2Phy);
            cleanup.Track(uePhy);
            cleanup.Track(dlHarq);
            cleanup.Track(ntnModel);
            cleanup.Track(dlChannel);

            uePhy->StartOperation();

            // Unicast DL data HARQ 0 TB (MCS 13, R=1) fails at -3 dB and seeds soft buffer.
            NbIotDci dataDci;
            dataDci.format = NbIotDciFormat::DCI_N1;
            dataDci.rnti = ueRnti;
            dataDci.mcs = 13;
            dataDci.resourceIndex = 0;
            dataDci.repetitions = 1;
            dataDci.harqProcessId = 0;
            dataDci.ndi = true;
            dataDci.harqFeedbackDisabled = false;
            dataDci.tbsBits = NbIotSpec::GetDlTbsBits(dataDci.mcs, dataDci.resourceIndex);

            NbIotMacHeader dataHdr;
            dataHdr.SetPduType(NbIotMacPduType::DATA_SEGMENT);
            dataHdr.SetRnti(ueRnti);
            dataHdr.SetSduId(1);
            dataHdr.SetSegmentIndex(0);
            dataHdr.SetIsLastSegment(true);
            Ptr<Packet> dataPkt = Create<Packet>(4);
            dataPkt->AddHeader(dataHdr);

            auto injectSib31Npdsch = [&](Ptr<NbIotEnbPhy> srcEnb,
                                         uint16_t cellId,
                                         uint8_t mcs,
                                         uint16_t reps) {
                auto params = Create<NbIotSpectrumSignalParameters>();
                params->cellId = cellId;
                params->rnti = 0;
                params->channelType = NbIotChannelType::NPDSCH;
                params->scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
                params->startTone = 0;
                params->numTones = NB_IOT_NUM_SUBCARRIERS_15KHZ;
                params->mcs = mcs;
                params->resourceIndex = 3;
                params->repetitions = reps;
                params->dci.format = NbIotDciFormat::DCI_N1;
                params->dci.rnti = 0;
                params->dci.harqFeedbackDisabled = true;
                params->duration = MilliSeconds(NbIotSpec::GetNpdschDurationMs(3, reps));
                params->sib31 = ntnModel->GenerateSib31();
                params->txPhy = srcEnb;
                params->txAntenna = DynamicCast<AntennaModel>(srcEnb->GetAntenna());
                params->psd = NbIotSpectrumValueHelper::CreateTxPowerSpectralDensity(
                    dlFreqHz,
                    NbIotSubcarrierSpacing::SCS_15_KHZ,
                    enbTxPowerDbm,
                    0,
                    NB_IOT_NUM_SUBCARRIERS_15KHZ);
                dlChannel->StartTx(params);
            };

            bool sibValidAfterWeak = true;
            bool sibValidAfterNonServing = true;
            bool sibValidAfterServing = false;
            bool isSibValidAfterServing = false;
            Time cachedEpochAfterServing = Seconds(0);
            uint32_t npdschCountAfterSib = 0;

            // 2a (t=2..14 ms): Seed unicast DL HARQ 0 soft buffer at -3.0 dB via NPDCCH + NPDSCH.
            Simulator::Schedule(MilliSeconds(2),
                                &NbIotEnbPhy::SendNpdcch,
                                enb1Phy,
                                dataDci,
                                static_cast<uint16_t>(8));
            Simulator::Schedule(MilliSeconds(14),
                                &NbIotEnbPhy::SendNpdsch,
                                enb1Phy,
                                dataDci,
                                dataPkt->Copy());

            // 2b (t=30 ms): Weak (-25 dB SNR) serving SIB31-NB NPDSCH must fail error model.
            Simulator::Schedule(MilliSeconds(25), [&]() {
                dlLoss->SetLoss(sat1Mob, ueMob, weakLossDb, true);
            });
            Simulator::Schedule(MilliSeconds(30), [&]() { injectSib31Npdsch(enb1Phy, 1, 4, 1); });
            Simulator::Schedule(MilliSeconds(45), [&]() {
                sibValidAfterWeak = uePhy->GetCachedSib31().valid;
                dlLoss->SetLoss(sat1Mob, ueMob, baseLossDb, true);
            });

            // 2c (t=50 ms): Strong non-serving cell 2 SIB31-NB NPDSCH must be ignored.
            Simulator::Schedule(MilliSeconds(50), [&]() { injectSib31Npdsch(enb2Phy, 2, 0, 4); });
            Simulator::Schedule(MilliSeconds(75), [&]() {
                sibValidAfterNonServing = uePhy->GetCachedSib31().valid;
            });

            // 2d (t=80 ms): Serving cell 1 SIB31-NB NPDSCH (MCS 0, R=8 -> +5.13 dB) must decode
            // without firing NpdschRxCallback or corrupting DL HARQ 0 soft buffer.
            Simulator::Schedule(MilliSeconds(80), [&]() { injectSib31Npdsch(enb1Phy, 1, 0, 8); });
            Simulator::Schedule(MilliSeconds(125), [&]() {
                sibValidAfterServing = uePhy->GetCachedSib31().valid;
                isSibValidAfterServing = uePhy->IsSib31Valid();
                cachedEpochAfterServing = uePhy->GetCachedSib31().epochTime;
                npdschCountAfterSib = npdschObs.totalCount;
            });

            // 2e (t=130..142 ms): Unicast DL HARQ 0 retx must retain full +3.01 dB Chase combining.
            Simulator::Schedule(MilliSeconds(130),
                                &NbIotEnbPhy::SendNpdcch,
                                enb1Phy,
                                dataDci,
                                static_cast<uint16_t>(8));
            Simulator::Schedule(MilliSeconds(142),
                                &NbIotEnbPhy::SendNpdsch,
                                enb1Phy,
                                dataDci,
                                dataPkt->Copy());

            // 2f (t=160 ms): Serving SIB31-NB NPDSCH under -40 dB inter-cell interference must
            // fail error model and not overwrite cached SIB31 epoch.
            Simulator::Schedule(MilliSeconds(155), [&]() {
                dlLoss->SetLoss(sat1Mob, ueMob, enbTxPowerDbm - (-80.0), true);
                dlLoss->SetLoss(sat2Mob, ueMob, enbTxPowerDbm - (-40.0), true);
            });
            Simulator::Schedule(MilliSeconds(160), [&]() {
                auto interf = Create<NbIotSpectrumSignalParameters>();
                interf->cellId = 2;
                interf->rnti = 2002;
                interf->channelType = NbIotChannelType::NPDSCH;
                interf->scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
                interf->startTone = 0;
                interf->numTones = NB_IOT_NUM_SUBCARRIERS_15KHZ;
                interf->repetitions = 1;
                interf->duration = MilliSeconds(10);
                interf->txPhy = enb2Phy;
                interf->txAntenna = DynamicCast<AntennaModel>(enb2Phy->GetAntenna());
                interf->psd = NbIotSpectrumValueHelper::CreateTxPowerSpectralDensity(
                    dlFreqHz,
                    NbIotSubcarrierSpacing::SCS_15_KHZ,
                    enbTxPowerDbm,
                    0,
                    NB_IOT_NUM_SUBCARRIERS_15KHZ);
                dlChannel->StartTx(interf);
            });
            Simulator::Schedule(MilliSeconds(162), [&]() { injectSib31Npdsch(enb1Phy, 1, 0, 1); });

            Simulator::Stop(MilliSeconds(190));
            Simulator::Run();

            std::vector<PhyRxRecord> unicastRx;
            for (const auto& rec : rxObs.records)
            {
                if (rec.rnti == ueRnti && rec.channelType == NbIotChannelType::NPDSCH)
                {
                    unicastRx.push_back(rec);
                }
            }

            NS_TEST_EXPECT_MSG_EQ(sibValidAfterWeak,
                                  false,
                                  "Weak (-25 dB SNR) SIB31-NB NPDSCH must fail error model");
            NS_TEST_EXPECT_MSG_EQ(sibValidAfterNonServing,
                                  false,
                                  "Non-serving cell 2 SIB31-NB NPDSCH must not populate cell 1 "
                                  "cached SIB31-NB");
            NS_TEST_EXPECT_MSG_EQ(sibValidAfterServing,
                                  true,
                                  "Serving cell 1 SIB31-NB NPDSCH must decode and cache SIB31-NB");
            NS_TEST_EXPECT_MSG_EQ(isSibValidAfterServing,
                                  true,
                                  "IsSib31Valid() must be true after serving SIB31-NB NPDSCH");
            NS_TEST_EXPECT_MSG_EQ(npdschCountAfterSib,
                                  1u,
                                  "Broadcast SIB31-NB NPDSCH must not invoke NpdschRxCallback");
            NS_TEST_EXPECT_MSG_EQ(uePhy->GetCachedSib31().epochTime,
                                  cachedEpochAfterServing,
                                  "Inter-cell interfered (-40 dB) SIB31-NB NPDSCH must fail and "
                                  "not overwrite cached SIB31 epoch");

            NS_TEST_ASSERT_MSG_EQ(unicastRx.size(),
                                  2u,
                                  "Both unicast DL HARQ 0 attempts must be traced in RxTrace");
            NS_TEST_EXPECT_MSG_EQ(unicastRx[0].success,
                                  false,
                                  "Unicast DL HARQ 0 attempt 1 must fail at -3.0 dB");
            NS_TEST_EXPECT_MSG_EQ_TOL(unicastRx[0].combinedSinrDb,
                                      targetSinrDb,
                                      0.05,
                                      "Unicast DL HARQ 0 attempt 1 SINR mismatch");
            NS_TEST_EXPECT_MSG_EQ_TOL(
                unicastRx[1].combinedSinrDb,
                NbIotSpec::LinearToDb(2.0 * singleRepSinrLin),
                0.05,
                "Intervening SIB31-NB NPDSCH must not pollute DL data HARQ 0 soft buffer");
        }
    }

    /**
     * @brief Verify serving-cell DL self-interference elimination and TDM non-overlap across:
     * (A) periodic 500 ms broadcast and explicit SendBroadcastBeacon() during active NPDSCH/NPDCCH,
     * (B) direct ComputeInterferenceWatts() same-cell DL vs inter-cell DL vs intra-cell UL, and
     * (C) full MAC+PHY NTN LEO E2E continuous DL transfer across default periodic broadcasts.
     */
    void VerifyNoServingCellDlSelfInterferenceAndTxSerialization()
    {
        // Phase A: PHY periodic 500 ms broadcast + explicit SendBroadcastBeacon() straddling
        // active serving-cell NPDSCH and NPDCCH bursts.
        {
            DlTxRecorder txRec;
            DlBeaconObserver beaconObs;
            DlDciObserver dciObs;
            DlNpdschObserver npdschObs;
            PhyRxTraceObserver rxObs;
            NtnTestCleanupGuard cleanup;

            constexpr double dlFreqHz = 2170.0e6;
            constexpr double enbTxPowerDbm = 43.0;
            constexpr double ueNfDb = 7.0;
            constexpr double targetSnrDb = 20.0;
            constexpr uint16_t ueRnti = 1001;
            const double dlNoise180kDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + ueNfDb +
                                          10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
            const double lossDb = enbTxPowerDbm - (dlNoise180kDbm + targetSnrDb);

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
            ntnModel->SetAttribute("OscillatorDriftPpm", DoubleValue(0.0));
            ntnModel->SetAttribute("DlAfcTrackingPeriod", TimeValue(Seconds(0)));

            auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
            auto dlDelay = CreateObject<ConstantSpeedPropagationDelayModel>();
            auto dlLoss = CreateObject<MatrixPropagationLossModel>();
            dlLoss->SetDefaultLoss(lossDb);
            dlChannel->SetPropagationDelayModel(dlDelay);
            dlChannel->AddPropagationLossModel(dlLoss);

            auto enbPhy = CreateObject<NbIotEnbPhy>();
            enbPhy->SetAttribute("BeaconPeriod", TimeValue(MilliSeconds(500)));
            enbPhy->SetCellId(1);
            enbPhy->SetDlCenterFrequencyHz(dlFreqHz);
            enbPhy->SetTxPowerDbm(enbTxPowerDbm);
            enbPhy->SetMobility(satMob);
            enbPhy->SetNtnModel(ntnModel);
            enbPhy->SetTxChannel(dlChannel);

            auto uePhy = CreateObject<NbIotUePhy>();
            uePhy->SetCellId(1);
            uePhy->SetImsi(1);
            uePhy->SetRnti(ueRnti);
            uePhy->SetDlCenterFrequencyHz(dlFreqHz);
            uePhy->SetNoiseFigureDb(ueNfDb);
            uePhy->SetMobility(ueMob);
            uePhy->SetNtnModel(ntnModel);
            uePhy->SetChannel(dlChannel);
            uePhy->GetErrorModel()->AssignStreams(620);
            uePhy->SetBeaconRxCallback(MakeCallback(&DlBeaconObserver::OnBeaconRx, &beaconObs));
            uePhy->SetDciRxCallback(MakeCallback(&DlDciObserver::OnDciRx, &dciObs));
            uePhy->SetNpdschRxCallback(MakeCallback(&DlNpdschObserver::OnNpdschRx, &npdschObs));
            uePhy->TraceConnectWithoutContext("RxTrace",
                                              MakeCallback(&PhyRxTraceObserver::OnRx, &rxObs));

            cleanup.Track(enbPhy);
            cleanup.Track(uePhy);
            cleanup.Track(ntnModel);
            cleanup.Track(dlChannel);

            dlChannel->TraceConnectWithoutContext("TxSigParams",
                                                  MakeCallback(&DlTxRecorder::OnTx, &txRec));

            uePhy->StartOperation();
            enbPhy->StartOperation(); // Initial broadcast at t=1 ms, periodic at 501 ms, 1001+ ms.

            // MCS 13, I_SF=7 (10 SF), R=2 -> 20 ms NPDSCH. Without self-interference: +22.71 dB
            // (BLER=0). With self-interference (SINR<=0 dB): +2.67 dB vs sinr50=+8.3 dB (BLER=1).
            NbIotDci npdschDci;
            npdschDci.format = NbIotDciFormat::DCI_N1;
            npdschDci.rnti = ueRnti;
            npdschDci.mcs = 13;
            npdschDci.resourceIndex = 7;
            npdschDci.numTones = NB_IOT_NUM_SUBCARRIERS_15KHZ;
            npdschDci.scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
            npdschDci.repetitions = 2;
            npdschDci.harqProcessId = 0;
            npdschDci.ndi = true;
            npdschDci.tbsBits = NbIotSpec::GetDlTbsBits(npdschDci.mcs, npdschDci.resourceIndex);

            NbIotDci npdschDci2 = npdschDci;
            npdschDci2.harqProcessId = 1;

            // Straddle periodic beacon #1 (t=501 ms) with 20 ms NPDSCH [495, 515] ms
            // preceded by its scheduling NPDCCH [489, 491] ms (k0 = 4 ms).
            Simulator::Schedule(MilliSeconds(489),
                                &NbIotEnbPhy::SendNpdcch,
                                enbPhy,
                                npdschDci,
                                static_cast<uint16_t>(2));
            Simulator::Schedule(MilliSeconds(495),
                                &NbIotEnbPhy::SendNpdsch,
                                enbPhy,
                                npdschDci,
                                Create<Packet>(32));
            // Straddle periodic beacon #2 (t=1001..1015 ms) with 40 ms NPDCCH [995, 1035] ms.
            Simulator::Schedule(MilliSeconds(995), &NbIotEnbPhy::SendNpdcch, enbPhy, npdschDci, 40);
            // Straddle explicit SendBroadcastBeacon() at t=1205 ms with 20 ms NPDSCH [1200, 1220]
            // preceded by its scheduling NPDCCH [1194, 1196] ms (k0 = 4 ms).
            Simulator::Schedule(MilliSeconds(1194),
                                &NbIotEnbPhy::SendNpdcch,
                                enbPhy,
                                npdschDci2,
                                static_cast<uint16_t>(2));
            Simulator::Schedule(MilliSeconds(1200),
                                &NbIotEnbPhy::SendNpdsch,
                                enbPhy,
                                npdschDci2,
                                Create<Packet>(32));
            Simulator::Schedule(MilliSeconds(1205), &NbIotEnbPhy::SendBroadcastBeacon, enbPhy);

            Simulator::Stop(MilliSeconds(1350));
            Simulator::Run();

            uint32_t npbchTxCount = 0;
            uint32_t npbchWithSib31 = 0;
            uint32_t sib31NpdschCount = 0;
            for (const auto& b : txRec.bursts)
            {
                if (b.channelType == NbIotChannelType::NPBCH)
                {
                    npbchTxCount++;
                    if (b.sib31Valid)
                    {
                        npbchWithSib31++;
                    }
                }
                else if (b.channelType == NbIotChannelType::NPDSCH && b.sib31Valid)
                {
                    sib31NpdschCount++;
                }
            }

            std::vector<PhyRxRecord> unicastNpdschRx;
            std::vector<PhyRxRecord> unicastNpdcchRx;
            for (const auto& rec : rxObs.records)
            {
                if (rec.rnti != ueRnti)
                {
                    continue;
                }
                if (rec.channelType == NbIotChannelType::NPDSCH)
                {
                    unicastNpdschRx.push_back(rec);
                }
                else if (rec.channelType == NbIotChannelType::NPDCCH)
                {
                    unicastNpdcchRx.push_back(rec);
                }
            }

            const double expectedNpdschSinrDb =
                targetSnrDb + 10.0 * std::log10(std::pow(2.0, 0.90));
            const double expectedNpdcchSinrDb =
                targetSnrDb + 10.0 * std::log10(std::pow(40.0, 0.90));

            NS_TEST_EXPECT_MSG_EQ(txRec.CountSameCellOverlaps(1),
                                  0u,
                                  "Serving cell NPBCH, SIB31-NB NPDSCH, NPDCCH, and NPDSCH must "
                                  "not overlap in time on DL channel");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(npbchTxCount,
                                        4u,
                                        "All 4 scheduled/explicit NPBCH bursts must transmit");
            NS_TEST_EXPECT_MSG_EQ(npbchWithSib31,
                                  0u,
                                  "NPBCH bursts must never carry SIB31-NB");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(sib31NpdschCount,
                                        1u,
                                        "SIB31-NB must be broadcast on NPDSCH");
            NS_TEST_EXPECT_MSG_EQ(beaconObs.events.size(),
                                  npbchTxCount,
                                  "All NPBCH bursts must decode cleanly without self-interference");
            NS_TEST_EXPECT_MSG_EQ(uePhy->GetCachedSib31().valid,
                                  true,
                                  "UE must retain valid SIB31-NB from NPDSCH");
            NS_TEST_EXPECT_MSG_EQ(dciObs.events.size(),
                                  3u,
                                  "All 3 unicast NPDCCH bursts (including straddling 40-rep "
                                  "NPDCCH) must decode cleanly");
            NS_TEST_EXPECT_MSG_EQ(npdschObs.totalCount,
                                  2u,
                                  "Both unicast NPDSCH bursts must reach NpdschRxCallback");
            NS_TEST_EXPECT_MSG_EQ(npdschObs.successCount,
                                  2u,
                                  "Both MCS 13 NPDSCH bursts straddling beacons must decode "
                                  "(no <= 0 dB self-interference collapse)");

            NS_TEST_ASSERT_MSG_EQ(unicastNpdschRx.size(),
                                  2u,
                                  "Both unicast NPDSCH bursts must appear in RxTrace");
            for (const auto& rec : unicastNpdschRx)
            {
                NS_TEST_EXPECT_MSG_EQ(rec.success,
                                      true,
                                      "Unicast NPDSCH must succeed without self-interference");
                NS_TEST_EXPECT_MSG_EQ_TOL(
                    rec.combinedSinrDb,
                    expectedNpdschSinrDb,
                    0.15,
                    "Unicast NPDSCH must achieve full +22.71 dB thermal SINR (not <= 0 dB "
                    "single-rep self-interference)");
            }
            NS_TEST_EXPECT_MSG_EQ(unicastNpdcchRx.size(),
                                  3u,
                                  "All 3 unicast NPDCCH bursts must appear in RxTrace");
            for (const auto& rec : unicastNpdcchRx)
            {
                NS_TEST_EXPECT_MSG_EQ(rec.success,
                                      true,
                                      "Unicast NPDCCH must succeed without self-interference");
            }
            if (unicastNpdcchRx.size() >= 2u)
            {
                NS_TEST_EXPECT_MSG_EQ_TOL(
                    unicastNpdcchRx[1].combinedSinrDb,
                    expectedNpdcchSinrDb,
                    0.15,
                    "Straddling 40-rep unicast NPDCCH must achieve full +34.42 dB thermal SINR "
                    "(not -20 dB drop from serving-cell self-interference)");
            }
        }

        // Phase B: Direct ComputeInterferenceWatts() check:
        // B1: Same-cell DL overlap -> ZERO self-interference (+20 dB SNR, BLER=0).
        // B2: Inter-cell DL overlap (cell 2 at equal RX power) -> ~0 dB SINR, BLER=1.
        // B3: Intra-cell UL overlap (UE1 + UE2 in cell 1 at equal RX power) -> ~0 dB SINR, BLER=1.
        {
            DlBeaconObserver beaconObs;
            DlDciObserver dciObs;
            DlNpdschObserver npdschObs;
            PhyRxTraceObserver ueRxObs;
            PhyRxTraceObserver enbRxObs;
            NtnTestCleanupGuard cleanup;

            constexpr double dlFreqHz = 925.0e6;
            constexpr double ulFreqHz = 880.0e6;
            constexpr double enbTxPowerDbm = 43.0;
            constexpr double ueTxPowerDbm = 23.0;
            constexpr double ueNfDb = 7.0;
            constexpr double enbNfDb = 5.0;
            constexpr double targetSnrDb = 20.0;
            constexpr uint16_t ue1Rnti = 1001;
            constexpr uint16_t ue2Rnti = 1002;

            const double dlNoise180kDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + ueNfDb +
                                          10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
            const double ulNoise180kDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + enbNfDb +
                                          10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
            const double dlLossDb = enbTxPowerDbm - (dlNoise180kDbm + targetSnrDb);
            const double ulLossDb = ueTxPowerDbm - (ulNoise180kDbm + targetSnrDb);
            const double expectedEqualInterfSinrDb =
                NbIotSpec::LinearToDb(1.0 / (1.0 + NbIotSpec::DbToLinear(-targetSnrDb)));

            auto enb1Node = CreateObject<Node>();
            auto enb2Node = CreateObject<Node>();
            auto ue1Node = CreateObject<Node>();
            auto ue2Node = CreateObject<Node>();

            auto enb1Mob = CreateObject<ConstantPositionMobilityModel>();
            auto enb2Mob = CreateObject<ConstantPositionMobilityModel>();
            auto ue1Mob = CreateObject<ConstantPositionMobilityModel>();
            auto ue2Mob = CreateObject<ConstantPositionMobilityModel>();
            enb1Mob->SetPosition(Vector(0.0, 0.0, 0.0));
            enb2Mob->SetPosition(Vector(600.0, 0.0, 0.0));
            ue1Mob->SetPosition(Vector(300.0, 0.0, 0.0));
            ue2Mob->SetPosition(Vector(300.0, 1.0, 0.0));
            enb1Node->AggregateObject(enb1Mob);
            enb2Node->AggregateObject(enb2Mob);
            ue1Node->AggregateObject(ue1Mob);
            ue2Node->AggregateObject(ue2Mob);

            auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
            auto dlDelay = CreateObject<ConstantSpeedPropagationDelayModel>();
            auto dlLoss = CreateObject<MatrixPropagationLossModel>();
            dlLoss->SetLoss(enb1Mob, ue1Mob, dlLossDb, true);
            dlLoss->SetLoss(enb2Mob, ue1Mob, dlLossDb, true);
            dlChannel->SetPropagationDelayModel(dlDelay);
            dlChannel->AddPropagationLossModel(dlLoss);

            auto ulChannel = CreateObject<MultiModelSpectrumChannel>();
            auto ulDelay = CreateObject<ConstantSpeedPropagationDelayModel>();
            auto ulLoss = CreateObject<MatrixPropagationLossModel>();
            ulLoss->SetLoss(ue1Mob, enb1Mob, ulLossDb, true);
            ulLoss->SetLoss(ue2Mob, enb1Mob, ulLossDb, true);
            ulChannel->SetPropagationDelayModel(ulDelay);
            ulChannel->AddPropagationLossModel(ulLoss);

            auto enb1Phy = CreateObject<NbIotEnbPhy>();
            enb1Phy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
            enb1Phy->SetCellId(1);
            enb1Phy->SetDlCenterFrequencyHz(dlFreqHz);
            enb1Phy->SetUlCenterFrequencyHz(ulFreqHz);
            enb1Phy->SetTxPowerDbm(enbTxPowerDbm);
            enb1Phy->SetNoiseFigureDb(enbNfDb);
            enb1Phy->SetMobility(enb1Mob);
            enb1Phy->SetTxChannel(dlChannel);
            enb1Phy->SetChannel(ulChannel);
            enb1Phy->GetErrorModel()->AssignStreams(621);
            enb1Phy->TraceConnectWithoutContext("RxTrace",
                                                MakeCallback(&PhyRxTraceObserver::OnRx, &enbRxObs));

            auto enb2Phy = CreateObject<NbIotEnbPhy>();
            enb2Phy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
            enb2Phy->SetCellId(2);
            enb2Phy->SetDlCenterFrequencyHz(dlFreqHz);
            enb2Phy->SetTxPowerDbm(enbTxPowerDbm);
            enb2Phy->SetMobility(enb2Mob);
            enb2Phy->SetTxChannel(dlChannel);

            auto ue1Phy = CreateObject<NbIotUePhy>();
            ue1Phy->SetCellId(1);
            ue1Phy->SetImsi(1);
            ue1Phy->SetRnti(ue1Rnti);
            ue1Phy->SetDlCenterFrequencyHz(dlFreqHz);
            ue1Phy->SetUlCenterFrequencyHz(ulFreqHz);
            ue1Phy->SetTxPowerDbm(ueTxPowerDbm);
            ue1Phy->SetNoiseFigureDb(ueNfDb);
            ue1Phy->SetMobility(ue1Mob);
            ue1Phy->SetChannel(dlChannel);
            ue1Phy->SetTxChannel(ulChannel);
            ue1Phy->GetErrorModel()->AssignStreams(622);
            ue1Phy->SetBeaconRxCallback(MakeCallback(&DlBeaconObserver::OnBeaconRx, &beaconObs));
            ue1Phy->SetDciRxCallback(MakeCallback(&DlDciObserver::OnDciRx, &dciObs));
            ue1Phy->SetNpdschRxCallback(MakeCallback(&DlNpdschObserver::OnNpdschRx, &npdschObs));
            ue1Phy->TraceConnectWithoutContext("RxTrace",
                                               MakeCallback(&PhyRxTraceObserver::OnRx, &ueRxObs));

            auto ue2Phy = CreateObject<NbIotUePhy>();
            ue2Phy->SetCellId(1);
            ue2Phy->SetImsi(2);
            ue2Phy->SetRnti(ue2Rnti);
            ue2Phy->SetDlCenterFrequencyHz(dlFreqHz);
            ue2Phy->SetUlCenterFrequencyHz(ulFreqHz);
            ue2Phy->SetTxPowerDbm(ueTxPowerDbm);
            ue2Phy->SetMobility(ue2Mob);
            ue2Phy->SetTxChannel(ulChannel);

            cleanup.Track(enb1Phy);
            cleanup.Track(enb2Phy);
            cleanup.Track(ue1Phy);
            cleanup.Track(ue2Phy);
            cleanup.Track(dlChannel);
            cleanup.Track(ulChannel);

            enb1Phy->StartOperation();
            ue1Phy->StartOperation();

            auto makeDlBurst = [&](Ptr<NbIotEnbPhy> srcEnb,
                                   uint16_t cellId,
                                   uint16_t rnti,
                                   NbIotChannelType ch,
                                   uint8_t mcs,
                                   uint16_t reps,
                                   Time dur) {
                auto params = Create<NbIotSpectrumSignalParameters>();
                params->cellId = cellId;
                params->rnti = rnti;
                params->channelType = ch;
                params->scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
                params->startTone = 0;
                params->numTones = NB_IOT_NUM_SUBCARRIERS_15KHZ;
                params->mcs = mcs;
                params->resourceIndex = 7;
                params->repetitions = reps;
                params->dci.format = NbIotDciFormat::DCI_N1;
                params->dci.rnti = rnti;
                params->dci.mcs = mcs;
                params->dci.resourceIndex = 7;
                params->dci.repetitions = 1;
                params->dci.schedulingDelayMs = 4;
                params->duration = dur;
                params->txPhy = srcEnb;
                params->txAntenna = DynamicCast<AntennaModel>(srcEnb->GetAntenna());
                params->psd = NbIotSpectrumValueHelper::CreateTxPowerSpectralDensity(
                    dlFreqHz,
                    NbIotSubcarrierSpacing::SCS_15_KHZ,
                    enbTxPowerDbm,
                    0,
                    NB_IOT_NUM_SUBCARRIERS_15KHZ);
                return params;
            };

            // Pre-B1a scheduling NPDCCH (t=4..6 ms, k0 = 4 ms before B1a NPDSCH at t=10 ms).
            Simulator::Schedule(MilliSeconds(4), [&]() {
                auto p = makeDlBurst(enb1Phy,
                                     1,
                                     ue1Rnti,
                                     NbIotChannelType::NPDCCH,
                                     13,
                                     2,
                                     MilliSeconds(2));
                dlChannel->StartTx(p);
            });

            // B1a (t=10..20 ms): Serving cell 1 NPDSCH overlapped by serving cell 1 NPBCH [14..15].
            Simulator::Schedule(MilliSeconds(10), [&]() {
                auto p = makeDlBurst(enb1Phy,
                                     1,
                                     ue1Rnti,
                                     NbIotChannelType::NPDSCH,
                                     13,
                                     1,
                                     MilliSeconds(10));
                p->packet = Create<Packet>(32);
                dlChannel->StartTx(p);
            });
            Simulator::Schedule(MilliSeconds(14), [&]() {
                auto p = makeDlBurst(enb1Phy,
                                     1,
                                     0,
                                     NbIotChannelType::NPBCH,
                                     0,
                                     64,
                                     MilliSeconds(1));
                dlChannel->StartTx(p);
            });

            // B1b (t=40..50 ms): Serving cell 1 NPDCCH overlapped by serving cell 1 broadcast
            // SIB31-NB NPDSCH [44..48].
            Simulator::Schedule(MilliSeconds(40), [&]() {
                auto p = makeDlBurst(enb1Phy,
                                     1,
                                     ue1Rnti,
                                     NbIotChannelType::NPDCCH,
                                     0,
                                     1,
                                     MilliSeconds(10));
                dlChannel->StartTx(p);
            });
            Simulator::Schedule(MilliSeconds(44), [&]() {
                auto p = makeDlBurst(enb1Phy,
                                     1,
                                     0,
                                     NbIotChannelType::NPDSCH,
                                     0,
                                     1,
                                     MilliSeconds(4));
                p->sib31.valid = true;
                p->sib31.payloadMode = NbIotNtnPayloadMode::NTN_REGENERATIVE;
                p->sib31.orbitType = NbIotNtnOrbitType::LEO;
                p->sib31.epochTime = Simulator::Now();
                p->sib31.ulSyncValidityDuration = Seconds(10.0);
                dlChannel->StartTx(p);
            });

            // Pre-B2 scheduling NPDCCH (t=74..76 ms, k0 = 4 ms before B2 NPDSCH at t=80 ms).
            Simulator::Schedule(MilliSeconds(74), [&]() {
                auto p = makeDlBurst(enb1Phy,
                                     1,
                                     ue1Rnti,
                                     NbIotChannelType::NPDCCH,
                                     13,
                                     2,
                                     MilliSeconds(2));
                dlChannel->StartTx(p);
            });

            // B2 (t=80..90 ms): Serving cell 1 NPDSCH overlapped by neighbor cell 2 NPDSCH [84..88]
            // at equal RX power -> must still suffer inter-cell interference (~-0.04 dB).
            Simulator::Schedule(MilliSeconds(80), [&]() {
                auto p = makeDlBurst(enb1Phy,
                                     1,
                                     ue1Rnti,
                                     NbIotChannelType::NPDSCH,
                                     13,
                                     1,
                                     MilliSeconds(10));
                p->packet = Create<Packet>(32);
                dlChannel->StartTx(p);
            });
            Simulator::Schedule(MilliSeconds(84), [&]() {
                auto p = makeDlBurst(enb2Phy,
                                     2,
                                     2002,
                                     NbIotChannelType::NPDSCH,
                                     0,
                                     1,
                                     MilliSeconds(4));
                dlChannel->StartTx(p);
            });

            // B3 (t=120 ms): Two different UEs in cell 1 transmit simultaneous colliding
            // NPUSCH_F1 on the exact same 12 tones -> must still suffer intra-cell UL interference.
            NbIotDci ulDci1;
            ulDci1.format = NbIotDciFormat::DCI_N0;
            ulDci1.rnti = ue1Rnti;
            ulDci1.mcs = 13;
            ulDci1.resourceIndex = 3;
            ulDci1.numTones = NB_IOT_NUM_SUBCARRIERS_15KHZ;
            ulDci1.scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
            ulDci1.startSubcarrier = 0;
            ulDci1.repetitions = 1;
            ulDci1.tbsBits = NbIotSpec::GetUlTbsBits(ulDci1.mcs, ulDci1.resourceIndex);

            NbIotDci ulDci2 = ulDci1;
            ulDci2.rnti = ue2Rnti;

            bool ul1Sent = false;
            bool ul2Sent = false;
            Simulator::Schedule(MilliSeconds(120), [&]() {
                ul1Sent = ue1Phy->SendNpuschF1(ulDci1, Create<Packet>(16));
                ul2Sent = ue2Phy->SendNpuschF1(ulDci2, Create<Packet>(16));
            });

            Simulator::Stop(MilliSeconds(150));
            Simulator::Run();

            std::vector<PhyRxRecord> ue1Targeted;
            for (const auto& rec : ueRxObs.records)
            {
                if (rec.rnti == ue1Rnti)
                {
                    ue1Targeted.push_back(rec);
                }
            }

            NS_TEST_EXPECT_MSG_EQ(ue1Targeted.size(),
                                  5u,
                                  "UE1 must trace pre-B1a NPDCCH, B1a NPDSCH, B1b NPDCCH, "
                                  "pre-B2 NPDCCH, and B2 inter-cell NPDSCH");
            if (ue1Targeted.size() == 5u)
            {
                // B1a: Same-cell DL NPDSCH + NPBCH -> exact +20.0 dB SNR, decode success.
                NS_TEST_EXPECT_MSG_EQ(ue1Targeted[1].channelType,
                                      NbIotChannelType::NPDSCH,
                                      "Record 1 must be B1a NPDSCH");
                NS_TEST_EXPECT_MSG_EQ(ue1Targeted[1].success,
                                      true,
                                      "Same-cell NPBCH overlap must not fail serving NPDSCH");
                NS_TEST_EXPECT_MSG_EQ_TOL(
                    ue1Targeted[1].combinedSinrDb,
                    targetSnrDb,
                    0.1,
                    "ComputeInterferenceWatts() must exclude serving-cell DL self-interference");

                // B1b: Same-cell DL NPDCCH + broadcast SIB31-NB NPDSCH -> exact +20.0 dB SNR.
                NS_TEST_EXPECT_MSG_EQ(ue1Targeted[2].channelType,
                                      NbIotChannelType::NPDCCH,
                                      "Record 2 must be B1b NPDCCH");
                NS_TEST_EXPECT_MSG_EQ(
                    ue1Targeted[2].success,
                    true,
                    "Same-cell broadcast NPDSCH overlap must not fail serving NPDCCH");
                NS_TEST_EXPECT_MSG_EQ_TOL(
                    ue1Targeted[2].combinedSinrDb,
                    targetSnrDb,
                    0.1,
                    "Serving-cell DL NPDCCH must experience zero self-interference");

                // B2: Inter-cell DL NPDSCH (cell 2 vs cell 1) -> full interference (~-0.04 dB).
                NS_TEST_EXPECT_MSG_EQ(ue1Targeted[4].channelType,
                                      NbIotChannelType::NPDSCH,
                                      "Record 4 must be B2 inter-cell interfered NPDSCH");
                NS_TEST_EXPECT_MSG_EQ(ue1Targeted[4].success,
                                      false,
                                      "Equal-power neighbor cell 2 DL interference must fail MCS "
                                      "13 NPDSCH");
                NS_TEST_EXPECT_MSG_EQ_TOL(
                    ue1Targeted[4].combinedSinrDb,
                    expectedEqualInterfSinrDb,
                    0.1,
                    "Inter-cell DL co-channel interference must still be summed in "
                    "ComputeInterferenceWatts()");
            }
            NS_TEST_EXPECT_MSG_EQ(beaconObs.events.size(),
                                  2u,
                                  "Initial and overlapping same-cell NPBCH bursts must decode "
                                  "cleanly");
            NS_TEST_EXPECT_MSG_EQ(npdschObs.successCount,
                                  1u,
                                  "B1a same-cell NPDSCH must decode while B2 inter-cell "
                                  "interfered NPDSCH fails");
            NS_TEST_EXPECT_MSG_EQ(dciObs.events.size(),
                                  3u,
                                  "Pre-B1a, B1b, and pre-B2 NPDCCH bursts must deliver DCI "
                                  "callbacks");

            // B3: Intra-cell UL overlap from two different UEs in cell 1 -> full interference.
            NS_TEST_ASSERT_MSG_EQ(ul1Sent, true, "UE1 UL NPUSCH_F1 must start TX");
            NS_TEST_ASSERT_MSG_EQ(ul2Sent, true, "UE2 UL NPUSCH_F1 must start TX");
            NS_TEST_ASSERT_MSG_EQ(enbRxObs.records.size(),
                                  2u,
                                  "eNB must trace both colliding intra-cell UL NPUSCH_F1 bursts");
            for (const auto& rec : enbRxObs.records)
            {
                NS_TEST_EXPECT_MSG_EQ(rec.success,
                                      false,
                                      "Colliding intra-cell UL NPUSCH_F1 from two UEs must fail");
                NS_TEST_EXPECT_MSG_EQ_TOL(
                    rec.combinedSinrDb,
                    expectedEqualInterfSinrDb,
                    0.1,
                    "Intra-cell UL interference between distinct UEs must remain preserved");
            }
        }

        // Phase C: Full MAC+PHY NTN LEO 600 km E2E DL stream straddling default periodic
        // broadcasts (501, 641, 1001, 1281, 1501, 1921, 2561 ms) + periodic SIB31-NB refresh.
        {
            DlTxRecorder txRec;
            PhyRxTraceObserver ueRxObs;
            DlSduRxObserver dlSduObs;
            NtnTestCleanupGuard cleanup;

            NodeContainer satNodes;
            satNodes.Create(1);
            NodeContainer ueNodes;
            ueNodes.Create(1);

            NbIotHelper::InstallLeoSatelliteMobility(satNodes.Get(0), 600.0, 53.0, 0.0, 0.0);
            NbIotHelper::InstallGroundGeocentricMobility(ueNodes.Get(0), 2.0, 2.0, 0.0);

            auto ceConfigs = NbIotSpec::GetDefaultNtnCeConfigs(NbIotNtnOrbitType::LEO);
            // MCS 12 (sinr50=+7.0 dB), I_SF=7 (10 SF, 285 B TB), R=2 -> 20 ms NPDSCH.
            // True LEO Rural SNR (~+18.5 dB, combined ~+21.2 dB) gives BLER ~ 0, whereas any
            // serving-cell self-interference (<= 0 dB, combined ~+2.7 dB) causes BLER > 99.9%.
            ceConfigs[0].npdcchRepetitions = 2;
            ceConfigs[0].npdschRepetitions = 2;
            ceConfigs[0].defaultDlMcs = 12;
            ceConfigs[0].defaultDlSfIndex = 7;

            auto helper = CreateObject<NbIotHelper>();
            helper->ConfigureNtn(NbIotNtnPayloadMode::NTN_REGENERATIVE,
                                 NbIotNtnOrbitType::LEO,
                                 "Rural",
                                 2170.0e6,
                                 1980.0e6,
                                 false);
            helper->SetCeConfigs(ceConfigs);
            helper->SetNtnAttribute("UlSyncValidityDuration", TimeValue(Seconds(5.5)));
            helper->SetEnbMacAttribute("HarqFeedbackDisabled", BooleanValue(true));

            NetDeviceContainer enbDevs = helper->InstallEnbDevice(satNodes);
            NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
            helper->Attach(ueDevs, enbDevs.Get(0));
            helper->AssignStreams(enbDevs, ueDevs, 630);

            auto enbDev = DynamicCast<NbIotEnbNetDevice>(enbDevs.Get(0));
            auto ueDev = DynamicCast<NbIotUeNetDevice>(ueDevs.Get(0));
            ueDev->GetMac()->SetForcedCeLevel(NbIotCoverageLevel::CE0);

            cleanup.Track(helper);
            cleanup.Track(enbDev);
            cleanup.Track(ueDev);

            helper->GetDownlinkChannel()->TraceConnectWithoutContext(
                "TxSigParams",
                MakeCallback(&DlTxRecorder::OnTx, &txRec));
            ueDev->GetPhy()->TraceConnectWithoutContext(
                "RxTrace",
                MakeCallback(&PhyRxTraceObserver::OnRx, &ueRxObs));
            ueDev->GetMac()->SetDlSduRxCallback(MakeCallback(&DlSduRxObserver::OnDlSdu, &dlSduObs));

            // Connect UE via initial UL SDU at t=100 ms.
            Simulator::Schedule(MilliSeconds(100),
                                &NbIotUeMac::EnqueueUlSdu,
                                ueDev->GetMac(),
                                Create<Packet>(32));

            // Schedule 7 DL SDUs whose 20 ms NPDSCH bursts straddle 501, 641, 1001, 1281,
            // 1501, 1921, and 2561 ms (covering 500, 640, 1280, and 2560 ms broadcast grids).
            constexpr uint32_t dlSduBytes = 200;
            const std::array<uint64_t, 7> dlTimesMs = {490, 630, 990, 1270, 1490, 1910, 2550};
            for (uint64_t tMs : dlTimesMs)
            {
                Simulator::Schedule(MilliSeconds(tMs),
                                    &NbIotEnbMac::EnqueueDlSdu,
                                    enbDev->GetMac(),
                                    ueDev->GetImsi(),
                                    Create<Packet>(dlSduBytes));
            }

            Simulator::Stop(Seconds(6.0));
            Simulator::Run();

            const uint16_t ueRnti = ueDev->GetMac()->GetRnti();
            uint32_t npbchCount = 0;
            uint32_t npbchWithSib31 = 0;
            uint32_t sib31NpdschCount = 0;
            for (const auto& b : txRec.bursts)
            {
                if (b.channelType == NbIotChannelType::NPBCH)
                {
                    npbchCount++;
                    if (b.sib31Valid)
                    {
                        npbchWithSib31++;
                    }
                }
                else if (b.channelType == NbIotChannelType::NPDSCH && b.sib31Valid)
                {
                    sib31NpdschCount++;
                }
            }

            uint32_t unicastDlCount = 0;
            double minUnicastDlSinrDb = 1e9;
            for (const auto& rec : ueRxObs.records)
            {
                if (ueRnti != 0 && rec.rnti == ueRnti &&
                    (rec.channelType == NbIotChannelType::NPDCCH ||
                     rec.channelType == NbIotChannelType::NPDSCH))
                {
                    unicastDlCount++;
                    minUnicastDlSinrDb = std::min(minUnicastDlSinrDb, rec.combinedSinrDb);
                }
            }

            NS_TEST_ASSERT_MSG_NE(ueRnti, 0u, "UE must complete initial RA and obtain C-RNTI");
            NS_TEST_EXPECT_MSG_EQ(npbchWithSib31,
                                  0u,
                                  "E2E NTN NPBCH bursts must never carry SIB31-NB");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(npbchCount,
                                        2u,
                                        "E2E NTN eNB must transmit periodic NPBCH over 6.0 s");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(sib31NpdschCount,
                                        2u,
                                        "E2E NTN eNB must broadcast periodic SIB31-NB on NPDSCH "
                                        "over 6.0 s");
            NS_TEST_EXPECT_MSG_EQ(txRec.CountSameCellOverlaps(1),
                                  0u,
                                  "E2E serving-cell DL bursts (NPBCH, SIB31-NB NPDSCH, NPDCCH, "
                                  "NPDSCH) must have zero temporal overlap");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(unicastDlCount,
                                        14u,
                                        "All 7 DL SDU NPDCCH+NPDSCH pairs must be traced");
            NS_TEST_EXPECT_MSG_GT(minUnicastDlSinrDb,
                                  10.0,
                                  "No E2E unicast DL burst may suffer <= 0 dB self-interference "
                                  "collapse across periodic broadcasts");
            NS_TEST_EXPECT_MSG_EQ(dlSduObs.rxPackets,
                                  dlTimesMs.size(),
                                  "All 7 feedback-disabled DL SDUs straddling periodic broadcasts "
                                  "must arrive intact without self-interference drops");
            NS_TEST_EXPECT_MSG_EQ(dlSduObs.rxBytes,
                                  dlTimesMs.size() * dlSduBytes,
                                  "Reassembled E2E DL SDU byte count must match 7 * 200 bytes");
            NS_TEST_EXPECT_MSG_EQ(ueDev->GetPhy()->IsSib31Valid(),
                                  true,
                                  "Periodic SIB31-NB NPDSCH refresh must keep SIB31-NB valid at "
                                  "t=6.0 s (beyond 5.5 s UlSyncValidityDuration)");
            NS_TEST_EXPECT_MSG_GT(ueDev->GetPhy()->GetCachedSib31().epochTime,
                                  MilliSeconds(100),
                                  "Cached SIB31-NB epoch must advance via periodic NPDSCH refresh");
        }
    }

    void DoRun() override
    {
        VerifySib31OnNpdschAndNpbchClean();
        VerifyUePhySib31ChannelGatingErrorModelAndHarqIsolation();
        VerifyNoServingCellDlSelfInterferenceAndTxSerialization();
    }
};

/**
 * @ingroup nb-iot-tests
 * @brief Test suite for Rel-17 NB-IoT NTN geometry, timing, Doppler, and payload models.
 */
class NbIotNtnModelTestSuite : public TestSuite
{
  public:
    NbIotNtnModelTestSuite()
        : TestSuite("nb-iot-ntn-model", Type::UNIT)
    {
        AddTestCase(new NbIotNtnLeoModelTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new NbIotNtnGeoModelTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new NbIotNtnDlAfcTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new NbIotSib31NpdschAndDlSelfInterferenceTestCase(),
                    TestCase::Duration::QUICK);
    }
};

static NbIotNtnModelTestSuite g_nbIotNtnModelTestSuite;
