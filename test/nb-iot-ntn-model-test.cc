/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "ns3/boolean.h"
#include "ns3/constant-position-mobility-model.h"
#include "ns3/double.h"
#include "ns3/geocentric-constant-position-mobility-model.h"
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
#include "ns3/nb-iot-rrc.h"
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
 * @brief Passive observer for NbIotEnbPhy NPUSCH Format 2 HARQ-ACK/NACK evaluations.
 */
struct UlNpuschF2Observer
{
    uint32_t totalCount{0};   ///< Total NPUSCH Format 2 evaluation callbacks
    uint32_t successCount{0}; ///< Successful NPUSCH Format 2 decodes

    /**
     * @brief Record an NPUSCH Format 2 reception evaluation from NbIotEnbPhy.
     *
     * @param rnti UE C-RNTI.
     * @param harqId HARQ process ID.
     * @param ack Decoded ACK/NACK flag.
     * @param success True if decoded reliably.
     */
    void OnNpuschF2Rx(uint16_t /* rnti */, uint8_t /* harqId */, bool /* ack */, bool success)
    {
        totalCount++;
        if (success)
        {
            successCount++;
        }
    }
};

/**
 * @brief Passive spy for NbIotEnbPhy UL HARQ Chase-combining callbacks.
 */
struct UlHarqSpy
{
    uint32_t queryCount{0};  ///< Count of GetUlHarqPriorSinrCallback invocations
    uint32_t updateCount{0}; ///< Count of UpdateUlHarqSinrCallback invocations

    /**
     * @brief Return zero prior UL HARQ SINR while recording the query.
     *
     * @param rnti UE C-RNTI.
     * @param harqId HARQ process ID.
     * @param ndi New Data Indicator bit.
     * @return Always 0.0 linear prior SINR.
     */
    double OnGetPriorSinr(uint16_t /* rnti */, uint8_t /* harqId */, bool /* ndi */)
    {
        queryCount++;
        return 0.0;
    }

    /**
     * @brief Record an UL HARQ soft-buffer update callback.
     *
     * @param rnti UE C-RNTI.
     * @param harqId HARQ process ID.
     * @param ndi New Data Indicator bit.
     * @param combinedSinrLin Combined linear SINR.
     * @param success Decoding outcome.
     */
    void OnUpdateSinr(uint16_t /* rnti */,
                      uint8_t /* harqId */,
                      bool /* ndi */,
                      double /* combinedSinrLin */,
                      bool /* success */)
    {
        updateCount++;
    }
};

/**
 * @brief Passive observer for NbIotEnbPhy NprachCollision trace notifications.
 */
struct NprachCollisionObserver
{
    uint32_t count{0}; ///< Cumulative NprachCollision trace events

    /**
     * @brief Record an NprachCollision trace event.
     *
     * @param cellId Serving cell ID.
     * @param preambleId Colliding preamble index.
     */
    void OnCollision(uint16_t /* cellId */, uint32_t /* preambleId */)
    {
        count++;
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

/**
 * @brief Recorded NbIotPhy PhyState trace transition.
 */
struct PhyStateTransitionRecord
{
    Time time{Seconds(0)};                     ///< Simulation timestamp of state transition
    NbIotPhyState oldState{NbIotPhyState::IDLE}; ///< Previous PHY state
    NbIotPhyState newState{NbIotPhyState::IDLE}; ///< New PHY state
};

/**
 * @brief Passive observer for NbIotPhy PhyState trace notifications.
 */
struct PhyStateObserver
{
    std::vector<PhyStateTransitionRecord> transitions; ///< Chronological PHY state transitions

    /**
     * @brief Record a PHY state transition from PhyState trace.
     *
     * @param oldState Previous PHY state.
     * @param newState New PHY state.
     */
    void OnStateChange(NbIotPhyState oldState, NbIotPhyState newState)
    {
        transitions.push_back({Simulator::Now(), oldState, newState});
    }

    /**
     * @brief Count state transitions strictly inside the open interval (start, end).
     *
     * @param start Exclusive interval start timestamp.
     * @param end Exclusive interval end timestamp.
     * @return Number of transitions strictly between start and end.
     */
    uint32_t CountTransitionsStrictlyBetween(Time start, Time end) const
    {
        uint32_t count = 0;
        for (const auto& tr : transitions)
        {
            if (tr.time > start && tr.time < end)
            {
                count++;
            }
        }
        return count;
    }
};

/**
 * @brief Passive spy for NbIotUePhy DL HARQ Chase-combining callbacks.
 */
struct DlHarqSpy
{
    uint32_t queryCount{0};  ///< Count of GetDlHarqPriorSinrCallback invocations
    uint32_t updateCount{0}; ///< Count of UpdateDlHarqSinrCallback invocations

    /**
     * @brief Return zero prior DL HARQ SINR while recording the query.
     *
     * @param harqId HARQ process ID.
     * @param ndi New Data Indicator bit.
     * @return Always 0.0 linear prior SINR.
     */
    double OnGetPriorSinr(uint8_t /* harqId */, bool /* ndi */)
    {
        queryCount++;
        return 0.0;
    }

    /**
     * @brief Record a DL HARQ soft-buffer update callback.
     *
     * @param harqId HARQ process ID.
     * @param ndi New Data Indicator bit.
     * @param combinedSinrLin Combined linear SINR.
     * @param success Decoding outcome.
     */
    void OnUpdateSinr(uint8_t /* harqId */,
                      bool /* ndi */,
                      double /* combinedSinrLin */,
                      bool /* success */)
    {
        updateCount++;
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
        // B2: Inter-cell DL partial overlap (cell 2 [84..88] on [80..90] = 40% at equal RX power)
        //     -> time-weighted SINR ~ +3.87 dB, MCS 13 BLER ~ 1.
        // B3: Intra-cell UL full overlap (UE1 + UE2 in cell 1 at equal RX power) -> ~0 dB SINR.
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
            const double expectedPartial40PctInterfSinrDb =
                NbIotSpec::LinearToDb(1.0 / (0.4 + NbIotSpec::DbToLinear(-targetSnrDb)));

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
            // (4 ms / 10 ms = 40% overlap) at equal RX power -> time-weighted SINR ~ +3.87 dB.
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

                // B2: Inter-cell DL NPDSCH (cell 2 [84..88] vs cell 1 [80..90]) -> 40% overlap
                // time-weighted interference (~+3.87 dB), still failing MCS 13 (sinr50=+8.3 dB).
                NS_TEST_EXPECT_MSG_EQ(ue1Targeted[4].channelType,
                                      NbIotChannelType::NPDSCH,
                                      "Record 4 must be B2 inter-cell interfered NPDSCH");
                NS_TEST_EXPECT_MSG_EQ(ue1Targeted[4].success,
                                      false,
                                      "Equal-power neighbor cell 2 DL interference must fail MCS "
                                      "13 NPDSCH");
                NS_TEST_EXPECT_MSG_EQ_TOL(
                    ue1Targeted[4].combinedSinrDb,
                    expectedPartial40PctInterfSinrDb,
                    0.1,
                    "Inter-cell DL partial overlap (4 ms / 10 ms = 40%) must apply time-weighted "
                    "interference integration (+3.87 dB) rather than uniform peak interference");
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
 * @brief Verify 3GPP TR 36.763 / TR 38.811 inter-cell UL interference tracking, time-weighted
 * overlap interference integration across DL and UL, and NTN spot-beam roll-off on interferers.
 */
class NbIotInterCellUlTimeWeightedInterfAndBeamRolloffTestCase : public TestCase
{
  public:
    NbIotInterCellUlTimeWeightedInterfAndBeamRolloffTestCase()
        : TestCase("NB-IoT inter-cell UL interference, time-weighted overlap integration, and "
                   "interferer NTN beam roll-off")
    {
    }

  private:
    /**
     * @brief Helper to construct an UL NPUSCH Format 1 DCI with given tone allocation, RU index,
     * MCS, and repetition count.
     *
     * @param rnti Source UE C-RNTI.
     * @param mcs UL MCS index (0..13).
     * @param iRu Resource unit index I_RU (0..7).
     * @param numTones Number of 15 kHz subcarriers (1, 3, 6, or 12).
     * @param startTone First subcarrier index.
     * @param repetitions Repetition count R.
     * @param harqId UL HARQ process ID.
     * @param ndi New Data Indicator bit.
     * @return Populated NbIotDci structure.
     */
    static NbIotDci MakeUlF1Dci(uint16_t rnti,
                                uint8_t mcs,
                                uint8_t iRu,
                                uint8_t numTones,
                                uint8_t startTone,
                                uint16_t repetitions,
                                uint8_t harqId = 0,
                                bool ndi = true)
    {
        NbIotDci dci;
        dci.format = NbIotDciFormat::DCI_N0;
        dci.rnti = rnti;
        dci.mcs = mcs;
        dci.resourceIndex = iRu;
        dci.numTones = numTones;
        dci.scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
        dci.startSubcarrier = startTone;
        dci.repetitions = repetitions;
        dci.harqProcessId = harqId;
        dci.ndi = ndi;
        dci.tbsBits = NbIotSpec::GetUlTbsBits(mcs, iRu);
        return dci;
    }

    /**
     * @brief Helper to construct a DL NPDSCH DCI_N1 assignment.
     *
     * @param rnti Target UE C-RNTI.
     * @param mcs DL MCS index (0..13).
     * @param iSf Subframe index I_SF (0..7).
     * @param repetitions Repetition count R.
     * @param harqId DL HARQ process ID.
     * @param ndi New Data Indicator bit.
     * @return Populated NbIotDci structure.
     */
    static NbIotDci MakeDlDci(uint16_t rnti,
                              uint8_t mcs,
                              uint8_t iSf,
                              uint16_t repetitions,
                              uint8_t harqId = 0,
                              bool ndi = true)
    {
        NbIotDci dci;
        dci.format = NbIotDciFormat::DCI_N1;
        dci.rnti = rnti;
        dci.mcs = mcs;
        dci.resourceIndex = iSf;
        dci.numTones = NB_IOT_NUM_SUBCARRIERS_15KHZ;
        dci.scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
        dci.repetitions = repetitions;
        dci.schedulingDelayMs = 4;
        dci.harqProcessId = harqId;
        dci.ndi = ndi;
        dci.harqFeedbackDisabled = true;
        dci.tbsBits = NbIotSpec::GetDlTbsBits(mcs, iSf);
        return dci;
    }

    /**
     * @brief Sub-bug 1: Verify NbIotEnbPhy tracks non-serving-cell UL bursts (cellId != m_cellId)
     * as co-channel interferers across NPUSCH_F1, NPUSCH_F2, and NPRACH without leaking neighbor
     * traffic into serving-cell RxTrace, MAC callbacks, UL HARQ soft buffers, or intra-cell
     * NPRACH collision detection, and without interfering across orthogonal subcarriers.
     */
    void VerifyInterCellUlInterferenceAndServingCellIsolation()
    {
        PhyRxTraceObserver enbRxObs;
        UlNpuschF1Observer f1Obs;
        UlNpuschF2Observer f2Obs;
        UlNprachObserver nprachObs;
        UlHarqSpy harqSpy;
        NprachCollisionObserver collObs;
        NtnTestCleanupGuard cleanup;

        constexpr double ulFreqHz = 880.0e6;
        constexpr double ueTxPowerDbm = 23.0;
        constexpr double enbNfDb = 5.0;
        constexpr double targetSnrDb = 20.0;
        constexpr uint16_t ue1Rnti = 1001;
        constexpr uint16_t ue2Rnti = 2001;
        constexpr uint16_t ue2bRnti = 2002;

        const double ulNoise180kDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + enbNfDb +
                                      10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double ulLossDb = ueTxPowerDbm - (ulNoise180kDbm + targetSnrDb);

        auto enb1Node = CreateObject<Node>();
        auto ue1Node = CreateObject<Node>();
        auto ue2Node = CreateObject<Node>();
        auto ue2bNode = CreateObject<Node>();

        // Equidistant 300 m placement -> identical 1.000 us propagation delay for all UL links.
        auto enb1Mob = CreateObject<ConstantPositionMobilityModel>();
        auto ue1Mob = CreateObject<ConstantPositionMobilityModel>();
        auto ue2Mob = CreateObject<ConstantPositionMobilityModel>();
        auto ue2bMob = CreateObject<ConstantPositionMobilityModel>();
        enb1Mob->SetPosition(Vector(0.0, 0.0, 0.0));
        ue1Mob->SetPosition(Vector(300.0, 0.0, 0.0));
        ue2Mob->SetPosition(Vector(-300.0, 0.0, 0.0));
        ue2bMob->SetPosition(Vector(0.0, 300.0, 0.0));
        enb1Node->AggregateObject(enb1Mob);
        ue1Node->AggregateObject(ue1Mob);
        ue2Node->AggregateObject(ue2Mob);
        ue2bNode->AggregateObject(ue2bMob);

        auto ulChannel = CreateObject<MultiModelSpectrumChannel>();
        auto ulDelay = CreateObject<ConstantSpeedPropagationDelayModel>();
        auto ulLoss = CreateObject<MatrixPropagationLossModel>();
        ulLoss->SetLoss(ue1Mob, enb1Mob, ulLossDb, true);
        ulLoss->SetLoss(ue2Mob, enb1Mob, ulLossDb, true);
        ulLoss->SetLoss(ue2bMob, enb1Mob, ulLossDb, true);
        ulChannel->SetPropagationDelayModel(ulDelay);
        ulChannel->AddPropagationLossModel(ulLoss);

        auto enb1Phy = CreateObject<NbIotEnbPhy>();
        enb1Phy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
        enb1Phy->SetCellId(1);
        enb1Phy->SetUlCenterFrequencyHz(ulFreqHz);
        enb1Phy->SetNoiseFigureDb(enbNfDb);
        enb1Phy->SetMobility(enb1Mob);
        enb1Phy->SetChannel(ulChannel);
        enb1Phy->GetErrorModel()->AssignStreams(701);
        enb1Phy->TraceConnectWithoutContext("RxTrace",
                                            MakeCallback(&PhyRxTraceObserver::OnRx, &enbRxObs));
        enb1Phy->TraceConnectWithoutContext(
            "NprachCollision",
            MakeCallback(&NprachCollisionObserver::OnCollision, &collObs));
        enb1Phy->SetNpuschF1RxCallback(MakeCallback(&UlNpuschF1Observer::OnNpuschF1Rx, &f1Obs));
        enb1Phy->SetNpuschF2RxCallback(MakeCallback(&UlNpuschF2Observer::OnNpuschF2Rx, &f2Obs));
        enb1Phy->SetNprachRxCallback(MakeCallback(&UlNprachObserver::OnNprachRx, &nprachObs));
        enb1Phy->SetGetUlHarqPriorSinrCallback(MakeCallback(&UlHarqSpy::OnGetPriorSinr, &harqSpy));
        enb1Phy->SetUpdateUlHarqSinrCallback(MakeCallback(&UlHarqSpy::OnUpdateSinr, &harqSpy));

        auto ue1Phy = CreateObject<NbIotUePhy>();
        ue1Phy->SetCellId(1);
        ue1Phy->SetImsi(1);
        ue1Phy->SetRnti(ue1Rnti);
        ue1Phy->SetRaRnti(11);
        ue1Phy->SetUlCenterFrequencyHz(ulFreqHz);
        ue1Phy->SetTxPowerDbm(ueTxPowerDbm);
        ue1Phy->SetMobility(ue1Mob);
        ue1Phy->SetTxChannel(ulChannel);

        auto ue2Phy = CreateObject<NbIotUePhy>();
        ue2Phy->SetCellId(2);
        ue2Phy->SetImsi(2);
        ue2Phy->SetRnti(ue2Rnti);
        ue2Phy->SetRaRnti(21);
        ue2Phy->SetUlCenterFrequencyHz(ulFreqHz);
        ue2Phy->SetTxPowerDbm(ueTxPowerDbm);
        ue2Phy->SetMobility(ue2Mob);
        ue2Phy->SetTxChannel(ulChannel);

        auto ue2bPhy = CreateObject<NbIotUePhy>();
        ue2bPhy->SetCellId(2);
        ue2bPhy->SetImsi(3);
        ue2bPhy->SetRnti(ue2bRnti);
        ue2bPhy->SetRaRnti(22);
        ue2bPhy->SetUlCenterFrequencyHz(ulFreqHz);
        ue2bPhy->SetTxPowerDbm(ueTxPowerDbm);
        ue2bPhy->SetMobility(ue2bMob);
        ue2bPhy->SetTxChannel(ulChannel);

        cleanup.Track(enb1Phy);
        cleanup.Track(ue1Phy);
        cleanup.Track(ue2Phy);
        cleanup.Track(ue2bPhy);
        cleanup.Track(ulChannel);

        enb1Phy->StartOperation();

        const NbIotDci dci1Full =
            MakeUlF1Dci(ue1Rnti, 13, 3, NB_IOT_NUM_SUBCARRIERS_15KHZ, 0, 1); // 4 ms, 12 tones
        const NbIotDci dci2Full =
            MakeUlF1Dci(ue2Rnti, 0, 3, NB_IOT_NUM_SUBCARRIERS_15KHZ, 0, 1); // 4 ms, 12 tones
        const NbIotDci dci1Half = MakeUlF1Dci(ue1Rnti, 13, 1, 6, 0, 1);     // 4 ms, tones 0..5
        const NbIotDci dci2Half = MakeUlF1Dci(ue2Rnti, 0, 1, 6, 6, 1);      // 4 ms, tones 6..11

        size_t rxCountAfter1A = 99;
        uint32_t f1After1A = 99;
        uint32_t f2After1A = 99;
        uint32_t nprachAfter1A = 99;
        uint32_t harqUpdatesAfter1A = 99;
        uint64_t collCountAfter1A = 99;
        uint32_t collTraceAfter1A = 99;

        // Phase 1A (t=10..40 ms): Cell 2 UL bursts alone (NPUSCH_F1, NPUSCH_F2, and colliding
        // cell-2 NPRACH) must never leak into cell 1 decoding, traces, HARQ, or collision counts.
        Simulator::Schedule(MilliSeconds(10), [&]() {
            ue2Phy->SendNpuschF1(dci2Full, Create<Packet>(16));
        });
        Simulator::Schedule(MilliSeconds(20), [&]() {
            ue2Phy->SendNpuschF2(0, true, 1, NbIotSubcarrierSpacing::SCS_15_KHZ, 0);
        });
        Simulator::Schedule(MilliSeconds(30), [&]() {
            ue2Phy->SendNprachPreamble(5,
                                       NbIotCoverageLevel::CE0,
                                       NbIotNprachFormat::NPRACH_FORMAT_0,
                                       1,
                                       1);
            ue2bPhy->SendNprachPreamble(5,
                                        NbIotCoverageLevel::CE0,
                                        NbIotNprachFormat::NPRACH_FORMAT_0,
                                        1,
                                        1);
        });
        Simulator::Schedule(MilliSeconds(45), [&]() {
            rxCountAfter1A = enbRxObs.records.size();
            f1After1A = f1Obs.totalCount;
            f2After1A = f2Obs.totalCount;
            nprachAfter1A = nprachObs.count;
            harqUpdatesAfter1A = harqSpy.updateCount;
            collCountAfter1A = enb1Phy->GetNprachCollisionCount();
            collTraceAfter1A = collObs.count;
        });

        // Phase 1B (t=50 ms): Co-channel inter-cell UL NPUSCH_F1 at equal RX power (100% overlap).
        Simulator::Schedule(MilliSeconds(50), [&]() {
            ue1Phy->SendNpuschF1(dci1Full, Create<Packet>(16));
            ue2Phy->SendNpuschF1(dci2Full, Create<Packet>(16));
        });

        // Phase 1C (t=70 ms): Co-channel inter-cell UL NPUSCH_F2 (+15 dB stronger cell 2 on tone 0).
        Simulator::Schedule(MilliSeconds(68), [&]() {
            ulLoss->SetLoss(ue2Mob, enb1Mob, ulLossDb - 15.0, true);
        });
        Simulator::Schedule(MilliSeconds(70), [&]() {
            ue1Phy->SendNpuschF2(0, true, 1, NbIotSubcarrierSpacing::SCS_15_KHZ, 0);
            ue2Phy->SendNpuschF2(0, true, 1, NbIotSubcarrierSpacing::SCS_15_KHZ, 0);
        });

        // Phase 1D (t=90 ms): Inter-cell NPRACH Format 0 with -30 dB weak neighbor on same tone 0
        // -> must apply inter-cell SINR (+29.18 dB) without false intra-cell collision drop.
        Simulator::Schedule(MilliSeconds(88), [&]() {
            ulLoss->SetLoss(ue2Mob, enb1Mob, ulLossDb + 30.0, true);
        });
        Simulator::Schedule(MilliSeconds(90), [&]() {
            ue1Phy->SendNprachPreamble(0,
                                       NbIotCoverageLevel::CE0,
                                       NbIotNprachFormat::NPRACH_FORMAT_0,
                                       1,
                                       2);
            ue2Phy->SendNprachPreamble(0,
                                       NbIotCoverageLevel::CE0,
                                       NbIotNprachFormat::NPRACH_FORMAT_0,
                                       1,
                                       2);
        });

        // Phase 1E (t=115 ms): Inter-cell NPRACH Format 0 with +15 dB strong neighbor on tone 0
        // -> must fail via inter-cell SINR (-15.0 dB), not via intra-cell collision drop.
        Simulator::Schedule(MilliSeconds(113), [&]() {
            ulLoss->SetLoss(ue2Mob, enb1Mob, ulLossDb - 15.0, true);
        });
        Simulator::Schedule(MilliSeconds(115), [&]() {
            ue1Phy->SendNprachPreamble(0,
                                       NbIotCoverageLevel::CE0,
                                       NbIotNprachFormat::NPRACH_FORMAT_0,
                                       1,
                                       3);
            ue2Phy->SendNprachPreamble(0,
                                       NbIotCoverageLevel::CE0,
                                       NbIotNprachFormat::NPRACH_FORMAT_0,
                                       1,
                                       3);
        });

        // Phase 1F (t=140 ms): Frequency-orthogonal inter-cell UL (cell 1 tones 0..5 vs +20 dB
        // strong cell 2 tones 6..11) -> zero interference (+23.01 dB 6-tone SNR).
        Simulator::Schedule(MilliSeconds(138), [&]() {
            ulLoss->SetLoss(ue2Mob, enb1Mob, ulLossDb - 20.0, true);
        });
        Simulator::Schedule(MilliSeconds(140), [&]() {
            ue1Phy->SendNpuschF1(dci1Half, Create<Packet>(16));
            ue2Phy->SendNpuschF1(dci2Half, Create<Packet>(16));
        });

        Simulator::Stop(MilliSeconds(165));
        Simulator::Run();

        // Phase 1A isolation assertions.
        NS_TEST_EXPECT_MSG_EQ(rxCountAfter1A,
                              0u,
                              "Non-serving cell 2 UL bursts must not emit cell 1 RxTrace records");
        NS_TEST_EXPECT_MSG_EQ(f1After1A,
                              0u,
                              "Non-serving cell 2 NPUSCH_F1 must not invoke cell 1 F1 callback");
        NS_TEST_EXPECT_MSG_EQ(f2After1A,
                              0u,
                              "Non-serving cell 2 NPUSCH_F2 must not invoke cell 1 F2 callback");
        NS_TEST_EXPECT_MSG_EQ(nprachAfter1A,
                              0u,
                              "Non-serving cell 2 NPRACH must not invoke cell 1 NPRACH callback");
        NS_TEST_EXPECT_MSG_EQ(harqUpdatesAfter1A,
                              0u,
                              "Non-serving cell 2 UL bursts must not update cell 1 UL HARQ state");
        NS_TEST_EXPECT_MSG_EQ(collCountAfter1A,
                              0u,
                              "Non-serving cell 2 colliding NPRACH must not increment cell 1 "
                              "NPRACH collision counter");
        NS_TEST_EXPECT_MSG_EQ(collTraceAfter1A,
                              0u,
                              "Non-serving cell 2 colliding NPRACH must not fire cell 1 "
                              "NprachCollision trace");

        // Serving-cell records for Phases 1B, 1C, 1D, 1E, 1F (exact count = 5).
        NS_TEST_ASSERT_MSG_EQ(enbRxObs.records.size(),
                              5u,
                              "Cell 1 eNB must trace exactly the 5 serving-cell UL bursts "
                              "(never neighbor cell 2 bursts)");

        const double expected1BSinrDb =
            NbIotSpec::LinearToDb(1.0 / (1.0 + NbIotSpec::DbToLinear(-targetSnrDb)));
        const double snr1Tone15kDb = targetSnrDb + 10.0 * std::log10(12.0);
        const double expected1CSinrDb = NbIotSpec::LinearToDb(
            1.0 / (NbIotSpec::DbToLinear(15.0) + NbIotSpec::DbToLinear(-snr1Tone15kDb)));
        const double snr1Tone3_75kDb = targetSnrDb + 10.0 * std::log10(48.0);
        const double expected1DSinrDb = NbIotSpec::LinearToDb(
            1.0 / (NbIotSpec::DbToLinear(-30.0) + NbIotSpec::DbToLinear(-snr1Tone3_75kDb)));
        const double expected1ESinrDb = NbIotSpec::LinearToDb(
            1.0 / (NbIotSpec::DbToLinear(15.0) + NbIotSpec::DbToLinear(-snr1Tone3_75kDb)));
        const double expected1FSinrDb = targetSnrDb + 10.0 * std::log10(2.0);

        // Phase 1B: Equal-power inter-cell UL NPUSCH_F1 -> ~-0.04 dB, fails MCS 13.
        NS_TEST_EXPECT_MSG_EQ(enbRxObs.records[0].channelType,
                              NbIotChannelType::NPUSCH_F1,
                              "Record 0 must be Phase 1B NPUSCH_F1");
        NS_TEST_EXPECT_MSG_EQ(enbRxObs.records[0].rnti, ue1Rnti, "Record 0 must belong to UE1");
        NS_TEST_EXPECT_MSG_EQ(enbRxObs.records[0].success,
                              false,
                              "Equal-power inter-cell UL NPUSCH_F1 interference must fail MCS 13");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            enbRxObs.records[0].combinedSinrDb,
            expected1BSinrDb,
            0.1,
            "Cell 1 eNB must include neighbor cell 2 UL NPUSCH_F1 co-channel interference");

        // Phase 1C: +15 dB inter-cell UL NPUSCH_F2 -> ~-15.00 dB, fails.
        NS_TEST_EXPECT_MSG_EQ(enbRxObs.records[1].channelType,
                              NbIotChannelType::NPUSCH_F2,
                              "Record 1 must be Phase 1C NPUSCH_F2");
        NS_TEST_EXPECT_MSG_EQ(enbRxObs.records[1].success,
                              false,
                              "+15 dB inter-cell UL interference must fail NPUSCH_F2");
        NS_TEST_EXPECT_MSG_EQ_TOL(enbRxObs.records[1].combinedSinrDb,
                                  expected1CSinrDb,
                                  0.15,
                                  "Inter-cell UL interference must degrade NPUSCH_F2 SINR");

        // Phase 1D: -30 dB weak inter-cell NPRACH on same tone -> +29.18 dB, succeeds, 0 collisions.
        NS_TEST_EXPECT_MSG_EQ(enbRxObs.records[2].channelType,
                              NbIotChannelType::NPRACH,
                              "Record 2 must be Phase 1D NPRACH");
        NS_TEST_EXPECT_MSG_EQ(enbRxObs.records[2].success,
                              true,
                              "Weak (-30 dB) neighbor-cell NPRACH must not trigger false "
                              "intra-cell collision drop");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            enbRxObs.records[2].combinedSinrDb,
            expected1DSinrDb,
            0.15,
            "Weak neighbor-cell NPRACH must degrade serving NPRACH SINR via RF interference "
            "only (+29.18 dB)");

        // Phase 1E: +15 dB strong inter-cell NPRACH on same tone -> -15.00 dB, fails via SINR.
        NS_TEST_EXPECT_MSG_EQ(enbRxObs.records[3].channelType,
                              NbIotChannelType::NPRACH,
                              "Record 3 must be Phase 1E NPRACH");
        NS_TEST_EXPECT_MSG_EQ(enbRxObs.records[3].success,
                              false,
                              "Strong (+15 dB) neighbor-cell NPRACH interference must fail "
                              "serving NPRACH");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            enbRxObs.records[3].combinedSinrDb,
            expected1ESinrDb,
            0.15,
            "Strong neighbor-cell NPRACH must fail via inter-cell SINR (-15.0 dB), not -100 dB "
            "intra-cell collision drop");

        // Phase 1F: Orthogonal subcarriers (tones 0..5 vs 6..11) -> zero inter-cell interference.
        NS_TEST_EXPECT_MSG_EQ(enbRxObs.records[4].channelType,
                              NbIotChannelType::NPUSCH_F1,
                              "Record 4 must be Phase 1F orthogonal NPUSCH_F1");
        NS_TEST_EXPECT_MSG_EQ(enbRxObs.records[4].success,
                              true,
                              "Frequency-orthogonal neighbor UL must not degrade serving UL");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            enbRxObs.records[4].combinedSinrDb,
            expected1FSinrDb,
            0.1,
            "Orthogonal neighbor UL subcarriers must produce zero interference (+23.01 dB)");

        NS_TEST_EXPECT_MSG_EQ(f1Obs.totalCount, 2u, "Exactly 2 serving NPUSCH_F1 callbacks");
        NS_TEST_EXPECT_MSG_EQ(f1Obs.successCount, 1u, "Only orthogonal Phase 1F NPUSCH_F1 decodes");
        NS_TEST_EXPECT_MSG_EQ(f2Obs.totalCount, 1u, "Exactly 1 serving NPUSCH_F2 callback");
        NS_TEST_EXPECT_MSG_EQ(f2Obs.successCount, 0u, "Interfered NPUSCH_F2 must fail");
        NS_TEST_EXPECT_MSG_EQ(nprachObs.count, 1u, "Only weak-interferer Phase 1D NPRACH detects");
        NS_TEST_EXPECT_MSG_EQ(enb1Phy->GetNprachCollisionCount(),
                              0u,
                              "Inter-cell NPRACH must never increment intra-cell collision count");
        NS_TEST_EXPECT_MSG_EQ(collObs.count,
                              0u,
                              "Inter-cell NPRACH must never fire intra-cell NprachCollision trace");
    }

    /**
     * @brief Sub-bug 2: Verify time-weighted overlap interference integration on both DL
     * (NbIotUePhy) and UL (NbIotEnbPhy) across interior, leading, trailing, multi-interferer
     * overlapping, back-to-back zero-overlap, and full 100% overlap topologies.
     */
    void VerifyTimeWeightedOverlapIntegrationDlAndUl()
    {
        constexpr double dlFreqHz = 925.0e6;
        constexpr double ulFreqHz = 880.0e6;
        constexpr double enbTxPowerDbm = 43.0;
        constexpr double ueTxPowerDbm = 23.0;
        constexpr double ueNfDb = 7.0;
        constexpr double enbNfDb = 5.0;
        constexpr double targetSnrDb = 20.0;

        auto expectedSinrDb = [&](double overlapFraction) {
            return NbIotSpec::LinearToDb(
                1.0 / (overlapFraction + NbIotSpec::DbToLinear(-targetSnrDb)));
        };

        // Part A: Downlink time-weighted overlap integration at NbIotUePhy.
        {
            PhyRxTraceObserver ueRxObs;
            DlNpdschObserver npdschObs;
            NtnTestCleanupGuard cleanup;

            constexpr uint16_t ue1Rnti = 1001;
            const double dlNoise180kDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + ueNfDb +
                                          10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
            const double dlLossDb = enbTxPowerDbm - (dlNoise180kDbm + targetSnrDb);

            auto enb1Node = CreateObject<Node>();
            auto enb2Node = CreateObject<Node>();
            auto enb3Node = CreateObject<Node>();
            auto ue1Node = CreateObject<Node>();

            // All 3 eNBs exactly 300 m from UE1 -> identical 1.000 us propagation delay.
            auto enb1Mob = CreateObject<ConstantPositionMobilityModel>();
            auto enb2Mob = CreateObject<ConstantPositionMobilityModel>();
            auto enb3Mob = CreateObject<ConstantPositionMobilityModel>();
            auto ue1Mob = CreateObject<ConstantPositionMobilityModel>();
            enb1Mob->SetPosition(Vector(0.0, 0.0, 0.0));
            ue1Mob->SetPosition(Vector(300.0, 0.0, 0.0));
            enb2Mob->SetPosition(Vector(600.0, 0.0, 0.0));
            enb3Mob->SetPosition(Vector(300.0, 300.0, 0.0));
            enb1Node->AggregateObject(enb1Mob);
            enb2Node->AggregateObject(enb2Mob);
            enb3Node->AggregateObject(enb3Mob);
            ue1Node->AggregateObject(ue1Mob);

            auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
            auto dlDelay = CreateObject<ConstantSpeedPropagationDelayModel>();
            auto dlLoss = CreateObject<MatrixPropagationLossModel>();
            dlLoss->SetLoss(enb1Mob, ue1Mob, dlLossDb, true);
            dlLoss->SetLoss(enb2Mob, ue1Mob, dlLossDb, true);
            dlLoss->SetLoss(enb3Mob, ue1Mob, dlLossDb, true);
            dlChannel->SetPropagationDelayModel(dlDelay);
            dlChannel->AddPropagationLossModel(dlLoss);

            auto enb1Phy = CreateObject<NbIotEnbPhy>();
            enb1Phy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
            enb1Phy->SetCellId(1);
            enb1Phy->SetDlCenterFrequencyHz(dlFreqHz);
            enb1Phy->SetTxPowerDbm(enbTxPowerDbm);
            enb1Phy->SetMobility(enb1Mob);
            enb1Phy->SetTxChannel(dlChannel);

            auto enb2Phy = CreateObject<NbIotEnbPhy>();
            enb2Phy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
            enb2Phy->SetCellId(2);
            enb2Phy->SetDlCenterFrequencyHz(dlFreqHz);
            enb2Phy->SetTxPowerDbm(enbTxPowerDbm);
            enb2Phy->SetMobility(enb2Mob);
            enb2Phy->SetTxChannel(dlChannel);

            auto enb3Phy = CreateObject<NbIotEnbPhy>();
            enb3Phy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
            enb3Phy->SetCellId(3);
            enb3Phy->SetDlCenterFrequencyHz(dlFreqHz);
            enb3Phy->SetTxPowerDbm(enbTxPowerDbm);
            enb3Phy->SetMobility(enb3Mob);
            enb3Phy->SetTxChannel(dlChannel);

            auto ue1Phy = CreateObject<NbIotUePhy>();
            ue1Phy->SetCellId(1);
            ue1Phy->SetImsi(1);
            ue1Phy->SetRnti(ue1Rnti);
            ue1Phy->SetDlCenterFrequencyHz(dlFreqHz);
            ue1Phy->SetNoiseFigureDb(ueNfDb);
            ue1Phy->SetMobility(ue1Mob);
            ue1Phy->SetChannel(dlChannel);
            ue1Phy->GetErrorModel()->AssignStreams(702);
            ue1Phy->SetNpdschRxCallback(MakeCallback(&DlNpdschObserver::OnNpdschRx, &npdschObs));
            ue1Phy->TraceConnectWithoutContext("RxTrace",
                                               MakeCallback(&PhyRxTraceObserver::OnRx, &ueRxObs));

            cleanup.Track(enb1Phy);
            cleanup.Track(enb2Phy);
            cleanup.Track(enb3Phy);
            cleanup.Track(ue1Phy);
            cleanup.Track(dlChannel);

            ue1Phy->StartOperation();

            // Helper to schedule paired scheduling NPDCCH [t-6, t-4] + 10 ms MCS 10 NPDSCH [t, t+10].
            auto scheduleServingDl = [&](uint64_t tMs, bool ndi) {
                NbIotDci dci = MakeDlDci(ue1Rnti, 10, 7, 1, 0, ndi);
                Simulator::Schedule(MilliSeconds(tMs - 6),
                                    &NbIotEnbPhy::SendNpdcch,
                                    enb1Phy,
                                    dci,
                                    static_cast<uint16_t>(2));
                Simulator::Schedule(MilliSeconds(tMs),
                                    &NbIotEnbPhy::SendNpdsch,
                                    enb1Phy,
                                    dci,
                                    Create<Packet>(32));
            };
            auto scheduleInterfDl = [&](Ptr<NbIotEnbPhy> srcEnb,
                                        uint16_t rnti,
                                        uint64_t tMs,
                                        uint8_t iSf) {
                NbIotDci interfDci = MakeDlDci(rnti, 0, iSf, 1, 0, true);
                Simulator::Schedule(MilliSeconds(tMs),
                                    &NbIotEnbPhy::SendNpdsch,
                                    srcEnb,
                                    interfDci,
                                    nullptr);
            };

            // DL-1 (t=20..30 ms): Interior 10% overlap (enb2 1 ms [24..25]).
            scheduleServingDl(20, true);
            scheduleInterfDl(enb2Phy, 2001, 24, 0); // iSf=0 -> 1 ms

            // DL-2 (t=60..70 ms): Leading 20% overlap (enb2 5 ms [57..62], after NPDCCH [54..56]).
            scheduleServingDl(60, false);
            scheduleInterfDl(enb2Phy, 2001, 57, 4); // iSf=4 -> 5 ms

            // DL-3 (t=100..110 ms): Trailing 30% overlap (enb2 5 ms [107..112]).
            scheduleServingDl(100, true);
            scheduleInterfDl(enb2Phy, 2001, 107, 4); // iSf=4 -> 5 ms

            // DL-4 (t=140..150 ms): Two overlapping neighbor interferers:
            // enb2 3 ms [142..145] (30%) + enb3 2 ms [144..146] (20%) -> total 50% (peak was 200%).
            scheduleServingDl(140, false);
            scheduleInterfDl(enb2Phy, 2001, 142, 2); // iSf=2 -> 3 ms
            scheduleInterfDl(enb3Phy, 3001, 144, 1); // iSf=1 -> 2 ms

            // DL-5 (t=180..190 ms): Back-to-back zero-overlap boundaries [178..180] and [190..192].
            scheduleServingDl(180, true);
            scheduleInterfDl(enb2Phy, 2001, 178, 1); // ends at exact target start 180 ms
            scheduleInterfDl(enb3Phy, 3001, 190, 1); // starts at exact target end 190 ms

            // DL-6 (t=220..230 ms): Full 100% overlap (enb2 10 ms [220..230]).
            scheduleServingDl(220, false);
            scheduleInterfDl(enb2Phy, 2001, 220, 7); // iSf=7 -> 10 ms

            Simulator::Stop(MilliSeconds(250));
            Simulator::Run();

            std::vector<PhyRxRecord> dlNpdsch;
            for (const auto& rec : ueRxObs.records)
            {
                if (rec.rnti == ue1Rnti && rec.channelType == NbIotChannelType::NPDSCH)
                {
                    dlNpdsch.push_back(rec);
                }
            }

            NS_TEST_ASSERT_MSG_EQ(dlNpdsch.size(),
                                  6u,
                                  "UE1 must trace all 6 DL NPDSCH overlap test bursts");

            // DL-1: Interior 10% -> +9.59 dB (MCS 10 sinr50=+4.6 dB succeeds vs peak -0.04 dB fail).
            NS_TEST_EXPECT_MSG_EQ_TOL(dlNpdsch[0].combinedSinrDb,
                                      expectedSinrDb(0.10),
                                      0.1,
                                      "DL interior 10% overlap must yield +9.59 dB");
            NS_TEST_EXPECT_MSG_EQ(dlNpdsch[0].success,
                                  true,
                                  "DL 10% interior overlap must decode MCS 10 cleanly");

            // DL-2: Leading 20% -> +6.78 dB.
            NS_TEST_EXPECT_MSG_EQ_TOL(dlNpdsch[1].combinedSinrDb,
                                      expectedSinrDb(0.20),
                                      0.1,
                                      "DL leading 20% overlap must yield +6.78 dB");

            // DL-3: Trailing 30% -> +5.09 dB.
            NS_TEST_EXPECT_MSG_EQ_TOL(dlNpdsch[2].combinedSinrDb,
                                      expectedSinrDb(0.30),
                                      0.1,
                                      "DL trailing 30% overlap must yield +5.09 dB");

            // DL-4: Two overlapping interferers (30% + 20% = 50% integrated) -> +2.92 dB.
            NS_TEST_EXPECT_MSG_EQ_TOL(
                dlNpdsch[3].combinedSinrDb,
                expectedSinrDb(0.50),
                0.1,
                "DL two overlapping interferers (30% + 20%) must integrate to 50% (+2.92 dB), "
                "not 200% peak (-3.03 dB)");

            // DL-5: Back-to-back zero overlap -> +20.00 dB.
            NS_TEST_EXPECT_MSG_EQ_TOL(dlNpdsch[4].combinedSinrDb,
                                      expectedSinrDb(0.0),
                                      0.1,
                                      "DL back-to-back adjacent bursts must have zero overlap "
                                      "interference (+20.0 dB)");
            NS_TEST_EXPECT_MSG_EQ(dlNpdsch[4].success,
                                  true,
                                  "DL back-to-back zero-overlap NPDSCH must decode cleanly");

            // DL-6: Full 100% overlap -> -0.04 dB, fails MCS 10.
            NS_TEST_EXPECT_MSG_EQ_TOL(dlNpdsch[5].combinedSinrDb,
                                      expectedSinrDb(1.0),
                                      0.1,
                                      "DL 100% overlap must match full interference (-0.04 dB)");
            NS_TEST_EXPECT_MSG_EQ(dlNpdsch[5].success,
                                  false,
                                  "DL 100% equal-power overlap must fail MCS 10");
        }

        // Part B: Uplink time-weighted overlap integration at NbIotEnbPhy (including inter-cell).
        {
            PhyRxTraceObserver enbRxObs;
            NtnTestCleanupGuard cleanup;

            constexpr uint16_t ue1Rnti = 1001;
            constexpr uint16_t ue1bRnti = 1002;
            constexpr uint16_t ue2Rnti = 2001;
            const double ulNoise180kDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + enbNfDb +
                                          10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
            const double ulLossDb = ueTxPowerDbm - (ulNoise180kDbm + targetSnrDb);

            auto enb1Node = CreateObject<Node>();
            auto ue1Node = CreateObject<Node>();
            auto ue1bNode = CreateObject<Node>();
            auto ue2Node = CreateObject<Node>();

            // All 3 UEs exactly 300 m from eNB1 -> identical 1.000 us propagation delay.
            auto enb1Mob = CreateObject<ConstantPositionMobilityModel>();
            auto ue1Mob = CreateObject<ConstantPositionMobilityModel>();
            auto ue1bMob = CreateObject<ConstantPositionMobilityModel>();
            auto ue2Mob = CreateObject<ConstantPositionMobilityModel>();
            enb1Mob->SetPosition(Vector(0.0, 0.0, 0.0));
            ue1Mob->SetPosition(Vector(300.0, 0.0, 0.0));
            ue1bMob->SetPosition(Vector(0.0, 300.0, 0.0));
            ue2Mob->SetPosition(Vector(-300.0, 0.0, 0.0));
            enb1Node->AggregateObject(enb1Mob);
            ue1Node->AggregateObject(ue1Mob);
            ue1bNode->AggregateObject(ue1bMob);
            ue2Node->AggregateObject(ue2Mob);

            auto ulChannel = CreateObject<MultiModelSpectrumChannel>();
            auto ulDelay = CreateObject<ConstantSpeedPropagationDelayModel>();
            auto ulLoss = CreateObject<MatrixPropagationLossModel>();
            ulLoss->SetLoss(ue1Mob, enb1Mob, ulLossDb, true);
            ulLoss->SetLoss(ue1bMob, enb1Mob, ulLossDb, true);
            ulLoss->SetLoss(ue2Mob, enb1Mob, ulLossDb, true);
            ulChannel->SetPropagationDelayModel(ulDelay);
            ulChannel->AddPropagationLossModel(ulLoss);

            auto enb1Phy = CreateObject<NbIotEnbPhy>();
            enb1Phy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
            enb1Phy->SetCellId(1);
            enb1Phy->SetUlCenterFrequencyHz(ulFreqHz);
            enb1Phy->SetNoiseFigureDb(enbNfDb);
            enb1Phy->SetMobility(enb1Mob);
            enb1Phy->SetChannel(ulChannel);
            enb1Phy->GetErrorModel()->AssignStreams(703);
            enb1Phy->TraceConnectWithoutContext("RxTrace",
                                                MakeCallback(&PhyRxTraceObserver::OnRx, &enbRxObs));

            auto ue1Phy = CreateObject<NbIotUePhy>();
            ue1Phy->SetCellId(1);
            ue1Phy->SetImsi(1);
            ue1Phy->SetRnti(ue1Rnti);
            ue1Phy->SetUlCenterFrequencyHz(ulFreqHz);
            ue1Phy->SetTxPowerDbm(ueTxPowerDbm);
            ue1Phy->SetMobility(ue1Mob);
            ue1Phy->SetTxChannel(ulChannel);

            auto ue1bPhy = CreateObject<NbIotUePhy>();
            ue1bPhy->SetCellId(1);
            ue1bPhy->SetImsi(2);
            ue1bPhy->SetRnti(ue1bRnti);
            ue1bPhy->SetUlCenterFrequencyHz(ulFreqHz);
            ue1bPhy->SetTxPowerDbm(ueTxPowerDbm);
            ue1bPhy->SetMobility(ue1bMob);
            ue1bPhy->SetTxChannel(ulChannel);

            auto ue2Phy = CreateObject<NbIotUePhy>();
            ue2Phy->SetCellId(2);
            ue2Phy->SetImsi(3);
            ue2Phy->SetRnti(ue2Rnti);
            ue2Phy->SetUlCenterFrequencyHz(ulFreqHz);
            ue2Phy->SetTxPowerDbm(ueTxPowerDbm);
            ue2Phy->SetMobility(ue2Mob);
            ue2Phy->SetTxChannel(ulChannel);

            cleanup.Track(enb1Phy);
            cleanup.Track(ue1Phy);
            cleanup.Track(ue1bPhy);
            cleanup.Track(ue2Phy);
            cleanup.Track(ulChannel);

            enb1Phy->StartOperation();

            auto scheduleUl = [&](Ptr<NbIotUePhy> uePhy,
                                  uint16_t rnti,
                                  uint64_t tMs,
                                  uint8_t mcs,
                                  uint8_t iRu) {
                NbIotDci dci =
                    MakeUlF1Dci(rnti, mcs, iRu, NB_IOT_NUM_SUBCARRIERS_15KHZ, 0, 1);
                Simulator::Schedule(MilliSeconds(tMs), [uePhy, dci]() {
                    uePhy->SendNpuschF1(dci, Create<Packet>(16));
                });
            };

            // UL-1 (t=20..30 ms): Interior 10% overlap from neighbor cell 2 UE2 [24..25].
            scheduleUl(ue1Phy, ue1Rnti, 20, 10, 7); // 10 ms, MCS 10 (sinr50=+4.1 dB)
            scheduleUl(ue2Phy, ue2Rnti, 24, 0, 0);  // 1 ms

            // UL-2 (t=60..70 ms): Leading 20% overlap from neighbor cell 2 UE2 [57..62].
            scheduleUl(ue1Phy, ue1Rnti, 60, 10, 7);
            scheduleUl(ue2Phy, ue2Rnti, 57, 0, 4); // 5 ms

            // UL-3 (t=100..110 ms): Trailing 30% overlap from neighbor cell 2 UE2 [107..112].
            scheduleUl(ue1Phy, ue1Rnti, 100, 10, 7);
            scheduleUl(ue2Phy, ue2Rnti, 107, 0, 4); // 5 ms

            // UL-4 (t=140..150 ms): Two overlapping interferers (cell 2 UE2 [142..145] 30% +
            // intra-cell UE1b [144..146] 20%) -> total 50% (peak was 200%).
            scheduleUl(ue1Phy, ue1Rnti, 140, 10, 7);
            scheduleUl(ue2Phy, ue2Rnti, 142, 0, 2);  // 3 ms
            scheduleUl(ue1bPhy, ue1bRnti, 144, 0, 1); // 2 ms

            // UL-5 (t=180..190 ms): Back-to-back zero-overlap boundaries [178..180] and [190..192].
            scheduleUl(ue1Phy, ue1Rnti, 180, 10, 7);
            scheduleUl(ue2Phy, ue2Rnti, 178, 0, 1);  // ends at 180 ms
            scheduleUl(ue1bPhy, ue1bRnti, 190, 0, 1); // starts at 190 ms

            // UL-6 (t=220..230 ms): Full 100% overlap from neighbor cell 2 UE2 [220..230].
            scheduleUl(ue1Phy, ue1Rnti, 220, 10, 7);
            scheduleUl(ue2Phy, ue2Rnti, 220, 0, 7); // 10 ms

            Simulator::Stop(MilliSeconds(250));
            Simulator::Run();

            std::vector<PhyRxRecord> ue1Ul;
            for (const auto& rec : enbRxObs.records)
            {
                if (rec.rnti == ue1Rnti && rec.channelType == NbIotChannelType::NPUSCH_F1)
                {
                    ue1Ul.push_back(rec);
                }
            }

            NS_TEST_ASSERT_MSG_EQ(ue1Ul.size(),
                                  6u,
                                  "eNB1 must trace all 6 UE1 UL NPUSCH_F1 overlap test bursts");

            // UL-1: Interior 10% -> +9.59 dB, succeeds MCS 10.
            NS_TEST_EXPECT_MSG_EQ_TOL(ue1Ul[0].combinedSinrDb,
                                      expectedSinrDb(0.10),
                                      0.1,
                                      "UL interior 10% inter-cell overlap must yield +9.59 dB");
            NS_TEST_EXPECT_MSG_EQ(ue1Ul[0].success,
                                  true,
                                  "UL 10% interior overlap must decode MCS 10 cleanly");

            // UL-2: Leading 20% -> +6.78 dB.
            NS_TEST_EXPECT_MSG_EQ_TOL(ue1Ul[1].combinedSinrDb,
                                      expectedSinrDb(0.20),
                                      0.1,
                                      "UL leading 20% inter-cell overlap must yield +6.78 dB");

            // UL-3: Trailing 30% -> +5.09 dB.
            NS_TEST_EXPECT_MSG_EQ_TOL(ue1Ul[2].combinedSinrDb,
                                      expectedSinrDb(0.30),
                                      0.1,
                                      "UL trailing 30% inter-cell overlap must yield +5.09 dB");

            // UL-4: Two overlapping interferers (30% + 20% = 50% integrated) -> +2.92 dB.
            NS_TEST_EXPECT_MSG_EQ_TOL(
                ue1Ul[3].combinedSinrDb,
                expectedSinrDb(0.50),
                0.1,
                "UL two overlapping interferers (30% + 20%) must integrate to 50% (+2.92 dB), "
                "not 200% peak (-3.03 dB)");

            // UL-5: Back-to-back zero overlap -> +20.00 dB.
            NS_TEST_EXPECT_MSG_EQ_TOL(ue1Ul[4].combinedSinrDb,
                                      expectedSinrDb(0.0),
                                      0.1,
                                      "UL back-to-back adjacent bursts must have zero overlap "
                                      "interference (+20.0 dB)");
            NS_TEST_EXPECT_MSG_EQ(ue1Ul[4].success,
                                  true,
                                  "UL back-to-back zero-overlap NPUSCH_F1 must decode cleanly");

            // UL-6: Full 100% overlap -> -0.04 dB, fails MCS 10.
            NS_TEST_EXPECT_MSG_EQ_TOL(ue1Ul[5].combinedSinrDb,
                                      expectedSinrDb(1.0),
                                      0.1,
                                      "UL 100% inter-cell overlap must yield -0.04 dB");
            NS_TEST_EXPECT_MSG_EQ(ue1Ul[5].success,
                                  false,
                                  "UL 100% equal-power overlap must fail MCS 10");
        }
    }

    /**
     * @brief Sub-bug 3: Verify NTN satellite spot-beam roll-off is applied to interfering signals
     * on both UL (NbIotEnbPhy receiving beam roll-off toward inter-cell and intra-cell off-boresight
     * UEs) and DL (NbIotUePhy receiving interfering neighbor beams' roll-off toward the UE).
     */
    void VerifyInterfererBeamRolloffUlAndDlNtn()
    {
        constexpr double dlFreqHz = 2170.0e6;
        constexpr double ulFreqHz = 1980.0e6;
        constexpr double enbTxPowerDbm = 30.0;
        constexpr double ueTxPowerDbm = 23.0;
        constexpr double ueNfDb = 7.0;
        constexpr double enbNfDb = 5.0;
        constexpr double targetSnrDb = 25.0;
        constexpr double beam3dBWidthDeg = 10.0;

        auto makeBeamNtn = [&](Ptr<MobilityModel> satMob, Ptr<MobilityModel> beamCenterMob) {
            auto ntn = CreateObject<NbIotNtnModel>();
            ntn->SetPayloadMode(NbIotNtnPayloadMode::NTN_REGENERATIVE);
            ntn->SetOrbitType(NbIotNtnOrbitType::LEO);
            ntn->SetSatelliteMobility(satMob);
            ntn->SetCarrierFrequencyHz(ulFreqHz);
            ntn->SetMinElevationDeg(10.0);
            ntn->SetGnssPreCompensationEnabled(true);
            ntn->SetAttribute("GnssPositionErrorStdM", DoubleValue(0.0));
            ntn->SetAttribute("OscillatorDriftPpm", DoubleValue(0.0));
            ntn->SetAttribute("DlAfcTrackingPeriod", TimeValue(Seconds(0)));
            ntn->SetAttribute("Beam3dBWidthDeg", DoubleValue(beam3dBWidthDeg));
            auto geo = DynamicCast<GeocentricConstantPositionMobilityModel>(beamCenterMob);
            NS_ASSERT(geo);
            ntn->SetBeamCenterEcef(geo->GetGeocentricPosition());
            return ntn;
        };

        // Part A: UL interferer beam roll-off at NbIotEnbPhy (inter-cell parabolic, inter-cell
        // sidelobe floor, and intra-cell off-boresight).
        {
            PhyRxTraceObserver enbRxObs;
            NtnTestCleanupGuard cleanup;

            constexpr uint16_t ue1Rnti = 1001;
            constexpr uint16_t ue1OffRnti = 1002;
            constexpr uint16_t ue2Rnti = 2001;
            constexpr uint16_t ue3Rnti = 3001;

            const double ulNoise180kDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + enbNfDb +
                                          10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
            const double ulLossDb = ueTxPowerDbm - (ulNoise180kDbm + targetSnrDb);

            auto satNode = CreateObject<Node>();
            auto ue1Node = CreateObject<Node>();
            auto ue2Node = CreateObject<Node>();
            auto ue3Node = CreateObject<Node>();
            auto ue1OffNode = CreateObject<Node>();

            auto satMob = NbIotHelper::InstallLeoSatelliteMobility(satNode, 600.0, 53.0, 0.0, 0.0);
            auto ue1Mob = NbIotHelper::InstallGroundGeocentricMobility(ue1Node, 0.0, 0.0, 0.0);
            auto ue2Mob = NbIotHelper::InstallGroundGeocentricMobility(ue2Node, 0.0, 1.0, 0.0);
            auto ue3Mob = NbIotHelper::InstallGroundGeocentricMobility(ue3Node, 0.0, 2.0, 0.0);
            auto ue1OffMob =
                NbIotHelper::InstallGroundGeocentricMobility(ue1OffNode, 0.0, 1.0, 0.0);

            auto ntn1 = makeBeamNtn(satMob, ue1Mob);
            auto ntn2 = makeBeamNtn(satMob, ue2Mob);
            auto ntn3 = makeBeamNtn(satMob, ue3Mob);

            const double rolloff1AtUe1 = ntn1->ComputeBeamRolloffDb(ue1Mob);
            const double rolloff2AtUe2 = ntn2->ComputeBeamRolloffDb(ue2Mob);
            const double rolloff3AtUe3 = ntn3->ComputeBeamRolloffDb(ue3Mob);
            const double rolloff1AtUe2 = ntn1->ComputeBeamRolloffDb(ue2Mob);
            const double rolloff1AtUe3 = ntn1->ComputeBeamRolloffDb(ue3Mob);

            NS_TEST_ASSERT_MSG_EQ_TOL(rolloff1AtUe1, 0.0, 0.01, "UE1 at Beam 1 boresight");
            NS_TEST_ASSERT_MSG_EQ_TOL(rolloff2AtUe2, 0.0, 0.01, "UE2 at Beam 2 boresight");
            NS_TEST_ASSERT_MSG_EQ_TOL(rolloff3AtUe3, 0.0, 0.01, "UE3 at Beam 3 boresight");
            NS_TEST_ASSERT_MSG_LT(rolloff1AtUe2, -10.0, "UE2 must lie >10 dB off Beam 1 boresight");
            NS_TEST_ASSERT_MSG_GT(rolloff1AtUe2, -16.0, "UE2 must lie in parabolic roll-off zone");
            NS_TEST_ASSERT_MSG_EQ_TOL(rolloff1AtUe3,
                                      -25.0,
                                      0.01,
                                      "UE3 must sit at Beam 1 -25 dB sidelobe floor");

            auto ulChannel = CreateObject<MultiModelSpectrumChannel>();
            auto ulDelay = CreateObject<ConstantSpeedPropagationDelayModel>();
            auto ulLoss = CreateObject<MatrixPropagationLossModel>();
            ulLoss->SetLoss(ue1Mob, satMob, ulLossDb, true);
            ulLoss->SetLoss(ue2Mob, satMob, ulLossDb, true);
            ulLoss->SetLoss(ue3Mob, satMob, ulLossDb, true);
            ulLoss->SetLoss(ue1OffMob, satMob, ulLossDb, true);
            ulChannel->SetPropagationDelayModel(ulDelay);
            ulChannel->AddPropagationLossModel(ulLoss);

            auto enb1Phy = CreateObject<NbIotEnbPhy>();
            enb1Phy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
            enb1Phy->SetCellId(1);
            enb1Phy->SetUlCenterFrequencyHz(ulFreqHz);
            enb1Phy->SetNoiseFigureDb(enbNfDb);
            enb1Phy->SetMobility(satMob);
            enb1Phy->SetNtnModel(ntn1);
            enb1Phy->SetChannel(ulChannel);
            enb1Phy->GetErrorModel()->AssignStreams(704);
            enb1Phy->TraceConnectWithoutContext("RxTrace",
                                                MakeCallback(&PhyRxTraceObserver::OnRx, &enbRxObs));

            auto makeUlUe = [&](uint16_t cellId,
                                uint64_t imsi,
                                uint16_t rnti,
                                Ptr<MobilityModel> mob,
                                Ptr<NbIotNtnModel> ntn) {
                auto ue = CreateObject<NbIotUePhy>();
                ue->SetCellId(cellId);
                ue->SetImsi(imsi);
                ue->SetRnti(rnti);
                ue->SetUlCenterFrequencyHz(ulFreqHz);
                ue->SetTxPowerDbm(ueTxPowerDbm);
                ue->SetMobility(mob);
                ue->SetNtnModel(ntn);
                ue->SetTxChannel(ulChannel);
                return ue;
            };

            auto ue1Phy = makeUlUe(1, 1, ue1Rnti, ue1Mob, ntn1);
            auto ue2Phy = makeUlUe(2, 2, ue2Rnti, ue2Mob, ntn2);
            auto ue3Phy = makeUlUe(3, 3, ue3Rnti, ue3Mob, ntn3);
            auto ue1OffPhy = makeUlUe(1, 4, ue1OffRnti, ue1OffMob, ntn1);

            cleanup.Track(enb1Phy);
            cleanup.Track(ue1Phy);
            cleanup.Track(ue2Phy);
            cleanup.Track(ue3Phy);
            cleanup.Track(ue1OffPhy);
            cleanup.Track(ntn1);
            cleanup.Track(ntn2);
            cleanup.Track(ntn3);
            cleanup.Track(ulChannel);

            enb1Phy->StartOperation();

            // Target UE1: 10 ms (iRu=7, R=1, MCS 11 sinr50=+5.3 dB).
            // Interferers: 12 ms (iRu=5 -> 6 ms, R=2 -> 12 ms) starting 1 ms earlier so they
            // cover 100.0% of UE1's 10 ms arrival window despite 35..137 us slant-range offsets.
            const NbIotDci ue1Dci =
                MakeUlF1Dci(ue1Rnti, 11, 7, NB_IOT_NUM_SUBCARRIERS_15KHZ, 0, 1);
            const NbIotDci ue2Dci =
                MakeUlF1Dci(ue2Rnti, 0, 5, NB_IOT_NUM_SUBCARRIERS_15KHZ, 0, 2);
            const NbIotDci ue3Dci =
                MakeUlF1Dci(ue3Rnti, 0, 5, NB_IOT_NUM_SUBCARRIERS_15KHZ, 0, 2);
            const NbIotDci ue1OffDci =
                MakeUlF1Dci(ue1OffRnti, 11, 5, NB_IOT_NUM_SUBCARRIERS_15KHZ, 0, 2);

            // UL-Beam-1 (t=20..30 ms): Inter-cell UE2 (at Beam 2 boresight -> extraBeamGainDb=0,
            // Beam 1 roll-off ~ -13.25 dB).
            Simulator::Schedule(MilliSeconds(19), [&]() {
                ue2Phy->SendNpuschF1(ue2Dci, Create<Packet>(16));
            });
            Simulator::Schedule(MilliSeconds(20), [&]() {
                ue1Phy->SendNpuschF1(ue1Dci, Create<Packet>(16));
            });

            // UL-Beam-2 (t=60..70 ms): Inter-cell UE3 (Beam 1 sidelobe floor = -25.0 dB).
            Simulator::Schedule(MilliSeconds(59), [&]() {
                ue3Phy->SendNpuschF1(ue3Dci, Create<Packet>(16));
            });
            Simulator::Schedule(MilliSeconds(60), [&]() {
                ue1Phy->SendNpuschF1(ue1Dci, Create<Packet>(16));
            });

            // UL-Beam-3 (t=100..110 ms): Intra-cell off-boresight UE1Off (~ -13.25 dB in Beam 1).
            Simulator::Schedule(MilliSeconds(99), [&]() {
                ue1OffPhy->SendNpuschF1(ue1OffDci, Create<Packet>(16));
            });
            Simulator::Schedule(MilliSeconds(100), [&]() {
                ue1Phy->SendNpuschF1(ue1Dci, Create<Packet>(16));
            });

            Simulator::Stop(MilliSeconds(140));
            Simulator::Run();

            std::vector<PhyRxRecord> ue1Recs;
            std::vector<PhyRxRecord> ue1OffRecs;
            for (const auto& rec : enbRxObs.records)
            {
                if (rec.rnti == ue1Rnti)
                {
                    ue1Recs.push_back(rec);
                }
                else if (rec.rnti == ue1OffRnti)
                {
                    ue1OffRecs.push_back(rec);
                }
            }

            NS_TEST_ASSERT_MSG_EQ(ue1Recs.size(),
                                  3u,
                                  "eNB1 must trace all 3 UE1 UL beam roll-off bursts");
            NS_TEST_ASSERT_MSG_EQ(ue1OffRecs.size(),
                                  1u,
                                  "eNB1 must trace the intra-cell UE1Off UL burst");

            const double expectedParabolicSinrDb = NbIotSpec::LinearToDb(
                1.0 / (NbIotSpec::DbToLinear(rolloff1AtUe2) + NbIotSpec::DbToLinear(-targetSnrDb)));
            const double expectedFloorSinrDb = NbIotSpec::LinearToDb(
                1.0 / (NbIotSpec::DbToLinear(rolloff1AtUe3) + NbIotSpec::DbToLinear(-targetSnrDb)));

            // UL-Beam-1: Inter-cell UE2 attenuated by Beam 1 parabolic roll-off (~+12.97 dB).
            NS_TEST_EXPECT_MSG_EQ_TOL(
                ue1Recs[0].combinedSinrDb,
                expectedParabolicSinrDb,
                0.15,
                "Cell 1 eNB must apply Beam 1 receiving roll-off to inter-cell UE2 UL interferer "
                "(not 0 dB unattenuated and not UE2's own Beam 2 extraBeamGainDb=0 dB)");
            NS_TEST_EXPECT_MSG_EQ(ue1Recs[0].success,
                                  true,
                                  "UE1 MCS 11 must decode cleanly once Beam 1 attenuates UE2");

            // UL-Beam-2: Inter-cell UE3 attenuated by Beam 1 -25 dB sidelobe floor (+21.99 dB).
            NS_TEST_EXPECT_MSG_EQ_TOL(
                ue1Recs[1].combinedSinrDb,
                expectedFloorSinrDb,
                0.15,
                "Cell 1 eNB must apply Beam 1 -25 dB sidelobe floor to inter-cell UE3 UL "
                "interferer (+21.99 dB)");
            NS_TEST_EXPECT_MSG_EQ(ue1Recs[1].success,
                                  true,
                                  "UE1 MCS 11 must decode cleanly against sidelobe-floor UE3");

            // UL-Beam-3: Intra-cell off-boresight UE1Off attenuated by Beam 1 roll-off (~+12.97 dB).
            NS_TEST_EXPECT_MSG_EQ_TOL(
                ue1Recs[2].combinedSinrDb,
                expectedParabolicSinrDb,
                0.15,
                "Cell 1 eNB must apply Beam 1 roll-off to intra-cell off-boresight UE1Off");
            NS_TEST_EXPECT_MSG_EQ(ue1Recs[2].success,
                                  true,
                                  "UE1 MCS 11 must decode cleanly against off-boresight UE1Off");

            // Symmetry check on UE1Off: desired signal attenuated by rolloff1AtUe2, interfered
            // by boresight UE1 (0 dB roll-off) for 10 ms / 12 ms = 5/6 overlap, R=2 combining.
            const double ue1OffSingleRepLin =
                NbIotSpec::DbToLinear(rolloff1AtUe2) /
                ((10.0 / 12.0) + NbIotSpec::DbToLinear(-targetSnrDb));
            const double expectedUe1OffCombSinrDb =
                NbIotSpec::LinearToDb(ue1OffSingleRepLin * std::pow(2.0, 0.90));
            NS_TEST_EXPECT_MSG_EQ_TOL(
                ue1OffRecs[0].combinedSinrDb,
                expectedUe1OffCombSinrDb,
                0.15,
                "Off-boresight UE1Off must see both its own Beam 1 roll-off and boresight UE1 "
                "partial-overlap (10/12) interference");
            NS_TEST_EXPECT_MSG_EQ(ue1OffRecs[0].success,
                                  false,
                                  "Off-boresight UE1Off MCS 11 must fail under boresight UE1");
        }

        // Part B: DL multi-beam interferer beam roll-off at NbIotUePhy (interfering neighbor
        // beams' roll-off toward serving UE1: parabolic ~-13.25 dB and sidelobe floor -25.0 dB).
        {
            PhyRxTraceObserver ueRxObs;
            NtnTestCleanupGuard cleanup;

            constexpr uint16_t ue1Rnti = 1001;
            const double dlNoise180kDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + ueNfDb +
                                          10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
            const double dlLossDb = enbTxPowerDbm - (dlNoise180kDbm + targetSnrDb);

            auto satNode = CreateObject<Node>();
            auto ue1Node = CreateObject<Node>();
            auto beam2RefNode = CreateObject<Node>();
            auto beam3RefNode = CreateObject<Node>();

            auto satMob = NbIotHelper::InstallLeoSatelliteMobility(satNode, 600.0, 53.0, 0.0, 0.0);
            auto ue1Mob = NbIotHelper::InstallGroundGeocentricMobility(ue1Node, 0.0, 0.0, 0.0);
            auto beam2RefMob =
                NbIotHelper::InstallGroundGeocentricMobility(beam2RefNode, 0.0, 1.0, 0.0);
            auto beam3RefMob =
                NbIotHelper::InstallGroundGeocentricMobility(beam3RefNode, 0.0, 2.0, 0.0);

            auto ntn1 = makeBeamNtn(satMob, ue1Mob);
            auto ntn2 = makeBeamNtn(satMob, beam2RefMob);
            auto ntn3 = makeBeamNtn(satMob, beam3RefMob);
            ntn1->SetCarrierFrequencyHz(dlFreqHz);
            ntn2->SetCarrierFrequencyHz(dlFreqHz);
            ntn3->SetCarrierFrequencyHz(dlFreqHz);

            const double rolloff2AtUe1 = ntn2->ComputeBeamRolloffDb(ue1Mob);
            const double rolloff3AtUe1 = ntn3->ComputeBeamRolloffDb(ue1Mob);
            NS_TEST_ASSERT_MSG_LT(rolloff2AtUe1, -10.0, "UE1 must lie >10 dB off Beam 2 boresight");
            NS_TEST_ASSERT_MSG_GT(rolloff2AtUe1, -16.0, "UE1 must lie in Beam 2 parabolic zone");
            NS_TEST_ASSERT_MSG_EQ_TOL(rolloff3AtUe1,
                                      -25.0,
                                      0.01,
                                      "UE1 must lie in Beam 3 -25 dB sidelobe floor");

            auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
            auto dlDelay = CreateObject<ConstantSpeedPropagationDelayModel>();
            auto dlLoss = CreateObject<MatrixPropagationLossModel>();
            dlLoss->SetLoss(satMob, ue1Mob, dlLossDb, true);
            dlChannel->SetPropagationDelayModel(dlDelay);
            dlChannel->AddPropagationLossModel(dlLoss);

            auto makeDlEnb = [&](uint16_t cellId, Ptr<NbIotNtnModel> ntn) {
                auto enb = CreateObject<NbIotEnbPhy>();
                enb->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
                enb->SetCellId(cellId);
                enb->SetDlCenterFrequencyHz(dlFreqHz);
                enb->SetTxPowerDbm(enbTxPowerDbm);
                enb->SetMobility(satMob);
                enb->SetNtnModel(ntn);
                enb->SetTxChannel(dlChannel);
                return enb;
            };

            auto enb1Phy = makeDlEnb(1, ntn1);
            auto enb2Phy = makeDlEnb(2, ntn2);
            auto enb3Phy = makeDlEnb(3, ntn3);

            auto ue1Phy = CreateObject<NbIotUePhy>();
            ue1Phy->SetCellId(1);
            ue1Phy->SetImsi(1);
            ue1Phy->SetRnti(ue1Rnti);
            ue1Phy->SetDlCenterFrequencyHz(dlFreqHz);
            ue1Phy->SetNoiseFigureDb(ueNfDb);
            ue1Phy->SetMobility(ue1Mob);
            ue1Phy->SetNtnModel(ntn1);
            ue1Phy->SetChannel(dlChannel);
            ue1Phy->GetErrorModel()->AssignStreams(705);
            ue1Phy->TraceConnectWithoutContext("RxTrace",
                                               MakeCallback(&PhyRxTraceObserver::OnRx, &ueRxObs));

            cleanup.Track(enb1Phy);
            cleanup.Track(enb2Phy);
            cleanup.Track(enb3Phy);
            cleanup.Track(ue1Phy);
            cleanup.Track(ntn1);
            cleanup.Track(ntn2);
            cleanup.Track(ntn3);
            cleanup.Track(dlChannel);

            ue1Phy->StartOperation();

            const NbIotDci dlDci1 = MakeDlDci(ue1Rnti, 11, 7, 1, 0, true);  // 10 ms, MCS 11
            const NbIotDci dlDci2 = MakeDlDci(ue1Rnti, 11, 7, 1, 0, false); // 10 ms, MCS 11
            const NbIotDci interf2Dci = MakeDlDci(2001, 0, 5, 2, 0, true);  // 12 ms
            const NbIotDci interf3Dci = MakeDlDci(3001, 0, 5, 2, 0, true);  // 12 ms

            // DL-Beam-1 (t=20..30 ms): Neighbor Beam 2 interferer [19..31] (~ -13.25 dB at UE1).
            Simulator::Schedule(MilliSeconds(14),
                                &NbIotEnbPhy::SendNpdcch,
                                enb1Phy,
                                dlDci1,
                                static_cast<uint16_t>(2));
            Simulator::Schedule(MilliSeconds(19),
                                &NbIotEnbPhy::SendNpdsch,
                                enb2Phy,
                                interf2Dci,
                                nullptr);
            Simulator::Schedule(MilliSeconds(20),
                                &NbIotEnbPhy::SendNpdsch,
                                enb1Phy,
                                dlDci1,
                                Create<Packet>(32));

            // DL-Beam-2 (t=60..70 ms): Neighbor Beam 3 interferer [59..71] (-25.0 dB at UE1).
            Simulator::Schedule(MilliSeconds(54),
                                &NbIotEnbPhy::SendNpdcch,
                                enb1Phy,
                                dlDci2,
                                static_cast<uint16_t>(2));
            Simulator::Schedule(MilliSeconds(59),
                                &NbIotEnbPhy::SendNpdsch,
                                enb3Phy,
                                interf3Dci,
                                nullptr);
            Simulator::Schedule(MilliSeconds(60),
                                &NbIotEnbPhy::SendNpdsch,
                                enb1Phy,
                                dlDci2,
                                Create<Packet>(32));

            Simulator::Stop(MilliSeconds(100));
            Simulator::Run();

            std::vector<PhyRxRecord> dlNpdsch;
            for (const auto& rec : ueRxObs.records)
            {
                if (rec.rnti == ue1Rnti && rec.channelType == NbIotChannelType::NPDSCH)
                {
                    dlNpdsch.push_back(rec);
                }
            }

            NS_TEST_ASSERT_MSG_EQ(dlNpdsch.size(),
                                  2u,
                                  "UE1 must trace both DL multi-beam interferer roll-off bursts");

            const double expectedDlParabolicSinrDb = NbIotSpec::LinearToDb(
                1.0 / (NbIotSpec::DbToLinear(rolloff2AtUe1) + NbIotSpec::DbToLinear(-targetSnrDb)));
            const double expectedDlFloorSinrDb = NbIotSpec::LinearToDb(
                1.0 / (NbIotSpec::DbToLinear(rolloff3AtUe1) + NbIotSpec::DbToLinear(-targetSnrDb)));

            NS_TEST_EXPECT_MSG_EQ_TOL(
                dlNpdsch[0].combinedSinrDb,
                expectedDlParabolicSinrDb,
                0.15,
                "UE1 must apply neighbor Beam 2 parabolic roll-off to cell 2 DL interferer "
                "(not 0 dB unattenuated)");
            NS_TEST_EXPECT_MSG_EQ(dlNpdsch[0].success,
                                  true,
                                  "UE1 MCS 11 must decode cleanly once Beam 2 roll-off attenuates "
                                  "cell 2 DL interferer");

            NS_TEST_EXPECT_MSG_EQ_TOL(
                dlNpdsch[1].combinedSinrDb,
                expectedDlFloorSinrDb,
                0.15,
                "UE1 must apply neighbor Beam 3 -25 dB sidelobe floor to cell 3 DL interferer "
                "(+21.99 dB)");
            NS_TEST_EXPECT_MSG_EQ(dlNpdsch[1].success,
                                  true,
                                  "UE1 MCS 11 must decode cleanly against sidelobe-floor Beam 3");
        }
    }

    /**
     * @brief Joint interaction test verifying all three fixes simultaneously (inter-cell UL + 20%
     * interior partial time overlap + NTN parabolic beam roll-off with +10 dB stronger interferer)
     * on both UL and DL, separating the true 3GPP SINR (~+10.0 dB) by >= 6.8 dB from every
     * partial or buggy subset.
     */
    void VerifyCombinedInterCellPartialOverlapAndBeamRolloff()
    {
        PhyRxTraceObserver enbRxObs;
        PhyRxTraceObserver ueRxObs;
        NtnTestCleanupGuard cleanup;

        constexpr double dlFreqHz = 2170.0e6;
        constexpr double ulFreqHz = 1980.0e6;
        constexpr double enbTxPowerDbm = 30.0;
        constexpr double ueTxPowerDbm = 23.0;
        constexpr double ueNfDb = 7.0;
        constexpr double enbNfDb = 5.0;
        constexpr double targetSnrDb = 25.0;
        constexpr double interfererPreBeamBoostDb = 10.0;
        constexpr uint16_t ue1Rnti = 1001;
        constexpr uint16_t ue2Rnti = 2001;

        const double ulNoise180kDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + enbNfDb +
                                      10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double dlNoise180kDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + ueNfDb +
                                      10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double ulLossDb = ueTxPowerDbm - (ulNoise180kDbm + targetSnrDb);
        const double dlLossDb = enbTxPowerDbm - (dlNoise180kDbm + targetSnrDb);

        auto satNode = CreateObject<Node>();
        auto ue1Node = CreateObject<Node>();
        auto ue2Node = CreateObject<Node>();

        auto satMob = NbIotHelper::InstallLeoSatelliteMobility(satNode, 600.0, 53.0, 0.0, 0.0);
        auto ue1Mob = NbIotHelper::InstallGroundGeocentricMobility(ue1Node, 0.0, 0.0, 0.0);
        auto ue2Mob = NbIotHelper::InstallGroundGeocentricMobility(ue2Node, 0.0, 1.0, 0.0);

        auto makeNtn = [&](Ptr<MobilityModel> beamCenterMob, double freqHz) {
            auto ntn = CreateObject<NbIotNtnModel>();
            ntn->SetPayloadMode(NbIotNtnPayloadMode::NTN_REGENERATIVE);
            ntn->SetOrbitType(NbIotNtnOrbitType::LEO);
            ntn->SetSatelliteMobility(satMob);
            ntn->SetCarrierFrequencyHz(freqHz);
            ntn->SetMinElevationDeg(10.0);
            ntn->SetGnssPreCompensationEnabled(true);
            ntn->SetAttribute("GnssPositionErrorStdM", DoubleValue(0.0));
            ntn->SetAttribute("OscillatorDriftPpm", DoubleValue(0.0));
            ntn->SetAttribute("DlAfcTrackingPeriod", TimeValue(Seconds(0)));
            ntn->SetAttribute("Beam3dBWidthDeg", DoubleValue(10.0));
            auto geo = DynamicCast<GeocentricConstantPositionMobilityModel>(beamCenterMob);
            NS_ASSERT(geo);
            ntn->SetBeamCenterEcef(geo->GetGeocentricPosition());
            return ntn;
        };

        auto ntn1 = makeNtn(ue1Mob, ulFreqHz);
        auto ntn2 = makeNtn(ue2Mob, ulFreqHz);
        const double ulInterfRolloffDb = ntn1->ComputeBeamRolloffDb(ue2Mob);
        const double dlInterfRolloffDb = ntn2->ComputeBeamRolloffDb(ue1Mob);

        auto ulChannel = CreateObject<MultiModelSpectrumChannel>();
        auto ulDelay = CreateObject<ConstantSpeedPropagationDelayModel>();
        auto ulLoss = CreateObject<MatrixPropagationLossModel>();
        ulLoss->SetLoss(ue1Mob, satMob, ulLossDb, true);
        ulLoss->SetLoss(ue2Mob, satMob, ulLossDb - interfererPreBeamBoostDb, true);
        ulChannel->SetPropagationDelayModel(ulDelay);
        ulChannel->AddPropagationLossModel(ulLoss);

        auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
        auto dlDelay = CreateObject<ConstantSpeedPropagationDelayModel>();
        auto dlLoss = CreateObject<MatrixPropagationLossModel>();
        dlLoss->SetLoss(satMob, ue1Mob, dlLossDb, true);
        dlChannel->SetPropagationDelayModel(dlDelay);
        dlChannel->AddPropagationLossModel(dlLoss);

        auto enb1Phy = CreateObject<NbIotEnbPhy>();
        enb1Phy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
        enb1Phy->SetCellId(1);
        enb1Phy->SetDlCenterFrequencyHz(dlFreqHz);
        enb1Phy->SetUlCenterFrequencyHz(ulFreqHz);
        enb1Phy->SetTxPowerDbm(enbTxPowerDbm);
        enb1Phy->SetNoiseFigureDb(enbNfDb);
        enb1Phy->SetMobility(satMob);
        enb1Phy->SetNtnModel(ntn1);
        enb1Phy->SetChannel(ulChannel);
        enb1Phy->SetTxChannel(dlChannel);
        enb1Phy->GetErrorModel()->AssignStreams(706);
        enb1Phy->TraceConnectWithoutContext("RxTrace",
                                            MakeCallback(&PhyRxTraceObserver::OnRx, &enbRxObs));

        auto enb2Phy = CreateObject<NbIotEnbPhy>();
        enb2Phy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
        enb2Phy->SetCellId(2);
        enb2Phy->SetDlCenterFrequencyHz(dlFreqHz);
        enb2Phy->SetTxPowerDbm(enbTxPowerDbm + interfererPreBeamBoostDb);
        enb2Phy->SetMobility(satMob);
        enb2Phy->SetNtnModel(ntn2);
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
        ue1Phy->SetNtnModel(ntn1);
        ue1Phy->SetChannel(dlChannel);
        ue1Phy->SetTxChannel(ulChannel);
        ue1Phy->GetErrorModel()->AssignStreams(707);
        ue1Phy->TraceConnectWithoutContext("RxTrace",
                                           MakeCallback(&PhyRxTraceObserver::OnRx, &ueRxObs));

        auto ue2Phy = CreateObject<NbIotUePhy>();
        ue2Phy->SetCellId(2);
        ue2Phy->SetImsi(2);
        ue2Phy->SetRnti(ue2Rnti);
        ue2Phy->SetUlCenterFrequencyHz(ulFreqHz);
        ue2Phy->SetTxPowerDbm(ueTxPowerDbm);
        ue2Phy->SetMobility(ue2Mob);
        ue2Phy->SetNtnModel(ntn2);
        ue2Phy->SetTxChannel(ulChannel);

        cleanup.Track(enb1Phy);
        cleanup.Track(enb2Phy);
        cleanup.Track(ue1Phy);
        cleanup.Track(ue2Phy);
        cleanup.Track(ntn1);
        cleanup.Track(ntn2);
        cleanup.Track(ulChannel);
        cleanup.Track(dlChannel);

        enb1Phy->StartOperation();
        ue1Phy->StartOperation();

        // Joint UL (t=40..50 ms, well after t=1..18 ms initial broadcast):
        // UE1 sends 10 ms MCS 10 NPUSCH_F1; +10 dB stronger neighbor UE2 sends 2 ms interior burst
        // at t=44 ms -> exact 20.0% overlap despite ~35 us slant-range offset.
        const NbIotDci ulDci1 = MakeUlF1Dci(ue1Rnti, 10, 7, NB_IOT_NUM_SUBCARRIERS_15KHZ, 0, 1);
        const NbIotDci ulDci2 = MakeUlF1Dci(ue2Rnti, 0, 1, NB_IOT_NUM_SUBCARRIERS_15KHZ, 0, 1);
        Simulator::Schedule(MilliSeconds(40), [&]() {
            ue1Phy->SendNpuschF1(ulDci1, Create<Packet>(16));
        });
        Simulator::Schedule(MilliSeconds(44), [&]() {
            ue2Phy->SendNpuschF1(ulDci2, Create<Packet>(16));
        });

        // Joint DL (t=80..90 ms, well after UE1 HD-FDD TX ends at t=51 ms):
        // eNB1 sends paired NPDCCH [74..76] + 10 ms MCS 10 NPDSCH [80..90]; +10 dB stronger Beam 2
        // sends 2 ms interior burst [84..86] (20.0% overlap).
        const NbIotDci dlDci1 = MakeDlDci(ue1Rnti, 10, 7, 1, 0, true);
        const NbIotDci dlDci2 = MakeDlDci(ue2Rnti, 0, 1, 1, 0, true);
        Simulator::Schedule(MilliSeconds(74),
                            &NbIotEnbPhy::SendNpdcch,
                            enb1Phy,
                            dlDci1,
                            static_cast<uint16_t>(2));
        Simulator::Schedule(MilliSeconds(80),
                            &NbIotEnbPhy::SendNpdsch,
                            enb1Phy,
                            dlDci1,
                            Create<Packet>(32));
        Simulator::Schedule(MilliSeconds(84),
                            &NbIotEnbPhy::SendNpdsch,
                            enb2Phy,
                            dlDci2,
                            nullptr);

        Simulator::Stop(MilliSeconds(110));
        Simulator::Run();

        const double expectedJointUlSinrDb = NbIotSpec::LinearToDb(
            1.0 / (0.20 * NbIotSpec::DbToLinear(interfererPreBeamBoostDb + ulInterfRolloffDb) +
                   NbIotSpec::DbToLinear(-targetSnrDb)));
        const double expectedJointDlSinrDb = NbIotSpec::LinearToDb(
            1.0 / (0.20 * NbIotSpec::DbToLinear(interfererPreBeamBoostDb + dlInterfRolloffDb) +
                   NbIotSpec::DbToLinear(-targetSnrDb)));

        NS_TEST_ASSERT_MSG_EQ(enbRxObs.records.size(),
                              1u,
                              "eNB1 must trace the single serving-cell joint UL burst");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            enbRxObs.records[0].combinedSinrDb,
            expectedJointUlSinrDb,
            0.15,
            "Joint UL (inter-cell + 20% overlap + Beam 1 roll-off) must match exact ~+10.0 dB "
            "3GPP SINR");
        NS_TEST_EXPECT_MSG_EQ(enbRxObs.records[0].success,
                              true,
                              "Joint UL MCS 10 must decode cleanly once time-weighting and Beam 1 "
                              "roll-off are applied");

        std::vector<PhyRxRecord> dlNpdsch;
        for (const auto& rec : ueRxObs.records)
        {
            if (rec.rnti == ue1Rnti && rec.channelType == NbIotChannelType::NPDSCH)
            {
                dlNpdsch.push_back(rec);
            }
        }
        NS_TEST_ASSERT_MSG_EQ(dlNpdsch.size(),
                              1u,
                              "UE1 must trace the single serving-cell joint DL NPDSCH burst");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            dlNpdsch[0].combinedSinrDb,
            expectedJointDlSinrDb,
            0.15,
            "Joint DL (inter-cell + 20% overlap + Beam 2 roll-off) must match exact ~+10.0 dB "
            "3GPP SINR");
        NS_TEST_EXPECT_MSG_EQ(dlNpdsch[0].success,
                              true,
                              "Joint DL MCS 10 must decode cleanly once time-weighting and Beam 2 "
                              "roll-off are applied");
    }

    void DoRun() override
    {
        VerifyInterCellUlInterferenceAndServingCellIsolation();
        VerifyTimeWeightedOverlapIntegrationDlAndUl();
        VerifyInterfererBeamRolloffUlAndDlNtn();
        VerifyCombinedInterCellPartialOverlapAndBeamRolloff();
    }
};

/**
 * @ingroup nb-iot-tests
 * @brief Verify NbIotUePhy preserves co-channel DL interferers across HD-FDD TX, SWITCHING,
 * eDRX sleep, and PSM sleep while still aborting/blocking UE DL demodulation per 3GPP
 * TS 36.211 Sec. 10.2, TS 36.213 Sec. 16.4, TR 36.824 Sec. 6, and TR 36.763 Sec. 6.1.
 */
class NbIotUeDlInterfererPreservationTestCase : public TestCase
{
  public:
    NbIotUeDlInterfererPreservationTestCase()
        : TestCase("NB-IoT UE PHY co-channel DL interferer preservation across HD-FDD TX, "
                   "SWITCHING, and sleep")
    {
    }

  private:
    /**
     * @brief Construct a 15 kHz 12-tone UL NPUSCH Format 1 DCI of known duration (N_RU * 1 ms).
     *
     * @param rnti Source UE C-RNTI.
     * @param iRu Resource unit index I_RU (3 -> 4 ms, 6 -> 8 ms).
     * @return Populated NbIotDci structure.
     */
    static NbIotDci MakeUlF1Dci(uint16_t rnti, uint8_t iRu)
    {
        NbIotDci dci;
        dci.format = NbIotDciFormat::DCI_N0;
        dci.rnti = rnti;
        dci.mcs = 6;
        dci.resourceIndex = iRu;
        dci.numTones = NB_IOT_NUM_SUBCARRIERS_15KHZ;
        dci.scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
        dci.startSubcarrier = 0;
        dci.repetitions = 1;
        dci.harqProcessId = 0;
        dci.ndi = true;
        dci.tbsBits = NbIotSpec::GetUlTbsBits(dci.mcs, iRu);
        return dci;
    }

    /**
     * @brief Construct a DL DCI_N1 assignment.
     *
     * @param rnti Target UE C-RNTI.
     * @param mcs DL MCS index (0..13).
     * @param iSf Subframe index I_SF (0..7).
     * @param repetitions Repetition count R.
     * @param harqId DL HARQ process ID.
     * @param ndi New Data Indicator bit.
     * @param schedulingDelayMs k0 scheduling delay in ms.
     * @return Populated NbIotDci structure.
     */
    static NbIotDci MakeDlDci(uint16_t rnti,
                              uint8_t mcs,
                              uint8_t iSf,
                              uint16_t repetitions,
                              uint8_t harqId,
                              bool ndi,
                              uint32_t schedulingDelayMs = 4)
    {
        NbIotDci dci;
        dci.format = NbIotDciFormat::DCI_N1;
        dci.rnti = rnti;
        dci.mcs = mcs;
        dci.resourceIndex = iSf;
        dci.numTones = NB_IOT_NUM_SUBCARRIERS_15KHZ;
        dci.scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
        dci.repetitions = repetitions;
        dci.schedulingDelayMs = schedulingDelayMs;
        dci.harqProcessId = harqId;
        dci.ndi = ndi;
        // Terrestrial feedback-enabled DL-SCH so DlHarqSpy validates soft-buffer isolation.
        dci.harqFeedbackDisabled = false;
        dci.tbsBits = NbIotSpec::GetDlTbsBits(mcs, iSf);
        return dci;
    }

    /**
     * @brief Build DL spectrum signal parameters for direct channel injection with exact timing.
     *
     * @param srcEnb Transmitting eNB PHY.
     * @param cellId Transmitting cell ID.
     * @param rnti Target or broadcast RNTI.
     * @param ch Downlink physical channel type.
     * @param dlFreqHz DL carrier center frequency in Hz.
     * @param txPowerDbm eNB transmit power in dBm.
     * @param burstReps Repetition count carried by this burst.
     * @param dci Paired DL DCI payload (for NPDCCH/NPDSCH).
     * @param duration Burst air-time duration.
     * @param packet Optional MAC PDU packet for NPDSCH.
     * @return Populated NbIotSpectrumSignalParameters object.
     */
    static Ptr<NbIotSpectrumSignalParameters> MakeDlBurst(Ptr<NbIotEnbPhy> srcEnb,
                                                          uint16_t cellId,
                                                          uint16_t rnti,
                                                          NbIotChannelType ch,
                                                          double dlFreqHz,
                                                          double txPowerDbm,
                                                          uint16_t burstReps,
                                                          const NbIotDci& dci,
                                                          Time duration,
                                                          Ptr<Packet> packet = nullptr)
    {
        auto params = Create<NbIotSpectrumSignalParameters>();
        params->cellId = cellId;
        params->rnti = rnti;
        params->channelType = ch;
        params->scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
        params->startTone = 0;
        params->numTones = NB_IOT_NUM_SUBCARRIERS_15KHZ;
        params->mcs = dci.mcs;
        params->resourceIndex = dci.resourceIndex;
        params->repetitions = burstReps;
        params->harqProcessId = dci.harqProcessId;
        params->ndi = dci.ndi;
        params->tbsBits = dci.tbsBits;
        params->dci = dci;
        params->packet = packet ? packet->Copy() : nullptr;
        params->duration = duration;
        params->txPhy = srcEnb;
        params->txAntenna = DynamicCast<AntennaModel>(srcEnb->GetAntenna());
        params->psd = NbIotSpectrumValueHelper::CreateTxPowerSpectralDensity(
            dlFreqHz,
            NbIotSubcarrierSpacing::SCS_15_KHZ,
            txPowerDbm,
            0,
            NB_IOT_NUM_SUBCARRIERS_15KHZ);
        return params;
    }

    /**
     * @brief Verify co-channel DL interferers starting before TX, during TX, and during
     * HD-FDD SWITCHING remain preserved for subsequent DL receptions (with exact full and 50%
     * time-weighted overlap and clean expiration), while HD-FDD TX/SWITCHING still aborts and
     * blocks UE demodulation and does not strand the PHY in RX state.
     */
    void VerifyInterfererPreservedAcrossHdFddTxAndSwitching()
    {
        DlBeaconObserver beaconObs;
        DlDciObserver dciObs;
        DlNpdschObserver npdschObs;
        PhyRxTraceObserver ueRxObs;
        PhyStateObserver stateObs;
        DlHarqSpy harqSpy;
        NtnTestCleanupGuard cleanup;

        constexpr double dlFreqHz = 925.0e6;
        constexpr double ulFreqHz = 880.0e6;
        constexpr double enbTxPowerDbm = 43.0;
        constexpr double ueTxPowerDbm = 23.0;
        constexpr double ueNfDb = 7.0;
        constexpr double targetSnrDb = 20.0;
        constexpr uint16_t ue1Rnti = 1001;

        const double dlNoise180kDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + ueNfDb +
                                      10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double dlLossDb = enbTxPowerDbm - (dlNoise180kDbm + targetSnrDb);

        const double fullInterfSinrDb =
            NbIotSpec::LinearToDb(1.0 / (1.0 + NbIotSpec::DbToLinear(-targetSnrDb)));
        const double halfInterfSinrDb =
            NbIotSpec::LinearToDb(1.0 / (0.5 + NbIotSpec::DbToLinear(-targetSnrDb)));
        const double npdcchR4FullInterfDb =
            fullInterfSinrDb + 10.0 * std::log10(std::pow(4.0, 0.90));
        const double npdcchR2CleanDb = targetSnrDb + 10.0 * std::log10(std::pow(2.0, 0.90));

        auto enb1Node = CreateObject<Node>();
        auto enb2Node = CreateObject<Node>();
        auto ue1Node = CreateObject<Node>();

        auto enb1Mob = CreateObject<ConstantPositionMobilityModel>();
        auto enb2Mob = CreateObject<ConstantPositionMobilityModel>();
        auto ue1Mob = CreateObject<ConstantPositionMobilityModel>();
        enb1Mob->SetPosition(Vector(0.0, 0.0, 0.0));
        enb2Mob->SetPosition(Vector(600.0, 0.0, 0.0));
        ue1Mob->SetPosition(Vector(300.0, 0.0, 0.0));
        enb1Node->AggregateObject(enb1Mob);
        enb2Node->AggregateObject(enb2Mob);
        ue1Node->AggregateObject(ue1Mob);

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
        ulLoss->SetDefaultLoss(100.0);
        ulChannel->SetPropagationDelayModel(ulDelay);
        ulChannel->AddPropagationLossModel(ulLoss);

        auto enb1Phy = CreateObject<NbIotEnbPhy>();
        enb1Phy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
        enb1Phy->SetAttribute("NpbchRepetitions", UintegerValue(1));
        enb1Phy->SetCellId(1);
        enb1Phy->SetDlCenterFrequencyHz(dlFreqHz);
        enb1Phy->SetUlCenterFrequencyHz(ulFreqHz);
        enb1Phy->SetTxPowerDbm(enbTxPowerDbm);
        enb1Phy->SetMobility(enb1Mob);
        enb1Phy->SetTxChannel(dlChannel);
        enb1Phy->SetChannel(ulChannel);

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
        ue1Phy->GetErrorModel()->AssignStreams(710);
        ue1Phy->SetBeaconRxCallback(MakeCallback(&DlBeaconObserver::OnBeaconRx, &beaconObs));
        ue1Phy->SetDciRxCallback(MakeCallback(&DlDciObserver::OnDciRx, &dciObs));
        ue1Phy->SetNpdschRxCallback(MakeCallback(&DlNpdschObserver::OnNpdschRx, &npdschObs));
        ue1Phy->SetGetDlHarqPriorSinrCallback(MakeCallback(&DlHarqSpy::OnGetPriorSinr, &harqSpy));
        ue1Phy->SetUpdateDlHarqSinrCallback(MakeCallback(&DlHarqSpy::OnUpdateSinr, &harqSpy));
        ue1Phy->TraceConnectWithoutContext("RxTrace",
                                           MakeCallback(&PhyRxTraceObserver::OnRx, &ueRxObs));
        ue1Phy->TraceConnectWithoutContext("PhyState",
                                           MakeCallback(&PhyStateObserver::OnStateChange,
                                                        &stateObs));

        cleanup.Track(enb1Phy);
        cleanup.Track(enb2Phy);
        cleanup.Track(ue1Phy);
        cleanup.Track(dlChannel);
        cleanup.Track(ulChannel);

        ue1Phy->StartOperation();

        const NbIotDci interfDci = MakeDlDci(2001, 0, 7, 1, 0, true);
        const NbIotDci ul4msDci = MakeUlF1Dci(ue1Rnti, 3); // 4 ms TX
        const NbIotDci ul8msDci = MakeUlF1Dci(ue1Rnti, 6); // 8 ms TX

        // Window 1A (t=0..80 ms): Neighbor cell 2 interferer [10, 60] starts BEFORE HD-FDD TX
        // [14, 18] + SWITCHING [18, 19]. Serving authorized NPDSCH [10, 30] is aborted by TX,
        // while neighbor [10, 60] must survive to interfere 100% with [36, 40] and [44, 54],
        // UE must return to IDLE at t=56 ms, and [10, 60] must expire cleanly before [64, 66].
        const NbIotDci dci1aAborted = MakeDlDci(ue1Rnti, 13, 7, 2, 0, true);
        const NbIotDci dci1aPostTx = MakeDlDci(ue1Rnti, 13, 7, 1, 1, true);
        const NbIotDci dciClean = MakeDlDci(ue1Rnti, 6, 3, 1, 0, false);

        bool tx1aStarted = false;
        NbIotPhyState stateAt16ms = NbIotPhyState::IDLE;
        NbIotPhyState stateAt18_5ms = NbIotPhyState::IDLE;
        NbIotPhyState stateAt20ms = NbIotPhyState::TX;
        NbIotPhyState stateAt56ms = NbIotPhyState::RX;

        Simulator::Schedule(MilliSeconds(4), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb1Phy,
                                           1,
                                           ue1Rnti,
                                           NbIotChannelType::NPDCCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           2,
                                           dci1aAborted,
                                           MilliSeconds(2)));
        });
        Simulator::Schedule(MilliSeconds(10), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb1Phy,
                                           1,
                                           ue1Rnti,
                                           NbIotChannelType::NPDSCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           2,
                                           dci1aAborted,
                                           MilliSeconds(20),
                                           Create<Packet>(32)));
            dlChannel->StartTx(MakeDlBurst(enb2Phy,
                                           2,
                                           2001,
                                           NbIotChannelType::NPDSCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           5,
                                           interfDci,
                                           MilliSeconds(50)));
        });
        Simulator::Schedule(MilliSeconds(14), [&]() {
            tx1aStarted = ue1Phy->SendNpuschF1(ul4msDci, Create<Packet>(16));
        });
        Simulator::Schedule(MilliSeconds(16), [&]() { stateAt16ms = ue1Phy->GetState(); });
        Simulator::Schedule(MicroSeconds(18500), [&]() { stateAt18_5ms = ue1Phy->GetState(); });
        Simulator::Schedule(MilliSeconds(20), [&]() { stateAt20ms = ue1Phy->GetState(); });
        Simulator::Schedule(MilliSeconds(36), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb1Phy,
                                           1,
                                           ue1Rnti,
                                           NbIotChannelType::NPDCCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           4,
                                           dci1aPostTx,
                                           MilliSeconds(4)));
        });
        Simulator::Schedule(MilliSeconds(44), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb1Phy,
                                           1,
                                           ue1Rnti,
                                           NbIotChannelType::NPDSCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           1,
                                           dci1aPostTx,
                                           MilliSeconds(10),
                                           Create<Packet>(32)));
        });
        Simulator::Schedule(MilliSeconds(56), [&]() { stateAt56ms = ue1Phy->GetState(); });
        Simulator::Schedule(MilliSeconds(64), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb1Phy,
                                           1,
                                           ue1Rnti,
                                           NbIotChannelType::NPDCCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           2,
                                           dciClean,
                                           MilliSeconds(2)));
        });

        // Window 1B (t=100..160 ms): Neighbor cell 2 interferer [104, 132] starts DURING
        // HD-FDD TX [100, 108]. Serving NPDCCH [104, 118] arriving during TX must NOT decode
        // even though it finishes after IDLE (109 ms), while neighbor [104, 132] must produce
        // 100% overlap on [119, 123] and exact 50% time-weighted overlap on [127, 137].
        const NbIotDci dci1bPostTx = MakeDlDci(ue1Rnti, 13, 7, 1, 0, false);
        bool tx1bStarted = false;
        NbIotPhyState stateAt105ms = NbIotPhyState::IDLE;

        Simulator::Schedule(MilliSeconds(100), [&]() {
            tx1bStarted = ue1Phy->SendNpuschF1(ul8msDci, Create<Packet>(16));
        });
        Simulator::Schedule(MilliSeconds(104), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb2Phy,
                                           2,
                                           2001,
                                           NbIotChannelType::NPDSCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           3,
                                           interfDci,
                                           MilliSeconds(28)));
            dlChannel->StartTx(MakeDlBurst(enb1Phy,
                                           1,
                                           ue1Rnti,
                                           NbIotChannelType::NPDCCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           14,
                                           dciClean,
                                           MilliSeconds(14)));
        });
        Simulator::Schedule(MilliSeconds(105), [&]() { stateAt105ms = ue1Phy->GetState(); });
        Simulator::Schedule(MilliSeconds(119), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb1Phy,
                                           1,
                                           ue1Rnti,
                                           NbIotChannelType::NPDCCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           4,
                                           dci1bPostTx,
                                           MilliSeconds(4)));
        });
        Simulator::Schedule(MilliSeconds(127), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb1Phy,
                                           1,
                                           ue1Rnti,
                                           NbIotChannelType::NPDSCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           1,
                                           dci1bPostTx,
                                           MilliSeconds(10),
                                           Create<Packet>(32)));
        });

        // Window 1C (t=200..260 ms): Neighbor cell 2 interferer [204.3, 234.3] starts DURING
        // HD-FDD SWITCHING [204, 205]. Serving NPDCCH [204.3, 209.3] and neighbor NPBCH
        // [204.4, 205.4] straddling SWITCHING -> IDLE must NOT decode, while neighbor
        // [204.3, 234.3] must interfere 100% with [210, 214] and [218, 228] and expire cleanly
        // before [240, 242].
        const NbIotDci dci1cPostSw = MakeDlDci(ue1Rnti, 13, 7, 1, 1, false);
        bool tx1cStarted = false;
        NbIotPhyState stateAt204_2ms = NbIotPhyState::IDLE;
        NbIotPhyState stateAt204_7ms = NbIotPhyState::IDLE;
        size_t beaconsAt250ms = 999;

        Simulator::Schedule(MilliSeconds(200), [&]() {
            tx1cStarted = ue1Phy->SendNpuschF1(ul4msDci, Create<Packet>(16));
        });
        Simulator::Schedule(MicroSeconds(204200), [&]() { stateAt204_2ms = ue1Phy->GetState(); });
        Simulator::Schedule(MicroSeconds(204300), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb2Phy,
                                           2,
                                           2001,
                                           NbIotChannelType::NPDSCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           3,
                                           interfDci,
                                           MilliSeconds(30)));
            dlChannel->StartTx(MakeDlBurst(enb1Phy,
                                           1,
                                           ue1Rnti,
                                           NbIotChannelType::NPDCCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           5,
                                           dciClean,
                                           MilliSeconds(5)));
        });
        Simulator::Schedule(MicroSeconds(204400), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb2Phy,
                                           2,
                                           0,
                                           NbIotChannelType::NPBCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           64,
                                           interfDci,
                                           MilliSeconds(1)));
        });
        Simulator::Schedule(MicroSeconds(204700), [&]() { stateAt204_7ms = ue1Phy->GetState(); });
        Simulator::Schedule(MilliSeconds(210), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb1Phy,
                                           1,
                                           ue1Rnti,
                                           NbIotChannelType::NPDCCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           4,
                                           dci1cPostSw,
                                           MilliSeconds(4)));
        });
        Simulator::Schedule(MilliSeconds(218), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb1Phy,
                                           1,
                                           ue1Rnti,
                                           NbIotChannelType::NPDSCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           1,
                                           dci1cPostSw,
                                           MilliSeconds(10),
                                           Create<Packet>(32)));
        });
        Simulator::Schedule(MilliSeconds(240), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb1Phy,
                                           1,
                                           ue1Rnti,
                                           NbIotChannelType::NPDCCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           2,
                                           dciClean,
                                           MilliSeconds(2)));
        });
        Simulator::Schedule(MilliSeconds(250), [&]() { beaconsAt250ms = beaconObs.events.size(); });

        // Window 1D (t=300..340 ms): Strong (+20 dB) neighbor interferer [301, 316] arrives
        // during NPUSCH_F2 TX [300, 302] + SWITCHING [302, 303] and must block serving NPBCH
        // (R=1) at [308, 309], while serving NPBCH at [320, 321] decodes cleanly after expiry.
        bool tx1dStarted = false;
        size_t beaconsAt312ms = 999;
        Simulator::Schedule(MilliSeconds(300), [&]() {
            dlLoss->SetLoss(enb2Mob, ue1Mob, dlLossDb - 20.0, true);
            tx1dStarted =
                ue1Phy->SendNpuschF2(0, true, 1, NbIotSubcarrierSpacing::SCS_15_KHZ, 0);
        });
        Simulator::Schedule(MilliSeconds(301), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb2Phy,
                                           2,
                                           2001,
                                           NbIotChannelType::NPDSCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           2,
                                           interfDci,
                                           MilliSeconds(15)));
        });
        Simulator::Schedule(MilliSeconds(308), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb1Phy,
                                           1,
                                           0,
                                           NbIotChannelType::NPBCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           1,
                                           dciClean,
                                           MilliSeconds(1)));
        });
        Simulator::Schedule(MilliSeconds(312), [&]() { beaconsAt312ms = beaconObs.events.size(); });
        Simulator::Schedule(MilliSeconds(320), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb1Phy,
                                           1,
                                           0,
                                           NbIotChannelType::NPBCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           1,
                                           dciClean,
                                           MilliSeconds(1)));
        });

        Simulator::Stop(MilliSeconds(340));
        Simulator::Run();

        // HD-FDD state progression checks
        NS_TEST_ASSERT_MSG_EQ(tx1aStarted, true, "Window 1A UL NPUSCH_F1 must start TX");
        NS_TEST_ASSERT_MSG_EQ(tx1bStarted, true, "Window 1B UL NPUSCH_F1 must start TX");
        NS_TEST_ASSERT_MSG_EQ(tx1cStarted, true, "Window 1C UL NPUSCH_F1 must start TX");
        NS_TEST_ASSERT_MSG_EQ(tx1dStarted, true, "Window 1D UL NPUSCH_F2 must start TX");
        NS_TEST_EXPECT_MSG_EQ(stateAt16ms, NbIotPhyState::TX, "UE must be in TX at t=16 ms");
        NS_TEST_EXPECT_MSG_EQ(stateAt18_5ms,
                              NbIotPhyState::SWITCHING,
                              "UE must be in SWITCHING at t=18.5 ms");
        NS_TEST_EXPECT_MSG_EQ(stateAt20ms, NbIotPhyState::IDLE, "UE must be IDLE at t=20 ms");
        NS_TEST_EXPECT_MSG_EQ(stateAt56ms,
                              NbIotPhyState::IDLE,
                              "UE must return to IDLE after serving NPDSCH ends even while "
                              "neighbor interferer remains active on air");
        NS_TEST_EXPECT_MSG_EQ(stateAt105ms,
                              NbIotPhyState::TX,
                              "DL bursts arriving during TX must not alter TX state");
        NS_TEST_EXPECT_MSG_EQ(stateAt204_2ms,
                              NbIotPhyState::SWITCHING,
                              "UE must be in SWITCHING before Window 1C interferer arrives");
        NS_TEST_EXPECT_MSG_EQ(stateAt204_7ms,
                              NbIotPhyState::SWITCHING,
                              "DL bursts arriving during SWITCHING must not alter SWITCHING state");
        NS_TEST_EXPECT_MSG_EQ(
            stateObs.CountTransitionsStrictlyBetween(MilliSeconds(100), MilliSeconds(108)),
            0u,
            "No PhyState transitions may occur inside HD-FDD TX window (100, 108) ms");
        NS_TEST_EXPECT_MSG_EQ(
            stateObs.CountTransitionsStrictlyBetween(MilliSeconds(204), MilliSeconds(205)),
            0u,
            "No PhyState transitions may occur inside HD-FDD SWITCHING guard (204, 205) ms");

        // Exactly 9 serving RxTrace records across Windows 1A..1C (zero from aborted/masked bursts)
        NS_TEST_ASSERT_MSG_EQ(ueRxObs.records.size(),
                              9u,
                              "Exactly 9 serving DL bursts must be evaluated (aborted pre-TX "
                              "NPDSCH and in-TX/in-SWITCHING serving bursts must be suppressed)");

        // Window 1A checks
        NS_TEST_EXPECT_MSG_EQ(ueRxObs.records[0].channelType,
                              NbIotChannelType::NPDCCH,
                              "Record 0 must be pre-TX clean NPDCCH");
        NS_TEST_EXPECT_MSG_EQ_TOL(ueRxObs.records[0].combinedSinrDb,
                                  npdcchR2CleanDb,
                                  0.15,
                                  "Pre-TX clean NPDCCH must achieve +22.71 dB thermal SNR");
        NS_TEST_EXPECT_MSG_EQ(ueRxObs.records[1].channelType,
                              NbIotChannelType::NPDCCH,
                              "Record 1 must be Window 1A post-TX NPDCCH");
        NS_TEST_EXPECT_MSG_EQ(ueRxObs.records[1].success,
                              true,
                              "Window 1A R=4 NPDCCH must decode to authorize paired NPDSCH");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            ueRxObs.records[1].combinedSinrDb,
            npdcchR4FullInterfDb,
            0.15,
            "Pre-TX neighbor interferer must survive TransmitUlBurst() and degrade post-TX "
            "NPDCCH to +5.38 dB");
        NS_TEST_EXPECT_MSG_EQ(ueRxObs.records[2].channelType,
                              NbIotChannelType::NPDSCH,
                              "Record 2 must be Window 1A post-TX NPDSCH");
        NS_TEST_EXPECT_MSG_EQ(ueRxObs.records[2].success,
                              false,
                              "Preserved pre-TX equal-power neighbor interferer must fail MCS 13 "
                              "NPDSCH");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            ueRxObs.records[2].combinedSinrDb,
            fullInterfSinrDb,
            0.15,
            "Window 1A post-TX NPDSCH must measure -0.04 dB SINR under preserved pre-TX "
            "interferer");
        NS_TEST_EXPECT_MSG_EQ(ueRxObs.records[3].channelType,
                              NbIotChannelType::NPDCCH,
                              "Record 3 must be Window 1A post-expiry clean NPDCCH");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            ueRxObs.records[3].combinedSinrDb,
            npdcchR2CleanDb,
            0.15,
            "Preserved pre-TX interferer must expire cleanly at t=60 ms with zero stale leak");

        // Window 1B checks (interferer arriving DURING TX, 50% time-weighted overlap)
        NS_TEST_EXPECT_MSG_EQ(ueRxObs.records[4].channelType,
                              NbIotChannelType::NPDCCH,
                              "Record 4 must be Window 1B post-TX NPDCCH");
        NS_TEST_EXPECT_MSG_EQ(ueRxObs.records[4].success,
                              true,
                              "Window 1B R=4 NPDCCH must decode to authorize paired NPDSCH");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            ueRxObs.records[4].combinedSinrDb,
            npdcchR4FullInterfDb,
            0.15,
            "Neighbor interferer arriving during TX must be tracked and degrade post-TX NPDCCH "
            "to +5.38 dB");
        NS_TEST_EXPECT_MSG_EQ(ueRxObs.records[5].channelType,
                              NbIotChannelType::NPDSCH,
                              "Record 5 must be Window 1B post-TX NPDSCH");
        NS_TEST_EXPECT_MSG_EQ(ueRxObs.records[5].success,
                              false,
                              "50% overlap from in-TX neighbor interferer must fail MCS 13 NPDSCH");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            ueRxObs.records[5].combinedSinrDb,
            halfInterfSinrDb,
            0.15,
            "In-TX neighbor interferer ending mid-burst must yield exact 50% time-weighted SINR "
            "(+2.92 dB)");

        // Window 1C checks (interferer arriving DURING SWITCHING, 100% overlap + clean expiry)
        NS_TEST_EXPECT_MSG_EQ(ueRxObs.records[6].channelType,
                              NbIotChannelType::NPDCCH,
                              "Record 6 must be Window 1C post-SWITCHING NPDCCH");
        NS_TEST_EXPECT_MSG_EQ(ueRxObs.records[6].success,
                              true,
                              "Window 1C R=4 NPDCCH must decode to authorize paired NPDSCH");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            ueRxObs.records[6].combinedSinrDb,
            npdcchR4FullInterfDb,
            0.15,
            "Neighbor interferer arriving during SWITCHING must be tracked and degrade NPDCCH "
            "to +5.38 dB");
        NS_TEST_EXPECT_MSG_EQ(ueRxObs.records[7].channelType,
                              NbIotChannelType::NPDSCH,
                              "Record 7 must be Window 1C post-SWITCHING NPDSCH");
        NS_TEST_EXPECT_MSG_EQ(
            ueRxObs.records[7].success,
            false,
            "Preserved in-SWITCHING equal-power neighbor interferer must fail MCS 13 NPDSCH");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            ueRxObs.records[7].combinedSinrDb,
            fullInterfSinrDb,
            0.15,
            "Window 1C post-SWITCHING NPDSCH must measure -0.04 dB SINR");
        NS_TEST_EXPECT_MSG_EQ(ueRxObs.records[8].channelType,
                              NbIotChannelType::NPDCCH,
                              "Record 8 must be Window 1C post-expiry clean NPDCCH");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            ueRxObs.records[8].combinedSinrDb,
            npdcchR2CleanDb,
            0.15,
            "Preserved in-SWITCHING interferer must expire cleanly with zero stale leak");

        // Aborted/masked callback & HARQ isolation checks + Window 1D NPBCH check
        NS_TEST_EXPECT_MSG_EQ(dciObs.events.size(),
                              6u,
                              "Only the 6 awake serving NPDCCH bursts may deliver DCI callbacks");
        NS_TEST_EXPECT_MSG_EQ(npdschObs.totalCount,
                              3u,
                              "Aborted pre-TX NPDSCH must not invoke NpdschRxCallback");
        NS_TEST_EXPECT_MSG_EQ(npdschObs.successCount,
                              0u,
                              "All 3 interfered post-TX/post-SWITCHING MCS 13 NPDSCH bursts must "
                              "fail");
        NS_TEST_EXPECT_MSG_EQ(harqSpy.updateCount,
                              3u,
                              "Aborted pre-TX NPDSCH must not mutate DL HARQ soft buffer");
        NS_TEST_EXPECT_MSG_EQ(beaconsAt250ms,
                              0u,
                              "Neighbor NPBCH straddling SWITCHING -> IDLE must not fire "
                              "BeaconRxCallback");
        NS_TEST_EXPECT_MSG_EQ(beaconsAt312ms,
                              0u,
                              "Serving NPBCH (R=1) must fail under preserved +20 dB in-TX "
                              "neighbor interferer");
        NS_TEST_ASSERT_MSG_EQ(beaconObs.events.size(),
                              1u,
                              "Clean post-expiry serving NPBCH at t=320 ms must decode once");
        NS_TEST_EXPECT_MSG_EQ(beaconObs.events[0].cellId,
                              1u,
                              "Decoded clean NPBCH must belong to serving cell 1");
        NS_TEST_EXPECT_MSG_EQ_TOL(ue1Phy->GetLastSinrDb(),
                                  targetSnrDb,
                                  0.15,
                                  "Clean post-expiry NPBCH must recover full +20.0 dB SNR");
    }

    /**
     * @brief Verify co-channel DL interferers starting before or during EDRX_SLEEP and PSM_SLEEP
     * survive sleep entry, sleep duration, wakeup (WakeUp() and SetPowerSavingState(IDLE)), and
     * chained sleep-to-UL-TX wakeup without causing spurious state transitions or decoding
     * aborted/sleep-masked bursts.
     */
    void VerifyInterfererPreservedAcrossEdrxAndPsmSleep()
    {
        DlBeaconObserver beaconObs;
        DlDciObserver dciObs;
        DlNpdschObserver npdschObs;
        PhyRxTraceObserver ueRxObs;
        PhyStateObserver stateObs;
        DlHarqSpy harqSpy;
        NtnTestCleanupGuard cleanup;

        constexpr double dlFreqHz = 925.0e6;
        constexpr double ulFreqHz = 880.0e6;
        constexpr double enbTxPowerDbm = 43.0;
        constexpr double ueTxPowerDbm = 23.0;
        constexpr double ueNfDb = 7.0;
        constexpr double targetSnrDb = 20.0;
        constexpr uint16_t ue1Rnti = 1001;

        const double dlNoise180kDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + ueNfDb +
                                      10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double dlLossDb = enbTxPowerDbm - (dlNoise180kDbm + targetSnrDb);

        const double singleInterfSinrDb =
            NbIotSpec::LinearToDb(1.0 / (1.0 + NbIotSpec::DbToLinear(-targetSnrDb)));
        const double halfInterfSinrDb =
            NbIotSpec::LinearToDb(1.0 / (0.5 + NbIotSpec::DbToLinear(-targetSnrDb)));
        const double dualInterfSinrDb =
            NbIotSpec::LinearToDb(1.0 / (2.0 + NbIotSpec::DbToLinear(-targetSnrDb)));
        const double npdcchR4SingleDb =
            singleInterfSinrDb + 10.0 * std::log10(std::pow(4.0, 0.90));
        const double npdcchR8DualDb = dualInterfSinrDb + 10.0 * std::log10(std::pow(8.0, 0.90));
        const double npdcchR2CleanDb = targetSnrDb + 10.0 * std::log10(std::pow(2.0, 0.90));

        auto enb1Node = CreateObject<Node>();
        auto enb2Node = CreateObject<Node>();
        auto enb3Node = CreateObject<Node>();
        auto ue1Node = CreateObject<Node>();

        auto enb1Mob = CreateObject<ConstantPositionMobilityModel>();
        auto enb2Mob = CreateObject<ConstantPositionMobilityModel>();
        auto enb3Mob = CreateObject<ConstantPositionMobilityModel>();
        auto ue1Mob = CreateObject<ConstantPositionMobilityModel>();
        enb1Mob->SetPosition(Vector(0.0, 0.0, 0.0));
        enb2Mob->SetPosition(Vector(600.0, 0.0, 0.0));
        enb3Mob->SetPosition(Vector(300.0, 300.0, 0.0));
        ue1Mob->SetPosition(Vector(300.0, 0.0, 0.0));
        enb1Node->AggregateObject(enb1Mob);
        enb2Node->AggregateObject(enb2Mob);
        enb3Node->AggregateObject(enb3Mob);
        ue1Node->AggregateObject(ue1Mob);

        auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
        auto dlDelay = CreateObject<ConstantSpeedPropagationDelayModel>();
        auto dlLoss = CreateObject<MatrixPropagationLossModel>();
        dlLoss->SetLoss(enb1Mob, ue1Mob, dlLossDb, true);
        dlLoss->SetLoss(enb2Mob, ue1Mob, dlLossDb, true);
        dlLoss->SetLoss(enb3Mob, ue1Mob, dlLossDb, true);
        dlChannel->SetPropagationDelayModel(dlDelay);
        dlChannel->AddPropagationLossModel(dlLoss);

        auto ulChannel = CreateObject<MultiModelSpectrumChannel>();
        auto ulDelay = CreateObject<ConstantSpeedPropagationDelayModel>();
        auto ulLoss = CreateObject<MatrixPropagationLossModel>();
        ulLoss->SetDefaultLoss(100.0);
        ulChannel->SetPropagationDelayModel(ulDelay);
        ulChannel->AddPropagationLossModel(ulLoss);

        auto makeEnb = [&](uint16_t cellId, Ptr<MobilityModel> mob) {
            auto enb = CreateObject<NbIotEnbPhy>();
            enb->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
            enb->SetCellId(cellId);
            enb->SetDlCenterFrequencyHz(dlFreqHz);
            enb->SetUlCenterFrequencyHz(ulFreqHz);
            enb->SetTxPowerDbm(enbTxPowerDbm);
            enb->SetMobility(mob);
            enb->SetTxChannel(dlChannel);
            return enb;
        };

        auto enb1Phy = makeEnb(1, enb1Mob);
        enb1Phy->SetChannel(ulChannel);
        auto enb2Phy = makeEnb(2, enb2Mob);
        auto enb3Phy = makeEnb(3, enb3Mob);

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
        ue1Phy->GetErrorModel()->AssignStreams(711);
        ue1Phy->SetBeaconRxCallback(MakeCallback(&DlBeaconObserver::OnBeaconRx, &beaconObs));
        ue1Phy->SetDciRxCallback(MakeCallback(&DlDciObserver::OnDciRx, &dciObs));
        ue1Phy->SetNpdschRxCallback(MakeCallback(&DlNpdschObserver::OnNpdschRx, &npdschObs));
        ue1Phy->SetGetDlHarqPriorSinrCallback(MakeCallback(&DlHarqSpy::OnGetPriorSinr, &harqSpy));
        ue1Phy->SetUpdateDlHarqSinrCallback(MakeCallback(&DlHarqSpy::OnUpdateSinr, &harqSpy));
        ue1Phy->TraceConnectWithoutContext("RxTrace",
                                           MakeCallback(&PhyRxTraceObserver::OnRx, &ueRxObs));
        ue1Phy->TraceConnectWithoutContext("PhyState",
                                           MakeCallback(&PhyStateObserver::OnStateChange,
                                                        &stateObs));

        cleanup.Track(enb1Phy);
        cleanup.Track(enb2Phy);
        cleanup.Track(enb3Phy);
        cleanup.Track(ue1Phy);
        cleanup.Track(dlChannel);
        cleanup.Track(ulChannel);

        ue1Phy->StartOperation();

        const NbIotDci interf2Dci = MakeDlDci(2001, 0, 7, 1, 0, true);
        const NbIotDci interf3Dci = MakeDlDci(3001, 0, 7, 1, 0, true);
        const NbIotDci dciClean = MakeDlDci(ue1Rnti, 6, 3, 1, 0, false);

        // Window 2A (t=0..85 ms): Pre-sleep neighbor cell 2 [10, 70] preserved across
        // EDRX_SLEEP [14, 22] -> SetPowerSavingState(IDLE) (eDRX PTW entry), while pre-sleep
        // authorized NPDSCH [10, 30] is aborted and pre-sleep pending DL DCI (HARQ 1) is cleared.
        const NbIotDci dci2aAborted = MakeDlDci(ue1Rnti, 13, 7, 2, 0, true);
        const NbIotDci dci2aPreSleepPending = MakeDlDci(ue1Rnti, 13, 7, 1, 1, false, 16);
        const NbIotDci dci2aPostWake = MakeDlDci(ue1Rnti, 13, 7, 1, 1, true);
        NbIotPhyState stateAt18ms = NbIotPhyState::IDLE;
        NbIotPhyState stateAt23ms = NbIotPhyState::EDRX_SLEEP;
        NbIotPhyState stateAt58ms = NbIotPhyState::RX;

        Simulator::Schedule(MilliSeconds(4), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb1Phy,
                                           1,
                                           ue1Rnti,
                                           NbIotChannelType::NPDCCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           2,
                                           dci2aAborted,
                                           MilliSeconds(2)));
        });
        Simulator::Schedule(MilliSeconds(7), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb1Phy,
                                           1,
                                           ue1Rnti,
                                           NbIotChannelType::NPDCCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           2,
                                           dci2aPreSleepPending,
                                           MilliSeconds(2)));
        });
        Simulator::Schedule(MilliSeconds(10), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb1Phy,
                                           1,
                                           ue1Rnti,
                                           NbIotChannelType::NPDSCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           2,
                                           dci2aAborted,
                                           MilliSeconds(20),
                                           Create<Packet>(32)));
            dlChannel->StartTx(MakeDlBurst(enb2Phy,
                                           2,
                                           2001,
                                           NbIotChannelType::NPDSCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           6,
                                           interf2Dci,
                                           MilliSeconds(60)));
        });
        Simulator::Schedule(MilliSeconds(14),
                            &NbIotUePhy::SetPowerSavingState,
                            ue1Phy,
                            NbIotPhyState::EDRX_SLEEP);
        Simulator::Schedule(MilliSeconds(18), [&]() { stateAt18ms = ue1Phy->GetState(); });
        Simulator::Schedule(MilliSeconds(22),
                            &NbIotUePhy::SetPowerSavingState,
                            ue1Phy,
                            NbIotPhyState::IDLE);
        Simulator::Schedule(MilliSeconds(23), [&]() { stateAt23ms = ue1Phy->GetState(); });
        // Orphan NPDSCH matching pre-sleep DCI (HARQ 1): must be ignored because sleep cleared
        // m_pendingDlDcis.
        Simulator::Schedule(MilliSeconds(26), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb1Phy,
                                           1,
                                           ue1Rnti,
                                           NbIotChannelType::NPDSCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           1,
                                           dci2aPreSleepPending,
                                           MilliSeconds(10),
                                           Create<Packet>(32)));
        });
        Simulator::Schedule(MilliSeconds(38), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb1Phy,
                                           1,
                                           ue1Rnti,
                                           NbIotChannelType::NPDCCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           4,
                                           dci2aPostWake,
                                           MilliSeconds(4)));
        });
        Simulator::Schedule(MilliSeconds(46), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb1Phy,
                                           1,
                                           ue1Rnti,
                                           NbIotChannelType::NPDSCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           1,
                                           dci2aPostWake,
                                           MilliSeconds(10),
                                           Create<Packet>(32)));
        });
        Simulator::Schedule(MilliSeconds(58), [&]() { stateAt58ms = ue1Phy->GetState(); });
        Simulator::Schedule(MilliSeconds(75), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb1Phy,
                                           1,
                                           ue1Rnti,
                                           NbIotChannelType::NPDCCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           2,
                                           dciClean,
                                           MilliSeconds(2)));
        });

        // Window 2B (t=100..160 ms): In-sleep neighbor cell 2 [105, 140] arrives DURING
        // EDRX_SLEEP [100, 115] -> WakeUp(), producing exact 50% time-weighted overlap on
        // [135, 145], while in-sleep serving NPDCCH [105, 125] and wakeup-straddling neighbor
        // NPBCH [114.5, 115.5] are suppressed with zero PhyState transitions during sleep.
        const NbIotDci dci2bPostWake = MakeDlDci(ue1Rnti, 13, 7, 1, 0, false);
        NbIotPhyState stateAt110ms = NbIotPhyState::IDLE;

        Simulator::Schedule(MilliSeconds(100),
                            &NbIotUePhy::SetPowerSavingState,
                            ue1Phy,
                            NbIotPhyState::EDRX_SLEEP);
        Simulator::Schedule(MilliSeconds(105), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb2Phy,
                                           2,
                                           2001,
                                           NbIotChannelType::NPDSCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           4,
                                           interf2Dci,
                                           MilliSeconds(35)));
            dlChannel->StartTx(MakeDlBurst(enb1Phy,
                                           1,
                                           ue1Rnti,
                                           NbIotChannelType::NPDCCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           20,
                                           dciClean,
                                           MilliSeconds(20)));
        });
        Simulator::Schedule(MilliSeconds(110), [&]() { stateAt110ms = ue1Phy->GetState(); });
        Simulator::Schedule(MicroSeconds(114500), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb3Phy,
                                           3,
                                           0,
                                           NbIotChannelType::NPBCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           64,
                                           interf3Dci,
                                           MilliSeconds(1)));
        });
        Simulator::Schedule(MilliSeconds(115), &NbIotUePhy::WakeUp, ue1Phy);
        Simulator::Schedule(MilliSeconds(127), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb1Phy,
                                           1,
                                           ue1Rnti,
                                           NbIotChannelType::NPDCCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           4,
                                           dci2bPostWake,
                                           MilliSeconds(4)));
        });
        Simulator::Schedule(MilliSeconds(135), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb1Phy,
                                           1,
                                           ue1Rnti,
                                           NbIotChannelType::NPDSCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           1,
                                           dci2bPostWake,
                                           MilliSeconds(10),
                                           Create<Packet>(32)));
        });

        // Window 2C (t=200..280 ms): PSM_SLEEP [205, 225] preserves BOTH pre-sleep neighbor
        // cell 2 [200, 270] AND in-sleep neighbor cell 3 [210, 270] simultaneously (-3.03 dB
        // dual-interferer SINR on [252, 262]), while suppressing in-sleep serving NPDCCH
        // [210, 235] with zero PhyState transitions during PSM_SLEEP.
        const NbIotDci dci2cPostPsm = MakeDlDci(ue1Rnti, 13, 7, 1, 1, false);
        NbIotPhyState stateAt215ms = NbIotPhyState::IDLE;

        Simulator::Schedule(MilliSeconds(200), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb2Phy,
                                           2,
                                           2001,
                                           NbIotChannelType::NPDSCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           7,
                                           interf2Dci,
                                           MilliSeconds(70)));
        });
        Simulator::Schedule(MilliSeconds(205),
                            &NbIotUePhy::SetPowerSavingState,
                            ue1Phy,
                            NbIotPhyState::PSM_SLEEP);
        Simulator::Schedule(MilliSeconds(210), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb3Phy,
                                           3,
                                           3001,
                                           NbIotChannelType::NPDSCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           6,
                                           interf3Dci,
                                           MilliSeconds(60)));
            dlChannel->StartTx(MakeDlBurst(enb1Phy,
                                           1,
                                           ue1Rnti,
                                           NbIotChannelType::NPDCCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           25,
                                           dciClean,
                                           MilliSeconds(25)));
        });
        Simulator::Schedule(MilliSeconds(215), [&]() { stateAt215ms = ue1Phy->GetState(); });
        Simulator::Schedule(MilliSeconds(225), &NbIotUePhy::WakeUp, ue1Phy);
        Simulator::Schedule(MilliSeconds(240), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb1Phy,
                                           1,
                                           ue1Rnti,
                                           NbIotChannelType::NPDCCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           8,
                                           dci2cPostPsm,
                                           MilliSeconds(8)));
        });
        Simulator::Schedule(MilliSeconds(252), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb1Phy,
                                           1,
                                           ue1Rnti,
                                           NbIotChannelType::NPDSCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           1,
                                           dci2cPostPsm,
                                           MilliSeconds(10),
                                           Create<Packet>(32)));
        });

        // Window 2D (t=300..380 ms): Chained PSM_SLEEP -> MO SendNprachPreamble (WakeUp -> TX
        // [315, 320.6] -> SWITCHING [320.6, 321.6] -> IDLE) preserving in-sleep neighbor cell 2
        // [305, 365] across all non-RX states, followed by clean expiry before [370, 372].
        const NbIotDci dci2dPostChain = MakeDlDci(ue1Rnti, 13, 7, 1, 0, true);
        bool nprach2dStarted = false;

        Simulator::Schedule(MilliSeconds(300),
                            &NbIotUePhy::SetPowerSavingState,
                            ue1Phy,
                            NbIotPhyState::PSM_SLEEP);
        Simulator::Schedule(MilliSeconds(305), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb2Phy,
                                           2,
                                           2001,
                                           NbIotChannelType::NPDSCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           6,
                                           interf2Dci,
                                           MilliSeconds(60)));
        });
        Simulator::Schedule(MilliSeconds(315), [&]() {
            nprach2dStarted = ue1Phy->SendNprachPreamble(0,
                                                         NbIotCoverageLevel::CE0,
                                                         NbIotNprachFormat::NPRACH_FORMAT_0,
                                                         1,
                                                         0);
        });
        Simulator::Schedule(MilliSeconds(330), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb1Phy,
                                           1,
                                           ue1Rnti,
                                           NbIotChannelType::NPDCCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           4,
                                           dci2dPostChain,
                                           MilliSeconds(4)));
        });
        Simulator::Schedule(MilliSeconds(338), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb1Phy,
                                           1,
                                           ue1Rnti,
                                           NbIotChannelType::NPDSCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           1,
                                           dci2dPostChain,
                                           MilliSeconds(10),
                                           Create<Packet>(32)));
        });
        Simulator::Schedule(MilliSeconds(370), [&]() {
            dlChannel->StartTx(MakeDlBurst(enb1Phy,
                                           1,
                                           ue1Rnti,
                                           NbIotChannelType::NPDCCH,
                                           dlFreqHz,
                                           enbTxPowerDbm,
                                           2,
                                           dciClean,
                                           MilliSeconds(2)));
        });

        Simulator::Stop(MilliSeconds(380));
        Simulator::Run();

        // Sleep state invariants
        NS_TEST_ASSERT_MSG_EQ(nprach2dStarted,
                              true,
                              "MO NPRACH wakeup from PSM_SLEEP must start UL TX");
        NS_TEST_EXPECT_MSG_EQ(stateAt18ms,
                              NbIotPhyState::EDRX_SLEEP,
                              "UE must be in EDRX_SLEEP at t=18 ms");
        NS_TEST_EXPECT_MSG_EQ(stateAt23ms,
                              NbIotPhyState::IDLE,
                              "SetPowerSavingState(IDLE) must wake UE to IDLE");
        NS_TEST_EXPECT_MSG_EQ(stateAt58ms,
                              NbIotPhyState::IDLE,
                              "UE must return to IDLE after serving NPDSCH ends while pre-sleep "
                              "neighbor interferer remains active");
        NS_TEST_EXPECT_MSG_EQ(stateAt110ms,
                              NbIotPhyState::EDRX_SLEEP,
                              "DL bursts arriving during EDRX_SLEEP must not wake UE");
        NS_TEST_EXPECT_MSG_EQ(stateAt215ms,
                              NbIotPhyState::PSM_SLEEP,
                              "DL bursts arriving during PSM_SLEEP must not wake UE");
        NS_TEST_EXPECT_MSG_EQ(
            stateObs.CountTransitionsStrictlyBetween(MilliSeconds(100), MilliSeconds(115)),
            0u,
            "No PhyState transitions may occur during EDRX_SLEEP (100, 115) ms");
        NS_TEST_EXPECT_MSG_EQ(
            stateObs.CountTransitionsStrictlyBetween(MilliSeconds(205), MilliSeconds(225)),
            0u,
            "No PhyState transitions may occur during PSM_SLEEP (205, 225) ms");
        NS_TEST_EXPECT_MSG_EQ(beaconObs.events.size(),
                              0u,
                              "Neighbor NPBCH straddling EDRX_SLEEP -> WakeUp must not fire "
                              "BeaconRxCallback");

        // Exactly 12 serving RxTrace records across Windows 2A..2D (zero from aborted/orphan/sleep)
        NS_TEST_ASSERT_MSG_EQ(ueRxObs.records.size(),
                              12u,
                              "Exactly 12 awake serving DL bursts must be evaluated across "
                              "EDRX_SLEEP and PSM_SLEEP scenarios");

        // Window 2A checks (pre-sleep interferer across EDRX_SLEEP -> SetPowerSavingState(IDLE))
        NS_TEST_EXPECT_MSG_EQ_TOL(ueRxObs.records[0].combinedSinrDb,
                                  npdcchR2CleanDb,
                                  0.15,
                                  "Pre-sleep clean NPDCCH #1 must achieve +22.71 dB SNR");
        NS_TEST_EXPECT_MSG_EQ_TOL(ueRxObs.records[1].combinedSinrDb,
                                  npdcchR2CleanDb,
                                  0.15,
                                  "Pre-sleep clean NPDCCH #2 must achieve +22.71 dB SNR");
        NS_TEST_EXPECT_MSG_EQ(ueRxObs.records[2].channelType,
                              NbIotChannelType::NPDCCH,
                              "Record 2 must be Window 2A post-wakeup NPDCCH (pre-sleep aborted "
                              "and orphan NPDSCH bursts must be suppressed)");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            ueRxObs.records[2].combinedSinrDb,
            npdcchR4SingleDb,
            0.15,
            "Pre-sleep neighbor interferer must survive EDRX_SLEEP and degrade post-PTW NPDCCH "
            "to +5.38 dB");
        NS_TEST_EXPECT_MSG_EQ(ueRxObs.records[3].channelType,
                              NbIotChannelType::NPDSCH,
                              "Record 3 must be Window 2A post-wakeup NPDSCH");
        NS_TEST_EXPECT_MSG_EQ(ueRxObs.records[3].success,
                              false,
                              "Preserved pre-sleep neighbor interferer must fail MCS 13 NPDSCH");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            ueRxObs.records[3].combinedSinrDb,
            singleInterfSinrDb,
            0.15,
            "Window 2A post-wakeup NPDSCH must measure -0.04 dB SINR");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            ueRxObs.records[4].combinedSinrDb,
            npdcchR2CleanDb,
            0.15,
            "Pre-sleep neighbor interferer must expire cleanly before t=75 ms");

        // Window 2B checks (in-sleep interferer across EDRX_SLEEP -> WakeUp, 50% overlap)
        NS_TEST_EXPECT_MSG_EQ(ueRxObs.records[5].channelType,
                              NbIotChannelType::NPDCCH,
                              "Record 5 must be Window 2B post-WakeUp NPDCCH");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            ueRxObs.records[5].combinedSinrDb,
            npdcchR4SingleDb,
            0.15,
            "Neighbor interferer arriving during EDRX_SLEEP must degrade post-WakeUp NPDCCH");
        NS_TEST_EXPECT_MSG_EQ(ueRxObs.records[6].channelType,
                              NbIotChannelType::NPDSCH,
                              "Record 6 must be Window 2B post-WakeUp NPDSCH");
        NS_TEST_EXPECT_MSG_EQ(ueRxObs.records[6].success,
                              false,
                              "50% overlap from in-EDRX_SLEEP interferer must fail MCS 13 NPDSCH");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            ueRxObs.records[6].combinedSinrDb,
            halfInterfSinrDb,
            0.15,
            "In-EDRX_SLEEP interferer ending mid-burst must yield exact 50% time-weighted SINR "
            "(+2.92 dB)");

        // Window 2C checks (dual pre-sleep + in-sleep interferers across PSM_SLEEP -> WakeUp)
        NS_TEST_EXPECT_MSG_EQ(ueRxObs.records[7].channelType,
                              NbIotChannelType::NPDCCH,
                              "Record 7 must be Window 2C post-PSM NPDCCH");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            ueRxObs.records[7].combinedSinrDb,
            npdcchR8DualDb,
            0.15,
            "Both pre-PSM (cell 2) and in-PSM (cell 3) interferers must sum on post-PSM NPDCCH "
            "(+5.10 dB)");
        NS_TEST_EXPECT_MSG_EQ(ueRxObs.records[8].channelType,
                              NbIotChannelType::NPDSCH,
                              "Record 8 must be Window 2C post-PSM NPDSCH");
        NS_TEST_EXPECT_MSG_EQ(ueRxObs.records[8].success,
                              false,
                              "Dual preserved PSM interferers must fail MCS 13 NPDSCH");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            ueRxObs.records[8].combinedSinrDb,
            dualInterfSinrDb,
            0.15,
            "Both pre-PSM cell 2 and in-PSM cell 3 interferers must sum to -3.03 dB SINR");

        // Window 2D checks (chained PSM_SLEEP -> WakeUp -> NPRACH TX -> SWITCHING -> IDLE)
        NS_TEST_EXPECT_MSG_EQ(ueRxObs.records[9].channelType,
                              NbIotChannelType::NPDCCH,
                              "Record 9 must be Window 2D post-chain NPDCCH");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            ueRxObs.records[9].combinedSinrDb,
            npdcchR4SingleDb,
            0.15,
            "In-PSM interferer must survive chained PSM -> NPRACH TX -> SWITCHING -> IDLE");
        NS_TEST_EXPECT_MSG_EQ(ueRxObs.records[10].channelType,
                              NbIotChannelType::NPDSCH,
                              "Record 10 must be Window 2D post-chain NPDSCH");
        NS_TEST_EXPECT_MSG_EQ(ueRxObs.records[10].success,
                              false,
                              "Chained-transition preserved interferer must fail MCS 13 NPDSCH");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            ueRxObs.records[10].combinedSinrDb,
            singleInterfSinrDb,
            0.15,
            "Window 2D post-chain NPDSCH must measure -0.04 dB SINR");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            ueRxObs.records[11].combinedSinrDb,
            npdcchR2CleanDb,
            0.15,
            "Chained-transition interferer must expire cleanly before t=370 ms");

        // Callback & HARQ isolation checks
        NS_TEST_EXPECT_MSG_EQ(dciObs.events.size(),
                              8u,
                              "Only the 8 awake serving NPDCCH bursts may deliver DCI callbacks");
        NS_TEST_EXPECT_MSG_EQ(npdschObs.totalCount,
                              4u,
                              "Aborted pre-sleep and orphan post-sleep NPDSCH must not invoke "
                              "NpdschRxCallback");
        NS_TEST_EXPECT_MSG_EQ(npdschObs.successCount,
                              0u,
                              "All 4 interfered post-sleep MCS 13 NPDSCH bursts must fail");
        NS_TEST_EXPECT_MSG_EQ(harqSpy.updateCount,
                              4u,
                              "Aborted pre-sleep and orphan post-sleep NPDSCH must not mutate DL "
                              "HARQ soft buffer");
    }

    /**
     * @brief Verify NTN multi-beam spot-beam roll-off (3GPP TR 36.763 Sec. 6.1) remains intact
     * on preserved neighbor-beam DL interferers across both HD-FDD TX (100% overlap) and
     * EDRX_SLEEP (50% time-weighted overlap).
     */
    void VerifyNtnSpotBeamRolloffPreservedAcrossHdFddAndSleep()
    {
        PhyRxTraceObserver ueRxObs;
        NtnTestCleanupGuard cleanup;

        constexpr double dlFreqHz = 2170.0e6;
        constexpr double ulFreqHz = 1980.0e6;
        constexpr double enbTxPowerDbm = 30.0;
        constexpr double interfererPreBeamBoostDb = 12.0;
        constexpr double ueTxPowerDbm = 23.0;
        constexpr double ueNfDb = 7.0;
        constexpr double targetSnrDb = 25.0;
        constexpr uint16_t ue1Rnti = 1001;

        const double dlNoise180kDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + ueNfDb +
                                      10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double dlLossDb = enbTxPowerDbm - (dlNoise180kDbm + targetSnrDb);

        auto satNode = CreateObject<Node>();
        auto ue1Node = CreateObject<Node>();
        auto beam2RefNode = CreateObject<Node>();

        auto satMob = NbIotHelper::InstallLeoSatelliteMobility(satNode, 600.0, 53.0, 0.0, 0.0);
        auto ue1Mob = NbIotHelper::InstallGroundGeocentricMobility(ue1Node, 0.0, 0.0, 0.0);
        auto beam2RefMob =
            NbIotHelper::InstallGroundGeocentricMobility(beam2RefNode, 0.0, 1.0, 0.0);

        auto makeNtn = [&](Ptr<MobilityModel> beamCenterMob) {
            auto ntn = CreateObject<NbIotNtnModel>();
            ntn->SetPayloadMode(NbIotNtnPayloadMode::NTN_REGENERATIVE);
            ntn->SetOrbitType(NbIotNtnOrbitType::LEO);
            ntn->SetSatelliteMobility(satMob);
            ntn->SetCarrierFrequencyHz(dlFreqHz);
            ntn->SetMinElevationDeg(10.0);
            ntn->SetGnssPreCompensationEnabled(true);
            ntn->SetAttribute("GnssPositionErrorStdM", DoubleValue(0.0));
            ntn->SetAttribute("OscillatorDriftPpm", DoubleValue(0.0));
            ntn->SetAttribute("DlAfcTrackingPeriod", TimeValue(Seconds(0)));
            ntn->SetAttribute("Beam3dBWidthDeg", DoubleValue(10.0));
            auto geo = DynamicCast<GeocentricConstantPositionMobilityModel>(beamCenterMob);
            NS_ASSERT(geo);
            ntn->SetBeamCenterEcef(geo->GetGeocentricPosition());
            return ntn;
        };

        auto ntn1 = makeNtn(ue1Mob);
        auto ntn2 = makeNtn(beam2RefMob);

        auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
        auto dlDelay = CreateObject<ConstantSpeedPropagationDelayModel>();
        auto dlLoss = CreateObject<MatrixPropagationLossModel>();
        dlLoss->SetLoss(satMob, ue1Mob, dlLossDb, true);
        dlChannel->SetPropagationDelayModel(dlDelay);
        dlChannel->AddPropagationLossModel(dlLoss);

        auto ulChannel = CreateObject<MultiModelSpectrumChannel>();
        auto ulDelay = CreateObject<ConstantSpeedPropagationDelayModel>();
        auto ulLoss = CreateObject<MatrixPropagationLossModel>();
        ulLoss->SetDefaultLoss(150.0);
        ulChannel->SetPropagationDelayModel(ulDelay);
        ulChannel->AddPropagationLossModel(ulLoss);

        auto enb1Phy = CreateObject<NbIotEnbPhy>();
        enb1Phy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
        enb1Phy->SetCellId(1);
        enb1Phy->SetDlCenterFrequencyHz(dlFreqHz);
        enb1Phy->SetUlCenterFrequencyHz(ulFreqHz);
        enb1Phy->SetTxPowerDbm(enbTxPowerDbm);
        enb1Phy->SetMobility(satMob);
        enb1Phy->SetNtnModel(ntn1);
        enb1Phy->SetTxChannel(dlChannel);
        enb1Phy->SetChannel(ulChannel);

        auto enb2Phy = CreateObject<NbIotEnbPhy>();
        enb2Phy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
        enb2Phy->SetCellId(2);
        enb2Phy->SetDlCenterFrequencyHz(dlFreqHz);
        enb2Phy->SetTxPowerDbm(enbTxPowerDbm + interfererPreBeamBoostDb);
        enb2Phy->SetMobility(satMob);
        enb2Phy->SetNtnModel(ntn2);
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
        ue1Phy->SetNtnModel(ntn1);
        ue1Phy->SetChannel(dlChannel);
        ue1Phy->SetTxChannel(ulChannel);
        ue1Phy->GetErrorModel()->AssignStreams(712);
        ue1Phy->TraceConnectWithoutContext("RxTrace",
                                           MakeCallback(&PhyRxTraceObserver::OnRx, &ueRxObs));

        cleanup.Track(enb1Phy);
        cleanup.Track(enb2Phy);
        cleanup.Track(ue1Phy);
        cleanup.Track(ntn1);
        cleanup.Track(ntn2);
        cleanup.Track(dlChannel);
        cleanup.Track(ulChannel);

        ue1Phy->StartOperation();

        const NbIotDci ul8msDci = MakeUlF1Dci(ue1Rnti, 6);
        const NbIotDci dlDciTx = MakeDlDci(ue1Rnti, 13, 7, 1, 0, true);
        const NbIotDci dlDciSleep = MakeDlDci(ue1Rnti, 13, 7, 1, 1, true);
        const NbIotDci beam2InterfDci = MakeDlDci(2001, 0, 7, 4, 0, true); // 40 ms

        bool ntnTxStarted = false;
        double rolloffAt50ms = 0.0;
        double rolloffAt140ms = 0.0;

        // NTN-3A: Neighbor Beam 2 40 ms burst transmitted at t=22 ms arrives at UE1 at ~24.0 ms
        // squarely inside UE1 HD-FDD TX [20, 28] ms, then overlaps Beam 1 NPDSCH [44.0, 54.0] ms
        // by 100% with Beam 2 parabolic roll-off (~ -13.25 dB).
        Simulator::Schedule(MilliSeconds(20), [&]() {
            ntnTxStarted = ue1Phy->SendNpuschF1(ul8msDci, Create<Packet>(16));
        });
        Simulator::Schedule(MilliSeconds(22),
                            &NbIotEnbPhy::SendNpdsch,
                            enb2Phy,
                            beam2InterfDci,
                            nullptr);
        Simulator::Schedule(MilliSeconds(30),
                            &NbIotEnbPhy::SendNpdcch,
                            enb1Phy,
                            dlDciTx,
                            static_cast<uint16_t>(8));
        Simulator::Schedule(MilliSeconds(42),
                            &NbIotEnbPhy::SendNpdsch,
                            enb1Phy,
                            dlDciTx,
                            Create<Packet>(32));
        Simulator::Schedule(MilliSeconds(50),
                            [&]() { rolloffAt50ms = ntn2->ComputeBeamRolloffDb(ue1Mob); });

        // NTN-3B: Neighbor Beam 2 40 ms burst arrives at UE1 at ~102.0 ms BEFORE EDRX_SLEEP
        // [106, 116] ms, survives EDRX_SLEEP -> WakeUp(), and overlaps Beam 1 NPDSCH
        // [137.0, 147.0] ms by exactly 50% (ending at ~142.0 ms) with Beam 2 roll-off intact.
        Simulator::Schedule(MilliSeconds(100),
                            &NbIotEnbPhy::SendNpdsch,
                            enb2Phy,
                            beam2InterfDci,
                            nullptr);
        Simulator::Schedule(MilliSeconds(106),
                            &NbIotUePhy::SetPowerSavingState,
                            ue1Phy,
                            NbIotPhyState::EDRX_SLEEP);
        Simulator::Schedule(MilliSeconds(116), &NbIotUePhy::WakeUp, ue1Phy);
        Simulator::Schedule(MilliSeconds(120),
                            &NbIotEnbPhy::SendNpdcch,
                            enb1Phy,
                            dlDciSleep,
                            static_cast<uint16_t>(8));
        Simulator::Schedule(MilliSeconds(135),
                            &NbIotEnbPhy::SendNpdsch,
                            enb1Phy,
                            dlDciSleep,
                            Create<Packet>(32));
        Simulator::Schedule(MilliSeconds(140),
                            [&]() { rolloffAt140ms = ntn2->ComputeBeamRolloffDb(ue1Mob); });

        Simulator::Stop(MilliSeconds(165));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_EQ(ntnTxStarted, true, "NTN UE1 HD-FDD UL TX must start cleanly");
        NS_TEST_ASSERT_MSG_LT(rolloffAt50ms,
                              -10.0,
                              "UE1 must lie in Beam 2 parabolic roll-off zone at t=50 ms");
        NS_TEST_ASSERT_MSG_GT(rolloffAt50ms,
                              -16.0,
                              "Beam 2 roll-off at t=50 ms must remain above -16 dB");

        std::vector<PhyRxRecord> dlNpdsch;
        for (const auto& rec : ueRxObs.records)
        {
            if (rec.rnti == ue1Rnti && rec.channelType == NbIotChannelType::NPDSCH)
            {
                dlNpdsch.push_back(rec);
            }
        }
        NS_TEST_ASSERT_MSG_EQ(dlNpdsch.size(),
                              2u,
                              "UE1 must trace both NTN Beam 1 NPDSCH bursts across TX and sleep");

        const double expectedTxSinrDb = NbIotSpec::LinearToDb(
            1.0 / (NbIotSpec::DbToLinear(interfererPreBeamBoostDb + rolloffAt50ms) +
                   NbIotSpec::DbToLinear(-targetSnrDb)));
        const double expectedSleep50PctSinrDb = NbIotSpec::LinearToDb(
            1.0 / (0.5 * NbIotSpec::DbToLinear(interfererPreBeamBoostDb + rolloffAt140ms) +
                   NbIotSpec::DbToLinear(-targetSnrDb)));

        NS_TEST_EXPECT_MSG_EQ_TOL(
            dlNpdsch[0].combinedSinrDb,
            expectedTxSinrDb,
            0.20,
            "Preserved in-TX NTN Beam 2 interferer must apply exact parabolic beam roll-off "
            "(~+1.2 dB, neither dropped +25 dB nor unattenuated -12 dB)");
        NS_TEST_EXPECT_MSG_EQ(dlNpdsch[0].success,
                              false,
                              "Preserved in-TX NTN Beam 2 interferer must fail MCS 13 NPDSCH");

        NS_TEST_EXPECT_MSG_EQ_TOL(
            dlNpdsch[1].combinedSinrDb,
            expectedSleep50PctSinrDb,
            0.20,
            "Preserved pre-EDRX_SLEEP NTN Beam 2 interferer must apply exact 50% time-weighting "
            "and parabolic beam roll-off (~+4.2 dB)");
        NS_TEST_EXPECT_MSG_EQ(
            dlNpdsch[1].success,
            false,
            "Preserved pre-EDRX_SLEEP NTN Beam 2 interferer must fail MCS 13 NPDSCH");
    }

    void DoRun() override
    {
        VerifyInterfererPreservedAcrossHdFddTxAndSwitching();
        VerifyInterfererPreservedAcrossEdrxAndPsmSleep();
        VerifyNtnSpotBeamRolloffPreservedAcrossHdFddAndSleep();
    }
};

/**
 * @ingroup nb-iot-tests
 * @brief Verify Transparent NTN receding-pass feeder-delay drift never splits reserved
 * [NPDCCH, k0, NPDSCH] DL slots past the 3GPP TS 36.213 Sec. 16.4.1 k0 timing window across
 * LEO/MEO DL-SCH data (CE0 and CE2), RAR, Msg4, Paging, and cascading back-to-back MAC DL bursts.
 */
class NbIotNtnTransparentFeederDriftDlSlotTestCase : public TestCase
{
  public:
    NbIotNtnTransparentFeederDriftDlSlotTestCase()
        : TestCase("NB-IoT NTN Transparent receding-pass feeder-delay drift DL k0 slot integrity")
    {
    }

  private:
    /**
     * @brief Captured over-the-air DL burst with DCI metadata for NPDCCH/NPDSCH k0 pairing checks.
     */
    struct DlDciAirBurst
    {
        Time txStart{Seconds(0)};                               ///< Air TX start time
        Time txEnd{Seconds(0)};                                 ///< Air TX end time
        Time duration{Seconds(0)};                              ///< Burst duration
        uint16_t cellId{0};                                     ///< Source cell ID
        uint16_t rnti{0};                                       ///< Target or broadcast RNTI
        NbIotChannelType channelType{NbIotChannelType::NPDSCH}; ///< Physical channel type
        NbIotDci dci{};                                         ///< Carried or associated DCI
        bool sib31Valid{false};                                 ///< True if SIB31-NB broadcast
    };

    /**
     * @brief Passive DL SpectrumChannel observer recording NPDCCH/NPDSCH air slots and optional
     * one-shot SendBroadcastBeacon() triggers on RAR or Msg4 NPDCCH transmission.
     */
    struct DlPairAirObserver
    {
        std::vector<DlDciAirBurst> bursts;    ///< Chronological transmitted DL bursts
        NbIotEnbPhy* beaconTarget{nullptr};   ///< Non-owning eNB PHY pointer for one-shot trigger
        bool triggerOnFirstRarNpdcch{false};  ///< Trigger SendBroadcastBeacon() on first RAR DCI
        bool triggerOnFirstMsg4Npdcch{false}; ///< Trigger SendBroadcastBeacon() on first Msg4 DCI
        bool rarBeaconTriggered{false};       ///< True after RAR broadcast trigger fired
        bool msg4BeaconTriggered{false};      ///< True after Msg4 broadcast trigger fired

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
                              nb->dci,
                              nb->sib31.valid});

            if (beaconTarget && nb->channelType == NbIotChannelType::NPDCCH)
            {
                if (triggerOnFirstRarNpdcch && !rarBeaconTriggered && nb->dci.isRar)
                {
                    rarBeaconTriggered = true;
                    Simulator::Schedule(MicroSeconds(1),
                                        &NbIotEnbPhy::SendBroadcastBeacon,
                                        Ptr<NbIotEnbPhy>(beaconTarget));
                }
                if (triggerOnFirstMsg4Npdcch && !msg4BeaconTriggered && nb->dci.isMsg4)
                {
                    msg4BeaconTriggered = true;
                    Simulator::Schedule(MicroSeconds(1),
                                        &NbIotEnbPhy::SendBroadcastBeacon,
                                        Ptr<NbIotEnbPhy>(beaconTarget));
                }
            }
        }

        /**
         * @brief Count pairwise temporal overlaps among DL bursts emitted by cellId.
         *
         * @param cellId Serving cell ID to inspect.
         * @return Number of overlapping burst pairs from cellId.
         */
        uint32_t CountSameCellOverlaps(uint16_t cellId) const
        {
            std::vector<DlDciAirBurst> cellBursts;
            for (const auto& b : bursts)
            {
                if (b.cellId == cellId)
                {
                    cellBursts.push_back(b);
                }
            }
            std::sort(cellBursts.begin(),
                      cellBursts.end(),
                      [](const DlDciAirBurst& a, const DlDciAirBurst& b) {
                          if (a.txStart != b.txStart)
                          {
                              return a.txStart < b.txStart;
                          }
                          return a.txEnd < b.txEnd;
                      });

            uint32_t overlaps = 0;
            for (size_t i = 1; i < cellBursts.size(); ++i)
            {
                if (cellBursts[i].txStart < cellBursts[i - 1].txEnd)
                {
                    overlaps++;
                }
            }
            return overlaps;
        }
    };

    /**
     * @brief Passive observer counting reassembled UL SDUs delivered by NbIotEnbMac.
     */
    struct UlSduRxCounter
    {
        uint32_t rxPackets{0}; ///< Reassembled UL SDU count
        uint32_t rxBytes{0};   ///< Cumulative reassembled UL SDU bytes

        /**
         * @brief Record a reassembled UL SDU delivered by NbIotEnbMac.
         *
         * @param imsi Source UE IMSI.
         * @param rnti Source UE C-RNTI.
         * @param pkt Reassembled UL SDU packet.
         */
        void OnUlSdu(uint64_t /* imsi */, uint16_t /* rnti */, Ptr<Packet> pkt)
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
     * @brief Find the first NPDCCH + paired NPDSCH burst sequence matching the requested identity.
     *
     * @param bursts Chronological transmitted DL bursts.
     * @param minTime Minimum txStart timestamp to search from.
     * @param rnti Target RNTI (0 for Paging DCI_N2; ignored when ignoreRnti is true).
     * @param ignoreRnti True to match any RNTI.
     * @param wantFormat Expected DCI format (DCI_N1 or DCI_N2).
     * @param wantRar Expected isRar flag.
     * @param wantMsg4 Expected isMsg4 flag.
     * @param outPdcch Output matched NPDCCH burst.
     * @param outPdsch Output matched NPDSCH burst.
     * @return True if both NPDCCH and paired NPDSCH were found.
     */
    static bool FindFirstDlPair(const std::vector<DlDciAirBurst>& bursts,
                                Time minTime,
                                uint16_t rnti,
                                bool ignoreRnti,
                                NbIotDciFormat wantFormat,
                                bool wantRar,
                                bool wantMsg4,
                                DlDciAirBurst& outPdcch,
                                DlDciAirBurst& outPdsch)
    {
        for (size_t i = 0; i < bursts.size(); ++i)
        {
            const auto& c = bursts[i];
            if (c.txStart < minTime || c.channelType != NbIotChannelType::NPDCCH)
            {
                continue;
            }
            if (c.dci.format != wantFormat || c.dci.isRar != wantRar || c.dci.isMsg4 != wantMsg4)
            {
                continue;
            }
            if (!ignoreRnti && c.rnti != rnti)
            {
                continue;
            }
            outPdcch = c;
            for (size_t j = i + 1; j < bursts.size(); ++j)
            {
                const auto& d = bursts[j];
                if (d.channelType != NbIotChannelType::NPDSCH || d.sib31Valid)
                {
                    continue;
                }
                if (d.cellId != c.cellId || d.rnti != c.rnti || d.dci.format != c.dci.format ||
                    d.dci.isRar != c.dci.isRar || d.dci.isMsg4 != c.dci.isMsg4)
                {
                    continue;
                }
                if (c.dci.format == NbIotDciFormat::DCI_N1 && !c.dci.isRar && !c.dci.isMsg4)
                {
                    if (d.dci.harqProcessId != c.dci.harqProcessId || d.dci.ndi != c.dci.ndi)
                    {
                        continue;
                    }
                }
                if (c.dci.isRar && d.dci.preambleId != c.dci.preambleId)
                {
                    continue;
                }
                outPdsch = d;
                return true;
            }
            return false;
        }
        return false;
    }

    /**
     * @brief Count broadcast NPBCH and SIB31-NB NPDSCH bursts starting at or after minTime.
     *
     * @param bursts Chronological transmitted DL bursts.
     * @param minTime Minimum txStart timestamp.
     * @param outNpbchCount Output count of NPBCH bursts.
     * @param outSib31Count Output count of SIB31-NB NPDSCH bursts.
     */
    static void CountBroadcastsSince(const std::vector<DlDciAirBurst>& bursts,
                                     Time minTime,
                                     uint32_t& outNpbchCount,
                                     uint32_t& outSib31Count)
    {
        outNpbchCount = 0;
        outSib31Count = 0;
        for (const auto& b : bursts)
        {
            if (b.txStart < minTime)
            {
                continue;
            }
            if (b.channelType == NbIotChannelType::NPBCH)
            {
                outNpbchCount++;
            }
            else if (b.channelType == NbIotChannelType::NPDSCH && b.sib31Valid)
            {
                outSib31Count++;
            }
        }
    }

    /**
     * @brief Run a single-UE Transparent NTN receding-pass DL-SCH data test where periodic
     * SendBroadcastBeacon()/SendSib31() fires between ReserveDlSlot (t0) and SendNpdsch (t2).
     *
     * @param orbitType NTN orbit class (LEO or MEO).
     * @param altitudeKm Satellite circular orbit altitude in km.
     * @param argOfLatDeg Initial satellite argument of latitude in degrees (receding from GW).
     * @param ueLatDeg UE geographic latitude in degrees.
     * @param ueLonDeg UE geographic longitude in degrees.
     * @param ceLevel Forced UE coverage enhancement level (CE0 or CE2).
     * @param harqFeedbackDisabled Rel-17 harq-FeedbackDisabled flag.
     * @param ulTriggerTime Time to enqueue initial UL SDU to connect UE.
     * @param ulTriggerBytes Initial UL SDU payload size in bytes.
     * @param dlEnqueueTime Time to enqueue DL SDU so periodic beacon fires in (t0, t2).
     * @param dlPayloadBytes DL SDU payload size in bytes.
     * @param stopTime Simulation stop timestamp.
     * @param seedBase Base RNG stream seed.
     * @param label Human-readable scenario label for assertion messages.
     */
    void RunRecedingDlDataScenario(NbIotNtnOrbitType orbitType,
                                   double altitudeKm,
                                   double argOfLatDeg,
                                   double ueLatDeg,
                                   double ueLonDeg,
                                   NbIotCoverageLevel ceLevel,
                                   bool harqFeedbackDisabled,
                                   Time ulTriggerTime,
                                   uint32_t ulTriggerBytes,
                                   Time dlEnqueueTime,
                                   uint32_t dlPayloadBytes,
                                   Time stopTime,
                                   int64_t seedBase,
                                   const std::string& label)
    {
        DlPairAirObserver airObs;
        PhyRxTraceObserver ueRxObs;
        DlSduRxObserver dlSduObs;
        UlSduRxCounter ulSduObs;
        NtnTestCleanupGuard cleanup;

        constexpr uint64_t ueImsi = 1;
        constexpr double dlFreqHz = 2170.0e6;
        constexpr double ulFreqHz = 1980.0e6;
        constexpr double enbTxDbm = 43.0;
        constexpr double ueTxDbm = 23.0;
        constexpr double ueNfDb = 7.0;
        constexpr double enbNfDb = 5.0;
        const double dlNoiseDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + ueNfDb +
                                  10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double ulNoiseDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + enbNfDb +
                                  10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double dlLossDb = enbTxDbm - (dlNoiseDbm + 20.0);
        const double ulLossDb = ueTxDbm - (ulNoiseDbm + 20.0);

        auto satNode = CreateObject<Node>();
        auto gwNode = CreateObject<Node>();
        auto ueNode = CreateObject<Node>();
        auto satMob =
            NbIotHelper::InstallLeoSatelliteMobility(satNode, altitudeKm, 53.0, 0.0, argOfLatDeg);
        auto gwMob = NbIotHelper::InstallGroundGeocentricMobility(gwNode, 0.0, 0.0, 0.0);
        auto ueMob = NbIotHelper::InstallGroundGeocentricMobility(ueNode, ueLatDeg, ueLonDeg, 0.0);

        auto ntnModel = CreateObject<NbIotNtnModel>();
        ntnModel->SetPayloadMode(NbIotNtnPayloadMode::NTN_TRANSPARENT);
        ntnModel->SetOrbitType(orbitType);
        ntnModel->SetSatelliteMobility(satMob);
        ntnModel->SetGatewayMobility(gwMob);
        ntnModel->SetCarrierFrequencyHz(ulFreqHz);
        ntnModel->SetMinElevationDeg(10.0);
        ntnModel->SetGnssPreCompensationEnabled(true);
        ntnModel->SetAttribute("GnssPositionErrorStdM", DoubleValue(0.0));
        ntnModel->SetAttribute("OscillatorDriftPpm", DoubleValue(0.0));
        ntnModel->SetAttribute("DlAfcTrackingPeriod", TimeValue(Seconds(0)));
        ntnModel->SetAttribute("UlSyncValidityDuration", TimeValue(Seconds(30.0)));
        ntnModel->AssignStreams(seedBase);

        auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
        auto ulChannel = CreateObject<MultiModelSpectrumChannel>();
        auto delayModel = CreateObject<ConstantSpeedPropagationDelayModel>();
        auto dlLoss = CreateObject<MatrixPropagationLossModel>();
        auto ulLoss = CreateObject<MatrixPropagationLossModel>();
        dlLoss->SetDefaultLoss(dlLossDb);
        ulLoss->SetDefaultLoss(ulLossDb);
        dlChannel->SetPropagationDelayModel(delayModel);
        dlChannel->AddPropagationLossModel(dlLoss);
        ulChannel->SetPropagationDelayModel(delayModel);
        ulChannel->AddPropagationLossModel(ulLoss);

        auto enbPhy = CreateObject<NbIotEnbPhy>();
        enbPhy->SetAttribute("BeaconPeriod", TimeValue(MilliSeconds(640)));
        enbPhy->SetAttribute("Sib31Repetitions", UintegerValue(2));
        enbPhy->SetCellId(1);
        enbPhy->SetDlCenterFrequencyHz(dlFreqHz);
        enbPhy->SetUlCenterFrequencyHz(ulFreqHz);
        enbPhy->SetTxPowerDbm(enbTxDbm);
        enbPhy->SetNoiseFigureDb(enbNfDb);
        enbPhy->SetMobility(gwMob);
        enbPhy->SetNtnModel(ntnModel);
        enbPhy->SetTxChannel(dlChannel);
        enbPhy->SetChannel(ulChannel);
        enbPhy->GetErrorModel()->AssignStreams(seedBase + 1);

        const auto ceConfigs = NbIotSpec::GetDefaultNtnCeConfigs(orbitType);
        auto enbMac = CreateObject<NbIotEnbMac>();
        enbMac->SetCeConfigs(ceConfigs);
        enbMac->SetNumHarqProcesses(2);
        enbMac->SetMaxHarqRetx(3);
        enbMac->SetHarqFeedbackDisabled(harqFeedbackDisabled);
        enbMac->SetAttribute("UeInactivityTimer", TimeValue(Seconds(30.0)));
        enbMac->SetPhy(enbPhy);
        enbMac->SetUlSduRxCallback(MakeCallback(&UlSduRxCounter::OnUlSdu, &ulSduObs));

        auto uePhy = CreateObject<NbIotUePhy>();
        uePhy->SetCellId(1);
        uePhy->SetImsi(ueImsi);
        uePhy->SetDlCenterFrequencyHz(dlFreqHz);
        uePhy->SetUlCenterFrequencyHz(ulFreqHz);
        uePhy->SetTxPowerDbm(ueTxDbm);
        uePhy->SetNoiseFigureDb(ueNfDb);
        uePhy->SetMobility(ueMob);
        uePhy->SetNtnModel(ntnModel);
        uePhy->SetChannel(dlChannel);
        uePhy->SetTxChannel(ulChannel);
        uePhy->GetErrorModel()->AssignStreams(seedBase + 2);

        auto ueRrc = CreateObject<NbIotUeRrc>();
        ueRrc->SetAttribute("InactivityTimer", TimeValue(Seconds(30.0)));
        ueRrc->SetPhy(uePhy);

        auto ueMac = CreateObject<NbIotUeMac>();
        ueMac->SetImsi(ueImsi);
        ueMac->SetCeConfigs(ceConfigs);
        ueMac->SetForcedCeLevel(ceLevel);
        ueMac->SetPhy(uePhy);
        ueMac->SetRrc(ueRrc);
        ueMac->AssignStreams(seedBase + 3);
        ueMac->SetDlSduRxCallback(MakeCallback(&DlSduRxObserver::OnDlSdu, &dlSduObs));

        cleanup.Track(enbMac);
        cleanup.Track(enbPhy);
        cleanup.Track(ueMac);
        cleanup.Track(ueRrc);
        cleanup.Track(uePhy);
        cleanup.Track(ntnModel);
        cleanup.Track(dlChannel);
        cleanup.Track(ulChannel);
        cleanup.Track(satMob);
        cleanup.Track(gwMob);
        cleanup.Track(ueMob);

        dlChannel->TraceConnectWithoutContext("TxSigParams",
                                              MakeCallback(&DlPairAirObserver::OnTx, &airObs));
        uePhy->TraceConnectWithoutContext("RxTrace",
                                          MakeCallback(&PhyRxTraceObserver::OnRx, &ueRxObs));

        uePhy->StartOperation();
        enbPhy->StartOperation();

        const Time feederStart = ntnModel->ComputeFeederOneWayDelay();
        Time feederAtDlEnqueue = Seconds(0);
        Time feederAfterDl = Seconds(0);
        uint32_t ueDecodedNpdschBeforeDl = 0;

        Simulator::Schedule(ulTriggerTime,
                            &NbIotUeMac::EnqueueUlSdu,
                            ueMac,
                            Create<Packet>(ulTriggerBytes));
        Simulator::Schedule(dlEnqueueTime, [&]() {
            feederAtDlEnqueue = ntnModel->ComputeFeederOneWayDelay();
            const uint16_t rntiNow = ueMac->GetRnti();
            for (const auto& rec : ueRxObs.records)
            {
                if (rec.rnti == rntiNow && rec.channelType == NbIotChannelType::NPDSCH &&
                    rec.success)
                {
                    ueDecodedNpdschBeforeDl++;
                }
            }
            enbMac->EnqueueDlSdu(ueImsi, Create<Packet>(dlPayloadBytes));
        });
        Simulator::Schedule(dlEnqueueTime + MilliSeconds(25),
                            [&]() { feederAfterDl = ntnModel->ComputeFeederOneWayDelay(); });

        Simulator::Stop(stopTime);
        Simulator::Run();

        const uint16_t ueRnti = ueMac->GetRnti();
        const NbIotHarqStats dlStats = enbMac->GetAggregateDlHarqStats();

        NS_TEST_ASSERT_MSG_GT(feederAfterDl,
                              feederAtDlEnqueue,
                              label << ": receding pass must have strictly increasing feeder "
                                       "delay across the DL scheduling window");
        NS_TEST_ASSERT_MSG_GT(feederAtDlEnqueue,
                              feederStart,
                              label << ": satellite must be receding from gateway");
        if (orbitType == NbIotNtnOrbitType::MEO)
        {
            NS_TEST_ASSERT_MSG_GT(feederStart,
                                  MilliSeconds(25),
                                  label << ": MEO feeder one-way delay must exceed 25 ms");
        }
        NS_TEST_ASSERT_MSG_EQ(ueMac->IsConnected(),
                              true,
                              label << ": UE must connect before DL SDU test window");
        NS_TEST_ASSERT_MSG_EQ(ulSduObs.rxPackets,
                              1u,
                              label << ": initial UL SDU must deliver before DL test window");

        NS_TEST_EXPECT_MSG_EQ(airObs.CountSameCellOverlaps(1),
                              0u,
                              label << ": serving cell DL bursts must have zero temporal overlap");

        uint32_t npbchInWindow = 0;
        uint32_t sib31InWindow = 0;
        CountBroadcastsSince(airObs.bursts, dlEnqueueTime, npbchInWindow, sib31InWindow);
        NS_TEST_EXPECT_MSG_GT_OR_EQ(npbchInWindow,
                                    1u,
                                    label << ": periodic NPBCH must still transmit on air");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(sib31InWindow,
                                    1u,
                                    label << ": periodic SIB31-NB must still transmit on air");

        DlDciAirBurst dlPdcch;
        DlDciAirBurst dlPdsch;
        const bool foundPair = FindFirstDlPair(airObs.bursts,
                                               dlEnqueueTime,
                                               ueRnti,
                                               false,
                                               NbIotDciFormat::DCI_N1,
                                               false,
                                               false,
                                               dlPdcch,
                                               dlPdsch);
        NS_TEST_ASSERT_MSG_EQ(foundPair,
                              true,
                              label << ": unicast DL NPDCCH and NPDSCH pair must transmit on air");
        if (foundPair)
        {
            const uint32_t k0Ms = std::max<uint32_t>(4u, dlPdcch.dci.schedulingDelayMs);
            const Time airGap = dlPdsch.txStart - dlPdcch.txEnd;
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                airGap,
                MilliSeconds(k0Ms) - MicroSeconds(500),
                label << ": NPDSCH must not start earlier than k0 lower bound");
            NS_TEST_EXPECT_MSG_LT_OR_EQ(
                airGap,
                MilliSeconds(k0Ms) + MilliSeconds(2),
                label << ": feeder-delay drift must not shove NPDSCH past deferred "
                         "NPBCH+SIB31-NB outside the k0 contract");
        }

        uint32_t ueDecodedNpdschTotal = 0;
        for (const auto& rec : ueRxObs.records)
        {
            if (rec.rnti == ueRnti && rec.channelType == NbIotChannelType::NPDSCH && rec.success)
            {
                ueDecodedNpdschTotal++;
            }
        }
        NS_TEST_EXPECT_MSG_EQ(ueDecodedNpdschTotal - ueDecodedNpdschBeforeDl,
                              1u,
                              label << ": UE PHY must authorize and decode the DL-SCH data NPDSCH "
                                       "without silent DTX drop");
        NS_TEST_EXPECT_MSG_EQ(dlSduObs.rxPackets,
                              1u,
                              label << ": high-SNR DL SDU must not suffer silent DTX drop");
        NS_TEST_EXPECT_MSG_EQ(dlSduObs.rxBytes,
                              dlPayloadBytes,
                              label << ": delivered DL SDU byte count must match");
        NS_TEST_EXPECT_MSG_EQ(dlStats.newTxCount,
                              1u,
                              label << ": exactly one DL TB new-TX must occur");
        NS_TEST_EXPECT_MSG_EQ(dlStats.nackCount,
                              0u,
                              label << ": zero DL HARQ timeouts/NACKs may occur on 0% BLER link");
        NS_TEST_EXPECT_MSG_EQ(dlStats.retxCount,
                              0u,
                              label << ": zero spurious DL HARQ retransmissions may occur");
        NS_TEST_EXPECT_MSG_EQ(dlStats.droppedCount,
                              0u,
                              label << ": zero DL TBs may be dropped");
        if (!harqFeedbackDisabled)
        {
            NS_TEST_EXPECT_MSG_EQ(dlStats.ackCount,
                                  1u,
                                  label << ": feedback-enabled DL TB must be ACKed cleanly");
        }
    }

    /**
     * @brief Verify LEO 600 km Transparent receding-pass DL-SCH data bursts survive periodic
     * broadcasts without feeder-delay drift DTX drops in both CE0 (HARQ-enabled) and CE2
     * (feedback-disabled, >140 ms buggy shift).
     */
    void VerifyLeoRecedingDlDataCe0AndCe2NoFeederDriftDrop()
    {
        // Part A: Default LEO CE0 (pdcch=2 ms, k0=4 ms, pdsch=10 ms), periodic beacon at 641 ms
        // fires strictly inside [t0=638 ms, t2=644 ms).
        RunRecedingDlDataScenario(NbIotNtnOrbitType::LEO,
                                  600.0,
                                  3.0,
                                  2.0,
                                  2.0,
                                  NbIotCoverageLevel::CE0,
                                  false,
                                  MilliSeconds(100),
                                  16u,
                                  MilliSeconds(637),
                                  32u,
                                  Seconds(1.2),
                                  9100,
                                  "LEO-CE0-DL-Data");

        // Part B: Default LEO CE2 (pdcch=16 ms, k0=4 ms, pdsch=128 ms), periodic beacon at
        // 3841 ms fires strictly inside [t0=3838 ms, t2=3858 ms) after initial CE2 UL grants drain.
        RunRecedingDlDataScenario(NbIotNtnOrbitType::LEO,
                                  600.0,
                                  3.0,
                                  2.0,
                                  2.0,
                                  NbIotCoverageLevel::CE2,
                                  true,
                                  MilliSeconds(100),
                                  2u,
                                  MilliSeconds(3837),
                                  8u,
                                  Seconds(4.5),
                                  9120,
                                  "LEO-CE2-DL-Data");
    }

    /**
     * @brief Verify MEO 8000 km Transparent receding-pass DL-SCH data burst survives periodic
     * broadcast without feeder-delay drift detaching NPDSCH from NPDCCH.
     */
    void VerifyMeoRecedingDlDataNoFeederDriftDrop()
    {
        // MEO 8000 km at argOfLat=15 deg (sub-satellite ~11.9 N, 9.2 E, receding from GW at 0,0).
        // Periodic beacon at 1281 ms fires strictly inside [t0=1278 ms, t2=1284 ms).
        RunRecedingDlDataScenario(NbIotNtnOrbitType::MEO,
                                  8000.0,
                                  15.0,
                                  12.0,
                                  9.0,
                                  NbIotCoverageLevel::CE0,
                                  false,
                                  MilliSeconds(120),
                                  16u,
                                  MilliSeconds(1277),
                                  32u,
                                  Seconds(2.0),
                                  9140,
                                  "MEO-CE0-DL-Data");
    }

    /**
     * @brief Verify LEO 600 km Transparent receding-pass Paging (DCI_N2), Msg2 RAR, and Msg4
     * Contention Resolution bursts stay paired within k0 when SendBroadcastBeacon()/SendSib31()
     * fires before SendNpdsch.
     */
    void VerifyLeoRecedingControlChannelsRarMsg4AndPagingNoDrop()
    {
        constexpr uint64_t ueImsi = 1;
        constexpr double dlFreqHz = 2170.0e6;
        constexpr double ulFreqHz = 1980.0e6;
        constexpr double enbTxDbm = 43.0;
        constexpr double ueTxDbm = 23.0;
        constexpr double ueNfDb = 7.0;
        constexpr double enbNfDb = 5.0;
        const double dlNoiseDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + ueNfDb +
                                  10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double ulNoiseDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + enbNfDb +
                                  10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double dlLossDb = enbTxDbm - (dlNoiseDbm + 20.0);
        const double ulLossDb = ueTxDbm - (ulNoiseDbm + 20.0);

        // Part A: Paging (DCI_N2, CE1 pdcch=4 ms, k0=4 ms, pdsch=16 ms) with retries disabled
        // and real periodic 640 ms beacon firing at t=641 ms inside [t0=639 ms, t2=647 ms).
        {
            DlPairAirObserver airObs;
            PhyRxTraceObserver ueRxObs;
            DlSduRxObserver dlSduObs;
            NtnTestCleanupGuard cleanup;

            auto satNode = CreateObject<Node>();
            auto gwNode = CreateObject<Node>();
            auto ueNode = CreateObject<Node>();
            auto satMob = NbIotHelper::InstallLeoSatelliteMobility(satNode, 600.0, 53.0, 0.0, 3.0);
            auto gwMob = NbIotHelper::InstallGroundGeocentricMobility(gwNode, 0.0, 0.0, 0.0);
            auto ueMob = NbIotHelper::InstallGroundGeocentricMobility(ueNode, 2.0, 2.0, 0.0);

            auto ntnModel = CreateObject<NbIotNtnModel>();
            ntnModel->SetPayloadMode(NbIotNtnPayloadMode::NTN_TRANSPARENT);
            ntnModel->SetOrbitType(NbIotNtnOrbitType::LEO);
            ntnModel->SetSatelliteMobility(satMob);
            ntnModel->SetGatewayMobility(gwMob);
            ntnModel->SetCarrierFrequencyHz(ulFreqHz);
            ntnModel->SetMinElevationDeg(10.0);
            ntnModel->SetGnssPreCompensationEnabled(true);
            ntnModel->SetAttribute("GnssPositionErrorStdM", DoubleValue(0.0));
            ntnModel->SetAttribute("OscillatorDriftPpm", DoubleValue(0.0));
            ntnModel->SetAttribute("DlAfcTrackingPeriod", TimeValue(Seconds(0)));
            ntnModel->SetAttribute("UlSyncValidityDuration", TimeValue(Seconds(30.0)));
            ntnModel->AssignStreams(9200);

            auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
            auto ulChannel = CreateObject<MultiModelSpectrumChannel>();
            auto delayModel = CreateObject<ConstantSpeedPropagationDelayModel>();
            auto dlLoss = CreateObject<MatrixPropagationLossModel>();
            auto ulLoss = CreateObject<MatrixPropagationLossModel>();
            dlLoss->SetDefaultLoss(dlLossDb);
            ulLoss->SetDefaultLoss(ulLossDb);
            dlChannel->SetPropagationDelayModel(delayModel);
            dlChannel->AddPropagationLossModel(dlLoss);
            ulChannel->SetPropagationDelayModel(delayModel);
            ulChannel->AddPropagationLossModel(ulLoss);

            auto enbPhy = CreateObject<NbIotEnbPhy>();
            enbPhy->SetAttribute("BeaconPeriod", TimeValue(MilliSeconds(640)));
            enbPhy->SetAttribute("Sib31Repetitions", UintegerValue(2));
            enbPhy->SetCellId(1);
            enbPhy->SetDlCenterFrequencyHz(dlFreqHz);
            enbPhy->SetUlCenterFrequencyHz(ulFreqHz);
            enbPhy->SetTxPowerDbm(enbTxDbm);
            enbPhy->SetNoiseFigureDb(enbNfDb);
            enbPhy->SetMobility(gwMob);
            enbPhy->SetNtnModel(ntnModel);
            enbPhy->SetTxChannel(dlChannel);
            enbPhy->SetChannel(ulChannel);
            enbPhy->GetErrorModel()->AssignStreams(9201);

            const auto ceConfigs = NbIotSpec::GetDefaultNtnCeConfigs(NbIotNtnOrbitType::LEO);
            auto enbMac = CreateObject<NbIotEnbMac>();
            enbMac->SetCeConfigs(ceConfigs);
            enbMac->SetAttribute("PagingRetryInterval", TimeValue(Seconds(0)));
            enbMac->SetAttribute("UeInactivityTimer", TimeValue(Seconds(30.0)));
            enbMac->SetPhy(enbPhy);

            auto uePhy = CreateObject<NbIotUePhy>();
            uePhy->SetCellId(1);
            uePhy->SetImsi(ueImsi);
            uePhy->SetDlCenterFrequencyHz(dlFreqHz);
            uePhy->SetUlCenterFrequencyHz(ulFreqHz);
            uePhy->SetTxPowerDbm(ueTxDbm);
            uePhy->SetNoiseFigureDb(ueNfDb);
            uePhy->SetMobility(ueMob);
            uePhy->SetNtnModel(ntnModel);
            uePhy->SetChannel(dlChannel);
            uePhy->SetTxChannel(ulChannel);
            uePhy->GetErrorModel()->AssignStreams(9202);

            auto ueRrc = CreateObject<NbIotUeRrc>();
            ueRrc->SetAttribute("InactivityTimer", TimeValue(Seconds(30.0)));
            ueRrc->SetPhy(uePhy);

            auto ueMac = CreateObject<NbIotUeMac>();
            ueMac->SetImsi(ueImsi);
            ueMac->SetCeConfigs(ceConfigs);
            ueMac->SetForcedCeLevel(NbIotCoverageLevel::CE0);
            ueMac->SetPhy(uePhy);
            ueMac->SetRrc(ueRrc);
            ueMac->AssignStreams(9203);
            ueMac->SetDlSduRxCallback(MakeCallback(&DlSduRxObserver::OnDlSdu, &dlSduObs));

            cleanup.Track(enbMac);
            cleanup.Track(enbPhy);
            cleanup.Track(ueMac);
            cleanup.Track(ueRrc);
            cleanup.Track(uePhy);
            cleanup.Track(ntnModel);
            cleanup.Track(dlChannel);
            cleanup.Track(ulChannel);
            cleanup.Track(satMob);
            cleanup.Track(gwMob);
            cleanup.Track(ueMob);

            dlChannel->TraceConnectWithoutContext("TxSigParams",
                                                  MakeCallback(&DlPairAirObserver::OnTx, &airObs));
            uePhy->TraceConnectWithoutContext("RxTrace",
                                              MakeCallback(&PhyRxTraceObserver::OnRx, &ueRxObs));

            uePhy->StartOperation();
            enbPhy->StartOperation();

            // Enqueue DL SDU for idle UE at t=639 ms -> SendPaging() immediately reserves
            // [639, 663) ms while periodic OnBeaconTimer fires at t=641 ms inside [639, 647).
            Simulator::Schedule(MilliSeconds(639),
                                &NbIotEnbMac::EnqueueDlSdu,
                                enbMac,
                                ueImsi,
                                Create<Packet>(32));

            Simulator::Stop(Seconds(1.5));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(airObs.CountSameCellOverlaps(1),
                                  0u,
                                  "LEO-Paging: serving cell DL bursts must have zero overlap");

            DlDciAirBurst pagePdcch;
            DlDciAirBurst pagePdsch;
            const bool foundPaging = FindFirstDlPair(airObs.bursts,
                                                     MilliSeconds(635),
                                                     0u,
                                                     false,
                                                     NbIotDciFormat::DCI_N2,
                                                     false,
                                                     false,
                                                     pagePdcch,
                                                     pagePdsch);
            NS_TEST_ASSERT_MSG_EQ(foundPaging,
                                  true,
                                  "LEO-Paging: Paging NPDCCH and NPDSCH must transmit on air");
            if (foundPaging)
            {
                const Time pageGap = pagePdsch.txStart - pagePdcch.txEnd;
                NS_TEST_EXPECT_MSG_GT_OR_EQ(pageGap,
                                            MilliSeconds(4) - MicroSeconds(500),
                                            "LEO-Paging: Paging NPDSCH must respect k0 lower "
                                            "bound");
                NS_TEST_EXPECT_MSG_LT_OR_EQ(
                    pageGap,
                    MilliSeconds(4) + MilliSeconds(2),
                    "LEO-Paging: feeder-delay drift must not shove Paging NPDSCH past deferred "
                    "NPBCH+SIB31-NB");
            }

            uint32_t pagingNpdschDecoded = 0;
            for (const auto& rec : ueRxObs.records)
            {
                if (rec.rnti == 0 && rec.channelType == NbIotChannelType::NPDSCH && rec.success)
                {
                    pagingNpdschDecoded++;
                }
            }
            NS_TEST_EXPECT_MSG_GT_OR_EQ(pagingNpdschDecoded,
                                        1u,
                                        "LEO-Paging: UE must decode Paging NPDSCH without DTX "
                                        "drop");
            NS_TEST_EXPECT_MSG_EQ(ueMac->IsConnected(),
                                  true,
                                  "LEO-Paging: UE must wake on first Paging burst and complete RA");
            NS_TEST_EXPECT_MSG_EQ(dlSduObs.rxPackets,
                                  1u,
                                  "LEO-Paging: buffered DL SDU must deliver after single Paging");
            NS_TEST_EXPECT_MSG_EQ(dlSduObs.rxBytes, 32u, "LEO-Paging: DL SDU bytes must match");
        }

        // Part B (CE0 RAR + Msg4) and Part C (CE1 RAR): verify 4-step RA completes on attempt 1
        // when SendBroadcastBeacon() fires between ReserveDlSlot and SendNpdsch for RAR / Msg4.
        auto runRaControlCase = [&](NbIotCoverageLevel ceLevel,
                                    bool triggerOnRar,
                                    bool triggerOnMsg4,
                                    uint32_t ulBytes,
                                    Time stopTime,
                                    int64_t seedBase,
                                    const std::string& label) {
            DlPairAirObserver airObs;
            PhyRxTraceObserver ueRxObs;
            UlSduRxCounter ulSduObs;
            NtnTestCleanupGuard cleanup;

            auto satNode = CreateObject<Node>();
            auto gwNode = CreateObject<Node>();
            auto ueNode = CreateObject<Node>();
            auto satMob = NbIotHelper::InstallLeoSatelliteMobility(satNode, 600.0, 53.0, 0.0, 3.0);
            auto gwMob = NbIotHelper::InstallGroundGeocentricMobility(gwNode, 0.0, 0.0, 0.0);
            auto ueMob = NbIotHelper::InstallGroundGeocentricMobility(ueNode, 2.0, 2.0, 0.0);

            auto ntnModel = CreateObject<NbIotNtnModel>();
            ntnModel->SetPayloadMode(NbIotNtnPayloadMode::NTN_TRANSPARENT);
            ntnModel->SetOrbitType(NbIotNtnOrbitType::LEO);
            ntnModel->SetSatelliteMobility(satMob);
            ntnModel->SetGatewayMobility(gwMob);
            ntnModel->SetCarrierFrequencyHz(ulFreqHz);
            ntnModel->SetMinElevationDeg(10.0);
            ntnModel->SetGnssPreCompensationEnabled(true);
            ntnModel->SetAttribute("GnssPositionErrorStdM", DoubleValue(0.0));
            ntnModel->SetAttribute("OscillatorDriftPpm", DoubleValue(0.0));
            ntnModel->SetAttribute("DlAfcTrackingPeriod", TimeValue(Seconds(0)));
            ntnModel->SetAttribute("UlSyncValidityDuration", TimeValue(Seconds(30.0)));
            ntnModel->AssignStreams(seedBase);

            auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
            auto ulChannel = CreateObject<MultiModelSpectrumChannel>();
            auto delayModel = CreateObject<ConstantSpeedPropagationDelayModel>();
            auto dlLoss = CreateObject<MatrixPropagationLossModel>();
            auto ulLoss = CreateObject<MatrixPropagationLossModel>();
            dlLoss->SetDefaultLoss(dlLossDb);
            ulLoss->SetDefaultLoss(ulLossDb);
            dlChannel->SetPropagationDelayModel(delayModel);
            dlChannel->AddPropagationLossModel(dlLoss);
            ulChannel->SetPropagationDelayModel(delayModel);
            ulChannel->AddPropagationLossModel(ulLoss);

            auto enbPhy = CreateObject<NbIotEnbPhy>();
            enbPhy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
            enbPhy->SetAttribute("Sib31Repetitions", UintegerValue(2));
            enbPhy->SetCellId(1);
            enbPhy->SetDlCenterFrequencyHz(dlFreqHz);
            enbPhy->SetUlCenterFrequencyHz(ulFreqHz);
            enbPhy->SetTxPowerDbm(enbTxDbm);
            enbPhy->SetNoiseFigureDb(enbNfDb);
            enbPhy->SetMobility(gwMob);
            enbPhy->SetNtnModel(ntnModel);
            enbPhy->SetTxChannel(dlChannel);
            enbPhy->SetChannel(ulChannel);
            enbPhy->GetErrorModel()->AssignStreams(seedBase + 1);

            const auto ceConfigs = NbIotSpec::GetDefaultNtnCeConfigs(NbIotNtnOrbitType::LEO);
            auto enbMac = CreateObject<NbIotEnbMac>();
            enbMac->SetCeConfigs(ceConfigs);
            enbMac->SetAttribute("UeInactivityTimer", TimeValue(Seconds(30.0)));
            enbMac->SetPhy(enbPhy);
            enbMac->SetUlSduRxCallback(MakeCallback(&UlSduRxCounter::OnUlSdu, &ulSduObs));

            auto uePhy = CreateObject<NbIotUePhy>();
            uePhy->SetCellId(1);
            uePhy->SetImsi(ueImsi);
            uePhy->SetDlCenterFrequencyHz(dlFreqHz);
            uePhy->SetUlCenterFrequencyHz(ulFreqHz);
            uePhy->SetTxPowerDbm(ueTxDbm);
            uePhy->SetNoiseFigureDb(ueNfDb);
            uePhy->SetMobility(ueMob);
            uePhy->SetNtnModel(ntnModel);
            uePhy->SetChannel(dlChannel);
            uePhy->SetTxChannel(ulChannel);
            uePhy->GetErrorModel()->AssignStreams(seedBase + 2);

            auto ueRrc = CreateObject<NbIotUeRrc>();
            ueRrc->SetAttribute("InactivityTimer", TimeValue(Seconds(30.0)));
            ueRrc->SetPhy(uePhy);

            auto ueMac = CreateObject<NbIotUeMac>();
            ueMac->SetImsi(ueImsi);
            ueMac->SetCeConfigs(ceConfigs);
            ueMac->SetForcedCeLevel(ceLevel);
            ueMac->SetPhy(uePhy);
            ueMac->SetRrc(ueRrc);
            ueMac->AssignStreams(seedBase + 3);

            cleanup.Track(enbMac);
            cleanup.Track(enbPhy);
            cleanup.Track(ueMac);
            cleanup.Track(ueRrc);
            cleanup.Track(uePhy);
            cleanup.Track(ntnModel);
            cleanup.Track(dlChannel);
            cleanup.Track(ulChannel);
            cleanup.Track(satMob);
            cleanup.Track(gwMob);
            cleanup.Track(ueMob);

            airObs.beaconTarget = PeekPointer(enbPhy);
            airObs.triggerOnFirstRarNpdcch = triggerOnRar;
            airObs.triggerOnFirstMsg4Npdcch = triggerOnMsg4;

            dlChannel->TraceConnectWithoutContext("TxSigParams",
                                                  MakeCallback(&DlPairAirObserver::OnTx, &airObs));
            uePhy->TraceConnectWithoutContext("RxTrace",
                                              MakeCallback(&PhyRxTraceObserver::OnRx, &ueRxObs));

            uePhy->StartOperation();
            enbPhy->StartOperation();

            Simulator::Schedule(MilliSeconds(100),
                                &NbIotUeMac::EnqueueUlSdu,
                                ueMac,
                                Create<Packet>(ulBytes));

            Simulator::Stop(stopTime);
            Simulator::Run();
            airObs.beaconTarget = nullptr;

            NS_TEST_EXPECT_MSG_EQ(airObs.CountSameCellOverlaps(1),
                                  0u,
                                  label << ": serving cell DL bursts must have zero overlap");

            if (triggerOnRar)
            {
                NS_TEST_ASSERT_MSG_EQ(airObs.rarBeaconTriggered,
                                      true,
                                      label << ": broadcast must trigger during RAR [t0, t2)");
                DlDciAirBurst rarPdcch;
                DlDciAirBurst rarPdsch;
                const bool foundRar = FindFirstDlPair(airObs.bursts,
                                                      MilliSeconds(100),
                                                      0u,
                                                      true,
                                                      NbIotDciFormat::DCI_N1,
                                                      true,
                                                      false,
                                                      rarPdcch,
                                                      rarPdsch);
                NS_TEST_ASSERT_MSG_EQ(foundRar,
                                      true,
                                      label << ": RAR NPDCCH and NPDSCH pair must transmit on air");
                if (foundRar)
                {
                    const Time rarGap = rarPdsch.txStart - rarPdcch.txEnd;
                    NS_TEST_EXPECT_MSG_GT_OR_EQ(
                        rarGap,
                        MilliSeconds(4) - MicroSeconds(500),
                        label << ": RAR NPDSCH must respect k0 lower bound");
                    NS_TEST_EXPECT_MSG_LT_OR_EQ(
                        rarGap,
                        MilliSeconds(4) + MilliSeconds(2),
                        label << ": feeder-delay drift must not split RAR NPDSCH past deferred "
                                 "NPBCH+SIB31-NB");
                }
            }

            if (triggerOnMsg4)
            {
                NS_TEST_ASSERT_MSG_EQ(airObs.msg4BeaconTriggered,
                                      true,
                                      label << ": broadcast must trigger during Msg4 [t0, t2)");
                DlDciAirBurst msg4Pdcch;
                DlDciAirBurst msg4Pdsch;
                const bool foundMsg4 = FindFirstDlPair(airObs.bursts,
                                                       MilliSeconds(100),
                                                       0u,
                                                       true,
                                                       NbIotDciFormat::DCI_N1,
                                                       false,
                                                       true,
                                                       msg4Pdcch,
                                                       msg4Pdsch);
                NS_TEST_ASSERT_MSG_EQ(foundMsg4,
                                      true,
                                      label << ": Msg4 NPDCCH and NPDSCH pair must transmit");
                if (foundMsg4)
                {
                    const Time msg4Gap = msg4Pdsch.txStart - msg4Pdcch.txEnd;
                    NS_TEST_EXPECT_MSG_GT_OR_EQ(
                        msg4Gap,
                        MilliSeconds(4) - MicroSeconds(500),
                        label << ": Msg4 NPDSCH must respect k0 lower bound");
                    NS_TEST_EXPECT_MSG_LT_OR_EQ(
                        msg4Gap,
                        MilliSeconds(4) + MilliSeconds(2),
                        label << ": feeder-delay drift must not shove Msg4 NPDSCH past deferred "
                                 "NPBCH+SIB31-NB");
                }
            }

            uint32_t npbchAfterRaStart = 0;
            uint32_t sib31AfterRaStart = 0;
            CountBroadcastsSince(airObs.bursts,
                                 MilliSeconds(100),
                                 npbchAfterRaStart,
                                 sib31AfterRaStart);
            const uint32_t expectedTriggered =
                (triggerOnRar ? 1u : 0u) + (triggerOnMsg4 ? 1u : 0u);
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                npbchAfterRaStart,
                expectedTriggered,
                label << ": triggered NPBCH broadcasts must still transmit");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                sib31AfterRaStart,
                expectedTriggered,
                label << ": triggered SIB31-NB broadcasts must still transmit");

            NS_TEST_EXPECT_MSG_EQ(ueMac->IsConnected(),
                                  true,
                                  label << ": UE must complete 4-step RA without RAR/Msg4 DTX");
            NS_TEST_EXPECT_MSG_EQ(ueMac->GetTotalRaAttempts(),
                                  1u,
                                  label << ": RA must succeed on attempt 1 with zero RAR/Msg4 "
                                           "timeout retries");
            NS_TEST_EXPECT_MSG_EQ(enbMac->GetCompletedRaCount(),
                                  1u,
                                  label << ": eNB must record exactly 1 completed RA");
            NS_TEST_EXPECT_MSG_EQ(ulSduObs.rxPackets,
                                  1u,
                                  label << ": initial UL SDU must deliver after clean RA");
        };

        // Part B: CE0 RAR + Msg4 (default Sib31Repetitions=2; Msg4 drops past expiresAt and RAR
        // splits by +19 ms under the bug).
        runRaControlCase(NbIotCoverageLevel::CE0,
                         true,
                         true,
                         16u,
                         Seconds(1.2),
                         9220,
                         "LEO-CE0-RAR-Msg4");

        // Part C: CE1 RAR (default Sib31Repetitions=2; CE1 RAR pdsch=16 ms -> +33 ms shift > 20 ms
        // drops RAR as silent DTX under the bug).
        runRaControlCase(NbIotCoverageLevel::CE1,
                         true,
                         false,
                         8u,
                         Seconds(1.5),
                         9240,
                         "LEO-CE1-RAR");
    }

    /**
     * @brief Verify cascading back-to-back MAC DL bursts queued 1 ms apart in LEO Transparent
     * receding pass do not allow a deferred 1 ms NPBCH to squeeze into the 1 ms inter-burst gap,
     * shove TB #1's NPDSCH onto TB #2's reserved NPDCCH slot, push TB #2's NPDCCH and NPDSCH
     * back-to-back (0 ms < k0 = 4 ms), and cascade into dropping multiple bursts.
     */
    void VerifyLeoRecedingBackToBackDlCascadeNoZeroGapCollapse()
    {
        constexpr size_t numUes = 3;
        DlPairAirObserver airObs;
        std::array<PhyRxTraceObserver, numUes> ueRxObs;
        std::array<DlSduRxObserver, numUes> dlSduObs;
        UlSduRxCounter ulSduObs;
        NtnTestCleanupGuard cleanup;

        constexpr double dlFreqHz = 2170.0e6;
        constexpr double ulFreqHz = 1980.0e6;
        constexpr double enbTxDbm = 43.0;
        constexpr double ueTxDbm = 23.0;
        constexpr double ueNfDb = 7.0;
        constexpr double enbNfDb = 5.0;
        const double dlNoiseDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + ueNfDb +
                                  10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double ulNoiseDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + enbNfDb +
                                  10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double dlLossDb = enbTxDbm - (dlNoiseDbm + 20.0);
        const double ulLossDb = ueTxDbm - (ulNoiseDbm + 20.0);

        auto satNode = CreateObject<Node>();
        auto gwNode = CreateObject<Node>();
        auto satMob = NbIotHelper::InstallLeoSatelliteMobility(satNode, 600.0, 53.0, 0.0, 3.0);
        auto gwMob = NbIotHelper::InstallGroundGeocentricMobility(gwNode, 0.0, 0.0, 0.0);

        auto ntnModel = CreateObject<NbIotNtnModel>();
        ntnModel->SetPayloadMode(NbIotNtnPayloadMode::NTN_TRANSPARENT);
        ntnModel->SetOrbitType(NbIotNtnOrbitType::LEO);
        ntnModel->SetSatelliteMobility(satMob);
        ntnModel->SetGatewayMobility(gwMob);
        ntnModel->SetCarrierFrequencyHz(ulFreqHz);
        ntnModel->SetMinElevationDeg(10.0);
        ntnModel->SetGnssPreCompensationEnabled(true);
        ntnModel->SetAttribute("GnssPositionErrorStdM", DoubleValue(0.0));
        ntnModel->SetAttribute("OscillatorDriftPpm", DoubleValue(0.0));
        ntnModel->SetAttribute("DlAfcTrackingPeriod", TimeValue(Seconds(0)));
        ntnModel->SetAttribute("UlSyncValidityDuration", TimeValue(Seconds(30.0)));
        ntnModel->AssignStreams(9300);

        auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
        auto ulChannel = CreateObject<MultiModelSpectrumChannel>();
        auto delayModel = CreateObject<ConstantSpeedPropagationDelayModel>();
        auto dlLoss = CreateObject<MatrixPropagationLossModel>();
        auto ulLoss = CreateObject<MatrixPropagationLossModel>();
        dlLoss->SetDefaultLoss(dlLossDb);
        ulLoss->SetDefaultLoss(ulLossDb);
        dlChannel->SetPropagationDelayModel(delayModel);
        dlChannel->AddPropagationLossModel(dlLoss);
        ulChannel->SetPropagationDelayModel(delayModel);
        ulChannel->AddPropagationLossModel(ulLoss);

        auto enbPhy = CreateObject<NbIotEnbPhy>();
        enbPhy->SetAttribute("BeaconPeriod", TimeValue(MilliSeconds(640)));
        enbPhy->SetAttribute("Sib31Repetitions", UintegerValue(2));
        enbPhy->SetCellId(1);
        enbPhy->SetDlCenterFrequencyHz(dlFreqHz);
        enbPhy->SetUlCenterFrequencyHz(ulFreqHz);
        enbPhy->SetTxPowerDbm(enbTxDbm);
        enbPhy->SetNoiseFigureDb(enbNfDb);
        enbPhy->SetMobility(gwMob);
        enbPhy->SetNtnModel(ntnModel);
        enbPhy->SetTxChannel(dlChannel);
        enbPhy->SetChannel(ulChannel);
        enbPhy->GetErrorModel()->AssignStreams(9301);

        const auto ceConfigs = NbIotSpec::GetDefaultNtnCeConfigs(NbIotNtnOrbitType::LEO);
        auto enbMac = CreateObject<NbIotEnbMac>();
        enbMac->SetCeConfigs(ceConfigs);
        enbMac->SetNumHarqProcesses(2);
        enbMac->SetHarqFeedbackDisabled(true);
        enbMac->SetAttribute("UeInactivityTimer", TimeValue(Seconds(30.0)));
        enbMac->SetPhy(enbPhy);
        enbMac->SetUlSduRxCallback(MakeCallback(&UlSduRxCounter::OnUlSdu, &ulSduObs));

        cleanup.Track(enbMac);
        cleanup.Track(enbPhy);
        cleanup.Track(ntnModel);
        cleanup.Track(dlChannel);
        cleanup.Track(ulChannel);
        cleanup.Track(satMob);
        cleanup.Track(gwMob);

        std::array<Ptr<NbIotUePhy>, numUes> uePhys;
        std::array<Ptr<NbIotUeRrc>, numUes> ueRrcs;
        std::array<Ptr<NbIotUeMac>, numUes> ueMacs;
        const std::array<uint64_t, numUes> ulStartMs = {50u, 670u, 1310u};

        for (size_t i = 0; i < numUes; ++i)
        {
            auto ueNode = CreateObject<Node>();
            auto ueMob = NbIotHelper::InstallGroundGeocentricMobility(
                ueNode,
                2.0 + 0.05 * static_cast<double>(i),
                2.0,
                0.0);

            uePhys[i] = CreateObject<NbIotUePhy>();
            uePhys[i]->SetCellId(1);
            uePhys[i]->SetImsi(static_cast<uint64_t>(i + 1));
            uePhys[i]->SetDlCenterFrequencyHz(dlFreqHz);
            uePhys[i]->SetUlCenterFrequencyHz(ulFreqHz);
            uePhys[i]->SetTxPowerDbm(ueTxDbm);
            uePhys[i]->SetNoiseFigureDb(ueNfDb);
            uePhys[i]->SetMobility(ueMob);
            uePhys[i]->SetNtnModel(ntnModel);
            uePhys[i]->SetChannel(dlChannel);
            uePhys[i]->SetTxChannel(ulChannel);
            uePhys[i]->GetErrorModel()->AssignStreams(9310 + static_cast<int64_t>(i) * 4);

            ueRrcs[i] = CreateObject<NbIotUeRrc>();
            ueRrcs[i]->SetAttribute("InactivityTimer", TimeValue(Seconds(30.0)));
            ueRrcs[i]->SetPhy(uePhys[i]);

            ueMacs[i] = CreateObject<NbIotUeMac>();
            ueMacs[i]->SetImsi(static_cast<uint64_t>(i + 1));
            ueMacs[i]->SetCeConfigs(ceConfigs);
            ueMacs[i]->SetForcedCeLevel(NbIotCoverageLevel::CE1);
            ueMacs[i]->SetFixedPreambleId(static_cast<int32_t>(16 + i));
            ueMacs[i]->SetPhy(uePhys[i]);
            ueMacs[i]->SetRrc(ueRrcs[i]);
            ueMacs[i]->AssignStreams(9311 + static_cast<int64_t>(i) * 4);
            ueMacs[i]->SetDlSduRxCallback(MakeCallback(&DlSduRxObserver::OnDlSdu, &dlSduObs[i]));

            uePhys[i]->TraceConnectWithoutContext(
                "RxTrace",
                MakeCallback(&PhyRxTraceObserver::OnRx, &ueRxObs[i]));

            cleanup.Track(ueMacs[i]);
            cleanup.Track(ueRrcs[i]);
            cleanup.Track(uePhys[i]);
            cleanup.Track(ueMob);

            uePhys[i]->StartOperation();
            Simulator::Schedule(MilliSeconds(ulStartMs[i]),
                                &NbIotUeMac::EnqueueUlSdu,
                                ueMacs[i],
                                Create<Packet>(8));
        }

        dlChannel->TraceConnectWithoutContext("TxSigParams",
                                              MakeCallback(&DlPairAirObserver::OnTx, &airObs));
        enbPhy->StartOperation();

        // Enqueue 16-byte CE1 DL SDUs (1 TB each: pdcch=4 ms, k0=4 ms, pdsch=32 ms, dur=40 ms)
        // for all 3 connected UEs simultaneously at t=2557 ms so RunScheduler() at t0=2558 ms
        // reserves TB #1 [2558, 2598), TB #2 [2599, 2639), and TB #3 [2640, 2680) with 1 ms
        // inter-burst gaps right before the t=2561 ms periodic broadcast fires in [2558, 2566).
        constexpr uint32_t dlBytes = 16;
        const Time dlBatchTime = MilliSeconds(2557);
        std::array<uint32_t, numUes> decodedNpdschBeforeBatch{};
        Simulator::Schedule(dlBatchTime, [&]() {
            for (size_t i = 0; i < numUes; ++i)
            {
                const uint16_t rntiNow = ueMacs[i]->GetRnti();
                for (const auto& rec : ueRxObs[i].records)
                {
                    if (rec.rnti == rntiNow && rec.channelType == NbIotChannelType::NPDSCH &&
                        rec.success)
                    {
                        decodedNpdschBeforeBatch[i]++;
                    }
                }
                enbMac->EnqueueDlSdu(static_cast<uint64_t>(i + 1), Create<Packet>(dlBytes));
            }
        });

        Simulator::Stop(Seconds(3.2));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_EQ(ulSduObs.rxPackets,
                              numUes,
                              "Cascade: all 3 CE1 UEs must deliver initial UL trigger SDUs");
        for (size_t i = 0; i < numUes; ++i)
        {
            NS_TEST_ASSERT_MSG_EQ(ueMacs[i]->IsConnected(),
                                  true,
                                  "Cascade: UE " << (i + 1) << " must connect before DL batch");
        }

        NS_TEST_EXPECT_MSG_EQ(airObs.CountSameCellOverlaps(1),
                              0u,
                              "Cascade: serving cell DL bursts must have zero temporal overlap");

        uint32_t npbchInBatch = 0;
        uint32_t sib31InBatch = 0;
        CountBroadcastsSince(airObs.bursts, dlBatchTime, npbchInBatch, sib31InBatch);
        NS_TEST_EXPECT_MSG_GT_OR_EQ(npbchInBatch,
                                    1u,
                                    "Cascade: periodic NPBCH must still transmit on air");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(sib31InBatch,
                                    1u,
                                    "Cascade: periodic SIB31-NB must still transmit on air");

        for (size_t i = 0; i < numUes; ++i)
        {
            const uint16_t rnti = ueMacs[i]->GetRnti();
            DlDciAirBurst pdcch;
            DlDciAirBurst pdsch;
            const bool found = FindFirstDlPair(airObs.bursts,
                                               dlBatchTime,
                                               rnti,
                                               false,
                                               NbIotDciFormat::DCI_N1,
                                               false,
                                               false,
                                               pdcch,
                                               pdsch);
            NS_TEST_ASSERT_MSG_EQ(found,
                                  true,
                                  "Cascade: UE " << (i + 1)
                                                 << " NPDCCH+NPDSCH pair must transmit on air");
            if (found)
            {
                const Time gap = pdsch.txStart - pdcch.txEnd;
                NS_TEST_EXPECT_MSG_GT_OR_EQ(
                    gap,
                    MilliSeconds(4) - MicroSeconds(500),
                    "Cascade: UE " << (i + 1)
                                   << " NPDCCH and NPDSCH must not be pushed back-to-back "
                                      "(< k0=4 ms)");
                NS_TEST_EXPECT_MSG_LT_OR_EQ(
                    gap,
                    MilliSeconds(4) + MilliSeconds(2),
                    "Cascade: UE " << (i + 1)
                                   << " NPDSCH must not be shoved past k0 into neighboring slot "
                                      "or SIB31-NB");
            }

            uint32_t decodedNpdschTotal = 0;
            for (const auto& rec : ueRxObs[i].records)
            {
                if (rec.rnti == rnti && rec.channelType == NbIotChannelType::NPDSCH && rec.success)
                {
                    decodedNpdschTotal++;
                }
            }
            NS_TEST_EXPECT_MSG_EQ(
                decodedNpdschTotal - decodedNpdschBeforeBatch[i],
                1u,
                "Cascade: UE " << (i + 1)
                               << " PHY must authorize and decode its DL-SCH data NPDSCH without "
                                  "silent DTX drop");
            NS_TEST_EXPECT_MSG_EQ(dlSduObs[i].rxPackets,
                                  1u,
                                  "Cascade: UE " << (i + 1) << " must receive its DL SDU intact");
            NS_TEST_EXPECT_MSG_EQ(dlSduObs[i].rxBytes,
                                  dlBytes,
                                  "Cascade: UE " << (i + 1) << " DL SDU bytes must match");
        }
    }

    void DoRun() override
    {
        VerifyLeoRecedingDlDataCe0AndCe2NoFeederDriftDrop();
        VerifyMeoRecedingDlDataNoFeederDriftDrop();
        VerifyLeoRecedingControlChannelsRarMsg4AndPagingNoDrop();
        VerifyLeoRecedingBackToBackDlCascadeNoZeroGapCollapse();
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
        AddTestCase(new NbIotInterCellUlTimeWeightedInterfAndBeamRolloffTestCase(),
                    TestCase::Duration::QUICK);
        AddTestCase(new NbIotSib31NpdschAndDlSelfInterferenceTestCase(),
                    TestCase::Duration::QUICK);
        AddTestCase(new NbIotUeDlInterfererPreservationTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new NbIotNtnTransparentFeederDriftDlSlotTestCase(), TestCase::Duration::QUICK);
    }
};

static NbIotNtnModelTestSuite g_nbIotNtnModelTestSuite;
