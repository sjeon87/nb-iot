/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "ns3/boolean.h"
#include "ns3/double.h"
#include "ns3/multi-model-spectrum-channel.h"
#include "ns3/nb-iot-common.h"
#include "ns3/nb-iot-error-model.h"
#include "ns3/nb-iot-helper.h"
#include "ns3/nb-iot-ntn-model.h"
#include "ns3/nb-iot-phy.h"
#include "ns3/node.h"
#include "ns3/packet.h"
#include "ns3/propagation-delay-model.h"
#include "ns3/propagation-loss-model.h"
#include "ns3/simulator.h"
#include "ns3/test.h"

#include <algorithm>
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
        Simulator::Schedule(MilliSeconds(80),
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
            Simulator::Schedule(MilliSeconds(90),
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
            Simulator::Schedule(Seconds(240.05),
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
    }
};

static NbIotNtnModelTestSuite g_nbIotNtnModelTestSuite;
