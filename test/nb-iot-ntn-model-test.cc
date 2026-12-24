/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "ns3/boolean.h"
#include "ns3/double.h"
#include "ns3/nb-iot-helper.h"
#include "ns3/nb-iot-ntn-model.h"
#include "ns3/node.h"
#include "ns3/simulator.h"
#include "ns3/test.h"

#include <cmath>

using namespace ns3;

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
    }
};

static NbIotNtnModelTestSuite g_nbIotNtnModelTestSuite;
