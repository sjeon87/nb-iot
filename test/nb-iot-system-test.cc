/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "ns3/boolean.h"
#include "ns3/constant-position-mobility-model.h"
#include "ns3/double.h"
#include "ns3/inet-socket-address.h"
#include "ns3/internet-stack-helper.h"
#include "ns3/nb-iot-helper.h"
#include "ns3/simulator.h"
#include "ns3/socket.h"
#include "ns3/test.h"
#include "ns3/udp-socket-factory.h"
#include "ns3/uinteger.h"

#include <vector>

using namespace ns3;

namespace
{

struct UdpRxTracker
{
    uint32_t rxPackets{0};
    uint32_t rxBytes{0};
    std::vector<Time> rxTimes;

    void HandleRead(Ptr<Socket> socket)
    {
        Address from;
        while (Ptr<Packet> pkt = socket->RecvFrom(from))
        {
            rxPackets++;
            rxBytes += pkt->GetSize();
            rxTimes.push_back(Simulator::Now());
        }
    }
};

void
SendUdpPayload(Ptr<Socket> sock, Ipv4Address dst, uint16_t port, uint32_t bytes)
{
    sock->SendTo(Create<Packet>(bytes), 0, InetSocketAddress(dst, port));
}

} // namespace

/**
 * @ingroup nb-iot-tests
 * @brief End-to-end Terrestrial NB-IoT test covering CE0/CE1/CE2, SAR, UL/DL UDP, and energy.
 */
class NbIotTerrestrialSystemTestCase : public TestCase
{
  public:
    NbIotTerrestrialSystemTestCase()
        : TestCase("Terrestrial NB-IoT E2E UDP UL-DL across CE0-CE2 with SAR and energy")
    {
    }

  private:
    void DoRun() override
    {
        NodeContainer enbNodes;
        enbNodes.Create(1);
        NodeContainer ueNodes;
        ueNodes.Create(3);

        // Place eNB at origin and 3 UEs at increasing distances to cover CE0, CE1, CE2
        auto enbMob = CreateObject<ConstantPositionMobilityModel>();
        enbMob->SetPosition(Vector(0.0, 0.0, 30.0));
        enbNodes.Get(0)->AggregateObject(enbMob);

        const std::array<double, 3> distsM = {400.0, 2200.0, 4800.0};
        for (uint32_t i = 0; i < 3; ++i)
        {
            auto ueMob = CreateObject<ConstantPositionMobilityModel>();
            ueMob->SetPosition(Vector(distsM[i], 0.0, 1.5));
            ueNodes.Get(i)->AggregateObject(ueMob);
        }

        Ptr<NbIotHelper> helper = CreateObject<NbIotHelper>();
        helper->ConfigureTerrestrial(925.0e6, 880.0e6, NbIotDeploymentMode::STANDALONE);

        NetDeviceContainer enbDevs = helper->InstallEnbDevice(enbNodes);
        NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
        helper->Attach(ueDevs, enbDevs.Get(0));
        helper->AssignStreams(enbDevs, ueDevs, 100);

        InternetStackHelper internet;
        internet.Install(enbNodes);
        internet.Install(ueNodes);
        Ipv4InterfaceContainer ifaces = helper->AssignIpv4Addresses(enbDevs, ueDevs);
        auto energyModels = helper->InstallUeEnergyModel(ueDevs, 5000.0, 3.6);

        const Ipv4Address enbIp = ifaces.GetAddress(0);
        const uint16_t ulPort = 5000;
        const uint16_t dlPort = 6000;

        UdpRxTracker enbRx;
        Ptr<Socket> enbSock = Socket::CreateSocket(enbNodes.Get(0), UdpSocketFactory::GetTypeId());
        enbSock->Bind(InetSocketAddress(Ipv4Address::GetAny(), ulPort));
        enbSock->SetRecvCallback(MakeCallback(&UdpRxTracker::HandleRead, &enbRx));

        std::array<UdpRxTracker, 3> ueRx;
        std::array<Ptr<Socket>, 3> ueSocks;
        for (uint32_t i = 0; i < 3; ++i)
        {
            ueSocks[i] = Socket::CreateSocket(ueNodes.Get(i), UdpSocketFactory::GetTypeId());
            ueSocks[i]->Bind(InetSocketAddress(Ipv4Address::GetAny(), dlPort));
            ueSocks[i]->SetRecvCallback(MakeCallback(&UdpRxTracker::HandleRead, &ueRx[i]));

            // Send a 180-byte UL UDP payload (exercises SAR segmentation in CE1/CE2)
            Simulator::Schedule(Seconds(0.5 + 0.3 * i),
                                &SendUdpPayload,
                                ueSocks[i],
                                enbIp,
                                ulPort,
                                180);

            // Send a 120-byte DL UDP reply back to each UE after connection
            const Ipv4Address ueIp = ifaces.GetAddress(1 + i);
            Simulator::Schedule(Seconds(4.0 + 0.3 * i),
                                &SendUdpPayload,
                                enbSock,
                                ueIp,
                                dlPort,
                                120);
        }

        Simulator::Stop(Seconds(12.0));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_EQ(enbRx.rxPackets,
                              3,
                              "eNB must receive UL UDP packets from all 3 UEs across CE0/1/2");
        NS_TEST_ASSERT_MSG_EQ(enbRx.rxBytes, 540, "All 3 * 180 UL bytes must reassemble intact");

        for (uint32_t i = 0; i < 3; ++i)
        {
            NS_TEST_ASSERT_MSG_EQ(ueRx[i].rxPackets, 1, "Each UE must receive its DL UDP packet");
            NS_TEST_ASSERT_MSG_EQ(ueRx[i].rxBytes, 120, "DL UDP payload size must match 120 bytes");
            NS_TEST_ASSERT_MSG_GT(energyModels.Get(i)->GetTotalEnergyConsumption(),
                                  0.0,
                                  "Energy model must track positive consumption");
        }

        // Farther UEs must choose higher or equal CE level than near UE
        auto ue0 = DynamicCast<NbIotUeNetDevice>(ueDevs.Get(0));
        auto ue2 = DynamicCast<NbIotUeNetDevice>(ueDevs.Get(2));
        NS_TEST_ASSERT_MSG_GT_OR_EQ(static_cast<uint8_t>(ue2->GetMac()->GetCurrentCeLevel()),
                                    static_cast<uint8_t>(ue0->GetMac()->GetCurrentCeLevel()),
                                    "Cell-edge UE CE level must be >= near UE CE level");

        Simulator::Destroy();
    }
};

/**
 * @ingroup nb-iot-tests
 * @brief Verify NPRACH same-preamble collision detection and backoff retry recovery.
 */
class NbIotNprachCollisionTestCase : public TestCase
{
  public:
    NbIotNprachCollisionTestCase()
        : TestCase("NB-IoT NPRACH same-preamble collision detection and backoff recovery")
    {
    }

  private:
    void DoRun() override
    {
        NodeContainer enbNodes;
        enbNodes.Create(1);
        NodeContainer ueNodes;
        ueNodes.Create(2);

        auto enbMob = CreateObject<ConstantPositionMobilityModel>();
        enbMob->SetPosition(Vector(0.0, 0.0, 25.0));
        enbNodes.Get(0)->AggregateObject(enbMob);

        for (uint32_t i = 0; i < 2; ++i)
        {
            auto ueMob = CreateObject<ConstantPositionMobilityModel>();
            ueMob->SetPosition(Vector(300.0 + 10.0 * i, 0.0, 1.5));
            ueNodes.Get(i)->AggregateObject(ueMob);
        }

        Ptr<NbIotHelper> helper = CreateObject<NbIotHelper>();
        helper->ConfigureTerrestrial();
        NetDeviceContainer enbDevs = helper->InstallEnbDevice(enbNodes);
        NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
        helper->Attach(ueDevs, enbDevs.Get(0));
        helper->AssignStreams(enbDevs, ueDevs, 200);

        // Force both UEs onto the exact same NPRACH preamble so their first aligned occasion collides
        auto ue0 = DynamicCast<NbIotUeNetDevice>(ueDevs.Get(0));
        auto ue1 = DynamicCast<NbIotUeNetDevice>(ueDevs.Get(1));
        ue0->GetMac()->SetFixedPreambleId(3);
        ue1->GetMac()->SetFixedPreambleId(3);

        // Release fixed preamble after 1st collision window so retries can resolve cleanly
        Simulator::Schedule(Seconds(0.5), &NbIotUeMac::SetFixedPreambleId, ue0->GetMac(), -1);
        Simulator::Schedule(Seconds(0.5), &NbIotUeMac::SetFixedPreambleId, ue1->GetMac(), -1);

        InternetStackHelper internet;
        internet.Install(enbNodes);
        internet.Install(ueNodes);
        Ipv4InterfaceContainer ifaces = helper->AssignIpv4Addresses(enbDevs, ueDevs);

        UdpRxTracker enbRx;
        Ptr<Socket> enbSock = Socket::CreateSocket(enbNodes.Get(0), UdpSocketFactory::GetTypeId());
        enbSock->Bind(InetSocketAddress(Ipv4Address::GetAny(), 5000));
        enbSock->SetRecvCallback(MakeCallback(&UdpRxTracker::HandleRead, &enbRx));

        for (uint32_t i = 0; i < 2; ++i)
        {
            Ptr<Socket> sock = Socket::CreateSocket(ueNodes.Get(i), UdpSocketFactory::GetTypeId());
            Simulator::Schedule(Seconds(0.2), &SendUdpPayload, sock, ifaces.GetAddress(0), 5000, 64);
        }

        Simulator::Stop(Seconds(6.0));
        Simulator::Run();

        auto enbDev = DynamicCast<NbIotEnbNetDevice>(enbDevs.Get(0));
        NS_TEST_ASSERT_MSG_GT(enbDev->GetPhy()->GetNprachCollisionCount(),
                              0,
                              "Forced same-preamble simultaneous Msg1 must trigger collision");
        NS_TEST_ASSERT_MSG_EQ(enbRx.rxPackets,
                              2,
                              "Both UEs must recover via backoff retry and deliver UL UDP packets");

        Simulator::Destroy();
    }
};

/**
 * @ingroup nb-iot-tests
 * @brief End-to-end LEO 600 km NB-IoT NTN comparing Transparent vs Regenerative payload latency.
 */
class NbIotNtnLeoSystemTestCase : public TestCase
{
  public:
    NbIotNtnLeoSystemTestCase()
        : TestCase("NB-IoT NTN LEO 600 km E2E UDP for Regenerative vs Transparent payloads")
    {
    }

  private:
    Time RunLeoScenario(NbIotNtnPayloadMode mode, bool gnssPreComp, uint32_t& outRxPackets)
    {
        NodeContainer satNodes;
        satNodes.Create(1);
        NodeContainer gwNodes;
        gwNodes.Create(1);
        NodeContainer ueNodes;
        ueNodes.Create(1);

        NbIotHelper::InstallLeoSatelliteMobility(satNodes.Get(0), 600.0, 53.0, 0.0, 0.0);
        NbIotHelper::InstallGroundGeocentricMobility(gwNodes.Get(0), 0.0, 0.0, 0.0);
        NbIotHelper::InstallGroundGeocentricMobility(ueNodes.Get(0), 2.0, 2.0, 0.0);

        Ptr<NbIotHelper> helper = CreateObject<NbIotHelper>();
        helper->ConfigureNtn(mode, NbIotNtnOrbitType::LEO, "Rural", 2170.0e6, 1980.0e6, false);
        helper->SetNtnAttribute("GnssPreCompensationEnabled", BooleanValue(gnssPreComp));
        helper->SetNtnAttribute("GnssPositionErrorStdM", DoubleValue(10.0));
        helper->SetNtnAttribute("OscillatorDriftPpm", DoubleValue(0.05));

        NetDeviceContainer enbDevs;
        Ptr<Node> serverNode;
        if (mode == NbIotNtnPayloadMode::NTN_TRANSPARENT)
        {
            enbDevs.Add(helper->InstallTransparentNtnEnbDevice(gwNodes.Get(0), satNodes.Get(0)));
            serverNode = gwNodes.Get(0);
        }
        else
        {
            enbDevs = helper->InstallEnbDevice(satNodes);
            serverNode = satNodes.Get(0);
        }

        NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
        helper->Attach(ueDevs, enbDevs.Get(0));
        helper->AssignStreams(enbDevs, ueDevs, 300);

        InternetStackHelper internet;
        internet.Install(serverNode);
        internet.Install(ueNodes);
        Ipv4InterfaceContainer ifaces = helper->AssignIpv4Addresses(enbDevs, ueDevs);

        UdpRxTracker rx;
        Ptr<Socket> srvSock = Socket::CreateSocket(serverNode, UdpSocketFactory::GetTypeId());
        srvSock->Bind(InetSocketAddress(Ipv4Address::GetAny(), 5000));
        srvSock->SetRecvCallback(MakeCallback(&UdpRxTracker::HandleRead, &rx));

        Ptr<Socket> ueSock = Socket::CreateSocket(ueNodes.Get(0), UdpSocketFactory::GetTypeId());
        const Time sendTime = Seconds(0.5);
        Simulator::Schedule(sendTime, &SendUdpPayload, ueSock, ifaces.GetAddress(0), 5000, 64);

        Simulator::Stop(Seconds(5.0));
        Simulator::Run();

        outRxPackets = rx.rxPackets;
        Time latency = rx.rxTimes.empty() ? Seconds(0) : (rx.rxTimes.front() - sendTime);
        Simulator::Destroy();
        return latency;
    }

    void DoRun() override
    {
        uint32_t regenRx = 0;
        Time regenLat = RunLeoScenario(NbIotNtnPayloadMode::NTN_REGENERATIVE, true, regenRx);

        uint32_t transpRx = 0;
        Time transpLat = RunLeoScenario(NbIotNtnPayloadMode::NTN_TRANSPARENT, true, transpRx);

        uint32_t noCompRx = 0;
        RunLeoScenario(NbIotNtnPayloadMode::NTN_REGENERATIVE, false, noCompRx);

        NS_TEST_ASSERT_MSG_EQ(regenRx, 1, "LEO Regenerative must deliver UL UDP packet");
        NS_TEST_ASSERT_MSG_EQ(transpRx, 1, "LEO Transparent must deliver UL UDP packet");
        NS_TEST_ASSERT_MSG_GT(transpLat,
                              regenLat,
                              "LEO Transparent latency must exceed Regenerative due to feeder link");
        NS_TEST_ASSERT_MSG_EQ(noCompRx,
                              0,
                              "Uncompensated LEO Doppler + TA error must fail link reception");
    }
};

/**
 * @ingroup nb-iot-tests
 * @brief End-to-end GEO 35,786 km Transparent NB-IoT NTN comparing HARQ enabled vs disabled.
 */
class NbIotNtnGeoHarqSystemTestCase : public TestCase
{
  public:
    NbIotNtnGeoHarqSystemTestCase()
        : TestCase("NB-IoT NTN GEO 35786 km Transparent E2E: HARQ enabled vs feedback disabled")
    {
    }

  private:
    Time RunGeoBurst(bool harqFeedbackDisabled, uint32_t& outRxPackets)
    {
        NodeContainer satNodes;
        satNodes.Create(1);
        NodeContainer gwNodes;
        gwNodes.Create(1);
        NodeContainer ueNodes;
        ueNodes.Create(1);

        NbIotHelper::InstallGeoSatelliteMobility(satNodes.Get(0), 128.0, 35786.0);
        NbIotHelper::InstallGroundGeocentricMobility(gwNodes.Get(0), 37.5, 127.0, 0.0);
        NbIotHelper::InstallGroundGeocentricMobility(ueNodes.Get(0), 35.1, 129.0, 0.0);

        Ptr<NbIotHelper> helper = CreateObject<NbIotHelper>();
        helper->ConfigureNtn(NbIotNtnPayloadMode::NTN_TRANSPARENT,
                             NbIotNtnOrbitType::GEO,
                             "Rural",
                             2170.0e6,
                             1980.0e6,
                             false);
        helper->SetEnbMacAttribute("HarqFeedbackDisabled", BooleanValue(harqFeedbackDisabled));
        helper->SetEnbMacAttribute("NumHarqProcesses", UintegerValue(2));

        NetDeviceContainer enbDevs;
        enbDevs.Add(helper->InstallTransparentNtnEnbDevice(gwNodes.Get(0), satNodes.Get(0)));
        NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
        helper->Attach(ueDevs, enbDevs.Get(0));
        helper->AssignStreams(enbDevs, ueDevs, 400);

        InternetStackHelper internet;
        internet.Install(gwNodes);
        internet.Install(ueNodes);
        Ipv4InterfaceContainer ifaces = helper->AssignIpv4Addresses(enbDevs, ueDevs);

        // UE connects with an initial UL trigger at t=0.6s, then GW streams 4 DL packets at t=5.0s
        UdpRxTracker gwRx;
        Ptr<Socket> gwSock = Socket::CreateSocket(gwNodes.Get(0), UdpSocketFactory::GetTypeId());
        gwSock->Bind(InetSocketAddress(Ipv4Address::GetAny(), 5000));
        gwSock->SetRecvCallback(MakeCallback(&UdpRxTracker::HandleRead, &gwRx));

        UdpRxTracker ueRx;
        Ptr<Socket> ueSock = Socket::CreateSocket(ueNodes.Get(0), UdpSocketFactory::GetTypeId());
        ueSock->Bind(InetSocketAddress(Ipv4Address::GetAny(), 6000));
        ueSock->SetRecvCallback(MakeCallback(&UdpRxTracker::HandleRead, &ueRx));

        Simulator::Schedule(Seconds(0.6), &SendUdpPayload, ueSock, ifaces.GetAddress(0), 5000, 32);

        const Time burstStart = Seconds(5.0);
        for (uint32_t i = 0; i < 4; ++i)
        {
            Simulator::Schedule(burstStart + MilliSeconds(10 * i),
                                &SendUdpPayload,
                                gwSock,
                                ifaces.GetAddress(1),
                                6000,
                                80);
        }

        Simulator::Stop(Seconds(16.0));
        Simulator::Run();

        outRxPackets = ueRx.rxPackets;
        Time completionTime =
            ueRx.rxTimes.empty() ? Seconds(99.0) : (ueRx.rxTimes.back() - burstStart);
        Simulator::Destroy();
        return completionTime;
    }

    void DoRun() override
    {
        uint32_t rxEnabled = 0;
        Time durEnabled = RunGeoBurst(false, rxEnabled);

        uint32_t rxDisabled = 0;
        Time durDisabled = RunGeoBurst(true, rxDisabled);

        NS_TEST_ASSERT_MSG_EQ(rxEnabled, 4, "GEO HARQ-enabled must deliver all 4 DL packets");
        NS_TEST_ASSERT_MSG_EQ(rxDisabled, 4, "GEO HARQ-disabled must deliver all 4 DL packets");
        // Disabling HARQ feedback removes the ~500 ms per-round HARQ-ACK stall on GEO!
        NS_TEST_ASSERT_MSG_LT(durDisabled,
                              durEnabled,
                              "Rel-17 HARQ feedback disabling must complete GEO DL burst faster");
    }
};

/**
 * @ingroup nb-iot-tests
 * @brief System integration test suite for Terrestrial NB-IoT and Rel-17 NB-IoT NTN.
 */
class NbIotSystemTestSuite : public TestSuite
{
  public:
    NbIotSystemTestSuite()
        : TestSuite("nb-iot-system", Type::SYSTEM)
    {
        AddTestCase(new NbIotTerrestrialSystemTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new NbIotNprachCollisionTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new NbIotNtnLeoSystemTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new NbIotNtnGeoHarqSystemTestCase(), TestCase::Duration::QUICK);
    }
};

static NbIotSystemTestSuite g_nbIotSystemTestSuite;
