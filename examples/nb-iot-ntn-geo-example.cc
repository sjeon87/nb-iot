/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

/**
 * @file
 * @ingroup nb-iot
 *
 * 3GPP Rel-17 NB-IoT NTN GEO satellite example (35,786 km altitude, ~500 ms Transparent RTT
 * or ~250 ms Regenerative RTT) demonstrating K_offset extension and Rel-17 HARQ feedback
 * disabling for high-RTT satellite links.
 */

#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"
#include "ns3/nb-iot-helper.h"

#include <iomanip>
#include <iostream>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("NbIotNtnGeoExample");

int
main(int argc, char* argv[])
{
    std::string payloadModeStr = "transparent";
    bool harqFeedbackDisabled = true;
    uint32_t numPackets = 4;
    double simTimeS = 20.0;

    CommandLine cmd(__FILE__);
    cmd.AddValue("payloadMode", "NTN payload mode: transparent or regenerative", payloadModeStr);
    cmd.AddValue("harqFeedbackDisabled",
                 "Enable Rel-17 harq-FeedbackDisabled to avoid GEO RTT stalls",
                 harqFeedbackDisabled);
    cmd.AddValue("numPackets", "Number of DL UDP packets streamed to UE", numPackets);
    cmd.AddValue("simTime", "Simulation duration (seconds)", simTimeS);
    cmd.Parse(argc, argv);

    const NbIotNtnPayloadMode payloadMode =
        (payloadModeStr == "regenerative") ? NbIotNtnPayloadMode::NTN_REGENERATIVE
                                           : NbIotNtnPayloadMode::NTN_TRANSPARENT;

    NodeContainer satNodes;
    satNodes.Create(1);
    NodeContainer gwNodes;
    gwNodes.Create(1);
    NodeContainer ueNodes;
    ueNodes.Create(1);

    // GEO satellite at 128E (35,786 km), gateway near Seoul, UE near Busan
    NbIotHelper::InstallGeoSatelliteMobility(satNodes.Get(0), 128.0, 35786.0);
    NbIotHelper::InstallGroundGeocentricMobility(gwNodes.Get(0), 37.5, 127.0, 0.0);
    NbIotHelper::InstallGroundGeocentricMobility(ueNodes.Get(0), 35.1, 129.0, 0.0);

    Ptr<NbIotHelper> helper = CreateObject<NbIotHelper>();
    helper->ConfigureNtn(payloadMode, NbIotNtnOrbitType::GEO, "Rural", 2170.0e6, 1980.0e6, false);
    helper->SetEnbMacAttribute("HarqFeedbackDisabled", BooleanValue(harqFeedbackDisabled));
    helper->SetEnbMacAttribute("NumHarqProcesses", UintegerValue(2));

    NetDeviceContainer enbDevs;
    Ptr<Node> serverNode;
    if (payloadMode == NbIotNtnPayloadMode::NTN_TRANSPARENT)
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
    helper->AssignStreams(enbDevs, ueDevs, 20);

    InternetStackHelper internet;
    internet.Install(serverNode);
    internet.Install(ueNodes);
    Ipv4InterfaceContainer ifaces = helper->AssignIpv4Addresses(enbDevs, ueDevs);
    auto energyModels = helper->InstallUeEnergyModel(ueDevs, 5000.0, 3.6);

    const uint16_t ulPort = 5000;
    const uint16_t dlPort = 6000;

    UdpServerHelper ulServer(ulPort);
    ApplicationContainer ulSrvApps = ulServer.Install(serverNode);
    ulSrvApps.Start(Seconds(0.0));
    ulSrvApps.Stop(Seconds(simTimeS));

    UdpServerHelper dlServer(dlPort);
    ApplicationContainer dlSrvApps = dlServer.Install(ueNodes.Get(0));
    dlSrvApps.Start(Seconds(0.0));
    dlSrvApps.Stop(Seconds(simTimeS));

    // Initial UL MO trigger from UE so RRC connection is established
    UdpClientHelper ulTrigger(ifaces.GetAddress(0), ulPort);
    ulTrigger.SetAttribute("MaxPackets", UintegerValue(1));
    ulTrigger.SetAttribute("Interval", TimeValue(Seconds(1.0)));
    ulTrigger.SetAttribute("PacketSize", UintegerValue(48));
    ApplicationContainer ulCliApps = ulTrigger.Install(ueNodes.Get(0));
    ulCliApps.Start(Seconds(0.6));
    ulCliApps.Stop(Seconds(simTimeS));

    // Stream DL UDP burst from Gateway/Sat to UE
    UdpClientHelper dlBurst(ifaces.GetAddress(1), dlPort);
    dlBurst.SetAttribute("MaxPackets", UintegerValue(numPackets));
    dlBurst.SetAttribute("Interval", TimeValue(MilliSeconds(50)));
    dlBurst.SetAttribute("PacketSize", UintegerValue(80));
    ApplicationContainer dlCliApps = dlBurst.Install(serverNode);
    dlCliApps.Start(Seconds(5.0));
    dlCliApps.Stop(Seconds(simTimeS - 1.0));

    Simulator::Stop(Seconds(simTimeS));
    Simulator::Run();

    auto enbDev = DynamicCast<NbIotEnbNetDevice>(enbDevs.Get(0));
    auto ueDev = DynamicCast<NbIotUeNetDevice>(ueDevs.Get(0));
    auto em = DynamicCast<NbIotUeEnergyModel>(energyModels.Get(0));
    auto dlSrvApp = DynamicCast<UdpServer>(dlSrvApps.Get(0));
    auto ntn = enbDev->GetPhy()->GetNtnModel();
    auto m = ntn->ComputeLinkMetrics(ueNodes.Get(0)->GetObject<MobilityModel>());
    auto dlHarq = enbDev->GetMac()->GetAggregateDlHarqStats();

    std::cout << std::fixed << std::setprecision(2);
    std::cout << "=== Rel-17 NB-IoT NTN GEO (35786 km, " << payloadMode << ") ===" << std::endl;
    std::cout << "Elevation: " << m.serviceElevationDeg << " deg, Total RTT: "
              << (m.totalRtt.GetSeconds() * 1000.0) << " ms"
              << ", K_offset: " << ntn->ComputeRecommendedKOffsetMs(ueNodes.Get(0)->GetObject<MobilityModel>())
              << " ms" << std::endl;
    std::cout << "HARQ Feedback Disabled: " << (harqFeedbackDisabled ? "YES" : "NO")
              << " (DL NewTx=" << dlHarq.newTxCount
              << ", ACKs=" << dlHarq.ackCount
              << ", FB-DisabledTx=" << dlHarq.feedbackDisabledTxCount << ")" << std::endl;
    std::cout << "UE DL UDP received: " << dlSrvApp->GetReceived() << " / " << numPackets
              << " packets"
              << ", UE Total Energy: " << std::setprecision(4) << em->GetTotalEnergyConsumption()
              << " J" << std::endl;

    Simulator::Destroy();
    return 0;
}
