/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

/**
 * @file
 * @ingroup nb-iot
 *
 * 3GPP Rel-17 NB-IoT NTN LEO satellite example using LeoCircularOrbitMobilityModel and
 * ThreeGppNTNPropagationLossModel. Supports both Transparent (bent-pipe: Ground Gateway <->
 * LEO Satellite <-> UE) and Regenerative (on-board eNB satellite) payload modes, GNSS open-loop
 * Timing Advance and Doppler pre-compensation, K_offset scheduling, and energy tracking.
 */

#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"
#include "ns3/nb-iot-helper.h"

#include <iomanip>
#include <iostream>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("NbIotNtnLeoExample");

int
main(int argc, char* argv[])
{
    std::string payloadModeStr = "transparent";
    std::string scenario = "Rural";
    double altitudeKm = 600.0;
    double inclinationDeg = 53.0;
    uint32_t numUes = 2;
    uint32_t numPackets = 3;
    double simTimeS = 15.0;
    bool gnssPreComp = true;
    bool harqFeedbackDisabled = false;

    CommandLine cmd(__FILE__);
    cmd.AddValue("payloadMode", "NTN payload mode: transparent or regenerative", payloadModeStr);
    cmd.AddValue("scenario", "TR 38.811 scenario: Rural, Suburban, Urban, DenseUrban", scenario);
    cmd.AddValue("altitudeKm", "LEO orbit altitude in km (e.g., 600 or 1200)", altitudeKm);
    cmd.AddValue("inclinationDeg", "LEO orbital inclination in degrees", inclinationDeg);
    cmd.AddValue("numUes", "Number of ground NB-IoT UEs", numUes);
    cmd.AddValue("numPackets", "UL UDP packets per UE", numPackets);
    cmd.AddValue("simTime", "Simulation time in seconds", simTimeS);
    cmd.AddValue("gnssPreComp", "Enable Rel-17 GNSS open-loop TA/Doppler pre-comp", gnssPreComp);
    cmd.AddValue("harqFeedbackDisabled", "Enable Rel-17 harq-FeedbackDisabled", harqFeedbackDisabled);
    cmd.Parse(argc, argv);

    const NbIotNtnPayloadMode payloadMode =
        (payloadModeStr == "regenerative") ? NbIotNtnPayloadMode::NTN_REGENERATIVE
                                           : NbIotNtnPayloadMode::NTN_TRANSPARENT;

    NodeContainer satNodes;
    satNodes.Create(1);
    NodeContainer gwNodes;
    gwNodes.Create(1);
    NodeContainer ueNodes;
    ueNodes.Create(numUes);

    // Place LEO satellite initially over (0 deg N, 0 deg E) moving NE at 53 deg inclination
    NbIotHelper::InstallLeoSatelliteMobility(satNodes.Get(0), altitudeKm, inclinationDeg, 0.0, 0.0);
    // Ground gateway at (0 deg N, 0 deg E)
    NbIotHelper::InstallGroundGeocentricMobility(gwNodes.Get(0), 0.0, 0.0, 0.0);
    // Place UEs within the satellite footprint (~1 to 3 deg from nadir)
    for (uint32_t i = 0; i < numUes; ++i)
    {
        NbIotHelper::InstallGroundGeocentricMobility(ueNodes.Get(i), 1.0 + 0.8 * i, 1.0 + 0.5 * i, 0.0);
    }

    Ptr<NbIotHelper> helper = CreateObject<NbIotHelper>();
    helper->ConfigureNtn(payloadMode, NbIotNtnOrbitType::LEO, scenario, 2170.0e6, 1980.0e6, false);
    helper->SetNtnAttribute("GnssPreCompensationEnabled", BooleanValue(gnssPreComp));
    helper->SetNtnAttribute("GnssPositionErrorStdM", DoubleValue(10.0));
    helper->SetNtnAttribute("OscillatorDriftPpm", DoubleValue(0.05));
    helper->SetEnbMacAttribute("HarqFeedbackDisabled", BooleanValue(harqFeedbackDisabled));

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
    helper->AssignStreams(enbDevs, ueDevs, 10);

    InternetStackHelper internet;
    internet.Install(serverNode);
    internet.Install(ueNodes);
    Ipv4InterfaceContainer ifaces = helper->AssignIpv4Addresses(enbDevs, ueDevs);
    auto energyModels = helper->InstallUeEnergyModel(ueDevs, 5000.0, 3.6);

    const uint16_t ulPort = 5000;
    UdpServerHelper ulServer(ulPort);
    ApplicationContainer srvApps = ulServer.Install(serverNode);
    srvApps.Start(Seconds(0.0));
    srvApps.Stop(Seconds(simTimeS));

    for (uint32_t i = 0; i < numUes; ++i)
    {
        UdpClientHelper ulClient(ifaces.GetAddress(0), ulPort);
        ulClient.SetAttribute("MaxPackets", UintegerValue(numPackets));
        ulClient.SetAttribute("Interval", TimeValue(Seconds(2.0)));
        ulClient.SetAttribute("PacketSize", UintegerValue(80));
        ApplicationContainer cliApps = ulClient.Install(ueNodes.Get(i));
        cliApps.Start(Seconds(0.5 + 0.3 * i));
        cliApps.Stop(Seconds(simTimeS - 1.0));
    }

    Simulator::Stop(Seconds(simTimeS));
    Simulator::Run();

    auto enbDev = DynamicCast<NbIotEnbNetDevice>(enbDevs.Get(0));
    auto ntn = enbDev->GetPhy()->GetNtnModel();
    auto ulSrvApp = DynamicCast<UdpServer>(srvApps.Get(0));

    std::cout << std::fixed << std::setprecision(2);
    std::cout << "=== Rel-17 NB-IoT NTN LEO (" << altitudeKm << " km, " << payloadMode << ") ==="
              << std::endl;
    std::cout << "GNSS Pre-Comp: " << (gnssPreComp ? "ON" : "OFF")
              << ", HARQ Feedback Disabled: " << (harqFeedbackDisabled ? "YES" : "NO")
              << ", Recommended K_offset: " << ntn->ComputeRecommendedKOffsetMs() << " ms"
              << std::endl;
    std::cout << "Server UL UDP received: " << ulSrvApp->GetReceived() << " / "
              << (numUes * numPackets) << " packets" << std::endl;

    for (uint32_t i = 0; i < numUes; ++i)
    {
        auto ue = DynamicCast<NbIotUeNetDevice>(ueDevs.Get(i));
        auto em = DynamicCast<NbIotUeEnergyModel>(energyModels.Get(i));
        auto m = ue->GetPhy()->GetLastNtnMetrics();
        std::cout << "  UE " << i << ": Elev=" << m.serviceElevationDeg << " deg"
                  << ", RTT=" << (m.totalRtt.GetSeconds() * 1000.0) << " ms"
                  << " (Feeder=" << (m.feederOneWayDelay.GetSeconds() * 1000.0) << " ms)"
                  << ", ServiceDoppler=" << m.serviceDopplerHz << " Hz"
                  << ", ResidualCFO=" << m.residualCfoHz << " Hz"
                  << ", ResidualTA=" << m.residualTimingErrorUs << " us"
                  << ", Energy=" << std::setprecision(4) << em->GetTotalEnergyConsumption() << " J"
                  << std::setprecision(2) << std::endl;
    }

    Simulator::Destroy();
    return 0;
}
