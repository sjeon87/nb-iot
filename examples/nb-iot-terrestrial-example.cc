/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

/**
 * @file
 * @ingroup nb-iot
 *
 * Terrestrial NB-IoT example demonstrating multi-UE operation across Coverage Enhancement
 * levels (CE0, CE1, CE2), 4-step NPRACH Random Access, bi-directional UDP/IPv4 traffic with
 * segmentation/reassembly, and PSM/eDRX energy consumption accounting.
 */

#include "ns3/applications-module.h"
#include "ns3/core-module.h"
#include "ns3/internet-module.h"
#include "ns3/mobility-module.h"
#include "ns3/nb-iot-helper.h"

#include <iomanip>
#include <iostream>
#include <vector>

using namespace ns3;

NS_LOG_COMPONENT_DEFINE("NbIotTerrestrialExample");

int
main(int argc, char* argv[])
{
    uint32_t numUes = 3;
    double simTimeS = 40.0;
    uint32_t payloadBytes = 48;
    bool psmEnabled = true;
    bool edrxEnabled = true;

    CommandLine cmd(__FILE__);
    cmd.AddValue("numUes", "Number of NB-IoT UEs spread across CE0-CE2", numUes);
    cmd.AddValue("simTime", "Simulation duration (seconds)", simTimeS);
    cmd.AddValue("payloadBytes", "UDP payload size in bytes", payloadBytes);
    cmd.AddValue("psmEnabled", "Enable PSM deep sleep (T3324/T3412)", psmEnabled);
    cmd.AddValue("edrxEnabled", "Enable extended DRX sleep cycles", edrxEnabled);
    cmd.Parse(argc, argv);

    NodeContainer enbNodes;
    enbNodes.Create(1);
    NodeContainer ueNodes;
    ueNodes.Create(numUes);

    auto enbMob = CreateObject<ConstantPositionMobilityModel>();
    enbMob->SetPosition(Vector(0.0, 0.0, 30.0));
    enbNodes.Get(0)->AggregateObject(enbMob);

    // Spread UEs across CE0 (~500 m), CE1 (~4800 m), and CE2 (~9200 m)
    for (uint32_t i = 0; i < numUes; ++i)
    {
        double frac = (numUes > 1) ? static_cast<double>(i) / static_cast<double>(numUes - 1) : 0.0;
        double distM = 500.0 + frac * 8700.0;
        auto ueMob = CreateObject<ConstantPositionMobilityModel>();
        ueMob->SetPosition(Vector(distM, 0.0, 1.5));
        ueNodes.Get(i)->AggregateObject(ueMob);
    }

    Ptr<NbIotHelper> helper = CreateObject<NbIotHelper>();
    helper->ConfigureTerrestrial(925.0e6, 880.0e6, NbIotDeploymentMode::STANDALONE);
    helper->SetPathlossModelAttribute("ReferenceLoss", DoubleValue(42.0));
    helper->SetUeRrcAttribute("PsmEnabled", BooleanValue(psmEnabled));
    helper->SetUeRrcAttribute("EdrxEnabled", BooleanValue(edrxEnabled));
    helper->SetUeRrcAttribute("InactivityTimer", TimeValue(Seconds(5.0)));
    helper->SetEnbMacAttribute("UeInactivityTimer", TimeValue(Seconds(5.0)));
    helper->SetUeRrcAttribute("T3324", TimeValue(Seconds(3.0)));
    helper->SetUeRrcAttribute("T3412", TimeValue(Seconds(60.0)));

    NetDeviceContainer enbDevs = helper->InstallEnbDevice(enbNodes);
    NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
    helper->Attach(ueDevs, enbDevs.Get(0));
    helper->AssignStreams(enbDevs, ueDevs, 1);

    InternetStackHelper internet;
    internet.Install(enbNodes);
    internet.Install(ueNodes);
    Ipv4InterfaceContainer ifaces = helper->AssignIpv4Addresses(enbDevs, ueDevs);
    auto energyModels = helper->InstallUeEnergyModel(ueDevs, 5000.0, 3.6);

    const uint16_t ulPort = 5000;
    UdpServerHelper ulServer(ulPort);
    ApplicationContainer srvApps = ulServer.Install(enbNodes.Get(0));
    srvApps.Start(Seconds(0.0));
    srvApps.Stop(Seconds(simTimeS));

    for (uint32_t i = 0; i < numUes; ++i)
    {
        UdpClientHelper ulClient(ifaces.GetAddress(0), ulPort);
        ulClient.SetAttribute("MaxPackets", UintegerValue(3));
        ulClient.SetAttribute("Interval", TimeValue(Seconds(2.0)));
        ulClient.SetAttribute("PacketSize", UintegerValue(payloadBytes));
        ApplicationContainer cliApps = ulClient.Install(ueNodes.Get(i));
        cliApps.Start(Seconds(0.5 + 0.25 * i));
        cliApps.Stop(Seconds(simTimeS - 1.0));
    }

    Simulator::Stop(Seconds(simTimeS));
    Simulator::Run();

    auto enbDev = DynamicCast<NbIotEnbNetDevice>(enbDevs.Get(0));
    auto ulSrvApp = DynamicCast<UdpServer>(srvApps.Get(0));

    std::cout << "=== Terrestrial NB-IoT Summary ===" << std::endl;
    std::cout << "eNB UL UDP received: " << ulSrvApp->GetReceived() << " / " << (numUes * 3)
              << " packets" << std::endl;
    std::cout << "eNB Completed RAs: " << enbDev->GetMac()->GetCompletedRaCount()
              << ", NPRACH Collisions: " << enbDev->GetPhy()->GetNprachCollisionCount()
              << std::endl;

    std::cout << std::fixed << std::setprecision(3);
    for (uint32_t i = 0; i < numUes; ++i)
    {
        auto ue = DynamicCast<NbIotUeNetDevice>(ueDevs.Get(i));
        auto em = DynamicCast<NbIotUeEnergyModel>(energyModels.Get(i));
        std::cout << "  UE " << i << " (IMSI " << ue->GetImsi() << "): "
                  << "CE=" << ue->GetMac()->GetCurrentCeLevel()
                  << ", RSRP=" << ue->GetPhy()->GetLastRsrpDbm() << " dBm"
                  << ", RA_attempts=" << ue->GetMac()->GetTotalRaAttempts()
                  << ", TotalEnergy=" << em->GetTotalEnergyConsumption() << " J"
                  << " (TX=" << em->GetTxEnergyJ() << " J, PSM=" << (em->GetPsmEnergyJ() * 1e6)
                  << " uJ)" << std::endl;
    }

    Simulator::Destroy();
    return 0;
}
