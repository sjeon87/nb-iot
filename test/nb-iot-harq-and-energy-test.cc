/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "ns3/basic-energy-source.h"
#include "ns3/nb-iot-energy-model.h"
#include "ns3/nb-iot-harq.h"
#include "ns3/nb-iot-phy.h"
#include "ns3/nb-iot-rrc.h"
#include "ns3/node.h"
#include "ns3/simulator.h"
#include "ns3/test.h"

using namespace ns3;

/**
 * @ingroup nb-iot-tests
 * @brief Verify multi-process HARQ, Chase soft-combining, and Rel-17 NTN feedback disabling.
 */
class NbIotHarqManagerTestCase : public TestCase
{
  public:
    NbIotHarqManagerTestCase()
        : TestCase("NB-IoT HARQ multi-process lifecycle and Rel-17 NTN feedback disabling")
    {
    }

  private:
    void DoRun() override
    {
        Ptr<NbIotHarqManager> harq = CreateObject<NbIotHarqManager>();
        harq->SetNumProcesses(2);
        harq->SetMaxRetx(2);

        // Standard HARQ enabled: allocate both processes -> all busy
        auto p0 = harq->AllocateFreeProcess();
        NS_TEST_ASSERT_MSG_EQ(p0.has_value(), true, "Process 0 should be free");
        NbIotDci dci;
        bool ndi0 = harq->RecordNewTx(p0.value(), Create<Packet>(32), dci, MilliSeconds(100));

        auto p1 = harq->AllocateFreeProcess();
        NS_TEST_ASSERT_MSG_EQ(p1.has_value(), true, "Process 1 should be free");
        harq->RecordNewTx(p1.value(), Create<Packet>(32), dci, MilliSeconds(100));

        NS_TEST_ASSERT_MSG_EQ(harq->AreAllProcessesBusy(), true, "Both HARQ processes must be busy");

        // NACK on p0 triggers retransmission; after maxRetx (2 retx = 3 total attempts) drops TB
        NS_TEST_ASSERT_MSG_EQ(harq->HandleNack(p0.value()), true, "First NACK must schedule retx");
        NS_TEST_ASSERT_MSG_EQ(harq->GetPendingRetxProcess().value(), p0.value(), "p0 pending retx");
        Ptr<Packet> retx1 = harq->RecordRetx(p0.value(), dci, MilliSeconds(100));
        NS_TEST_ASSERT_MSG_NE(retx1, nullptr, "Retx 1 must return buffered packet");
        NS_TEST_ASSERT_MSG_EQ(harq->GetProcess(p0.value()).ndi, ndi0, "Retx must keep same NDI");

        NS_TEST_ASSERT_MSG_EQ(harq->HandleNack(p0.value()), true, "Second NACK must schedule retx");
        Ptr<Packet> retx2 = harq->RecordRetx(p0.value(), dci, MilliSeconds(100));
        NS_TEST_ASSERT_MSG_NE(retx2, nullptr, "Retx 2 must return buffered packet");

        // 3rd NACK exceeds maxRetx=2 -> drop and free process
        NS_TEST_ASSERT_MSG_EQ(harq->HandleNack(p0.value()), false, "Third NACK must drop TB");
        NS_TEST_ASSERT_MSG_EQ(harq->GetStats().droppedCount, 1, "Dropped count must be 1");
        NS_TEST_ASSERT_MSG_EQ(harq->AreAllProcessesBusy(), false, "p0 must be free after drop");

        // ACK on p1 frees it
        harq->HandleAck(p1.value());
        NS_TEST_ASSERT_MSG_EQ(harq->GetStats().ackCount, 1, "ACK count must be 1");

        // Chase-combining soft SINR buffer
        NS_TEST_ASSERT_MSG_EQ_TOL(harq->GetRxPriorSinrLinear(0, true), 0.0, 1e-9, "Initial prior 0");
        harq->UpdateRxCombiningState(0, true, 1.5, false);
        NS_TEST_ASSERT_MSG_EQ_TOL(harq->GetRxPriorSinrLinear(0, true),
                                  1.5,
                                  1e-9,
                                  "Same NDI must return stored failed SINR");
        NS_TEST_ASSERT_MSG_EQ_TOL(harq->GetRxPriorSinrLinear(0, false),
                                  0.0,
                                  1e-9,
                                  "Toggled NDI must flush prior soft SINR");

        // Rel-17 NTN HARQ feedback disabled mode: process frees immediately without RTT stall
        harq->SetAllFeedbackDisabled(true);
        for (int i = 0; i < 10; ++i)
        {
            auto pid = harq->AllocateFreeProcess();
            NS_TEST_ASSERT_MSG_EQ(pid.has_value(),
                                  true,
                                  "Feedback-disabled HARQ must never stall waiting for ACK");
            harq->RecordNewTx(pid.value(), Create<Packet>(32), dci, MilliSeconds(600));
        }
        NS_TEST_ASSERT_MSG_EQ(harq->GetStats().feedbackDisabledTxCount,
                              10,
                              "All 10 feedback-disabled TXs must be counted");

        Simulator::Destroy();
    }
};

/**
 * @ingroup nb-iot-tests
 * @brief Verify RRC PSM/eDRX state transitions and NbIotUeEnergyModel Joule accounting.
 */
class NbIotPsmEdrxAndEnergyTestCase : public TestCase
{
  public:
    NbIotPsmEdrxAndEnergyTestCase()
        : TestCase("NB-IoT RRC PSM and eDRX state transitions and NbIotUeEnergyModel accounting")
    {
    }

  private:
    void DoRun() override
    {
        // Node A: PSM + eDRX enabled
        Ptr<Node> nodePsm = CreateObject<Node>();
        Ptr<NbIotUePhy> phyPsm = CreateObject<NbIotUePhy>();
        Ptr<NbIotUeRrc> rrcPsm = CreateObject<NbIotUeRrc>();
        rrcPsm->SetPhy(phyPsm);
        rrcPsm->SetPsmEnabled(true);
        rrcPsm->SetEdrxEnabled(true);
        rrcPsm->SetInactivityTimer(Seconds(1.0));
        rrcPsm->SetT3324(Seconds(4.0));
        rrcPsm->SetT3412(Seconds(100.0));
        rrcPsm->SetEdrxCycle(Seconds(2.0));
        rrcPsm->SetEdrxPtw(Seconds(0.5));

        Ptr<energy::BasicEnergySource> srcPsm = CreateObject<energy::BasicEnergySource>();
        srcPsm->SetInitialEnergy(1000.0);
        srcPsm->SetSupplyVoltage(3.6);
        srcPsm->SetNode(nodePsm);
        nodePsm->AggregateObject(srcPsm);

        Ptr<NbIotUeEnergyModel> emPsm = CreateObject<NbIotUeEnergyModel>();
        emPsm->SetEnergySource(srcPsm);
        srcPsm->AppendDeviceEnergyModel(emPsm);
        emPsm->AttachToPhy(phyPsm);

        // Node B: No PSM / No eDRX (stays active-idle throughout)
        Ptr<Node> nodeActive = CreateObject<Node>();
        Ptr<NbIotUePhy> phyActive = CreateObject<NbIotUePhy>();
        Ptr<NbIotUeRrc> rrcActive = CreateObject<NbIotUeRrc>();
        rrcActive->SetPhy(phyActive);
        rrcActive->SetPsmEnabled(false);
        rrcActive->SetEdrxEnabled(false);
        rrcActive->SetInactivityTimer(Seconds(1.0));

        Ptr<energy::BasicEnergySource> srcActive = CreateObject<energy::BasicEnergySource>();
        srcActive->SetInitialEnergy(1000.0);
        srcActive->SetSupplyVoltage(3.6);
        srcActive->SetNode(nodeActive);
        nodeActive->AggregateObject(srcActive);

        Ptr<NbIotUeEnergyModel> emActive = CreateObject<NbIotUeEnergyModel>();
        emActive->SetEnergySource(srcActive);
        srcActive->AppendDeviceEnergyModel(emActive);
        emActive->AttachToPhy(phyActive);

        // Simulate connection at t=0.1s, then silence for 30s so Node A enters eDRX and then PSM
        Simulator::Schedule(Seconds(0.1), &NbIotUeRrc::NotifyConnected, rrcPsm, 1001);
        Simulator::Schedule(Seconds(0.1), &NbIotUeRrc::NotifyConnected, rrcActive, 1002);

        NbIotRrcState rrcStateAt3s = NbIotRrcState::RRC_CONNECTED;
        NbIotRrcState rrcStateAt10s = NbIotRrcState::RRC_CONNECTED;
        NbIotPhyState phyStateAt10s = NbIotPhyState::IDLE;

        Simulator::Schedule(Seconds(3.0), [&]() { rrcStateAt3s = rrcPsm->GetState(); });
        Simulator::Schedule(Seconds(10.0), [&]() {
            rrcStateAt10s = rrcPsm->GetState();
            phyStateAt10s = phyPsm->GetState();
        });

        Simulator::Stop(Seconds(30.0));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_EQ(rrcStateAt3s,
                              NbIotRrcState::RRC_IDLE,
                              "At t=3s (after 1s inactivity), UE must be in RRC_IDLE (T3324)");
        NS_TEST_ASSERT_MSG_EQ(rrcStateAt10s,
                              NbIotRrcState::RRC_SUSPENDED,
                              "At t=10s (after 4s T3324), UE must enter RRC_SUSPENDED (PSM)");
        NS_TEST_ASSERT_MSG_EQ(phyStateAt10s,
                              NbIotPhyState::PSM_SLEEP,
                              "At t=10s, PHY must be in PSM_SLEEP");

        const double energyPsm = emPsm->GetTotalEnergyConsumption();
        const double energyActive = emActive->GetTotalEnergyConsumption();
        NS_TEST_ASSERT_MSG_GT(energyPsm, 0.0, "PSM UE must consume positive energy");
        NS_TEST_ASSERT_MSG_LT(energyPsm,
                              energyActive * 0.25,
                              "PSM+eDRX UE must consume < 25% energy of always-idle UE over 30 s");

        Simulator::Destroy();
    }
};

/**
 * @ingroup nb-iot-tests
 * @brief Test suite for NB-IoT HARQ, PSM/eDRX RRC, and energy model.
 */
class NbIotHarqAndEnergyTestSuite : public TestSuite
{
  public:
    NbIotHarqAndEnergyTestSuite()
        : TestSuite("nb-iot-harq-and-energy", Type::UNIT)
    {
        AddTestCase(new NbIotHarqManagerTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new NbIotPsmEdrxAndEnergyTestCase(), TestCase::Duration::QUICK);
    }
};

static NbIotHarqAndEnergyTestSuite g_nbIotHarqAndEnergyTestSuite;
