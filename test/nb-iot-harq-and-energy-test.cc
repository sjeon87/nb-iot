/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "ns3/basic-energy-source.h"
#include "ns3/constant-position-mobility-model.h"
#include "ns3/multi-model-spectrum-channel.h"
#include "ns3/nb-iot-energy-model.h"
#include "ns3/nb-iot-harq.h"
#include "ns3/nb-iot-helper.h"
#include "ns3/nb-iot-mac-header.h"
#include "ns3/nb-iot-mac.h"
#include "ns3/nb-iot-phy.h"
#include "ns3/nb-iot-rrc.h"
#include "ns3/nb-iot-spectrum-signal-parameters.h"
#include "ns3/node.h"
#include "ns3/propagation-delay-model.h"
#include "ns3/propagation-loss-model.h"
#include "ns3/simulator.h"
#include "ns3/test.h"

#include <cmath>
#include <cstdint>
#include <functional>
#include <vector>

using namespace ns3;

namespace
{

/**
 * @brief RAII guard that disposes tracked ns-3 objects and calls Simulator::Destroy() before
 * stack-allocated trace observers leave scope.
 */
struct SimulatorCleanupGuard
{
    std::vector<Ptr<Object>> objects; ///< ns-3 objects to dispose on scope exit

    /**
     * @brief Register an ns-3 object to be disposed before Simulator::Destroy().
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

    ~SimulatorCleanupGuard()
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
 * @brief Recorded uplink burst metadata observed on the UL SpectrumChannel.
 */
struct UlBurstRecord
{
    Time txTime;                  ///< Transmission start timestamp
    NbIotChannelType channelType; ///< Physical channel type
    bool hasMacHeader;            ///< True if a MAC header was decoded
    NbIotMacPduType pduType;      ///< Decoded MAC PDU type (valid when hasMacHeader is true)
    bool isMsg3;                  ///< True if DCI indicates Msg3 or PDU type is MSG3_RRC_REQ
    uint16_t rnti;                ///< Transmitted RNTI
    uint8_t harqProcessId;        ///< Signaled HARQ process ID
    bool ndi;                     ///< Signaled NDI bit
};

/**
 * @brief Passive DL/UL SpectrumChannel observer enforcing that every UE NPUSCH_F1 burst has a
 * preceding eNB grant (RAR for Msg3 or DCI_N0 for data/granted BSR) per 3GPP TS 36.321 Sec. 5.4.4.
 */
struct GrantAndUlTxObserver
{
    uint32_t dciN0GrantCount{0};        ///< Total DCI_N0 grants transmitted on DL NPDCCH
    uint32_t rarGrantCount{0};          ///< Total RAR Msg3 grants transmitted on DL NPDSCH
    uint32_t availableDciN0Grants{0};   ///< Unconsumed DCI_N0 grants
    uint32_t availableRarMsg3Grants{0}; ///< Unconsumed RAR Msg3 grants
    uint32_t nprachTxCount{0};          ///< Total UE NPRACH preambles transmitted
    uint32_t ungrantedNpuschCount{0};   ///< NPUSCH_F1 bursts sent without a matching eNB grant
    uint32_t ungrantedBsrCount{0};      ///< Standalone BSR NPUSCH_F1 bursts sent without DCI_N0
    uint32_t ulDataSegTxCount{0};       ///< Transmitted UL DATA_SEGMENT bursts
    uint16_t lastRarAssignedRnti{0};    ///< Most recent temporary/C-RNTI assigned in RAR
    bool hasFirstDciN0{false};          ///< True once first DCI_N0 grant is observed
    NbIotDci firstDciN0{};              ///< First observed DCI_N0 grant
    std::vector<UlBurstRecord> ulEvents;///< Chronological UL transmissions

    /// Optional callback triggered once when the first DCI_N0 grant is observed on DL.
    std::function<void(NbIotDci)> onFirstDciN0;

    /**
     * @brief Observe downlink SpectrumChannel transmissions to track eNB UL grants and RARs.
     *
     * @param params Transmitted spectrum signal parameters.
     */
    void OnDlTx(Ptr<SpectrumSignalParameters> params)
    {
        auto nb = DynamicCast<NbIotSpectrumSignalParameters>(params);
        if (!nb)
        {
            return;
        }
        if (nb->channelType == NbIotChannelType::NPDCCH &&
            nb->dci.format == NbIotDciFormat::DCI_N0 && nb->dci.rnti != 0)
        {
            dciN0GrantCount++;
            availableDciN0Grants++;
            if (!hasFirstDciN0)
            {
                hasFirstDciN0 = true;
                firstDciN0 = nb->dci;
                if (onFirstDciN0)
                {
                    onFirstDciN0(nb->dci);
                }
            }
            return;
        }
        if (nb->channelType == NbIotChannelType::NPDSCH)
        {
            bool isRar = nb->dci.isRar;
            if (nb->packet && nb->packet->GetSize() >= NbIotMacHeader::GetMinSerializedSize())
            {
                Ptr<Packet> copy = nb->packet->Copy();
                NbIotMacHeader hdr;
                copy->RemoveHeader(hdr);
                if (hdr.GetPduType() == NbIotMacPduType::RAR)
                {
                    isRar = true;
                    lastRarAssignedRnti = hdr.GetAssignedRnti();
                }
            }
            if (isRar)
            {
                rarGrantCount++;
                availableRarMsg3Grants++;
            }
        }
    }

    /**
     * @brief Observe uplink SpectrumChannel transmissions and verify grant authorization.
     *
     * @param params Transmitted spectrum signal parameters.
     */
    void OnUlTx(Ptr<SpectrumSignalParameters> params)
    {
        auto nb = DynamicCast<NbIotSpectrumSignalParameters>(params);
        if (!nb)
        {
            return;
        }

        bool hasHdr = false;
        NbIotMacPduType pduType = NbIotMacPduType::DATA_SEGMENT;
        if (nb->channelType == NbIotChannelType::NPUSCH_F1 && nb->packet &&
            nb->packet->GetSize() >= NbIotMacHeader::GetMinSerializedSize())
        {
            Ptr<Packet> copy = nb->packet->Copy();
            NbIotMacHeader hdr;
            copy->RemoveHeader(hdr);
            hasHdr = true;
            pduType = hdr.GetPduType();
        }

        const bool isMsg3 =
            nb->dci.isMsg3 || (hasHdr && pduType == NbIotMacPduType::MSG3_RRC_REQ);

        ulEvents.push_back({Simulator::Now(),
                            nb->channelType,
                            hasHdr,
                            pduType,
                            isMsg3,
                            nb->rnti,
                            nb->harqProcessId,
                            nb->ndi});

        if (nb->channelType == NbIotChannelType::NPRACH)
        {
            nprachTxCount++;
            return;
        }

        if (nb->channelType == NbIotChannelType::NPUSCH_F1)
        {
            if (hasHdr && pduType == NbIotMacPduType::DATA_SEGMENT)
            {
                ulDataSegTxCount++;
            }
            if (isMsg3)
            {
                if (availableRarMsg3Grants > 0)
                {
                    availableRarMsg3Grants--;
                }
                else
                {
                    ungrantedNpuschCount++;
                }
            }
            else
            {
                if (availableDciN0Grants > 0)
                {
                    availableDciN0Grants--;
                }
                else
                {
                    ungrantedNpuschCount++;
                    if (hasHdr && pduType == NbIotMacPduType::BSR)
                    {
                        ungrantedBsrCount++;
                    }
                }
            }
        }
    }
};

/**
 * @brief Tracker for reassembled UL SDUs delivered by NbIotEnbMac.
 */
struct UlSduRxObserver
{
    uint32_t rxPackets{0}; ///< Count of received UL SDUs
    uint32_t rxBytes{0};   ///< Cumulative received UL SDU bytes

    /**
     * @brief Record a received UL SDU from NbIotEnbMac.
     *
     * @param imsi Source UE IMSI.
     * @param rnti Source UE C-RNTI.
     * @param pkt Reassembled UL SDU packet.
     */
    void HandleUlSdu(uint64_t /* imsi */, uint16_t /* rnti */, Ptr<Packet> pkt)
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
 * @brief Recorded PHY RxTrace outcome.
 */
struct PhyRxOutcome
{
    uint16_t rnti;                ///< Burst RNTI
    NbIotChannelType channelType; ///< Physical channel type
    double combinedSinrDb;        ///< Effective combined SINR (dB)
    double bler;                  ///< Computed BLER
    bool success;                 ///< Decoding outcome
};

/**
 * @brief Passive observer for NbIotPhy RxTrace events.
 */
struct PhyRxObserver
{
    std::vector<PhyRxOutcome> outcomes; ///< Chronological RxTrace records

    /**
     * @brief Record a PHY reception outcome.
     *
     * @param cellId Cell identifier.
     * @param rnti Target or source RNTI.
     * @param ch Channel type.
     * @param sinrDb Effective combined SINR in dB.
     * @param bler Computed error probability.
     * @param success True if decoded successfully.
     */
    void OnRx(uint16_t /* cellId */,
              uint16_t rnti,
              NbIotChannelType ch,
              double sinrDb,
              double bler,
              bool success)
    {
        outcomes.push_back({rnti, ch, sinrDb, bler, success});
    }
};

/**
 * @brief Adapter exposing NbIotHarqManager Chase-combining methods to NbIotEnbPhy UL callbacks.
 */
struct SingleUeUlHarqAdapter
{
    Ptr<NbIotHarqManager> harq; ///< Backing HARQ manager for the test UE

    /**
     * @brief Query prior UL HARQ Chase-combining SINR (linear).
     *
     * @param rnti UE C-RNTI.
     * @param harqId HARQ process ID.
     * @param ndi NDI bit.
     * @return Stored prior linear SINR.
     */
    double GetPriorSinr(uint16_t /* rnti */, uint8_t harqId, bool ndi)
    {
        return harq ? harq->GetRxPriorSinrLinear(harqId, ndi) : 0.0;
    }

    /**
     * @brief Update UL HARQ Chase-combining soft-buffer state.
     *
     * @param rnti UE C-RNTI.
     * @param harqId HARQ process ID.
     * @param ndi NDI bit.
     * @param combinedSinrLin Combined linear SINR.
     * @param success Decoding outcome.
     */
    void UpdateSinr(uint16_t /* rnti */,
                    uint8_t harqId,
                    bool ndi,
                    double combinedSinrLin,
                    bool success)
    {
        if (harq)
        {
            harq->UpdateRxCombiningState(harqId, ndi, combinedSinrLin, success);
        }
    }
};

} // namespace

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
 * @brief Verify 3GPP TS 36.321 Sec. 5.4.4/5.4.5 connected-mode RA-SR and granted-only NPUSCH_F1.
 *
 * Ensures that an RRC_CONNECTED UE with no UL grant initiates Random Access Scheduling Request
 * (RA-SR) over NPRACH instead of transmitting ungranted standalone BSR bursts on NPUSCH_F1, and
 * that every NPUSCH_F1 burst across normal and small-TB transfers is preceded by a real eNB grant
 * (RAR for Msg3 or DCI_N0 for data/granted BSR).
 */
class NbIotConnectedRaSrAndGrantedNpuschTestCase : public TestCase
{
  public:
    NbIotConnectedRaSrAndGrantedNpuschTestCase()
        : TestCase("NB-IoT TS 36.321 Sec. 5.4.4 and 5.4.5 connected-mode RA-SR and granted "
                   "NPUSCH_F1")
    {
    }

  private:
    /**
     * @brief Verify connected-mode new UL SDU arrival uses NPRACH RA-SR with zero ungranted
     * NPUSCH_F1 transmissions.
     */
    void VerifyConnectedModeRaSr()
    {
        GrantAndUlTxObserver observer;
        UlSduRxObserver ulRx;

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

        NetDeviceContainer enbDevs = helper->InstallEnbDevice(enbNodes);
        NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
        helper->Attach(ueDevs, enbDevs.Get(0));
        helper->AssignStreams(enbDevs, ueDevs, 800);

        auto enbDev = DynamicCast<NbIotEnbNetDevice>(enbDevs.Get(0));
        auto ueDev = DynamicCast<NbIotUeNetDevice>(ueDevs.Get(0));

        bool connectedBeforeSdu2 = false;
        uint16_t rntiBeforeSdu2 = 0;
        uint32_t rxPacketsBeforeSdu2 = 0;
        uint32_t rxBytesBeforeSdu2 = 0;
        uint32_t nprachBeforeSdu2 = 0;
        uint32_t raAttemptsBeforeSdu2 = 0;
        size_t ulEventCountBeforeSdu2 = 0;

        SimulatorCleanupGuard cleanup;
        cleanup.Track(helper);
        cleanup.Track(enbDev);
        cleanup.Track(ueDev);

        helper->GetDownlinkChannel()->TraceConnectWithoutContext(
            "TxSigParams",
            MakeCallback(&GrantAndUlTxObserver::OnDlTx, &observer));
        helper->GetUplinkChannel()->TraceConnectWithoutContext(
            "TxSigParams",
            MakeCallback(&GrantAndUlTxObserver::OnUlTx, &observer));
        enbDev->GetMac()->SetUlSduRxCallback(MakeCallback(&UlSduRxObserver::HandleUlSdu, &ulRx));

        // Phase 1: Initial RA + SDU 1 (40 bytes).
        Simulator::Schedule(MilliSeconds(100),
                            &NbIotUeMac::EnqueueUlSdu,
                            ueDev->GetMac(),
                            Create<Packet>(40));

        Simulator::Schedule(Seconds(2.0), [&]() {
            connectedBeforeSdu2 = ueDev->GetMac()->IsConnected();
            rntiBeforeSdu2 = ueDev->GetMac()->GetRnti();
            rxPacketsBeforeSdu2 = ulRx.rxPackets;
            rxBytesBeforeSdu2 = ulRx.rxBytes;
            nprachBeforeSdu2 = observer.nprachTxCount;
            raAttemptsBeforeSdu2 = ueDev->GetMac()->GetTotalRaAttempts();
            ulEventCountBeforeSdu2 = observer.ulEvents.size();
        });

        // Phase 2: While still RRC_CONNECTED (before 10 s inactivity release) and with no pending
        // UL grant, enqueue SDU 2 (48 bytes). UE must trigger RA-SR via NPRACH, not ungranted BSR.
        Simulator::Schedule(Seconds(2.5),
                            &NbIotUeMac::EnqueueUlSdu,
                            ueDev->GetMac(),
                            Create<Packet>(48));

        Simulator::Stop(Seconds(6.0));
        Simulator::Run();

        const bool connectedAfterSdu2 = ueDev->GetMac()->IsConnected();
        const uint32_t raAttemptsAfterSdu2 = ueDev->GetMac()->GetTotalRaAttempts();

        NS_TEST_ASSERT_MSG_EQ(connectedBeforeSdu2,
                              true,
                              "UE must be RRC_CONNECTED after first UL SDU completes");
        NS_TEST_ASSERT_MSG_NE(rntiBeforeSdu2, 0u, "Connected UE must hold a valid C-RNTI");
        NS_TEST_ASSERT_MSG_EQ(rxPacketsBeforeSdu2,
                              1u,
                              "First UL SDU must be delivered before phase 2");
        NS_TEST_ASSERT_MSG_EQ(rxBytesBeforeSdu2,
                              40u,
                              "First UL SDU byte count must match 40 bytes");

        NS_TEST_EXPECT_MSG_EQ(observer.ungrantedNpuschCount,
                              0u,
                              "UE must never transmit NPUSCH_F1 without a preceding RAR or DCI_N0");
        NS_TEST_EXPECT_MSG_EQ(observer.ungrantedBsrCount,
                              0u,
                              "UE must never transmit an ungranted standalone BSR on NPUSCH_F1");
        NS_TEST_EXPECT_MSG_GT(observer.nprachTxCount,
                              nprachBeforeSdu2,
                              "Connected UE with no UL grant must initiate RA-SR on NPRACH");
        NS_TEST_EXPECT_MSG_GT(raAttemptsAfterSdu2,
                              raAttemptsBeforeSdu2,
                              "Connected-mode RA-SR must increment UE MAC RA attempt count");

        bool foundPostSdu2Ul = false;
        NbIotChannelType firstPostSdu2Ch = NbIotChannelType::NPUSCH_F1;
        for (size_t i = ulEventCountBeforeSdu2; i < observer.ulEvents.size(); ++i)
        {
            if (observer.ulEvents[i].txTime >= Seconds(2.5))
            {
                foundPostSdu2Ul = true;
                firstPostSdu2Ch = observer.ulEvents[i].channelType;
                break;
            }
        }
        NS_TEST_EXPECT_MSG_EQ(foundPostSdu2Ul,
                              true,
                              "New UL SDU in connected mode must trigger UL activity");
        NS_TEST_EXPECT_MSG_EQ(firstPostSdu2Ch,
                              NbIotChannelType::NPRACH,
                              "First UL burst after connected-mode SDU arrival must be NPRACH "
                              "(RA-SR), not ungranted NPUSCH_F1");

        NS_TEST_EXPECT_MSG_EQ(connectedAfterSdu2,
                              true,
                              "UE must remain RRC_CONNECTED after RA-SR data transfer");
        NS_TEST_EXPECT_MSG_EQ(ulRx.rxPackets,
                              2u,
                              "eNB must receive both initial and RA-SR-triggered UL SDUs");
        NS_TEST_EXPECT_MSG_EQ(ulRx.rxBytes,
                              88u,
                              "Total reassembled UL SDU bytes must equal 40 + 48 bytes");
    }

    /**
     * @brief Verify small 32-bit UL TB (piggybacked BSR omitted) with mid-transfer SDU arrival
     * never sends ungranted NPUSCH_F1 BSR and preserves partial SDU reassembly across RA-SR.
     */
    void VerifySmallTbMidTransferNoUngrantedBsr()
    {
        GrantAndUlTxObserver observer;
        UlSduRxObserver ulRx;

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

        auto ceConfigs = NbIotSpec::GetDefaultTerrestrialCeConfigs();
        // 32-bit (4-byte) UL TB: 3B MAC+SAR header + 1B payload omits piggybacked Short BSR.
        ceConfigs[0].nprachPeriodicityMs = 80;
        ceConfigs[0].nprachRepetitions = 1;
        ceConfigs[0].npdcchRepetitions = 1;
        ceConfigs[0].npdschRepetitions = 1;
        ceConfigs[0].npuschRepetitions = 1;
        ceConfigs[0].defaultUlMcs = 0;
        ceConfigs[0].defaultUlRuIndex = 1; // 32 bits = 4 bytes
        ceConfigs[0].defaultUlTones = 1;   // 16 ms per 2-RU TB so SDU 1 spans >160 ms
        ceConfigs[0].ulScs = NbIotSubcarrierSpacing::SCS_15_KHZ;

        Ptr<NbIotHelper> helper = CreateObject<NbIotHelper>();
        helper->ConfigureTerrestrial(925.0e6, 880.0e6, NbIotDeploymentMode::STANDALONE);
        helper->SetCeConfigs(ceConfigs);

        NetDeviceContainer enbDevs = helper->InstallEnbDevice(enbNodes);
        NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
        helper->Attach(ueDevs, enbDevs.Get(0));
        helper->AssignStreams(enbDevs, ueDevs, 801);

        auto enbDev = DynamicCast<NbIotEnbNetDevice>(enbDevs.Get(0));
        auto ueDev = DynamicCast<NbIotUeNetDevice>(ueDevs.Get(0));
        ueDev->GetMac()->SetForcedCeLevel(NbIotCoverageLevel::CE0);

        SimulatorCleanupGuard cleanup;
        cleanup.Track(helper);
        cleanup.Track(enbDev);
        cleanup.Track(ueDev);

        helper->GetDownlinkChannel()->TraceConnectWithoutContext(
            "TxSigParams",
            MakeCallback(&GrantAndUlTxObserver::OnDlTx, &observer));
        helper->GetUplinkChannel()->TraceConnectWithoutContext(
            "TxSigParams",
            MakeCallback(&GrantAndUlTxObserver::OnUlTx, &observer));
        enbDev->GetMac()->SetUlSduRxCallback(MakeCallback(&UlSduRxObserver::HandleUlSdu, &ulRx));

        // SDU 1 (10 bytes) splits into ten 1-byte segments; SDU 2 (8 bytes) arrives mid-transfer
        // so remaining UL data exceeds the eNB's estimated BSR without piggybacked BSR space.
        Simulator::Schedule(MilliSeconds(100),
                            &NbIotUeMac::EnqueueUlSdu,
                            ueDev->GetMac(),
                            Create<Packet>(10));
        Simulator::Schedule(MilliSeconds(300),
                            &NbIotUeMac::EnqueueUlSdu,
                            ueDev->GetMac(),
                            Create<Packet>(8));

        Simulator::Stop(Seconds(8.0));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(observer.ungrantedNpuschCount,
                              0u,
                              "Small-TB omitted-BSR path must not emit ungranted NPUSCH_F1 bursts");
        NS_TEST_EXPECT_MSG_EQ(observer.ungrantedBsrCount,
                              0u,
                              "Small-TB omitted-BSR path must not emit ungranted standalone BSR");
        NS_TEST_EXPECT_MSG_EQ(
            ulRx.rxPackets,
            2u,
            "Both small-TB UL SDUs must reassemble intact across connected RA-SR");
        NS_TEST_EXPECT_MSG_EQ(ulRx.rxBytes,
                              18u,
                              "Total reassembled small-TB UL SDU bytes must match 10 + 8 bytes");
    }

    void DoRun() override
    {
        VerifyConnectedModeRaSr();
        VerifySmallTbMidTransferNoUngrantedBsr();
    }
};

/**
 * @ingroup nb-iot-tests
 * @brief Verify UL Msg3 and DL RAR/Msg4/Paging control bursts do not pollute data HARQ 0 soft
 * Chase-combining buffers at NbIotEnbPhy and NbIotUePhy.
 */
class NbIotControlIsolationHarqSoftBufferTestCase : public TestCase
{
  public:
    NbIotControlIsolationHarqSoftBufferTestCase()
        : TestCase("NB-IoT PHY control burst isolation from data HARQ 0 Chase-combining buffers")
    {
    }

  private:
    /**
     * @brief Verify UL Msg3 (harqProcessId=0, ndi=false, isMsg3=true) neither combines with nor
     * wipes/overwrites an active UL data HARQ 0 soft buffer at NbIotEnbPhy.
     *
     * @param dataNdi NDI bit of the in-progress UL data HARQ 0 TB.
     * @param msg3ShouldSucceed True to send a succeeding Msg3, false for a failing Msg3.
     */
    void VerifyUlMsg3Harq0SoftBufferIsolation(bool dataNdi, bool msg3ShouldSucceed)
    {
        PhyRxObserver rxObs;
        SingleUeUlHarqAdapter harqAdapter;

        auto enbNode = CreateObject<Node>();
        auto ueNode = CreateObject<Node>();
        auto enbPhy = CreateObject<NbIotEnbPhy>();
        auto uePhy = CreateObject<NbIotUePhy>();
        auto ulHarq = CreateObject<NbIotHarqManager>();
        auto ulChannel = CreateObject<MultiModelSpectrumChannel>();
        auto delayModel = CreateObject<ConstantSpeedPropagationDelayModel>();
        auto lossModel = CreateObject<MatrixPropagationLossModel>();
        auto enbMob = CreateObject<ConstantPositionMobilityModel>();
        auto ueMob = CreateObject<ConstantPositionMobilityModel>();
        enbNode->AggregateObject(enbMob);
        ueNode->AggregateObject(ueMob);

        bool tx1 = false;
        bool txMsg3 = false;
        bool tx2 = false;

        SimulatorCleanupGuard cleanup;
        cleanup.Track(enbPhy);
        cleanup.Track(uePhy);
        cleanup.Track(ulHarq);
        cleanup.Track(ulChannel);

        enbMob->SetPosition(Vector(0.0, 0.0, 0.0));
        ueMob->SetPosition(Vector(300.0, 0.0, 0.0));

        // Calibrate exact -3.0 dB single-repetition UL SINR over 12 tones (180 kHz).
        constexpr double targetSinrDb = -3.0;
        const double singleRepSinrLin = NbIotSpec::DbToLinear(targetSinrDb);
        const double noiseDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + enbPhy->GetNoiseFigureDb() +
                                10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double lossDb = uePhy->GetTxPowerDbm() - (noiseDbm + targetSinrDb);
        lossModel->SetDefaultLoss(lossDb);

        ulChannel->SetPropagationDelayModel(delayModel);
        ulChannel->AddPropagationLossModel(lossModel);

        enbPhy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
        enbPhy->SetCellId(1);
        enbPhy->SetMobility(enbMob);
        enbPhy->SetChannel(ulChannel);
        enbPhy->GetErrorModel()->AssignStreams(901);

        ulHarq->SetNumProcesses(2);
        harqAdapter.harq = ulHarq;
        enbPhy->SetGetUlHarqPriorSinrCallback(
            MakeCallback(&SingleUeUlHarqAdapter::GetPriorSinr, &harqAdapter));
        enbPhy->SetUpdateUlHarqSinrCallback(
            MakeCallback(&SingleUeUlHarqAdapter::UpdateSinr, &harqAdapter));
        enbPhy->TraceConnectWithoutContext("RxTrace", MakeCallback(&PhyRxObserver::OnRx, &rxObs));
        enbPhy->StartOperation();

        uePhy->SetCellId(1);
        uePhy->SetImsi(1);
        uePhy->SetRnti(1001);
        uePhy->SetMobility(ueMob);
        uePhy->SetTxChannel(ulChannel);

        // UL data HARQ 0 TB: MCS 13 R=1 fails deterministically at -3.0 dB and seeds soft buffer.
        NbIotDci dataDci;
        dataDci.format = NbIotDciFormat::DCI_N0;
        dataDci.rnti = 1001;
        dataDci.mcs = 13;
        dataDci.resourceIndex = 0;
        dataDci.numTones = 12;
        dataDci.scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
        dataDci.repetitions = 1;
        dataDci.harqProcessId = 0;
        dataDci.ndi = dataNdi;
        dataDci.isMsg3 = false;
        dataDci.tbsBits = NbIotSpec::GetUlTbsBits(dataDci.mcs, dataDci.resourceIndex);

        NbIotMacHeader dataHdr;
        dataHdr.SetPduType(NbIotMacPduType::DATA_SEGMENT);
        dataHdr.SetRnti(1001);
        dataHdr.SetSduId(1);
        dataHdr.SetSegmentIndex(0);
        dataHdr.SetIsLastSegment(true);
        Ptr<Packet> dataPkt = Create<Packet>(4);
        dataPkt->AddHeader(dataHdr);

        // Intervening Msg3 using default harqProcessId=0, ndi=false, isMsg3=true.
        NbIotDci msg3Dci;
        msg3Dci.format = NbIotDciFormat::DCI_N0;
        msg3Dci.rnti = 1001;
        msg3Dci.mcs = msg3ShouldSucceed ? 0 : 13;
        msg3Dci.resourceIndex = msg3ShouldSucceed ? 3 : 0;
        msg3Dci.numTones = 12;
        msg3Dci.scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
        msg3Dci.repetitions = msg3ShouldSucceed ? 4 : 1;
        msg3Dci.harqProcessId = 0;
        msg3Dci.ndi = false;
        msg3Dci.isMsg3 = true;
        msg3Dci.tbsBits = NbIotSpec::GetUlTbsBits(msg3Dci.mcs, msg3Dci.resourceIndex);

        NbIotMacHeader msg3Hdr;
        msg3Hdr.SetPduType(NbIotMacPduType::MSG3_RRC_REQ);
        msg3Hdr.SetRnti(1001);
        msg3Hdr.SetImsi(1);
        msg3Hdr.SetCeLevel(NbIotCoverageLevel::CE0);
        msg3Hdr.SetBsrBytes(40);
        Ptr<Packet> msg3Pkt = Create<Packet>(0);
        msg3Pkt->AddHeader(msg3Hdr);

        Simulator::Schedule(MilliSeconds(10), [&]() {
            tx1 = uePhy->SendNpuschF1(dataDci, dataPkt->Copy());
        });
        Simulator::Schedule(MilliSeconds(40), [&]() {
            txMsg3 = uePhy->SendNpuschF1(msg3Dci, msg3Pkt->Copy());
        });
        Simulator::Schedule(MilliSeconds(80), [&]() {
            tx2 = uePhy->SendNpuschF1(dataDci, dataPkt->Copy());
        });

        Simulator::Stop(MilliSeconds(120));
        Simulator::Run();

        const double priorAfterRetx = ulHarq->GetRxPriorSinrLinear(0, dataNdi);
        const double expectedMsg3SinrDb =
            NbIotSpec::LinearToDb(singleRepSinrLin * std::pow(msg3Dci.repetitions, 0.90));
        const double expectedRetxSinrDb = NbIotSpec::LinearToDb(2.0 * singleRepSinrLin);

        NS_TEST_ASSERT_MSG_EQ(tx1, true, "UL data attempt 1 must start transmission");
        NS_TEST_ASSERT_MSG_EQ(txMsg3, true, "UL Msg3 burst must start transmission");
        NS_TEST_ASSERT_MSG_EQ(tx2, true, "UL data attempt 2 must start transmission");
        NS_TEST_ASSERT_MSG_EQ(rxObs.outcomes.size(),
                              3u,
                              "eNB PHY must observe attempt 1, Msg3, and attempt 2");

        NS_TEST_EXPECT_MSG_EQ(rxObs.outcomes[0].success,
                              false,
                              "UL data attempt 1 must fail to seed HARQ 0 soft buffer");
        NS_TEST_EXPECT_MSG_EQ_TOL(rxObs.outcomes[0].combinedSinrDb,
                                  targetSinrDb,
                                  0.05,
                                  "UL data attempt 1 SINR must match calibrated -3.0 dB");

        NS_TEST_EXPECT_MSG_EQ(rxObs.outcomes[1].success,
                              msg3ShouldSucceed,
                              "UL Msg3 decoding outcome must match configured MCS/repetitions");
        NS_TEST_EXPECT_MSG_EQ_TOL(rxObs.outcomes[1].combinedSinrDb,
                                  expectedMsg3SinrDb,
                                  0.05,
                                  "UL Msg3 must not Chase-combine with data HARQ 0 prior SINR");

        NS_TEST_EXPECT_MSG_EQ_TOL(rxObs.outcomes[2].combinedSinrDb,
                                  expectedRetxSinrDb,
                                  0.05,
                                  "UL data HARQ 0 retx must retain full +3.01 dB Chase combining "
                                  "gain after intervening Msg3");
        NS_TEST_EXPECT_MSG_EQ_TOL(priorAfterRetx,
                                  2.0 * singleRepSinrLin,
                                  1e-3,
                                  "UL HARQ 0 soft buffer must accumulate 2x single-rep SINR");
    }

    /**
     * @brief Verify DL RAR, Msg4, and Paging (harqProcessId=0, ndi=false) neither combine with nor
     * wipe/overwrite an active DL data HARQ 0 soft buffer at NbIotUePhy.
     *
     * @param ctrlType DL control PDU type (RAR, MSG4_CONTENTION_RES, or PAGING).
     * @param dataNdi NDI bit of the in-progress DL data HARQ 0 TB.
     */
    void VerifyDlControlHarq0SoftBufferIsolation(NbIotMacPduType ctrlType, bool dataNdi)
    {
        PhyRxObserver rxObs;

        auto enbNode = CreateObject<Node>();
        auto ueNode = CreateObject<Node>();
        auto enbPhy = CreateObject<NbIotEnbPhy>();
        auto uePhy = CreateObject<NbIotUePhy>();
        auto dlHarq = CreateObject<NbIotHarqManager>();
        auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
        auto delayModel = CreateObject<ConstantSpeedPropagationDelayModel>();
        auto lossModel = CreateObject<MatrixPropagationLossModel>();
        auto enbMob = CreateObject<ConstantPositionMobilityModel>();
        auto ueMob = CreateObject<ConstantPositionMobilityModel>();
        enbNode->AggregateObject(enbMob);
        ueNode->AggregateObject(ueMob);

        SimulatorCleanupGuard cleanup;
        cleanup.Track(enbPhy);
        cleanup.Track(uePhy);
        cleanup.Track(dlHarq);
        cleanup.Track(dlChannel);

        enbMob->SetPosition(Vector(0.0, 0.0, 0.0));
        ueMob->SetPosition(Vector(300.0, 0.0, 0.0));

        // Calibrate exact -3.0 dB single-repetition DL SINR over 12 tones (180 kHz).
        constexpr double targetSinrDb = -3.0;
        const double singleRepSinrLin = NbIotSpec::DbToLinear(targetSinrDb);
        const double noiseDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + uePhy->GetNoiseFigureDb() +
                                10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double lossDb = enbPhy->GetTxPowerDbm() - (noiseDbm + targetSinrDb);
        lossModel->SetDefaultLoss(lossDb);

        dlChannel->SetPropagationDelayModel(delayModel);
        dlChannel->AddPropagationLossModel(lossModel);

        enbPhy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
        enbPhy->SetCellId(1);
        enbPhy->SetMobility(enbMob);
        enbPhy->SetTxChannel(dlChannel);
        enbPhy->StartOperation();

        dlHarq->SetNumProcesses(2);
        uePhy->SetCellId(1);
        uePhy->SetImsi(1);
        uePhy->SetRnti(1001);
        uePhy->SetRaRnti(1);
        uePhy->SetMobility(ueMob);
        uePhy->SetChannel(dlChannel);
        uePhy->GetErrorModel()->AssignStreams(902);
        uePhy->SetGetDlHarqPriorSinrCallback(
            MakeCallback(&NbIotHarqManager::GetRxPriorSinrLinear, dlHarq));
        uePhy->SetUpdateDlHarqSinrCallback(
            MakeCallback(&NbIotHarqManager::UpdateRxCombiningState, dlHarq));
        uePhy->TraceConnectWithoutContext("RxTrace", MakeCallback(&PhyRxObserver::OnRx, &rxObs));
        uePhy->StartOperation();

        // DL data HARQ 0 TB: MCS 13 R=1 fails deterministically at -3.0 dB and seeds soft buffer.
        NbIotDci dataDci;
        dataDci.format = NbIotDciFormat::DCI_N1;
        dataDci.rnti = 1001;
        dataDci.mcs = 13;
        dataDci.resourceIndex = 0;
        dataDci.repetitions = 1;
        dataDci.harqProcessId = 0;
        dataDci.ndi = dataNdi;
        dataDci.harqFeedbackDisabled = false;
        dataDci.tbsBits = NbIotSpec::GetDlTbsBits(dataDci.mcs, dataDci.resourceIndex);

        NbIotMacHeader dataHdr;
        dataHdr.SetPduType(NbIotMacPduType::DATA_SEGMENT);
        dataHdr.SetRnti(1001);
        dataHdr.SetSduId(1);
        dataHdr.SetSegmentIndex(0);
        dataHdr.SetIsLastSegment(true);
        Ptr<Packet> dataPkt = Create<Packet>(4);
        dataPkt->AddHeader(dataHdr);

        // Build intervening DL control burst matching NbIotEnbMac fields (harqProcessId=0, ndi=0).
        NbIotDci ctrlDci;
        ctrlDci.harqProcessId = 0;
        ctrlDci.ndi = false;
        ctrlDci.harqFeedbackDisabled = true;

        NbIotMacHeader ctrlHdr;
        ctrlHdr.SetPduType(ctrlType);
        if (ctrlType == NbIotMacPduType::RAR)
        {
            ctrlDci.format = NbIotDciFormat::DCI_N1;
            ctrlDci.rnti = 1001;
            ctrlDci.mcs = 0;
            ctrlDci.resourceIndex = 2; // 56 bits = 7 B
            ctrlDci.repetitions = 4;
            ctrlDci.isRar = true;
            ctrlHdr.SetRnti(1001);
            ctrlHdr.SetAssignedRnti(1001);
            ctrlHdr.SetPreambleId(0);
        }
        else if (ctrlType == NbIotMacPduType::MSG4_CONTENTION_RES)
        {
            ctrlDci.format = NbIotDciFormat::DCI_N1;
            ctrlDci.rnti = 1001;
            ctrlDci.mcs = 0;
            ctrlDci.resourceIndex = 3; // 88 bits = 11 B
            ctrlDci.repetitions = 4;
            ctrlDci.isMsg4 = true;
            ctrlHdr.SetRnti(1001);
            ctrlHdr.SetAssignedRnti(1001);
            ctrlHdr.SetImsi(1);
        }
        else
        {
            ctrlDci.format = NbIotDciFormat::DCI_N2;
            ctrlDci.rnti = 0;
            ctrlDci.mcs = 2;
            ctrlDci.resourceIndex = 1; // 72 bits = 9 B
            ctrlDci.repetitions = 6;
            ctrlHdr.SetRnti(0);
            ctrlHdr.SetImsi(1);
        }
        ctrlDci.tbsBits = NbIotSpec::GetDlTbsBits(ctrlDci.mcs, ctrlDci.resourceIndex);

        Ptr<Packet> ctrlPkt = Create<Packet>(0);
        ctrlPkt->AddHeader(ctrlHdr);

        Simulator::Schedule(MilliSeconds(10),
                            &NbIotEnbPhy::SendNpdcch,
                            enbPhy,
                            dataDci,
                            static_cast<uint16_t>(16));
        Simulator::Schedule(MilliSeconds(30),
                            &NbIotEnbPhy::SendNpdsch,
                            enbPhy,
                            dataDci,
                            dataPkt->Copy());
        Simulator::Schedule(MilliSeconds(40),
                            &NbIotEnbPhy::SendNpdcch,
                            enbPhy,
                            ctrlDci,
                            static_cast<uint16_t>(16));
        Simulator::Schedule(MilliSeconds(60),
                            &NbIotEnbPhy::SendNpdsch,
                            enbPhy,
                            ctrlDci,
                            ctrlPkt->Copy());
        Simulator::Schedule(MilliSeconds(85),
                            &NbIotEnbPhy::SendNpdcch,
                            enbPhy,
                            dataDci,
                            static_cast<uint16_t>(16));
        Simulator::Schedule(MilliSeconds(105),
                            &NbIotEnbPhy::SendNpdsch,
                            enbPhy,
                            dataDci,
                            dataPkt->Copy());

        Simulator::Stop(MilliSeconds(130));
        Simulator::Run();

        const double priorAfterRetx = dlHarq->GetRxPriorSinrLinear(0, dataNdi);
        const double expectedCtrlSinrDb =
            NbIotSpec::LinearToDb(singleRepSinrLin * std::pow(ctrlDci.repetitions, 0.90));
        const double expectedRetxSinrDb = NbIotSpec::LinearToDb(2.0 * singleRepSinrLin);

        std::vector<PhyRxOutcome> npdcchOutcomes;
        std::vector<PhyRxOutcome> npdschOutcomes;
        for (const auto& outcome : rxObs.outcomes)
        {
            if (outcome.channelType == NbIotChannelType::NPDCCH)
            {
                npdcchOutcomes.push_back(outcome);
            }
            else if (outcome.channelType == NbIotChannelType::NPDSCH)
            {
                npdschOutcomes.push_back(outcome);
            }
        }

        NS_TEST_ASSERT_MSG_EQ(npdcchOutcomes.size(),
                              3u,
                              "UE PHY must observe all 3 scheduling NPDCCH bursts");
        for (const auto& dciOutcome : npdcchOutcomes)
        {
            NS_TEST_EXPECT_MSG_EQ(dciOutcome.success,
                                  true,
                                  "Scheduling NPDCCH (R=16 at -3 dB) must decode cleanly");
        }
        NS_TEST_EXPECT_MSG_EQ(npdschOutcomes.size(),
                              3u,
                              "UE PHY must observe DL attempt 1, DL control burst, and attempt 2");
        if (npdschOutcomes.size() == 3u)
        {
            NS_TEST_EXPECT_MSG_EQ(npdschOutcomes[0].success,
                                  false,
                                  "DL data attempt 1 must fail to seed HARQ 0 soft buffer");
            NS_TEST_EXPECT_MSG_EQ_TOL(npdschOutcomes[0].combinedSinrDb,
                                      targetSinrDb,
                                      0.05,
                                      "DL data attempt 1 SINR must match calibrated -3.0 dB");

            NS_TEST_EXPECT_MSG_EQ(npdschOutcomes[1].success,
                                  true,
                                  "DL control burst must decode successfully");
            NS_TEST_EXPECT_MSG_EQ_TOL(npdschOutcomes[1].combinedSinrDb,
                                      expectedCtrlSinrDb,
                                      0.05,
                                      "DL RAR/Msg4/Paging must not Chase-combine with data HARQ 0");

            NS_TEST_EXPECT_MSG_EQ_TOL(npdschOutcomes[2].combinedSinrDb,
                                      expectedRetxSinrDb,
                                      0.05,
                                      "DL data HARQ 0 retx must retain full +3.01 dB Chase "
                                      "combining gain after intervening DL control burst");
        }
        NS_TEST_EXPECT_MSG_EQ_TOL(priorAfterRetx,
                                  2.0 * singleRepSinrLin,
                                  1e-3,
                                  "DL HARQ 0 soft buffer must accumulate 2x single-rep SINR");
    }

    void DoRun() override
    {
        // UL PHY: isolate Msg3 (both succeeded and failed) from UL data HARQ 0 under both NDIs.
        VerifyUlMsg3Harq0SoftBufferIsolation(true, true);
        VerifyUlMsg3Harq0SoftBufferIsolation(false, true);
        VerifyUlMsg3Harq0SoftBufferIsolation(true, false);
        VerifyUlMsg3Harq0SoftBufferIsolation(false, false);

        // DL PHY: isolate RAR, Msg4, and Paging from DL data HARQ 0 under both NDIs.
        VerifyDlControlHarq0SoftBufferIsolation(NbIotMacPduType::RAR, true);
        VerifyDlControlHarq0SoftBufferIsolation(NbIotMacPduType::RAR, false);
        VerifyDlControlHarq0SoftBufferIsolation(NbIotMacPduType::MSG4_CONTENTION_RES, true);
        VerifyDlControlHarq0SoftBufferIsolation(NbIotMacPduType::MSG4_CONTENTION_RES, false);
        VerifyDlControlHarq0SoftBufferIsolation(NbIotMacPduType::PAGING, true);
        VerifyDlControlHarq0SoftBufferIsolation(NbIotMacPduType::PAGING, false);
    }
};

/**
 * @ingroup nb-iot-tests
 * @brief Verify NbIotEnbMac isolates Msg3 (failed and connected-mode RA-SR) from an active UL
 * data HARQ 0 process and its ulGrantBytesByHarq[0] grant accounting.
 */
class NbIotEnbMacUlHarq0GrantAccountingIsolationTestCase : public TestCase
{
  public:
    NbIotEnbMacUlHarq0GrantAccountingIsolationTestCase()
        : TestCase("NB-IoT eNB MAC Msg3 isolation from active UL data HARQ 0 grant accounting")
    {
    }

  private:
    /**
     * @brief Verify an intervening Msg3 (failing or succeeding connected-mode RA-SR) does not
     * corrupt active UL data HARQ 0 NACK/ACK state or ulGrantBytesByHarq[0] accounting.
     *
     * @param msg3ShouldSucceed True to inject a succeeding connected-mode Msg3, false for a
     * failing Msg3.
     */
    void VerifyMsg3GrantAccountingIsolation(bool msg3ShouldSucceed)
    {
        GrantAndUlTxObserver dlObs;
        UlSduRxObserver ulRx;

        auto enbNode = CreateObject<Node>();
        auto ueNode = CreateObject<Node>();
        auto enbPhy = CreateObject<NbIotEnbPhy>();
        auto enbMac = CreateObject<NbIotEnbMac>();
        auto uePhy = CreateObject<NbIotUePhy>();
        auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
        auto ulChannel = CreateObject<MultiModelSpectrumChannel>();
        auto dlDelay = CreateObject<ConstantSpeedPropagationDelayModel>();
        auto ulDelay = CreateObject<ConstantSpeedPropagationDelayModel>();
        auto dlLoss = CreateObject<MatrixPropagationLossModel>();
        auto ulLoss = CreateObject<MatrixPropagationLossModel>();
        auto enbMob = CreateObject<ConstantPositionMobilityModel>();
        auto ueMob = CreateObject<ConstantPositionMobilityModel>();
        enbNode->AggregateObject(enbMob);
        ueNode->AggregateObject(ueMob);

        NbIotHarqStats statsBaseline{};
        uint32_t dciCountBaseline = 0;
        NbIotHarqStats statsAfterMsg3{};
        uint32_t dciCountAfterMsg3 = 0;
        NbIotHarqStats statsAfterData{};
        uint32_t dciCountAfterData = 0;
        uint32_t rxPacketsAfterData = 0;
        uint32_t rxBytesAfterData = 0;
        bool nprachSent = false;
        bool initMsg3Sent = false;
        bool probeMsg3Sent = false;
        bool dataSent = false;

        SimulatorCleanupGuard cleanup;
        cleanup.Track(enbMac);
        cleanup.Track(enbPhy);
        cleanup.Track(uePhy);
        cleanup.Track(dlChannel);
        cleanup.Track(ulChannel);

        enbMob->SetPosition(Vector(0.0, 0.0, 0.0));
        ueMob->SetPosition(Vector(300.0, 0.0, 0.0));

        // Calibrate +20 dB UL SINR at 23 dBm TX (BLER = 0.0) and -28 dB at -25 dBm (BLER = 1.0).
        const double ulNoiseDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + enbPhy->GetNoiseFigureDb() +
                                  10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        ulLoss->SetDefaultLoss(uePhy->GetTxPowerDbm() - (ulNoiseDbm + 20.0));
        dlLoss->SetDefaultLoss(100.0);

        dlChannel->SetPropagationDelayModel(dlDelay);
        dlChannel->AddPropagationLossModel(dlLoss);
        ulChannel->SetPropagationDelayModel(ulDelay);
        ulChannel->AddPropagationLossModel(ulLoss);

        enbPhy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
        enbPhy->SetCellId(1);
        enbPhy->SetMobility(enbMob);
        enbPhy->SetTxChannel(dlChannel);
        enbPhy->SetChannel(ulChannel);
        enbPhy->GetErrorModel()->AssignStreams(903);

        enbMac->SetNumHarqProcesses(2);
        enbMac->SetMaxHarqRetx(3);
        enbMac->SetPhy(enbPhy);
        enbMac->SetUlSduRxCallback(MakeCallback(&UlSduRxObserver::HandleUlSdu, &ulRx));
        enbPhy->StartOperation();

        uePhy->SetCellId(1);
        uePhy->SetImsi(1);
        uePhy->SetRaRnti(1);
        uePhy->SetMobility(ueMob);
        uePhy->SetTxChannel(ulChannel);
        uePhy->SetChannel(dlChannel);
        uePhy->StartOperation();

        dlChannel->TraceConnectWithoutContext(
            "TxSigParams",
            MakeCallback(&GrantAndUlTxObserver::OnDlTx, &dlObs));

        // Once the first UL data grant (DCI_N0 on HARQ 0) is transmitted, inject a probe Msg3
        // (either failing or succeeding connected-mode RA-SR), then send the real UL DATA TB
        // well before the ~134 ms UL ACK timeout.
        dlObs.onFirstDciN0 = [&](NbIotDci firstGrant) {
            Simulator::Schedule(MilliSeconds(2), [&]() {
                statsBaseline = enbMac->GetAggregateUlHarqStats();
                dciCountBaseline = dlObs.dciN0GrantCount;
            });

            Simulator::Schedule(MilliSeconds(15), [&, firstGrant]() {
                NbIotMacHeader hdr;
                hdr.SetPduType(NbIotMacPduType::MSG3_RRC_REQ);
                hdr.SetRnti(firstGrant.rnti);
                hdr.SetImsi(1);
                hdr.SetCeLevel(NbIotCoverageLevel::CE0);
                hdr.SetBsrBytes(60); // Decodes to 67 B <= 80 B already in flight on HARQ 0
                Ptr<Packet> pkt = Create<Packet>(0);
                pkt->AddHeader(hdr);

                NbIotDci msg3Dci;
                msg3Dci.format = NbIotDciFormat::DCI_N0;
                msg3Dci.rnti = firstGrant.rnti;
                msg3Dci.mcs = msg3ShouldSucceed ? 0 : 13;
                msg3Dci.resourceIndex = msg3ShouldSucceed ? 3 : 0;
                msg3Dci.numTones = 12;
                msg3Dci.scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
                msg3Dci.repetitions = 1;
                msg3Dci.harqProcessId = 0;
                msg3Dci.ndi = false;
                msg3Dci.isMsg3 = true;
                msg3Dci.tbsBits = NbIotSpec::GetUlTbsBits(msg3Dci.mcs, msg3Dci.resourceIndex);

                if (msg3ShouldSucceed)
                {
                    probeMsg3Sent = uePhy->SendNpuschF1(msg3Dci, pkt);
                }
                else
                {
                    const double savedPower = uePhy->GetTxPowerDbm();
                    uePhy->SetTxPowerDbm(-25.0);
                    probeMsg3Sent = uePhy->SendNpuschF1(msg3Dci, pkt);
                    uePhy->SetTxPowerDbm(savedPower);
                }
            });

            Simulator::Schedule(MilliSeconds(35), [&]() {
                statsAfterMsg3 = enbMac->GetAggregateUlHarqStats();
                dciCountAfterMsg3 = dlObs.dciN0GrantCount;
            });

            Simulator::Schedule(MilliSeconds(50), [&, firstGrant]() {
                NbIotMacHeader hdr;
                hdr.SetPduType(NbIotMacPduType::DATA_SEGMENT);
                hdr.SetRnti(firstGrant.rnti);
                hdr.SetImsi(1);
                hdr.SetCeLevel(NbIotCoverageLevel::CE0);
                hdr.SetSduId(1);
                hdr.SetSegmentIndex(0);
                hdr.SetIsLastSegment(true);
                hdr.SetBsrBytes(60);
                hdr.SetHasBsr(true);
                Ptr<Packet> pkt = Create<Packet>(40);
                pkt->AddHeader(hdr);

                NbIotDci dataDci = firstGrant;
                dataDci.isMsg3 = false;
                dataSent = uePhy->SendNpuschF1(dataDci, pkt);
            });

            Simulator::Schedule(MilliSeconds(75), [&]() {
                statsAfterData = enbMac->GetAggregateUlHarqStats();
                dciCountAfterData = dlObs.dciN0GrantCount;
                rxPacketsAfterData = ulRx.rxPackets;
                rxBytesAfterData = ulRx.rxBytes;
            });
        };

        // Establish initial connection via NPRACH + Msg3 (BSR=60 B -> 67 B <= 80 B single grant).
        Simulator::Schedule(MilliSeconds(10), [&]() {
            nprachSent = uePhy->SendNprachPreamble(0,
                                                   NbIotCoverageLevel::CE0,
                                                   NbIotNprachFormat::NPRACH_FORMAT_0,
                                                   1,
                                                   1);
        });
        Simulator::Schedule(MilliSeconds(40), [&]() {
            const uint16_t assignedRnti = dlObs.lastRarAssignedRnti;
            uePhy->SetRnti(assignedRnti);

            NbIotMacHeader hdr;
            hdr.SetPduType(NbIotMacPduType::MSG3_RRC_REQ);
            hdr.SetRnti(assignedRnti);
            hdr.SetImsi(1);
            hdr.SetCeLevel(NbIotCoverageLevel::CE0);
            hdr.SetBsrBytes(60);
            Ptr<Packet> pkt = Create<Packet>(0);
            pkt->AddHeader(hdr);

            NbIotDci msg3Dci;
            msg3Dci.format = NbIotDciFormat::DCI_N0;
            msg3Dci.rnti = assignedRnti;
            msg3Dci.mcs = 0;
            msg3Dci.resourceIndex = 3; // 88 bits = 11 B, 4 RU = 4 ms
            msg3Dci.numTones = 12;
            msg3Dci.scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
            msg3Dci.repetitions = 1;
            msg3Dci.harqProcessId = 0;
            msg3Dci.ndi = false;
            msg3Dci.isMsg3 = true;
            msg3Dci.tbsBits = NbIotSpec::GetUlTbsBits(msg3Dci.mcs, msg3Dci.resourceIndex);

            initMsg3Sent = uePhy->SendNpuschF1(msg3Dci, pkt);
        });

        Simulator::Stop(MilliSeconds(250));
        Simulator::Run();
        dlObs.onFirstDciN0 = nullptr;

        NS_TEST_ASSERT_MSG_EQ(nprachSent, true, "Initial NPRACH preamble must transmit");
        NS_TEST_ASSERT_MSG_NE(dlObs.lastRarAssignedRnti,
                              0u,
                              "eNB must assign a temporary C-RNTI in RAR");
        NS_TEST_ASSERT_MSG_EQ(initMsg3Sent, true, "Initial Msg3 must transmit");
        NS_TEST_ASSERT_MSG_EQ(dlObs.hasFirstDciN0,
                              true,
                              "eNB must schedule initial UL data grant on HARQ 0");
        NS_TEST_ASSERT_MSG_EQ(dlObs.firstDciN0.harqProcessId,
                              0u,
                              "First UL data grant must use HARQ process 0");
        NS_TEST_ASSERT_MSG_EQ(probeMsg3Sent, true, "Intervening probe Msg3 must transmit");
        NS_TEST_ASSERT_MSG_EQ(dataSent, true, "UL data TB for HARQ 0 must transmit");

        // Baseline checks right after HARQ 0 grant is issued.
        NS_TEST_EXPECT_MSG_EQ(statsBaseline.newTxCount,
                              1u,
                              "Only 1 UL data grant must be scheduled for 67 B <= 80 B");
        NS_TEST_EXPECT_MSG_EQ(statsBaseline.nackCount, 0u, "Baseline UL NACK count must be 0");
        NS_TEST_EXPECT_MSG_EQ(statsBaseline.retxCount, 0u, "Baseline UL retx count must be 0");
        NS_TEST_EXPECT_MSG_EQ(statsBaseline.ackCount, 0u, "Baseline UL ACK count must be 0");
        NS_TEST_EXPECT_MSG_EQ(dciCountBaseline, 1u, "Baseline DCI_N0 count must be 1");

        // Intervening Msg3 must not NACK, ACK, trigger retx, or erase ulGrantBytesByHarq[0].
        NS_TEST_EXPECT_MSG_EQ(statsAfterMsg3.nackCount,
                              0u,
                              "Intervening Msg3 must not NACK active UL data HARQ 0");
        NS_TEST_EXPECT_MSG_EQ(statsAfterMsg3.retxCount,
                              0u,
                              "Intervening Msg3 must not trigger UL data HARQ 0 retransmission");
        NS_TEST_EXPECT_MSG_EQ(statsAfterMsg3.ackCount,
                              0u,
                              "Intervening Msg3 must not ACK active UL data HARQ 0");
        NS_TEST_EXPECT_MSG_EQ(statsAfterMsg3.newTxCount,
                              1u,
                              "Intervening Msg3 must not wipe ulGrantBytesByHarq[0] / "
                              "inFlightUlGrantedBytes and cause a duplicate UL grant");
        NS_TEST_EXPECT_MSG_EQ(dciCountAfterMsg3,
                              1u,
                              "Intervening Msg3 must not cause any spurious DCI_N0");

        // Actual UL DATA TB must complete HARQ 0 cleanly and reconcile ulGrantBytesByHarq[0] so
        // the piggybacked 60 B BSR unlocks the next UL grant.
        NS_TEST_EXPECT_MSG_EQ(rxPacketsAfterData,
                              1u,
                              "eNB must receive the UL data SDU on HARQ 0 intact");
        NS_TEST_EXPECT_MSG_EQ(rxBytesAfterData,
                              40u,
                              "Received UL data SDU size must match 40 bytes");
        NS_TEST_EXPECT_MSG_EQ(statsAfterData.ackCount,
                              1u,
                              "UL data TB on HARQ 0 must be ACKed");
        NS_TEST_EXPECT_MSG_EQ(statsAfterData.nackCount,
                              0u,
                              "UL HARQ NACK count must remain 0 after clean HARQ 0 completion");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(statsAfterData.newTxCount,
                                    2u,
                                    "Preserved ulGrantBytesByHarq[0] must reconcile on data RX "
                                    "so piggybacked BSR unlocks the next UL grant");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(dciCountAfterData,
                                    2u,
                                    "eNB must issue a second DCI_N0 grant for piggybacked BSR");
    }

    void DoRun() override
    {
        VerifyMsg3GrantAccountingIsolation(false);
        VerifyMsg3GrantAccountingIsolation(true);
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
        AddTestCase(new NbIotConnectedRaSrAndGrantedNpuschTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new NbIotControlIsolationHarqSoftBufferTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new NbIotEnbMacUlHarq0GrantAccountingIsolationTestCase(),
                    TestCase::Duration::QUICK);
    }
};

static NbIotHarqAndEnergyTestSuite g_nbIotHarqAndEnergyTestSuite;
