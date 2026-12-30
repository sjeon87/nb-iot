/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "ns3/boolean.h"
#include "ns3/constant-position-mobility-model.h"
#include "ns3/double.h"
#include "ns3/geocentric-ecef-mobility-model.h"
#include "ns3/inet-socket-address.h"
#include "ns3/internet-stack-helper.h"
#include "ns3/multi-model-spectrum-channel.h"
#include "ns3/nb-iot-helper.h"
#include "ns3/nb-iot-mac-header.h"
#include "ns3/nb-iot-spectrum-signal-parameters.h"
#include "ns3/propagation-delay-model.h"
#include "ns3/propagation-loss-model.h"
#include "ns3/simulator.h"
#include "ns3/socket.h"
#include "ns3/test.h"
#include "ns3/udp-socket-factory.h"
#include "ns3/uinteger.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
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

/**
 * @brief RAII guard ensuring tracked ns-3 objects are disposed and Simulator::Destroy() runs
 * before stack-allocated test observers go out of scope, even on early assertion failure.
 */
struct SystemTestCleanupGuard
{
    std::vector<Ptr<Object>> objects; ///< Tracked ns-3 objects to dispose before destroy

    /**
     * @brief Register an ns-3 object for disposal on scope exit.
     *
     * @param obj Object pointer to dispose.
     */
    void Track(Ptr<Object> obj)
    {
        if (obj)
        {
            objects.push_back(obj);
        }
    }

    /**
     * @brief Dispose all tracked objects and destroy the simulator state.
     */
    ~SystemTestCleanupGuard()
    {
        for (auto& obj : objects)
        {
            if (obj)
            {
                obj->Dispose();
            }
        }
        objects.clear();
        Simulator::Destroy();
    }
};

/**
 * @brief Passive observer for NbIotUePhy decoded NPDCCH DCI callbacks.
 */
struct SysDciRxObserver
{
    std::vector<NbIotDci> dcis; ///< Chronological decoded DCIs

    /**
     * @brief Record a decoded DCI from NbIotUePhy.
     *
     * @param dci Decoded DCI structure.
     */
    void OnDciRx(NbIotDci dci)
    {
        dcis.push_back(dci);
    }
};

/**
 * @brief Passive observer for NbIotUePhy NPDSCH reception callbacks.
 */
struct SysNpdschRxObserver
{
    uint32_t totalCount{0};     ///< Total NPDSCH callbacks invoked
    uint32_t successCount{0};   ///< Successful NPDSCH decodes
    double lastSinrDb{-1000.0}; ///< Combined SINR (dB) of most recent callback

    /**
     * @brief Record an NPDSCH reception outcome from NbIotUePhy.
     *
     * @param harqId HARQ process ID.
     * @param ndi New Data Indicator bit.
     * @param pkt Decoded packet or nullptr.
     * @param success True if decoded without error.
     * @param sinrDb Effective combined SINR in dB.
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
 * @brief Recorded NbIotPhy RxTrace event.
 */
struct SysPhyRxRecord
{
    uint16_t rnti;                ///< Target or source RNTI
    NbIotChannelType channelType; ///< Physical channel type
    double sinrDb;                ///< Combined SINR (dB)
    bool success;                 ///< Decoding outcome
};

/**
 * @brief Passive observer for NbIotPhy RxTrace notifications.
 */
struct SysPhyRxObserver
{
    std::vector<SysPhyRxRecord> records; ///< Chronological RxTrace records

    /**
     * @brief Record a PHY reception outcome.
     *
     * @param cellId Cell identifier.
     * @param rnti Target or source RNTI.
     * @param ch Channel type.
     * @param sinrDb Combined SINR in dB.
     * @param bler Computed BLER.
     * @param success True if decoded successfully.
     */
    void OnRx(uint16_t /* cellId */,
              uint16_t rnti,
              NbIotChannelType ch,
              double sinrDb,
              double /* bler */,
              bool success)
    {
        records.push_back({rnti, ch, sinrDb, success});
    }

    /**
     * @brief Count RxTrace entries matching a given RNTI.
     *
     * @param rnti RNTI to filter on.
     * @return Number of matching RxTrace records.
     */
    uint32_t CountByRnti(uint16_t rnti) const
    {
        uint32_t count = 0;
        for (const auto& rec : records)
        {
            if (rec.rnti == rnti)
            {
                count++;
            }
        }
        return count;
    }

    /**
     * @brief Count RxTrace entries matching channel type and success outcome.
     *
     * @param ch Channel type to filter on.
     * @param ok Success flag to match.
     * @return Number of matching RxTrace records.
     */
    uint32_t CountByChannelAndSuccess(NbIotChannelType ch, bool ok) const
    {
        uint32_t count = 0;
        for (const auto& rec : records)
        {
            if (rec.channelType == ch && rec.success == ok)
            {
                count++;
            }
        }
        return count;
    }
};

/**
 * @brief Recorded NPUSCH Format 2 DL HARQ-ACK/NACK transmission on the UL channel.
 */
struct SysHarqAckRecord
{
    uint16_t rnti;   ///< Transmitting UE C-RNTI
    uint8_t harqId;  ///< Acknowledged DL HARQ process ID
    bool ack;        ///< True for ACK, false for NACK
    Time txTime;     ///< Transmission timestamp
};

/**
 * @brief Passive UL SpectrumChannel TxSigParams observer tracking NPRACH, Msg3, and HARQ-ACK.
 */
struct SysUlTxObserver
{
    uint32_t nprachCount{0};                 ///< Total NPRACH transmissions
    uint32_t msg3Count{0};                   ///< Total Msg3 NPUSCH_F1 transmissions
    uint32_t lastNprachPreambleId{0};        ///< Most recent NPRACH preamble ID
    std::vector<SysHarqAckRecord> harqAcks;  ///< Chronological NPUSCH_F2 HARQ-ACKs

    /**
     * @brief Inspect an UL burst transmitted on the UL SpectrumChannel.
     *
     * @param params Transmitted SpectrumSignalParameters.
     */
    void OnTx(Ptr<SpectrumSignalParameters> params)
    {
        auto nb = DynamicCast<NbIotSpectrumSignalParameters>(params);
        if (!nb)
        {
            return;
        }
        if (nb->channelType == NbIotChannelType::NPRACH)
        {
            nprachCount++;
            lastNprachPreambleId = nb->preambleId;
        }
        else if (nb->channelType == NbIotChannelType::NPUSCH_F1 && nb->dci.isMsg3)
        {
            msg3Count++;
        }
        else if (nb->channelType == NbIotChannelType::NPUSCH_F2)
        {
            harqAcks.push_back({nb->rnti, nb->harqProcessId, nb->harqAck, Simulator::Now()});
        }
    }
};

/**
 * @brief Passive observer for NbIotUeMac reassembled DL SDU delivery callbacks.
 */
struct SysDlSduObserver
{
    uint32_t rxPackets{0}; ///< Delivered DL SDUs
    uint32_t rxBytes{0};   ///< Total delivered DL SDU bytes

    /**
     * @brief Record a delivered DL SDU from NbIotUeMac.
     *
     * @param pkt Reassembled DL SDU packet.
     */
    void OnDlSdu(Ptr<Packet> pkt)
    {
        if (pkt)
        {
            rxPackets++;
            rxBytes += pkt->GetSize();
        }
    }
};

/**
 * @brief Passive observer for NbIotEnbMac reassembled UL SDU delivery callbacks.
 */
struct SysUlSduObserver
{
    uint32_t rxPackets{0}; ///< Delivered UL SDUs
    uint32_t rxBytes{0};   ///< Total delivered UL SDU bytes

    /**
     * @brief Record a delivered UL SDU from NbIotEnbMac.
     *
     * @param imsi Source UE IMSI.
     * @param rnti Source UE C-RNTI.
     * @param pkt Reassembled UL SDU packet.
     */
    void OnUlSdu(uint64_t /* imsi */, uint16_t /* rnti */, Ptr<Packet> pkt)
    {
        if (pkt)
        {
            rxPackets++;
            rxBytes += pkt->GetSize();
        }
    }
};

/**
 * @brief Recorded NbIotUeRrc SatelliteVisibility trace event.
 */
struct SysVisibilityRecord
{
    uint16_t cellId; ///< Reported serving cell ID
    bool visible;    ///< Reported NTN satellite visibility
};

/**
 * @brief Passive observer for NbIotUeRrc visibility traces, cell reselection callbacks, and RRC
 * state transitions.
 */
struct SysRrcObserver
{
    std::vector<SysVisibilityRecord> visibilityEvents;              ///< SatelliteVisibility log
    std::vector<uint16_t> reselections;                             ///< CellReselection targets
    std::vector<std::pair<NbIotRrcState, NbIotRrcState>> stateLog;  ///< RRC state transitions

    /**
     * @brief Record a SatelliteVisibility trace emission from NbIotUeRrc.
     *
     * @param cellId Cell ID reported in the visibility trace.
     * @param visible Visibility flag reported in the trace.
     */
    void OnVisibility(uint16_t cellId, bool visible)
    {
        visibilityEvents.push_back({cellId, visible});
    }

    /**
     * @brief Record a cell reselection callback invocation from NbIotUeRrc.
     *
     * @param newCellId Newly selected serving cell ID.
     */
    void OnReselection(uint16_t newCellId)
    {
        reselections.push_back(newCellId);
    }

    /**
     * @brief Record an RRC state transition trace from NbIotUeRrc.
     *
     * @param oldState Previous RRC state.
     * @param newState New RRC state.
     */
    void OnRrcState(NbIotRrcState oldState, NbIotRrcState newState)
    {
        stateLog.emplace_back(oldState, newState);
    }

    /**
     * @brief Clear all recorded events.
     */
    void Clear()
    {
        visibilityEvents.clear();
        reselections.clear();
        stateLog.clear();
    }
};

/**
 * @brief Helper to construct a single-segment DATA_SEGMENT MAC PDU packet.
 *
 * @param rnti Target UE C-RNTI.
 * @param imsi Target UE IMSI.
 * @param sduId SDU sequence ID.
 * @param payloadBytes Payload size in bytes.
 * @return MAC PDU packet with NbIotMacHeader attached.
 */
Ptr<Packet>
MakeDlDataPdu(uint16_t rnti, uint64_t imsi, uint32_t sduId, uint32_t payloadBytes)
{
    NbIotMacHeader hdr;
    hdr.SetPduType(NbIotMacPduType::DATA_SEGMENT);
    hdr.SetRnti(rnti);
    hdr.SetImsi(imsi);
    hdr.SetCeLevel(NbIotCoverageLevel::CE0);
    hdr.SetSduId(sduId);
    hdr.SetSegmentIndex(0);
    hdr.SetIsLastSegment(true);
    hdr.SetPayloadBytes(static_cast<uint16_t>(payloadBytes));
    Ptr<Packet> pkt = Create<Packet>(payloadBytes);
    pkt->AddHeader(hdr);
    return pkt;
}

/**
 * @brief Helper to construct a PAGING MAC PDU and matching DCI_N2.
 *
 * @param imsi Paged UE IMSI.
 * @param k0Ms Scheduling delay k0 in ms.
 * @param outDci Output DCI_N2 structure.
 * @return PAGING MAC PDU packet.
 */
Ptr<Packet>
MakePagingPduAndDci(uint64_t imsi, uint32_t k0Ms, NbIotDci& outDci)
{
    NbIotMacHeader hdr;
    hdr.SetPduType(NbIotMacPduType::PAGING);
    hdr.SetRnti(0);
    hdr.SetImsi(imsi);
    Ptr<Packet> pkt = Create<Packet>(0);
    pkt->AddHeader(hdr);

    outDci = {};
    outDci.format = NbIotDciFormat::DCI_N2;
    outDci.rnti = 0;
    outDci.mcs = 2;
    outDci.resourceIndex = 1; // 2 subframes, 72 bits = 9 B
    outDci.repetitions = 1;
    outDci.schedulingDelayMs = k0Ms;
    outDci.harqFeedbackDisabled = true;
    outDci.tbsBits = NbIotSpec::GetDlTbsBits(outDci.mcs, outDci.resourceIndex);
    return pkt;
}

/**
 * @brief Helper to construct a RAR MAC PDU and matching DCI_N1.
 *
 * @param assignedRnti Assigned temporary/permanent C-RNTI.
 * @param preambleId Echoed NPRACH preamble index.
 * @param k0Ms Scheduling delay k0 in ms.
 * @param outDci Output RAR DCI_N1 structure.
 * @return RAR MAC PDU packet.
 */
Ptr<Packet>
MakeRarPduAndDci(uint16_t assignedRnti, uint32_t preambleId, uint32_t k0Ms, NbIotDci& outDci)
{
    NbIotMacHeader hdr;
    hdr.SetPduType(NbIotMacPduType::RAR);
    hdr.SetRnti(assignedRnti);
    hdr.SetAssignedRnti(assignedRnti);
    hdr.SetPreambleId(static_cast<uint16_t>(preambleId));
    hdr.SetCeLevel(NbIotCoverageLevel::CE0);
    hdr.SetTaCommandUs(0);
    Ptr<Packet> pkt = Create<Packet>(0);
    pkt->AddHeader(hdr);

    outDci = {};
    outDci.format = NbIotDciFormat::DCI_N1;
    outDci.rnti = assignedRnti;
    outDci.mcs = 0;
    outDci.resourceIndex = 2; // 3 subframes, 56 bits = 7 B
    outDci.repetitions = 1;
    outDci.schedulingDelayMs = k0Ms;
    outDci.harqFeedbackDisabled = true;
    outDci.isRar = true;
    outDci.preambleId = preambleId;
    outDci.tbsBits = NbIotSpec::GetDlTbsBits(outDci.mcs, outDci.resourceIndex);
    return pkt;
}

/**
 * @brief Helper to construct a Msg4 Contention Resolution MAC PDU and matching DCI_N1.
 *
 * @param assignedRnti Target UE C-RNTI.
 * @param imsi Target UE IMSI.
 * @param k0Ms Scheduling delay k0 in ms.
 * @param outDci Output Msg4 DCI_N1 structure.
 * @return Msg4 MAC PDU packet.
 */
Ptr<Packet>
MakeMsg4PduAndDci(uint16_t assignedRnti, uint64_t imsi, uint32_t k0Ms, NbIotDci& outDci)
{
    NbIotMacHeader hdr;
    hdr.SetPduType(NbIotMacPduType::MSG4_CONTENTION_RES);
    hdr.SetRnti(assignedRnti);
    hdr.SetAssignedRnti(assignedRnti);
    hdr.SetImsi(imsi);
    hdr.SetCeLevel(NbIotCoverageLevel::CE0);
    Ptr<Packet> pkt = Create<Packet>(0);
    pkt->AddHeader(hdr);

    outDci = {};
    outDci.format = NbIotDciFormat::DCI_N1;
    outDci.rnti = assignedRnti;
    outDci.mcs = 0;
    outDci.resourceIndex = 3; // 4 subframes, 88 bits = 11 B
    outDci.repetitions = 1;
    outDci.schedulingDelayMs = k0Ms;
    outDci.harqFeedbackDisabled = true;
    outDci.isMsg4 = true;
    outDci.tbsBits = NbIotSpec::GetDlTbsBits(outDci.mcs, outDci.resourceIndex);
    return pkt;
}

/**
 * @brief Helper to construct a unicast DL-SCH DCI_N1 assignment.
 *
 * @param rnti Target UE C-RNTI.
 * @param harqId DL HARQ process ID.
 * @param ndi New Data Indicator bit.
 * @param mcs DL MCS index (0..13).
 * @param sfIndex DL subframe index I_SF (0..7).
 * @param k0Ms Scheduling delay k0 in ms.
 * @param harqFeedbackDisabled True to disable NPUSCH_F2 HARQ-ACK.
 * @return Populated NbIotDci structure.
 */
NbIotDci
MakeDlDataDci(uint16_t rnti,
              uint8_t harqId,
              bool ndi,
              uint8_t mcs,
              uint8_t sfIndex,
              uint32_t k0Ms,
              bool harqFeedbackDisabled = false)
{
    NbIotDci dci;
    dci.format = NbIotDciFormat::DCI_N1;
    dci.rnti = rnti;
    dci.mcs = mcs;
    dci.resourceIndex = sfIndex;
    dci.numTones = NB_IOT_NUM_SUBCARRIERS_15KHZ;
    dci.scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
    dci.repetitions = 1;
    dci.schedulingDelayMs = k0Ms;
    dci.harqAckDelayMs = 12;
    dci.harqProcessId = harqId;
    dci.ndi = ndi;
    dci.harqFeedbackDisabled = harqFeedbackDisabled;
    dci.tbsBits = NbIotSpec::GetDlTbsBits(mcs, sfIndex);
    return dci;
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
 * @brief Verify 3GPP TS 36.213 Sec. 16.4 NPDCCH-gated NPDSCH demodulation at PHY, MAC, and E2E
 * HARQ levels: missed or failed NPDCCH must suppress NPDSCH demodulation, soft-buffer mutation,
 * PDU acceptance, and HARQ-ACK transmission, while broadcast SIB31-NB remains NPDCCH-free.
 */
class NbIotNpdcchGatedNpdschTestCase : public TestCase
{
  public:
    NbIotNpdcchGatedNpdschTestCase()
        : TestCase("NB-IoT TS 36.213 Sec. 16.4 NPDCCH-gated NPDSCH demodulation and HARQ recovery")
    {
    }

  private:
    /**
     * @brief Verify NbIotUePhy gates unicast NPDSCH demodulation and DL HARQ Chase-combining
     * soft-buffer updates on a matching decoded DL DCI, enforces one-shot DCI consumption,
     * rejects DCI_N0/HARQ-ID mismatches, and still decodes broadcast SIB31-NB without NPDCCH.
     */
    void VerifyPhyNpdcchGatingAndSoftBufferProtection()
    {
        // Phase A: Terrestrial PHY-level NPDCCH gating and HARQ 0 soft-buffer preservation.
        {
            SysDciRxObserver dciObs;
            SysNpdschRxObserver npdschObs;
            SysPhyRxObserver rxObs;
            SystemTestCleanupGuard cleanup;

            constexpr uint16_t ueRnti = 1001;
            constexpr double dlFreqHz = 925.0e6;
            constexpr double txPowerDbm = 43.0;
            constexpr double ueNfDb = 7.0;
            const double noise180kDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + ueNfDb +
                                        10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
            const double highSnrLossDb = txPowerDbm - (noise180kDbm + 20.0);
            const double seedSnrDb = -3.0;
            const double seedSinrLin = NbIotSpec::DbToLinear(seedSnrDb);
            const double seedLossDb = txPowerDbm - (noise180kDbm + seedSnrDb);
            const double failNpdcchLossDb = txPowerDbm - (noise180kDbm - 25.0);

            auto enbNode = CreateObject<Node>();
            auto ueNode = CreateObject<Node>();
            auto enbMob = CreateObject<ConstantPositionMobilityModel>();
            auto ueMob = CreateObject<ConstantPositionMobilityModel>();
            enbMob->SetPosition(Vector(0.0, 0.0, 25.0));
            ueMob->SetPosition(Vector(300.0, 0.0, 1.5));
            enbNode->AggregateObject(enbMob);
            ueNode->AggregateObject(ueMob);

            auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
            auto delayModel = CreateObject<ConstantSpeedPropagationDelayModel>();
            auto lossModel = CreateObject<MatrixPropagationLossModel>();
            lossModel->SetDefaultLoss(highSnrLossDb);
            dlChannel->SetPropagationDelayModel(delayModel);
            dlChannel->AddPropagationLossModel(lossModel);

            auto enbPhy = CreateObject<NbIotEnbPhy>();
            enbPhy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
            enbPhy->SetCellId(1);
            enbPhy->SetDlCenterFrequencyHz(dlFreqHz);
            enbPhy->SetTxPowerDbm(txPowerDbm);
            enbPhy->SetMobility(enbMob);
            enbPhy->SetTxChannel(dlChannel);

            auto dlHarq = CreateObject<NbIotHarqManager>();
            dlHarq->SetNumProcesses(2);

            auto uePhy = CreateObject<NbIotUePhy>();
            uePhy->SetCellId(1);
            uePhy->SetImsi(1);
            uePhy->SetRnti(ueRnti);
            uePhy->SetDlCenterFrequencyHz(dlFreqHz);
            uePhy->SetNoiseFigureDb(ueNfDb);
            uePhy->SetMobility(ueMob);
            uePhy->SetChannel(dlChannel);
            uePhy->GetErrorModel()->AssignStreams(701);
            uePhy->SetDciRxCallback(MakeCallback(&SysDciRxObserver::OnDciRx, &dciObs));
            uePhy->SetNpdschRxCallback(MakeCallback(&SysNpdschRxObserver::OnNpdschRx, &npdschObs));
            uePhy->SetGetDlHarqPriorSinrCallback(
                MakeCallback(&NbIotHarqManager::GetRxPriorSinrLinear, dlHarq));
            uePhy->SetUpdateDlHarqSinrCallback(
                MakeCallback(&NbIotHarqManager::UpdateRxCombiningState, dlHarq));
            uePhy->TraceConnectWithoutContext("RxTrace",
                                              MakeCallback(&SysPhyRxObserver::OnRx, &rxObs));

            cleanup.Track(enbPhy);
            cleanup.Track(uePhy);
            cleanup.Track(dlHarq);
            cleanup.Track(dlChannel);

            uePhy->StartOperation();
            enbPhy->StartOperation();

            const NbIotDci unschedDci = MakeDlDataDci(ueRnti, 0, true, 6, 0, 4);
            const NbIotDci seedDci = MakeDlDataDci(ueRnti, 0, false, 13, 0, 4);
            const NbIotDci retxHighDci = MakeDlDataDci(ueRnti, 0, false, 6, 0, 4);
            const NbIotDci newNdiDci = MakeDlDataDci(ueRnti, 0, true, 6, 0, 4);
            const NbIotDci harq1Dci = MakeDlDataDci(ueRnti, 1, true, 6, 0, 4);
            NbIotDci ulGrantDci;
            ulGrantDci.format = NbIotDciFormat::DCI_N0;
            ulGrantDci.rnti = ueRnti;
            ulGrantDci.mcs = 6;
            ulGrantDci.resourceIndex = 0;
            ulGrantDci.numTones = NB_IOT_NUM_SUBCARRIERS_15KHZ;
            ulGrantDci.scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
            ulGrantDci.repetitions = 1;
            ulGrantDci.schedulingDelayMs = 4;
            ulGrantDci.harqProcessId = 1;
            ulGrantDci.ndi = true;
            ulGrantDci.tbsBits = NbIotSpec::GetUlTbsBits(ulGrantDci.mcs, ulGrantDci.resourceIndex);

            Ptr<Packet> pdu = MakeDlDataPdu(ueRnti, 1, 1, 4);

            uint32_t totalAfterUnsched = 99;
            uint32_t successAfterUnsched = 99;
            uint32_t traceSuccessAfterUnsched = 99;
            double priorAfterUnsched = -1.0;

            uint32_t dciAfterSeed = 0;
            uint32_t totalAfterSeed = 0;
            uint32_t successAfterSeed = 99;
            double priorAfterSeed = -1.0;

            uint32_t dciAfterFailRetx = 99;
            uint32_t totalAfterFailRetx = 99;
            uint32_t successAfterFailRetx = 99;
            double priorAfterFailRetx = -1.0;

            uint32_t dciAfterFailNewNdi = 99;
            uint32_t totalAfterFailNewNdi = 99;
            uint32_t successAfterFailNewNdi = 99;
            double priorAfterFailNewNdi = -1.0;

            uint32_t dciAfterValidRetx = 0;
            uint32_t totalAfterValidRetx = 0;
            double sinrAfterValidRetx = -1000.0;
            double priorAfterValidRetx = -1.0;

            uint32_t dciAfterDciN0 = 0;
            uint32_t totalAfterDciN0 = 99;
            uint32_t successAfterDciN0 = 99;

            uint32_t totalAfterFirstPdsch = 0;
            uint32_t successAfterFirstPdsch = 0;
            uint32_t totalAfterStraySecond = 99;
            uint32_t successAfterStraySecond = 99;

            uint32_t totalAfterHarqMismatch = 99;
            uint32_t successAfterHarqMismatch = 99;

            // Step 1: Unscheduled +20 dB NPDSCH with no preceding NPDCCH must not be demodulated.
            Simulator::Schedule(MilliSeconds(10),
                                &NbIotEnbPhy::SendNpdsch,
                                enbPhy,
                                unschedDci,
                                pdu->Copy());
            Simulator::Schedule(MilliSeconds(15), [&]() {
                totalAfterUnsched = npdschObs.totalCount;
                successAfterUnsched = npdschObs.successCount;
                traceSuccessAfterUnsched =
                    rxObs.CountByChannelAndSuccess(NbIotChannelType::NPDSCH, true);
                priorAfterUnsched = dlHarq->GetRxPriorSinrLinear(0, true);
            });

            // Step 2: Legitimate NPDCCH (+20 dB) + failing NPDSCH (-3 dB, MCS 13) seeds HARQ 0.
            Simulator::Schedule(MilliSeconds(20),
                                &NbIotEnbPhy::SendNpdcch,
                                enbPhy,
                                seedDci,
                                static_cast<uint16_t>(2));
            Simulator::Schedule(MilliSeconds(24),
                                [&]() { lossModel->SetDefaultLoss(seedLossDb); });
            Simulator::Schedule(MilliSeconds(26),
                                &NbIotEnbPhy::SendNpdsch,
                                enbPhy,
                                seedDci,
                                pdu->Copy());
            Simulator::Schedule(MilliSeconds(30), [&]() {
                dciAfterSeed = dciObs.dcis.size();
                totalAfterSeed = npdschObs.totalCount;
                successAfterSeed = npdschObs.successCount;
                priorAfterSeed = dlHarq->GetRxPriorSinrLinear(0, false);
            });

            // Step 3: Failed NPDCCH (-25 dB) + high-SNR (+20 dB) retx NPDSCH (HARQ 0, ndi=false)
            // must not demodulate or mutate HARQ 0 soft buffer.
            Simulator::Schedule(MilliSeconds(38),
                                [&]() { lossModel->SetDefaultLoss(failNpdcchLossDb); });
            Simulator::Schedule(MilliSeconds(40),
                                &NbIotEnbPhy::SendNpdcch,
                                enbPhy,
                                retxHighDci,
                                static_cast<uint16_t>(1));
            Simulator::Schedule(MilliSeconds(43),
                                [&]() { lossModel->SetDefaultLoss(highSnrLossDb); });
            Simulator::Schedule(MilliSeconds(45),
                                &NbIotEnbPhy::SendNpdsch,
                                enbPhy,
                                retxHighDci,
                                pdu->Copy());
            Simulator::Schedule(MilliSeconds(50), [&]() {
                dciAfterFailRetx = dciObs.dcis.size();
                totalAfterFailRetx = npdschObs.totalCount;
                successAfterFailRetx = npdschObs.successCount;
                priorAfterFailRetx = dlHarq->GetRxPriorSinrLinear(0, false);
            });

            // Step 4: Failed NPDCCH (-25 dB) + high-SNR (+20 dB) new-NDI NPDSCH (HARQ 0, ndi=true)
            // must not flush or overwrite HARQ 0's existing ndi=false soft buffer.
            Simulator::Schedule(MilliSeconds(58),
                                [&]() { lossModel->SetDefaultLoss(failNpdcchLossDb); });
            Simulator::Schedule(MilliSeconds(60),
                                &NbIotEnbPhy::SendNpdcch,
                                enbPhy,
                                newNdiDci,
                                static_cast<uint16_t>(1));
            Simulator::Schedule(MilliSeconds(63),
                                [&]() { lossModel->SetDefaultLoss(highSnrLossDb); });
            Simulator::Schedule(MilliSeconds(65),
                                &NbIotEnbPhy::SendNpdsch,
                                enbPhy,
                                newNdiDci,
                                pdu->Copy());
            Simulator::Schedule(MilliSeconds(70), [&]() {
                dciAfterFailNewNdi = dciObs.dcis.size();
                totalAfterFailNewNdi = npdschObs.totalCount;
                successAfterFailNewNdi = npdschObs.successCount;
                priorAfterFailNewNdi = dlHarq->GetRxPriorSinrLinear(0, false);
            });

            // Step 5: Valid retx NPDCCH (+20 dB) + NPDSCH (-3 dB) must achieve +3.01 dB Chase
            // combining against Step 2's intact soft buffer.
            Simulator::Schedule(MilliSeconds(78),
                                [&]() { lossModel->SetDefaultLoss(highSnrLossDb); });
            Simulator::Schedule(MilliSeconds(80),
                                &NbIotEnbPhy::SendNpdcch,
                                enbPhy,
                                seedDci,
                                static_cast<uint16_t>(2));
            Simulator::Schedule(MilliSeconds(84),
                                [&]() { lossModel->SetDefaultLoss(seedLossDb); });
            Simulator::Schedule(MilliSeconds(86),
                                &NbIotEnbPhy::SendNpdsch,
                                enbPhy,
                                seedDci,
                                pdu->Copy());
            Simulator::Schedule(MilliSeconds(92), [&]() {
                dciAfterValidRetx = dciObs.dcis.size();
                totalAfterValidRetx = npdschObs.totalCount;
                sinrAfterValidRetx = npdschObs.lastSinrDb;
                priorAfterValidRetx = dlHarq->GetRxPriorSinrLinear(0, false);
            });

            // Step 6: Succeeding UL grant DCI_N0 must not unlock NPDSCH reception.
            Simulator::Schedule(MilliSeconds(100),
                                [&]() { lossModel->SetDefaultLoss(highSnrLossDb); });
            Simulator::Schedule(MilliSeconds(102),
                                &NbIotEnbPhy::SendNpdcch,
                                enbPhy,
                                ulGrantDci,
                                static_cast<uint16_t>(2));
            Simulator::Schedule(MilliSeconds(108),
                                &NbIotEnbPhy::SendNpdsch,
                                enbPhy,
                                harq1Dci,
                                pdu->Copy());
            Simulator::Schedule(MilliSeconds(114), [&]() {
                dciAfterDciN0 = dciObs.dcis.size();
                totalAfterDciN0 = npdschObs.totalCount;
                successAfterDciN0 = npdschObs.successCount;
            });

            // Step 7: One decoded DCI_N1 unlocks only its paired NPDSCH, not a second stray burst.
            Simulator::Schedule(MilliSeconds(120),
                                &NbIotEnbPhy::SendNpdcch,
                                enbPhy,
                                harq1Dci,
                                static_cast<uint16_t>(2));
            Simulator::Schedule(MilliSeconds(126),
                                &NbIotEnbPhy::SendNpdsch,
                                enbPhy,
                                harq1Dci,
                                pdu->Copy());
            Simulator::Schedule(MilliSeconds(132), [&]() {
                totalAfterFirstPdsch = npdschObs.totalCount;
                successAfterFirstPdsch = npdschObs.successCount;
            });
            Simulator::Schedule(MilliSeconds(136),
                                &NbIotEnbPhy::SendNpdsch,
                                enbPhy,
                                harq1Dci,
                                pdu->Copy());
            Simulator::Schedule(MilliSeconds(142), [&]() {
                totalAfterStraySecond = npdschObs.totalCount;
                successAfterStraySecond = npdschObs.successCount;
            });

            // Step 8: Decoded DCI_N1 for HARQ 0 must not unlock an NPDSCH for HARQ 1.
            Simulator::Schedule(MilliSeconds(150),
                                &NbIotEnbPhy::SendNpdcch,
                                enbPhy,
                                newNdiDci,
                                static_cast<uint16_t>(2));
            Simulator::Schedule(MilliSeconds(156),
                                &NbIotEnbPhy::SendNpdsch,
                                enbPhy,
                                harq1Dci,
                                pdu->Copy());
            Simulator::Schedule(MilliSeconds(162), [&]() {
                totalAfterHarqMismatch = npdschObs.totalCount;
                successAfterHarqMismatch = npdschObs.successCount;
            });

            Simulator::Stop(MilliSeconds(170));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                totalAfterUnsched,
                0u,
                "TS 36.213 Sec. 16.4: unscheduled NPDSCH without NPDCCH must not invoke "
                "NpdschRxCallback");
            NS_TEST_EXPECT_MSG_EQ(successAfterUnsched,
                                  0u,
                                  "Unscheduled NPDSCH must not decode successfully");
            NS_TEST_EXPECT_MSG_EQ(traceSuccessAfterUnsched,
                                  0u,
                                  "Unscheduled NPDSCH must not trace a successful NPDSCH decode");
            NS_TEST_EXPECT_MSG_EQ_TOL(priorAfterUnsched,
                                      0.0,
                                      1e-9,
                                      "Unscheduled NPDSCH must not mutate DL HARQ soft buffer");

            NS_TEST_EXPECT_MSG_EQ(dciAfterSeed, 1u, "Step 2 NPDCCH must decode");
            NS_TEST_EXPECT_MSG_EQ(totalAfterSeed, 1u, "Step 2 scheduled NPDSCH must be evaluated");
            NS_TEST_EXPECT_MSG_EQ(successAfterSeed, 0u, "Step 2 MCS 13 NPDSCH at -3 dB must fail");
            NS_TEST_EXPECT_MSG_EQ_TOL(priorAfterSeed,
                                      seedSinrLin,
                                      1e-3,
                                      "Step 2 must seed HARQ 0 soft buffer with -3 dB linear SINR");

            NS_TEST_EXPECT_MSG_EQ(dciAfterFailRetx, 1u, "Step 3 -25 dB NPDCCH must fail");
            NS_TEST_EXPECT_MSG_EQ(
                totalAfterFailRetx,
                1u,
                "Step 3 high-SNR NPDSCH after failed NPDCCH must not be demodulated");
            NS_TEST_EXPECT_MSG_EQ(
                successAfterFailRetx,
                0u,
                "Step 3 high-SNR NPDSCH after failed NPDCCH must not decode");
            NS_TEST_EXPECT_MSG_EQ_TOL(
                priorAfterFailRetx,
                seedSinrLin,
                1e-3,
                "Step 3 missed-DCI NPDSCH must not combine with or clear HARQ 0 soft buffer");

            NS_TEST_EXPECT_MSG_EQ(dciAfterFailNewNdi, 1u, "Step 4 -25 dB NPDCCH must fail");
            NS_TEST_EXPECT_MSG_EQ(
                totalAfterFailNewNdi,
                1u,
                "Step 4 new-NDI NPDSCH after failed NPDCCH must not be demodulated");
            NS_TEST_EXPECT_MSG_EQ(successAfterFailNewNdi,
                                  0u,
                                  "Step 4 new-NDI NPDSCH after failed NPDCCH must not decode");
            NS_TEST_EXPECT_MSG_EQ_TOL(
                priorAfterFailNewNdi,
                seedSinrLin,
                1e-3,
                "Step 4 missed-DCI new-NDI NPDSCH must not flush HARQ 0 ndi=false soft buffer");

            NS_TEST_EXPECT_MSG_EQ(dciAfterValidRetx, 2u, "Step 5 valid retx NPDCCH must decode");
            NS_TEST_EXPECT_MSG_EQ(totalAfterValidRetx,
                                  2u,
                                  "Step 5 valid retx NPDSCH must be demodulated");
            NS_TEST_EXPECT_MSG_EQ_TOL(
                sinrAfterValidRetx,
                NbIotSpec::LinearToDb(2.0 * seedSinrLin),
                0.05,
                "Step 5 valid retx must achieve full +3.01 dB Chase combining gain");
            NS_TEST_EXPECT_MSG_EQ_TOL(priorAfterValidRetx,
                                      2.0 * seedSinrLin,
                                      1e-3,
                                      "HARQ 0 soft buffer must accumulate exactly 2x seed SINR");

            NS_TEST_EXPECT_MSG_EQ(dciAfterDciN0, 3u, "Step 6 DCI_N0 must decode");
            NS_TEST_EXPECT_MSG_EQ(totalAfterDciN0,
                                  2u,
                                  "Step 6 UL grant DCI_N0 must not unlock DL NPDSCH reception");
            NS_TEST_EXPECT_MSG_EQ(successAfterDciN0,
                                  0u,
                                  "Step 6 NPDSCH after DCI_N0 must not decode");

            NS_TEST_EXPECT_MSG_EQ(totalAfterFirstPdsch,
                                  3u,
                                  "Step 7 paired NPDSCH after DCI_N1 must be demodulated");
            NS_TEST_EXPECT_MSG_EQ(successAfterFirstPdsch,
                                  1u,
                                  "Step 7 paired NPDSCH after DCI_N1 must decode");
            NS_TEST_EXPECT_MSG_EQ(
                totalAfterStraySecond,
                3u,
                "Step 7 second unscheduled NPDSCH after consumed DCI_N1 must not be demodulated");
            NS_TEST_EXPECT_MSG_EQ(successAfterStraySecond,
                                  1u,
                                  "Step 7 second stray NPDSCH must not decode");

            NS_TEST_EXPECT_MSG_EQ(
                totalAfterHarqMismatch,
                3u,
                "Step 8 NPDSCH with mismatched HARQ process ID must not be demodulated");
            NS_TEST_EXPECT_MSG_EQ(successAfterHarqMismatch,
                                  1u,
                                  "Step 8 HARQ-ID-mismatched NPDSCH must not decode");
        }

        // Phase B: Broadcast SIB31-NB on NPDSCH (SI-RNTI) must still decode without NPDCCH
        // per 3GPP TS 36.213 Sec. 16.4.1 and TS 36.331.
        {
            SysNpdschRxObserver npdschObs;
            SystemTestCleanupGuard cleanup;

            constexpr double dlFreqHz = 2170.0e6;
            constexpr double txPowerDbm = 43.0;
            constexpr double targetRxDbm = -95.0;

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

            auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
            auto delayModel = CreateObject<ConstantSpeedPropagationDelayModel>();
            auto lossModel = CreateObject<MatrixPropagationLossModel>();
            lossModel->SetDefaultLoss(txPowerDbm - targetRxDbm);
            dlChannel->SetPropagationDelayModel(delayModel);
            dlChannel->AddPropagationLossModel(lossModel);

            auto enbPhy = CreateObject<NbIotEnbPhy>();
            enbPhy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
            enbPhy->SetCellId(1);
            enbPhy->SetDlCenterFrequencyHz(dlFreqHz);
            enbPhy->SetTxPowerDbm(txPowerDbm);
            enbPhy->SetMobility(satMob);
            enbPhy->SetNtnModel(ntnModel);
            enbPhy->SetTxChannel(dlChannel);

            auto uePhy = CreateObject<NbIotUePhy>();
            uePhy->SetCellId(1);
            uePhy->SetImsi(1);
            uePhy->SetDlCenterFrequencyHz(dlFreqHz);
            uePhy->SetMobility(ueMob);
            uePhy->SetNtnModel(ntnModel);
            uePhy->SetChannel(dlChannel);
            uePhy->GetErrorModel()->AssignStreams(702);
            uePhy->SetNpdschRxCallback(MakeCallback(&SysNpdschRxObserver::OnNpdschRx, &npdschObs));

            cleanup.Track(enbPhy);
            cleanup.Track(uePhy);
            cleanup.Track(ntnModel);
            cleanup.Track(dlChannel);

            uePhy->StartOperation();
            Simulator::Schedule(MilliSeconds(10), &NbIotEnbPhy::SendSib31, enbPhy);
            Simulator::Stop(MilliSeconds(50));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                uePhy->GetCachedSib31().valid,
                true,
                "Broadcast SIB31-NB on NPDSCH (SI-RNTI) must still decode without NPDCCH");
            NS_TEST_EXPECT_MSG_EQ(npdschObs.totalCount,
                                  0u,
                                  "Broadcast SIB31-NB must not invoke unicast NpdschRxCallback");
        }
    }

    /**
     * @brief Verify full UE PHY+MAC stack rejects Paging, RAR, Msg4, and DL-SCH DATA_SEGMENT
     * when NPDCCH fails (even if NPDSCH arrives at +20 dB SNR), sends no HARQ-ACK/NACK on
     * missed DCI, and recovers cleanly once the scheduling NPDCCH succeeds.
     */
    void VerifyMacPhyControlAndDataDciGating()
    {
        SysUlTxObserver ulObs;
        SysDlSduObserver dlSduObs;
        SystemTestCleanupGuard cleanup;

        constexpr uint64_t ueImsi = 1;
        constexpr uint16_t assignedRnti = 1001;
        constexpr uint32_t fixedPreamble = 5;
        constexpr double dlFreqHz = 925.0e6;
        constexpr double ulFreqHz = 880.0e6;
        constexpr double txPowerDbm = 43.0;
        constexpr double ueNfDb = 7.0;
        const double noise180kDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + ueNfDb +
                                    10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double highSnrLossDb = txPowerDbm - (noise180kDbm + 20.0);
        const double failNpdcchLossDb = txPowerDbm - (noise180kDbm - 25.0);

        auto enbNode = CreateObject<Node>();
        auto ueNode = CreateObject<Node>();
        auto enbMob = CreateObject<ConstantPositionMobilityModel>();
        auto ueMob = CreateObject<ConstantPositionMobilityModel>();
        enbMob->SetPosition(Vector(0.0, 0.0, 25.0));
        ueMob->SetPosition(Vector(300.0, 0.0, 1.5));
        enbNode->AggregateObject(enbMob);
        ueNode->AggregateObject(ueMob);

        auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
        auto ulChannel = CreateObject<MultiModelSpectrumChannel>();
        auto delayModel = CreateObject<ConstantSpeedPropagationDelayModel>();
        auto dlLoss = CreateObject<MatrixPropagationLossModel>();
        auto ulLoss = CreateObject<MatrixPropagationLossModel>();
        dlLoss->SetDefaultLoss(highSnrLossDb);
        ulLoss->SetDefaultLoss(highSnrLossDb);
        dlChannel->SetPropagationDelayModel(delayModel);
        dlChannel->AddPropagationLossModel(dlLoss);
        ulChannel->SetPropagationDelayModel(delayModel);
        ulChannel->AddPropagationLossModel(ulLoss);

        ulChannel->TraceConnectWithoutContext("TxSigParams",
                                              MakeCallback(&SysUlTxObserver::OnTx, &ulObs));

        auto enbPhy = CreateObject<NbIotEnbPhy>();
        enbPhy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
        enbPhy->SetCellId(1);
        enbPhy->SetDlCenterFrequencyHz(dlFreqHz);
        enbPhy->SetUlCenterFrequencyHz(ulFreqHz);
        enbPhy->SetTxPowerDbm(txPowerDbm);
        enbPhy->SetMobility(enbMob);
        enbPhy->SetTxChannel(dlChannel);
        enbPhy->SetChannel(ulChannel);

        auto uePhy = CreateObject<NbIotUePhy>();
        uePhy->SetCellId(1);
        uePhy->SetImsi(ueImsi);
        uePhy->SetDlCenterFrequencyHz(dlFreqHz);
        uePhy->SetUlCenterFrequencyHz(ulFreqHz);
        uePhy->SetNoiseFigureDb(ueNfDb);
        uePhy->SetMobility(ueMob);
        uePhy->SetChannel(dlChannel);
        uePhy->SetTxChannel(ulChannel);
        uePhy->GetErrorModel()->AssignStreams(703);

        auto ueRrc = CreateObject<NbIotUeRrc>();
        ueRrc->SetPhy(uePhy);

        auto ueMac = CreateObject<NbIotUeMac>();
        ueMac->SetImsi(ueImsi);
        ueMac->SetForcedCeLevel(NbIotCoverageLevel::CE0);
        ueMac->SetFixedPreambleId(static_cast<int32_t>(fixedPreamble));
        ueMac->SetPhy(uePhy);
        ueMac->SetRrc(ueRrc);
        ueMac->AssignStreams(704);
        ueMac->SetDlSduRxCallback(MakeCallback(&SysDlSduObserver::OnDlSdu, &dlSduObs));

        cleanup.Track(enbPhy);
        cleanup.Track(ueMac);
        cleanup.Track(ueRrc);
        cleanup.Track(uePhy);
        cleanup.Track(dlChannel);
        cleanup.Track(ulChannel);

        uePhy->StartOperation();
        enbPhy->StartOperation();

        NbIotDci pageDci;
        Ptr<Packet> pagePkt = MakePagingPduAndDci(ueImsi, 4, pageDci);
        NbIotDci rarDci;
        Ptr<Packet> rarPkt = MakeRarPduAndDci(assignedRnti, fixedPreamble, 4, rarDci);
        NbIotDci msg4Dci;
        Ptr<Packet> msg4Pkt = MakeMsg4PduAndDci(assignedRnti, ueImsi, 4, msg4Dci);
        const NbIotDci dataDci = MakeDlDataDci(assignedRnti, 0, true, 6, 3, 4, false);
        Ptr<Packet> dataPkt = MakeDlDataPdu(assignedRnti, ueImsi, 1, 24);

        uint32_t raAttemptsAfterFailedPaging = 99;
        uint32_t nprachAfterFailedPaging = 99;
        uint32_t nprachAfterValidPaging = 0;

        uint16_t rntiAfterFailedRar = 9999;
        uint32_t msg3AfterFailedRar = 99;
        uint16_t rntiAfterValidRar = 0;
        uint32_t msg3AfterValidRar = 0;

        bool connectedAfterFailedMsg4 = true;
        uint32_t raSuccessAfterFailedMsg4 = 99;
        bool connectedAfterValidMsg4 = false;
        uint32_t raSuccessAfterValidMsg4 = 0;

        uint32_t dlSduAfterFailedData = 99;
        size_t f2AfterFailedData = 99;

        // 1. Paging (DCI_N2): failed NPDCCH + strong NPDSCH must NOT wake idle UE.
        Simulator::Schedule(MilliSeconds(8), [&]() { dlLoss->SetDefaultLoss(failNpdcchLossDb); });
        Simulator::Schedule(MilliSeconds(10),
                            &NbIotEnbPhy::SendNpdcch,
                            enbPhy,
                            pageDci,
                            static_cast<uint16_t>(1));
        Simulator::Schedule(MilliSeconds(13), [&]() { dlLoss->SetDefaultLoss(highSnrLossDb); });
        Simulator::Schedule(MilliSeconds(15),
                            &NbIotEnbPhy::SendNpdsch,
                            enbPhy,
                            pageDci,
                            pagePkt->Copy());
        Simulator::Schedule(MilliSeconds(250), [&]() {
            raAttemptsAfterFailedPaging = ueMac->GetTotalRaAttempts();
            nprachAfterFailedPaging = ulObs.nprachCount;
        });

        // Succeeding Paging NPDCCH + NPDSCH wakes idle UE (NPRACH fires at t=320 ms).
        Simulator::Schedule(MilliSeconds(260),
                            &NbIotEnbPhy::SendNpdcch,
                            enbPhy,
                            pageDci,
                            static_cast<uint16_t>(2));
        Simulator::Schedule(MilliSeconds(266),
                            &NbIotEnbPhy::SendNpdsch,
                            enbPhy,
                            pageDci,
                            pagePkt->Copy());
        Simulator::Schedule(MilliSeconds(345),
                            [&]() { nprachAfterValidPaging = ulObs.nprachCount; });

        // 2. RAR (DCI_N1, isRar=true): failed NPDCCH + strong NPDSCH must NOT trigger Msg3.
        Simulator::Schedule(MilliSeconds(358), [&]() { dlLoss->SetDefaultLoss(failNpdcchLossDb); });
        Simulator::Schedule(MilliSeconds(360),
                            &NbIotEnbPhy::SendNpdcch,
                            enbPhy,
                            rarDci,
                            static_cast<uint16_t>(1));
        Simulator::Schedule(MilliSeconds(363), [&]() { dlLoss->SetDefaultLoss(highSnrLossDb); });
        Simulator::Schedule(MilliSeconds(365),
                            &NbIotEnbPhy::SendNpdsch,
                            enbPhy,
                            rarDci,
                            rarPkt->Copy());
        Simulator::Schedule(MilliSeconds(395), [&]() {
            rntiAfterFailedRar = ueMac->GetRnti();
            msg3AfterFailedRar = ulObs.msg3Count;
        });

        // Succeeding RAR NPDCCH + NPDSCH assigns RNTI 1001 and transmits Msg3.
        Simulator::Schedule(MilliSeconds(400),
                            &NbIotEnbPhy::SendNpdcch,
                            enbPhy,
                            rarDci,
                            static_cast<uint16_t>(2));
        Simulator::Schedule(MilliSeconds(406),
                            &NbIotEnbPhy::SendNpdsch,
                            enbPhy,
                            rarDci,
                            rarPkt->Copy());
        Simulator::Schedule(MilliSeconds(445), [&]() {
            rntiAfterValidRar = ueMac->GetRnti();
            msg3AfterValidRar = ulObs.msg3Count;
        });

        // 3. Msg4 (DCI_N1, isMsg4=true): failed NPDCCH + strong NPDSCH must NOT complete RA.
        Simulator::Schedule(MilliSeconds(458), [&]() { dlLoss->SetDefaultLoss(failNpdcchLossDb); });
        Simulator::Schedule(MilliSeconds(460),
                            &NbIotEnbPhy::SendNpdcch,
                            enbPhy,
                            msg4Dci,
                            static_cast<uint16_t>(1));
        Simulator::Schedule(MilliSeconds(463), [&]() { dlLoss->SetDefaultLoss(highSnrLossDb); });
        Simulator::Schedule(MilliSeconds(465),
                            &NbIotEnbPhy::SendNpdsch,
                            enbPhy,
                            msg4Dci,
                            msg4Pkt->Copy());
        Simulator::Schedule(MilliSeconds(480), [&]() {
            connectedAfterFailedMsg4 = ueMac->IsConnected();
            raSuccessAfterFailedMsg4 = ueMac->GetRaSuccessCount();
        });

        // Succeeding Msg4 NPDCCH + NPDSCH completes Random Access.
        Simulator::Schedule(MilliSeconds(490),
                            &NbIotEnbPhy::SendNpdcch,
                            enbPhy,
                            msg4Dci,
                            static_cast<uint16_t>(2));
        Simulator::Schedule(MilliSeconds(496),
                            &NbIotEnbPhy::SendNpdsch,
                            enbPhy,
                            msg4Dci,
                            msg4Pkt->Copy());
        Simulator::Schedule(MilliSeconds(510), [&]() {
            connectedAfterValidMsg4 = ueMac->IsConnected();
            raSuccessAfterValidMsg4 = ueMac->GetRaSuccessCount();
        });

        // 4. DL-SCH DATA_SEGMENT: failed NPDCCH + strong NPDSCH must neither deliver SDU nor
        // transmit HARQ-ACK/NACK (DTX per TS 36.213 Sec. 16.4.2).
        Simulator::Schedule(MilliSeconds(518), [&]() { dlLoss->SetDefaultLoss(failNpdcchLossDb); });
        Simulator::Schedule(MilliSeconds(520),
                            &NbIotEnbPhy::SendNpdcch,
                            enbPhy,
                            dataDci,
                            static_cast<uint16_t>(1));
        Simulator::Schedule(MilliSeconds(523), [&]() { dlLoss->SetDefaultLoss(highSnrLossDb); });
        Simulator::Schedule(MilliSeconds(525),
                            &NbIotEnbPhy::SendNpdsch,
                            enbPhy,
                            dataDci,
                            dataPkt->Copy());
        Simulator::Schedule(MilliSeconds(560), [&]() {
            dlSduAfterFailedData = dlSduObs.rxPackets;
            f2AfterFailedData = ulObs.harqAcks.size();
        });

        // Succeeding DL-SCH NPDCCH + NPDSCH delivers SDU once and sends HARQ-ACK.
        Simulator::Schedule(MilliSeconds(570),
                            &NbIotEnbPhy::SendNpdcch,
                            enbPhy,
                            dataDci,
                            static_cast<uint16_t>(2));
        Simulator::Schedule(MilliSeconds(576),
                            &NbIotEnbPhy::SendNpdsch,
                            enbPhy,
                            dataDci,
                            dataPkt->Copy());

        Simulator::Stop(MilliSeconds(620));
        Simulator::Run();

        NS_TEST_EXPECT_MSG_EQ(
            raAttemptsAfterFailedPaging,
            0u,
            "Idle UE must not initiate RA when Paging DCI_N2 NPDCCH fails");
        NS_TEST_EXPECT_MSG_EQ(nprachAfterFailedPaging,
                              0u,
                              "Idle UE must not transmit NPRACH when Paging NPDCCH fails");
        NS_TEST_EXPECT_MSG_EQ(nprachAfterValidPaging,
                              1u,
                              "Idle UE must wake and transmit NPRACH once Paging NPDCCH succeeds");

        NS_TEST_EXPECT_MSG_EQ(rntiAfterFailedRar,
                              0u,
                              "UE must not adopt temp C-RNTI when RAR NPDCCH fails");
        NS_TEST_EXPECT_MSG_EQ(msg3AfterFailedRar,
                              0u,
                              "UE must not transmit Msg3 when RAR NPDCCH fails");
        NS_TEST_EXPECT_MSG_EQ(rntiAfterValidRar,
                              assignedRnti,
                              "UE must adopt assigned C-RNTI once RAR NPDCCH succeeds");
        NS_TEST_EXPECT_MSG_EQ(msg3AfterValidRar,
                              1u,
                              "UE must transmit Msg3 once RAR NPDCCH succeeds");

        NS_TEST_EXPECT_MSG_EQ(connectedAfterFailedMsg4,
                              false,
                              "UE must not complete RA when Msg4 NPDCCH fails");
        NS_TEST_EXPECT_MSG_EQ(raSuccessAfterFailedMsg4,
                              0u,
                              "RA success count must remain 0 when Msg4 NPDCCH fails");
        NS_TEST_EXPECT_MSG_EQ(connectedAfterValidMsg4,
                              true,
                              "UE must enter RRC_CONNECTED once Msg4 NPDCCH succeeds");
        NS_TEST_EXPECT_MSG_EQ(raSuccessAfterValidMsg4,
                              1u,
                              "RA success count must increment to 1 once Msg4 NPDCCH succeeds");

        NS_TEST_EXPECT_MSG_EQ(dlSduAfterFailedData,
                              0u,
                              "Connected UE must not deliver DL-SCH SDU when DCI_N1 NPDCCH fails");
        NS_TEST_EXPECT_MSG_EQ(
            f2AfterFailedData,
            0u,
            "Connected UE must not transmit HARQ-ACK/NACK (DTX) when DCI_N1 NPDCCH fails");
        NS_TEST_EXPECT_MSG_EQ(dlSduObs.rxPackets,
                              1u,
                              "DL-SCH SDU must be delivered exactly once after valid NPDCCH");
        NS_TEST_EXPECT_MSG_EQ(dlSduObs.rxBytes, 24u, "Delivered DL-SCH SDU byte size must match");
        NS_TEST_EXPECT_MSG_EQ(ulObs.harqAcks.size(),
                              1u,
                              "UE must transmit exactly one NPUSCH_F2 HARQ-ACK after valid decode");
        if (!ulObs.harqAcks.empty())
        {
            NS_TEST_EXPECT_MSG_EQ(ulObs.harqAcks[0].harqId, 0u, "HARQ-ACK process ID must match 0");
            NS_TEST_EXPECT_MSG_EQ(ulObs.harqAcks[0].ack, true, "HARQ-ACK flag must be ACK (true)");
        }
    }

    /**
     * @brief Verify E2E NbIotEnbMac + NbIotUeMac HARQ DTX recovery when only Attempt 1's unicast
     * NPDCCH is jammed while Attempt 1's NPDSCH arrives at high SNR: UE must not deliver Attempt 1
     * prematurely or duplicate on retransmission; eNB HARQ timeout must retransmit and succeed.
     */
    void VerifyE2eHarqRecoveryAfterMissedNpdcch()
    {
        SysUlTxObserver ulObs;
        SysDlSduObserver dlSduObs;
        SystemTestCleanupGuard cleanup;

        constexpr uint64_t ueImsi = 1;
        constexpr uint32_t dlPayloadBytes = 40;
        constexpr double dlFreqHz = 925.0e6;
        constexpr double ulFreqHz = 880.0e6;
        constexpr double enbTxDbm = 43.0;
        constexpr double ueNfDb = 7.0;
        const double noise180kDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + ueNfDb +
                                    10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double normalLossDb = enbTxDbm - (noise180kDbm + 20.0);
        const double jamLossDb = enbTxDbm - (noise180kDbm - 30.0);

        auto enbNode = CreateObject<Node>();
        auto ueNode = CreateObject<Node>();
        auto enbMob = CreateObject<ConstantPositionMobilityModel>();
        auto ueMob = CreateObject<ConstantPositionMobilityModel>();
        enbMob->SetPosition(Vector(0.0, 0.0, 25.0));
        ueMob->SetPosition(Vector(300.0, 0.0, 1.5));
        enbNode->AggregateObject(enbMob);
        ueNode->AggregateObject(ueMob);

        auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
        auto ulChannel = CreateObject<MultiModelSpectrumChannel>();
        auto delayModel = CreateObject<ConstantSpeedPropagationDelayModel>();
        auto dlLoss = CreateObject<MatrixPropagationLossModel>();
        auto ulLoss = CreateObject<MatrixPropagationLossModel>();
        dlLoss->SetDefaultLoss(normalLossDb);
        ulLoss->SetDefaultLoss(normalLossDb);
        dlChannel->SetPropagationDelayModel(delayModel);
        dlChannel->AddPropagationLossModel(dlLoss);
        ulChannel->SetPropagationDelayModel(delayModel);
        ulChannel->AddPropagationLossModel(ulLoss);

        auto enbPhy = CreateObject<NbIotEnbPhy>();
        enbPhy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
        enbPhy->SetCellId(1);
        enbPhy->SetDlCenterFrequencyHz(dlFreqHz);
        enbPhy->SetUlCenterFrequencyHz(ulFreqHz);
        enbPhy->SetTxPowerDbm(enbTxDbm);
        enbPhy->SetMobility(enbMob);
        enbPhy->SetTxChannel(dlChannel);
        enbPhy->SetChannel(ulChannel);
        enbPhy->GetErrorModel()->AssignStreams(710);

        auto enbMac = CreateObject<NbIotEnbMac>();
        enbMac->SetNumHarqProcesses(1);
        enbMac->SetPhy(enbPhy);

        auto uePhy = CreateObject<NbIotUePhy>();
        uePhy->SetCellId(1);
        uePhy->SetImsi(ueImsi);
        uePhy->SetDlCenterFrequencyHz(dlFreqHz);
        uePhy->SetUlCenterFrequencyHz(ulFreqHz);
        uePhy->SetNoiseFigureDb(ueNfDb);
        uePhy->SetMobility(ueMob);
        uePhy->SetChannel(dlChannel);
        uePhy->SetTxChannel(ulChannel);
        uePhy->GetErrorModel()->AssignStreams(711);

        auto ueRrc = CreateObject<NbIotUeRrc>();
        ueRrc->SetPhy(uePhy);

        auto ueMac = CreateObject<NbIotUeMac>();
        ueMac->SetImsi(ueImsi);
        ueMac->SetForcedCeLevel(NbIotCoverageLevel::CE0);
        ueMac->SetPhy(uePhy);
        ueMac->SetRrc(ueRrc);
        ueMac->AssignStreams(712);
        ueMac->SetDlSduRxCallback(MakeCallback(&SysDlSduObserver::OnDlSdu, &dlSduObs));

        cleanup.Track(enbMac);
        cleanup.Track(enbPhy);
        cleanup.Track(ueMac);
        cleanup.Track(ueRrc);
        cleanup.Track(uePhy);
        cleanup.Track(dlChannel);
        cleanup.Track(ulChannel);

        ulChannel->TraceConnectWithoutContext("TxSigParams",
                                              MakeCallback(&SysUlTxObserver::OnTx, &ulObs));

        // Passive DL hook that jams ONLY the first unicast DL-SCH NPDCCH burst, then immediately
        // restores normalLossDb before the paired NPDSCH starts (k0 >= 4 ms later).
        struct FirstDlDataNpdcchJammer
        {
            Ptr<MatrixPropagationLossModel> loss;
            double normalDb;
            double jamDb;
            bool jammed{false};
            bool sampledAfterFirstPdsch{false};
            uint32_t sduCountAfterFirstPdsch{99};
            size_t f2CountAfterFirstPdsch{99};
            SysDlSduObserver* dlSduObs{nullptr};
            SysUlTxObserver* ulObs{nullptr};

            void OnDlTx(Ptr<SpectrumSignalParameters> params)
            {
                auto nb = DynamicCast<NbIotSpectrumSignalParameters>(params);
                if (!nb)
                {
                    return;
                }
                if (!jammed && nb->channelType == NbIotChannelType::NPDCCH &&
                    nb->dci.format == NbIotDciFormat::DCI_N1 && !nb->dci.isRar && !nb->dci.isMsg4 &&
                    nb->rnti != 0 && nb->rnti != NB_IOT_SI_RNTI)
                {
                    jammed = true;
                    loss->SetDefaultLoss(jamDb);
                    Simulator::Schedule(nb->duration, [this]() { loss->SetDefaultLoss(normalDb); });
                }
                else if (jammed && !sampledAfterFirstPdsch &&
                         nb->channelType == NbIotChannelType::NPDSCH &&
                         nb->dci.format == NbIotDciFormat::DCI_N1 && !nb->dci.isRar &&
                         !nb->dci.isMsg4 && nb->rnti != 0 && nb->rnti != NB_IOT_SI_RNTI)
                {
                    // Sample 25 ms after Attempt 1 NPDSCH ends (after k1=12 ms HARQ-ACK window,
                    // well before eNB 120+ ms HARQ timeout triggers Attempt 2).
                    sampledAfterFirstPdsch = true;
                    Simulator::Schedule(nb->duration + MilliSeconds(25), [this]() {
                        sduCountAfterFirstPdsch = dlSduObs->rxPackets;
                        f2CountAfterFirstPdsch = ulObs->harqAcks.size();
                    });
                }
            }
        };

        FirstDlDataNpdcchJammer jammer;
        jammer.loss = dlLoss;
        jammer.normalDb = normalLossDb;
        jammer.jamDb = jamLossDb;
        jammer.dlSduObs = &dlSduObs;
        jammer.ulObs = &ulObs;

        dlChannel->TraceConnectWithoutContext("TxSigParams",
                                              MakeCallback(&FirstDlDataNpdcchJammer::OnDlTx,
                                                           &jammer));

        uePhy->StartOperation();
        enbPhy->StartOperation();

        // Connect UE via an initial UL SDU, then enqueue two 40-byte DL SDUs on a 1-process
        // HARQ manager so the queued second SDU keeps the scheduler ticking across Attempt 1's
        // HARQ ACK timeout and triggers Attempt 2 retransmission cleanly.
        Simulator::Schedule(MilliSeconds(50),
                            &NbIotUeMac::EnqueueUlSdu,
                            ueMac,
                            Create<Packet>(16));
        Simulator::Schedule(MilliSeconds(600), [&]() {
            enbMac->EnqueueDlSdu(ueImsi, Create<Packet>(dlPayloadBytes));
            enbMac->EnqueueDlSdu(ueImsi, Create<Packet>(dlPayloadBytes));
        });

        Simulator::Stop(Seconds(2.0));
        Simulator::Run();

        const NbIotHarqStats dlStats = enbMac->GetAggregateDlHarqStats();

        NS_TEST_ASSERT_MSG_EQ(ueMac->IsConnected(),
                              true,
                              "UE must complete initial RA before DL SDU transfer");
        NS_TEST_ASSERT_MSG_EQ(jammer.jammed,
                              true,
                              "Test jammer must intercept Attempt 1 unicast DL-SCH NPDCCH");
        NS_TEST_ASSERT_MSG_EQ(jammer.sampledAfterFirstPdsch,
                              true,
                              "Test hook must observe Attempt 1 NPDSCH after jammed NPDCCH");
        NS_TEST_EXPECT_MSG_EQ(
            jammer.sduCountAfterFirstPdsch,
            0u,
            "UE must not deliver Attempt 1 DL SDU when Attempt 1 NPDCCH was jammed");
        NS_TEST_EXPECT_MSG_EQ(
            jammer.f2CountAfterFirstPdsch,
            0u,
            "UE must not send HARQ-ACK/NACK (DTX) for Attempt 1 when Attempt 1 NPDCCH was jammed");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(
            dlStats.retxCount,
            1u,
            "eNB DL HARQ must retransmit after UE DTX on jammed Attempt 1 NPDCCH");
        NS_TEST_EXPECT_MSG_EQ(
            dlStats.ackCount,
            2u,
            "eNB DL HARQ must receive ACKs for both DL SDUs after Attempt 2 recovery");
        NS_TEST_EXPECT_MSG_EQ(
            dlSduObs.rxPackets,
            2u,
            "Both DL SDUs must be delivered exactly once (no premature Attempt 1 delivery or "
            "duplicate)");
        NS_TEST_EXPECT_MSG_EQ(dlSduObs.rxBytes,
                              2u * dlPayloadBytes,
                              "Recovered DL SDU byte count must match 2 * 40 bytes");
    }

    void DoRun() override
    {
        VerifyPhyNpdcchGatingAndSoftBufferProtection();
        VerifyMacPhyControlAndDataDciGating();
        VerifyE2eHarqRecoveryAfterMissedNpdcch();
    }
};

/**
 * @ingroup nb-iot-tests
 * @brief Verify cross-UE control messages (other UEs' RAR, Msg4, and broadcast Paging DCI_N2)
 * never clobber a UE's pending DL DCI state (m_lastDlDci), suppress DL HARQ-ACK, cause DL data
 * loss, or leak across RNTIs at PHY or MAC.
 */
class NbIotCrossUeControlDciIsolationTestCase : public TestCase
{
  public:
    NbIotCrossUeControlDciIsolationTestCase()
        : TestCase("NB-IoT cross-UE control message isolation and m_lastDlDci clobbering "
                   "prevention")
    {
    }

  private:
    /**
     * @brief Verify a connected UE's pending unicast DL DCI_N1 (k0 = 20 ms) is unaffected when
     * another UE's RAR, another UE's Msg4, or broadcast Paging DCI_N2 (both full NPDCCH+NPDSCH
     * and NPDCCH-only) arrives inside the k0 gap.
     */
    void VerifyConnectedUeDlDciIsolatedFromOtherUeControl()
    {
        SysPhyRxObserver ueAPhyRxObs;
        SysPhyRxObserver idleUePhyRxObs;
        SysUlTxObserver ulObs;
        SysDlSduObserver dlSduObs;
        SystemTestCleanupGuard cleanup;

        constexpr uint64_t ueAImsi = 1;
        constexpr uint64_t ueBImsi = 2;
        constexpr uint64_t ueCImsi = 999;
        constexpr uint16_t rntiA = 1001;
        constexpr uint16_t rntiB = 1002;
        constexpr uint32_t ueAPreamble = 5;
        constexpr double dlFreqHz = 925.0e6;
        constexpr double ulFreqHz = 880.0e6;
        constexpr double txPowerDbm = 43.0;
        constexpr double ueNfDb = 7.0;
        const double noise180kDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + ueNfDb +
                                    10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double highSnrLossDb = txPowerDbm - (noise180kDbm + 20.0);

        auto enbNode = CreateObject<Node>();
        auto ueANode = CreateObject<Node>();
        auto enbMob = CreateObject<ConstantPositionMobilityModel>();
        auto ueAMob = CreateObject<ConstantPositionMobilityModel>();
        enbMob->SetPosition(Vector(0.0, 0.0, 25.0));
        ueAMob->SetPosition(Vector(300.0, 0.0, 1.5));
        enbNode->AggregateObject(enbMob);
        ueANode->AggregateObject(ueAMob);

        auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
        auto ulChannel = CreateObject<MultiModelSpectrumChannel>();
        auto delayModel = CreateObject<ConstantSpeedPropagationDelayModel>();
        auto dlLoss = CreateObject<MatrixPropagationLossModel>();
        auto ulLoss = CreateObject<MatrixPropagationLossModel>();
        dlLoss->SetDefaultLoss(highSnrLossDb);
        ulLoss->SetDefaultLoss(highSnrLossDb);
        dlChannel->SetPropagationDelayModel(delayModel);
        dlChannel->AddPropagationLossModel(dlLoss);
        ulChannel->SetPropagationDelayModel(delayModel);
        ulChannel->AddPropagationLossModel(ulLoss);

        ulChannel->TraceConnectWithoutContext("TxSigParams",
                                              MakeCallback(&SysUlTxObserver::OnTx, &ulObs));

        auto enbPhy = CreateObject<NbIotEnbPhy>();
        enbPhy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
        enbPhy->SetCellId(1);
        enbPhy->SetDlCenterFrequencyHz(dlFreqHz);
        enbPhy->SetUlCenterFrequencyHz(ulFreqHz);
        enbPhy->SetTxPowerDbm(txPowerDbm);
        enbPhy->SetMobility(enbMob);
        enbPhy->SetTxChannel(dlChannel);
        enbPhy->SetChannel(ulChannel);

        auto ueAPhy = CreateObject<NbIotUePhy>();
        ueAPhy->SetCellId(1);
        ueAPhy->SetImsi(ueAImsi);
        ueAPhy->SetDlCenterFrequencyHz(dlFreqHz);
        ueAPhy->SetUlCenterFrequencyHz(ulFreqHz);
        ueAPhy->SetNoiseFigureDb(ueNfDb);
        ueAPhy->SetMobility(ueAMob);
        ueAPhy->SetChannel(dlChannel);
        ueAPhy->SetTxChannel(ulChannel);
        ueAPhy->GetErrorModel()->AssignStreams(720);
        ueAPhy->TraceConnectWithoutContext("RxTrace",
                                           MakeCallback(&SysPhyRxObserver::OnRx, &ueAPhyRxObs));

        auto ueARrc = CreateObject<NbIotUeRrc>();
        ueARrc->SetPhy(ueAPhy);

        auto ueAMac = CreateObject<NbIotUeMac>();
        ueAMac->SetImsi(ueAImsi);
        ueAMac->SetForcedCeLevel(NbIotCoverageLevel::CE0);
        ueAMac->SetFixedPreambleId(static_cast<int32_t>(ueAPreamble));
        ueAMac->SetPhy(ueAPhy);
        ueAMac->SetRrc(ueARrc);
        ueAMac->AssignStreams(721);
        ueAMac->SetDlSduRxCallback(MakeCallback(&SysDlSduObserver::OnDlSdu, &dlSduObs));

        // Passive idle UE (not in RA, m_rnti=0, m_raRnti=0) on the same serving cell must not
        // target or decode other UEs' unicast data, RAR, or Msg4 bursts.
        auto idleUeNode = CreateObject<Node>();
        auto idleUeMob = CreateObject<ConstantPositionMobilityModel>();
        idleUeMob->SetPosition(Vector(305.0, 0.0, 1.5));
        idleUeNode->AggregateObject(idleUeMob);

        auto idleUePhy = CreateObject<NbIotUePhy>();
        idleUePhy->SetCellId(1);
        idleUePhy->SetImsi(4);
        idleUePhy->SetDlCenterFrequencyHz(dlFreqHz);
        idleUePhy->SetNoiseFigureDb(ueNfDb);
        idleUePhy->SetMobility(idleUeMob);
        idleUePhy->SetChannel(dlChannel);
        idleUePhy->GetErrorModel()->AssignStreams(722);
        idleUePhy->TraceConnectWithoutContext(
            "RxTrace",
            MakeCallback(&SysPhyRxObserver::OnRx, &idleUePhyRxObs));

        cleanup.Track(enbPhy);
        cleanup.Track(ueAMac);
        cleanup.Track(ueARrc);
        cleanup.Track(ueAPhy);
        cleanup.Track(idleUePhy);
        cleanup.Track(dlChannel);
        cleanup.Track(ulChannel);

        ueAPhy->StartOperation();
        idleUePhy->StartOperation();
        enbPhy->StartOperation();

        // Connect UE-A via real 4-step RA (Paging -> NPRACH at 160 ms -> RAR -> Msg3 -> Msg4).
        NbIotDci ueAPageDci;
        Ptr<Packet> ueAPagePkt = MakePagingPduAndDci(ueAImsi, 4, ueAPageDci);
        NbIotDci ueARarDci;
        Ptr<Packet> ueARarPkt = MakeRarPduAndDci(rntiA, ueAPreamble, 4, ueARarDci);
        NbIotDci ueAMsg4Dci;
        Ptr<Packet> ueAMsg4Pkt = MakeMsg4PduAndDci(rntiA, ueAImsi, 4, ueAMsg4Dci);

        Simulator::Schedule(MilliSeconds(10),
                            &NbIotEnbPhy::SendNpdcch,
                            enbPhy,
                            ueAPageDci,
                            static_cast<uint16_t>(2));
        Simulator::Schedule(MilliSeconds(16),
                            &NbIotEnbPhy::SendNpdsch,
                            enbPhy,
                            ueAPageDci,
                            ueAPagePkt->Copy());
        Simulator::Schedule(MilliSeconds(180),
                            &NbIotEnbPhy::SendNpdcch,
                            enbPhy,
                            ueARarDci,
                            static_cast<uint16_t>(2));
        Simulator::Schedule(MilliSeconds(186),
                            &NbIotEnbPhy::SendNpdsch,
                            enbPhy,
                            ueARarDci,
                            ueARarPkt->Copy());
        Simulator::Schedule(MilliSeconds(215),
                            &NbIotEnbPhy::SendNpdcch,
                            enbPhy,
                            ueAMsg4Dci,
                            static_cast<uint16_t>(2));
        Simulator::Schedule(MilliSeconds(221),
                            &NbIotEnbPhy::SendNpdsch,
                            enbPhy,
                            ueAMsg4Dci,
                            ueAMsg4Pkt->Copy());

        // Prepare cross-UE control bursts targeting UE-B (rnti=1002) and idle UE-C (imsi=999).
        NbIotDci ueBRarDci;
        Ptr<Packet> ueBRarPkt = MakeRarPduAndDci(rntiB, 42, 4, ueBRarDci);
        NbIotDci ueBMsg4Dci;
        Ptr<Packet> ueBMsg4Pkt = MakeMsg4PduAndDci(rntiB, ueBImsi, 4, ueBMsg4Dci);
        NbIotDci ueCPageDci;
        Ptr<Packet> ueCPagePkt = MakePagingPduAndDci(ueCImsi, 4, ueCPageDci);
        NbIotDci ueCPageLateDci;
        Ptr<Packet> ueCPageLatePkt = MakePagingPduAndDci(ueCImsi, 24, ueCPageLateDci);

        // Case 1 (t=300 ms): Intervening UE-B RAR (NPDCCH + NPDSCH) inside UE-A k0 = 20 ms gap.
        const NbIotDci dci1 = MakeDlDataDci(rntiA, 0, true, 6, 3, 20, false);
        Simulator::Schedule(MilliSeconds(300),
                            &NbIotEnbPhy::SendNpdcch,
                            enbPhy,
                            dci1,
                            static_cast<uint16_t>(2));
        Simulator::Schedule(MilliSeconds(305),
                            &NbIotEnbPhy::SendNpdcch,
                            enbPhy,
                            ueBRarDci,
                            static_cast<uint16_t>(2));
        Simulator::Schedule(MilliSeconds(311),
                            &NbIotEnbPhy::SendNpdsch,
                            enbPhy,
                            ueBRarDci,
                            ueBRarPkt->Copy());
        Simulator::Schedule(MilliSeconds(322),
                            &NbIotEnbPhy::SendNpdsch,
                            enbPhy,
                            dci1,
                            MakeDlDataPdu(rntiA, ueAImsi, 1, 20));

        // Case 2 (t=380 ms): Intervening UE-B Msg4 (NPDCCH + NPDSCH) inside UE-A k0 = 20 ms gap.
        const NbIotDci dci2 = MakeDlDataDci(rntiA, 1, true, 6, 3, 20, false);
        Simulator::Schedule(MilliSeconds(380),
                            &NbIotEnbPhy::SendNpdcch,
                            enbPhy,
                            dci2,
                            static_cast<uint16_t>(2));
        Simulator::Schedule(MilliSeconds(385),
                            &NbIotEnbPhy::SendNpdcch,
                            enbPhy,
                            ueBMsg4Dci,
                            static_cast<uint16_t>(2));
        Simulator::Schedule(MilliSeconds(391),
                            &NbIotEnbPhy::SendNpdsch,
                            enbPhy,
                            ueBMsg4Dci,
                            ueBMsg4Pkt->Copy());
        Simulator::Schedule(MilliSeconds(402),
                            &NbIotEnbPhy::SendNpdsch,
                            enbPhy,
                            dci2,
                            MakeDlDataPdu(rntiA, ueAImsi, 2, 20));

        // Case 3 (t=460 ms): Intervening UE-C Paging (NPDCCH + NPDSCH) inside UE-A k0 = 20 ms gap.
        const NbIotDci dci3 = MakeDlDataDci(rntiA, 0, false, 6, 3, 20, false);
        Simulator::Schedule(MilliSeconds(460),
                            &NbIotEnbPhy::SendNpdcch,
                            enbPhy,
                            dci3,
                            static_cast<uint16_t>(2));
        Simulator::Schedule(MilliSeconds(465),
                            &NbIotEnbPhy::SendNpdcch,
                            enbPhy,
                            ueCPageDci,
                            static_cast<uint16_t>(2));
        Simulator::Schedule(MilliSeconds(471),
                            &NbIotEnbPhy::SendNpdsch,
                            enbPhy,
                            ueCPageDci,
                            ueCPagePkt->Copy());
        Simulator::Schedule(MilliSeconds(482),
                            &NbIotEnbPhy::SendNpdsch,
                            enbPhy,
                            dci3,
                            MakeDlDataPdu(rntiA, ueAImsi, 3, 20));

        // Case 4 (t=540 ms): Intervening UE-C Paging NPDCCH ONLY inside UE-A k0 = 20 ms gap
        // (Paging NPDSCH arrives after UE-A NPDSCH), directly testing m_lastDlDci clobbering.
        const NbIotDci dci4 = MakeDlDataDci(rntiA, 1, false, 6, 3, 20, false);
        Simulator::Schedule(MilliSeconds(540),
                            &NbIotEnbPhy::SendNpdcch,
                            enbPhy,
                            dci4,
                            static_cast<uint16_t>(2));
        Simulator::Schedule(MilliSeconds(545),
                            &NbIotEnbPhy::SendNpdcch,
                            enbPhy,
                            ueCPageLateDci,
                            static_cast<uint16_t>(2));
        Simulator::Schedule(MilliSeconds(562),
                            &NbIotEnbPhy::SendNpdsch,
                            enbPhy,
                            dci4,
                            MakeDlDataPdu(rntiA, ueAImsi, 4, 20));
        Simulator::Schedule(MilliSeconds(571),
                            &NbIotEnbPhy::SendNpdsch,
                            enbPhy,
                            ueCPageLateDci,
                            ueCPageLatePkt->Copy());

        Simulator::Stop(MilliSeconds(620));
        Simulator::Run();

        NS_TEST_ASSERT_MSG_EQ(ueAMac->IsConnected(), true, "UE-A must be connected");
        NS_TEST_EXPECT_MSG_EQ(ueAMac->GetRnti(), rntiA, "UE-A C-RNTI must remain 1001");
        NS_TEST_EXPECT_MSG_EQ(
            ueAPhyRxObs.CountByRnti(rntiB),
            0u,
            "Connected UE-A PHY must not target or decode UE-B RAR/Msg4 bursts (RNTI 1002)");
        NS_TEST_EXPECT_MSG_EQ(
            idleUePhyRxObs.CountByRnti(rntiA),
            0u,
            "Idle non-RA UE PHY must not target UE-A RAR/Msg4/data bursts (RNTI 1001)");
        NS_TEST_EXPECT_MSG_EQ(
            idleUePhyRxObs.CountByRnti(rntiB),
            0u,
            "Idle non-RA UE PHY must not target UE-B RAR/Msg4 bursts (RNTI 1002)");
        NS_TEST_EXPECT_MSG_EQ(
            dlSduObs.rxPackets,
            4u,
            "Connected UE-A must deliver all 4 DL SDUs despite intervening cross-UE control");
        NS_TEST_EXPECT_MSG_EQ(dlSduObs.rxBytes, 80u, "Total delivered DL SDU bytes must equal 80");
        NS_TEST_EXPECT_MSG_EQ(
            ulObs.harqAcks.size(),
            4u,
            "Connected UE-A must transmit NPUSCH_F2 HARQ-ACK for all 4 DL TBs without "
            "m_lastDlDci clobbering");

        if (ulObs.harqAcks.size() == 4u)
        {
            const std::array<uint8_t, 4> expectedHarqIds = {0, 1, 0, 1};
            for (size_t i = 0; i < 4; ++i)
            {
                NS_TEST_EXPECT_MSG_EQ(ulObs.harqAcks[i].rnti,
                                      rntiA,
                                      "HARQ-ACK RNTI must match UE-A");
                NS_TEST_EXPECT_MSG_EQ(ulObs.harqAcks[i].harqId,
                                      expectedHarqIds[i],
                                      "HARQ-ACK process ID must match scheduled DL TB");
                NS_TEST_EXPECT_MSG_EQ(ulObs.harqAcks[i].ack,
                                      true,
                                      "HARQ-ACK must report ACK for decoded DL TB");
            }
        }
    }

    /**
     * @brief Verify cross-UE RAR/Msg4 (rntiB != rntiA) cannot clobber UE-A's pending DL DCI
     * while UE-A has m_raInProgress == true (both connected-mode RA-SR and initial-RA Msg4 wait).
     */
    void VerifyConnectedRaSrAndInitialRaCrossUeIsolation()
    {
        constexpr uint64_t ueAImsi = 1;
        constexpr uint64_t ueBImsi = 2;
        constexpr uint16_t rntiA = 1001;
        constexpr uint16_t rntiB = 1002;
        constexpr uint32_t ueAPreamble = 5;
        constexpr double dlFreqHz = 925.0e6;
        constexpr double ulFreqHz = 880.0e6;
        constexpr double txPowerDbm = 43.0;
        constexpr double ueNfDb = 7.0;
        const double noise180kDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + ueNfDb +
                                    10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double highSnrLossDb = txPowerDbm - (noise180kDbm + 20.0);

        // Sub-part A: Connected-mode RA-SR (m_connected=true, m_rnti=1001, m_raInProgress=true).
        {
            SysPhyRxObserver ueAPhyRxObs;
            SysUlTxObserver ulObs;
            SysDlSduObserver dlSduObs;
            SystemTestCleanupGuard cleanup;

            auto enbNode = CreateObject<Node>();
            auto ueANode = CreateObject<Node>();
            auto enbMob = CreateObject<ConstantPositionMobilityModel>();
            auto ueAMob = CreateObject<ConstantPositionMobilityModel>();
            enbMob->SetPosition(Vector(0.0, 0.0, 25.0));
            ueAMob->SetPosition(Vector(300.0, 0.0, 1.5));
            enbNode->AggregateObject(enbMob);
            ueANode->AggregateObject(ueAMob);

            auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
            auto ulChannel = CreateObject<MultiModelSpectrumChannel>();
            auto delayModel = CreateObject<ConstantSpeedPropagationDelayModel>();
            auto dlLoss = CreateObject<MatrixPropagationLossModel>();
            auto ulLoss = CreateObject<MatrixPropagationLossModel>();
            dlLoss->SetDefaultLoss(highSnrLossDb);
            ulLoss->SetDefaultLoss(highSnrLossDb);
            dlChannel->SetPropagationDelayModel(delayModel);
            dlChannel->AddPropagationLossModel(dlLoss);
            ulChannel->SetPropagationDelayModel(delayModel);
            ulChannel->AddPropagationLossModel(ulLoss);

            ulChannel->TraceConnectWithoutContext("TxSigParams",
                                                  MakeCallback(&SysUlTxObserver::OnTx, &ulObs));

            auto enbPhy = CreateObject<NbIotEnbPhy>();
            enbPhy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
            enbPhy->SetCellId(1);
            enbPhy->SetDlCenterFrequencyHz(dlFreqHz);
            enbPhy->SetUlCenterFrequencyHz(ulFreqHz);
            enbPhy->SetTxPowerDbm(txPowerDbm);
            enbPhy->SetMobility(enbMob);
            enbPhy->SetTxChannel(dlChannel);
            enbPhy->SetChannel(ulChannel);

            auto ueAPhy = CreateObject<NbIotUePhy>();
            ueAPhy->SetCellId(1);
            ueAPhy->SetImsi(ueAImsi);
            ueAPhy->SetDlCenterFrequencyHz(dlFreqHz);
            ueAPhy->SetUlCenterFrequencyHz(ulFreqHz);
            ueAPhy->SetNoiseFigureDb(ueNfDb);
            ueAPhy->SetMobility(ueAMob);
            ueAPhy->SetChannel(dlChannel);
            ueAPhy->SetTxChannel(ulChannel);
            ueAPhy->GetErrorModel()->AssignStreams(725);
            ueAPhy->TraceConnectWithoutContext("RxTrace",
                                               MakeCallback(&SysPhyRxObserver::OnRx, &ueAPhyRxObs));

            auto ueARrc = CreateObject<NbIotUeRrc>();
            ueARrc->SetPhy(ueAPhy);

            auto ueAMac = CreateObject<NbIotUeMac>();
            ueAMac->SetImsi(ueAImsi);
            ueAMac->SetForcedCeLevel(NbIotCoverageLevel::CE0);
            ueAMac->SetFixedPreambleId(static_cast<int32_t>(ueAPreamble));
            ueAMac->SetPhy(ueAPhy);
            ueAMac->SetRrc(ueARrc);
            ueAMac->AssignStreams(726);
            ueAMac->SetDlSduRxCallback(MakeCallback(&SysDlSduObserver::OnDlSdu, &dlSduObs));

            cleanup.Track(enbPhy);
            cleanup.Track(ueAMac);
            cleanup.Track(ueARrc);
            cleanup.Track(ueAPhy);
            cleanup.Track(dlChannel);
            cleanup.Track(ulChannel);

            ueAPhy->StartOperation();
            enbPhy->StartOperation();

            // Initial RA to reach RRC_CONNECTED with rnti=1001 by t=230 ms.
            NbIotDci ueAPageDci;
            Ptr<Packet> ueAPagePkt = MakePagingPduAndDci(ueAImsi, 4, ueAPageDci);
            NbIotDci ueARarDci;
            Ptr<Packet> ueARarPkt = MakeRarPduAndDci(rntiA, ueAPreamble, 4, ueARarDci);
            NbIotDci ueAMsg4Dci;
            Ptr<Packet> ueAMsg4Pkt = MakeMsg4PduAndDci(rntiA, ueAImsi, 4, ueAMsg4Dci);

            Simulator::Schedule(MilliSeconds(10),
                                &NbIotEnbPhy::SendNpdcch,
                                enbPhy,
                                ueAPageDci,
                                static_cast<uint16_t>(2));
            Simulator::Schedule(MilliSeconds(16),
                                &NbIotEnbPhy::SendNpdsch,
                                enbPhy,
                                ueAPageDci,
                                ueAPagePkt->Copy());
            Simulator::Schedule(MilliSeconds(180),
                                &NbIotEnbPhy::SendNpdcch,
                                enbPhy,
                                ueARarDci,
                                static_cast<uint16_t>(2));
            Simulator::Schedule(MilliSeconds(186),
                                &NbIotEnbPhy::SendNpdsch,
                                enbPhy,
                                ueARarDci,
                                ueARarPkt->Copy());
            Simulator::Schedule(MilliSeconds(215),
                                &NbIotEnbPhy::SendNpdcch,
                                enbPhy,
                                ueAMsg4Dci,
                                static_cast<uint16_t>(2));
            Simulator::Schedule(MilliSeconds(221),
                                &NbIotEnbPhy::SendNpdsch,
                                enbPhy,
                                ueAMsg4Dci,
                                ueAMsg4Pkt->Copy());

            // Trigger connected-mode RA-SR at t=250 ms -> NPRACH fires at t=320..325.6 ms,
            // leaving UE-A connected with m_raInProgress=true and active RA-RNTI during 340..600ms.
            Simulator::Schedule(MilliSeconds(250),
                                &NbIotUeMac::EnqueueUlSdu,
                                ueAMac,
                                Create<Packet>(32));

            NbIotDci ueBMsg4Dci;
            Ptr<Packet> ueBMsg4Pkt = MakeMsg4PduAndDci(rntiB, ueBImsi, 24, ueBMsg4Dci);
            NbIotDci ueBRarDci;
            Ptr<Packet> ueBRarPkt = MakeRarPduAndDci(rntiB, ueAPreamble + 1, 4, ueBRarDci);

            // Case A1 (t=350 ms): UE-B Msg4 DCI arrives inside UE-A k0 = 20 ms gap during RA-SR.
            const NbIotDci dciA1 = MakeDlDataDci(rntiA, 0, true, 6, 3, 20, false);
            Simulator::Schedule(MilliSeconds(350),
                                &NbIotEnbPhy::SendNpdcch,
                                enbPhy,
                                dciA1,
                                static_cast<uint16_t>(2));
            Simulator::Schedule(MilliSeconds(355),
                                &NbIotEnbPhy::SendNpdcch,
                                enbPhy,
                                ueBMsg4Dci,
                                static_cast<uint16_t>(2));
            Simulator::Schedule(MilliSeconds(372),
                                &NbIotEnbPhy::SendNpdsch,
                                enbPhy,
                                dciA1,
                                MakeDlDataPdu(rntiA, ueAImsi, 1, 20));
            Simulator::Schedule(MilliSeconds(381),
                                &NbIotEnbPhy::SendNpdsch,
                                enbPhy,
                                ueBMsg4Dci,
                                ueBMsg4Pkt->Copy());

            // Case A2 (t=430 ms): UE-B RAR (NPDCCH+NPDSCH) arrives inside UE-A k0 = 20 ms gap
            // during RA-SR.
            const NbIotDci dciA2 = MakeDlDataDci(rntiA, 1, true, 6, 3, 20, false);
            Simulator::Schedule(MilliSeconds(430),
                                &NbIotEnbPhy::SendNpdcch,
                                enbPhy,
                                dciA2,
                                static_cast<uint16_t>(2));
            Simulator::Schedule(MilliSeconds(435),
                                &NbIotEnbPhy::SendNpdcch,
                                enbPhy,
                                ueBRarDci,
                                static_cast<uint16_t>(2));
            Simulator::Schedule(MilliSeconds(441),
                                &NbIotEnbPhy::SendNpdsch,
                                enbPhy,
                                ueBRarDci,
                                ueBRarPkt->Copy());
            Simulator::Schedule(MilliSeconds(452),
                                &NbIotEnbPhy::SendNpdsch,
                                enbPhy,
                                dciA2,
                                MakeDlDataPdu(rntiA, ueAImsi, 2, 20));

            Simulator::Stop(MilliSeconds(500));
            Simulator::Run();

            NS_TEST_ASSERT_MSG_EQ(ulObs.nprachCount,
                                  2u,
                                  "UE-A must transmit initial RA and connected-mode RA-SR NPRACH");
            NS_TEST_EXPECT_MSG_EQ(
                ueAPhyRxObs.CountByRnti(rntiB),
                0u,
                "Connected-mode RA-SR UE-A (m_rnti=1001) must not accept UE-B RAR/Msg4 (1002)");
            NS_TEST_EXPECT_MSG_EQ(
                dlSduObs.rxPackets,
                2u,
                "UE-A during connected-mode RA-SR must deliver both DL SDUs intact");
            NS_TEST_EXPECT_MSG_EQ(
                ulObs.harqAcks.size(),
                2u,
                "UE-A during connected-mode RA-SR must send HARQ-ACK for both DL TBs (no "
                "m_lastDlDci clobbering by UE-B Msg4/RAR)");
            if (ulObs.harqAcks.size() >= 2u)
            {
                NS_TEST_EXPECT_MSG_EQ(ulObs.harqAcks[0].harqId,
                                      0u,
                                      "Case A1 HARQ-ACK must be HARQ 0");
                NS_TEST_EXPECT_MSG_EQ(ulObs.harqAcks[0].ack, true, "Case A1 HARQ-ACK must be ACK");
                NS_TEST_EXPECT_MSG_EQ(ulObs.harqAcks[1].harqId,
                                      1u,
                                      "Case A2 HARQ-ACK must be HARQ 1");
                NS_TEST_EXPECT_MSG_EQ(ulObs.harqAcks[1].ack, true, "Case A2 HARQ-ACK must be ACK");
            }
        }

        // Sub-part B: Initial RA waiting for Msg4 (m_connected=false, m_rnti=1001,
        // m_raInProgress=true): intervening UE-B Msg4 and UE-B RAR inside UE-A's Msg4 k0 = 32 ms
        // gap must not prevent UE-A from decoding its own Msg4 and completing RA.
        {
            SysPhyRxObserver ueAPhyRxObs;
            SysUlTxObserver ulObs;
            SystemTestCleanupGuard cleanup;

            auto enbNode = CreateObject<Node>();
            auto ueANode = CreateObject<Node>();
            auto enbMob = CreateObject<ConstantPositionMobilityModel>();
            auto ueAMob = CreateObject<ConstantPositionMobilityModel>();
            enbMob->SetPosition(Vector(0.0, 0.0, 25.0));
            ueAMob->SetPosition(Vector(300.0, 0.0, 1.5));
            enbNode->AggregateObject(enbMob);
            ueANode->AggregateObject(ueAMob);

            auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
            auto ulChannel = CreateObject<MultiModelSpectrumChannel>();
            auto delayModel = CreateObject<ConstantSpeedPropagationDelayModel>();
            auto dlLoss = CreateObject<MatrixPropagationLossModel>();
            auto ulLoss = CreateObject<MatrixPropagationLossModel>();
            dlLoss->SetDefaultLoss(highSnrLossDb);
            ulLoss->SetDefaultLoss(highSnrLossDb);
            dlChannel->SetPropagationDelayModel(delayModel);
            dlChannel->AddPropagationLossModel(dlLoss);
            ulChannel->SetPropagationDelayModel(delayModel);
            ulChannel->AddPropagationLossModel(ulLoss);

            ulChannel->TraceConnectWithoutContext("TxSigParams",
                                                  MakeCallback(&SysUlTxObserver::OnTx, &ulObs));

            auto enbPhy = CreateObject<NbIotEnbPhy>();
            enbPhy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
            enbPhy->SetCellId(1);
            enbPhy->SetDlCenterFrequencyHz(dlFreqHz);
            enbPhy->SetUlCenterFrequencyHz(ulFreqHz);
            enbPhy->SetTxPowerDbm(txPowerDbm);
            enbPhy->SetMobility(enbMob);
            enbPhy->SetTxChannel(dlChannel);
            enbPhy->SetChannel(ulChannel);

            auto ueAPhy = CreateObject<NbIotUePhy>();
            ueAPhy->SetCellId(1);
            ueAPhy->SetImsi(ueAImsi);
            ueAPhy->SetDlCenterFrequencyHz(dlFreqHz);
            ueAPhy->SetUlCenterFrequencyHz(ulFreqHz);
            ueAPhy->SetNoiseFigureDb(ueNfDb);
            ueAPhy->SetMobility(ueAMob);
            ueAPhy->SetChannel(dlChannel);
            ueAPhy->SetTxChannel(ulChannel);
            ueAPhy->GetErrorModel()->AssignStreams(727);
            ueAPhy->TraceConnectWithoutContext("RxTrace",
                                               MakeCallback(&SysPhyRxObserver::OnRx, &ueAPhyRxObs));

            auto ueARrc = CreateObject<NbIotUeRrc>();
            ueARrc->SetPhy(ueAPhy);

            auto ueAMac = CreateObject<NbIotUeMac>();
            ueAMac->SetImsi(ueAImsi);
            ueAMac->SetForcedCeLevel(NbIotCoverageLevel::CE0);
            ueAMac->SetFixedPreambleId(static_cast<int32_t>(ueAPreamble));
            ueAMac->SetPhy(ueAPhy);
            ueAMac->SetRrc(ueARrc);
            ueAMac->AssignStreams(728);

            cleanup.Track(enbPhy);
            cleanup.Track(ueAMac);
            cleanup.Track(ueARrc);
            cleanup.Track(ueAPhy);
            cleanup.Track(dlChannel);
            cleanup.Track(ulChannel);

            ueAPhy->StartOperation();
            enbPhy->StartOperation();

            NbIotDci ueARarDci;
            Ptr<Packet> ueARarPkt = MakeRarPduAndDci(rntiA, ueAPreamble, 4, ueARarDci);
            NbIotDci ueAMsg4Dci;
            Ptr<Packet> ueAMsg4Pkt = MakeMsg4PduAndDci(rntiA, ueAImsi, 32, ueAMsg4Dci);
            NbIotDci ueBMsg4Dci;
            Ptr<Packet> ueBMsg4Pkt = MakeMsg4PduAndDci(rntiB, ueBImsi, 4, ueBMsg4Dci);
            NbIotDci ueBRarDci;
            Ptr<Packet> ueBRarPkt = MakeRarPduAndDci(rntiB, 9, 4, ueBRarDci);

            // Start initial RA -> NPRACH at 160 ms -> RAR at 180..189 ms -> Msg3 at 197..201 ms.
            Simulator::Schedule(MilliSeconds(10),
                                &NbIotUeMac::EnqueueUlSdu,
                                ueAMac,
                                Create<Packet>(16));
            Simulator::Schedule(MilliSeconds(180),
                                &NbIotEnbPhy::SendNpdcch,
                                enbPhy,
                                ueARarDci,
                                static_cast<uint16_t>(2));
            Simulator::Schedule(MilliSeconds(186),
                                &NbIotEnbPhy::SendNpdsch,
                                enbPhy,
                                ueARarDci,
                                ueARarPkt->Copy());

            // UE-A Msg4 NPDCCH at 220..222 ms (k0 = 32 ms -> NPDSCH at 254..258 ms).
            // Inside the k0 gap, UE-B Msg4 and UE-B RAR arrive and must be ignored by UE-A.
            Simulator::Schedule(MilliSeconds(220),
                                &NbIotEnbPhy::SendNpdcch,
                                enbPhy,
                                ueAMsg4Dci,
                                static_cast<uint16_t>(2));
            Simulator::Schedule(MilliSeconds(225),
                                &NbIotEnbPhy::SendNpdcch,
                                enbPhy,
                                ueBMsg4Dci,
                                static_cast<uint16_t>(2));
            Simulator::Schedule(MilliSeconds(231),
                                &NbIotEnbPhy::SendNpdsch,
                                enbPhy,
                                ueBMsg4Dci,
                                ueBMsg4Pkt->Copy());
            Simulator::Schedule(MilliSeconds(238),
                                &NbIotEnbPhy::SendNpdcch,
                                enbPhy,
                                ueBRarDci,
                                static_cast<uint16_t>(2));
            Simulator::Schedule(MilliSeconds(244),
                                &NbIotEnbPhy::SendNpdsch,
                                enbPhy,
                                ueBRarDci,
                                ueBRarPkt->Copy());
            Simulator::Schedule(MilliSeconds(254),
                                &NbIotEnbPhy::SendNpdsch,
                                enbPhy,
                                ueAMsg4Dci,
                                ueAMsg4Pkt->Copy());

            Simulator::Stop(MilliSeconds(280));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(
                ueAPhyRxObs.CountByRnti(rntiB),
                0u,
                "UE-A waiting for Msg4 (m_rnti=1001) must not accept UE-B Msg4/RAR (1002)");
            NS_TEST_EXPECT_MSG_EQ(
                ueAMac->IsConnected(),
                true,
                "UE-A must still complete RA when UE-B Msg4/RAR arrives inside UE-A Msg4 k0 gap");
            NS_TEST_EXPECT_MSG_EQ(ueAMac->GetRnti(), rntiA, "UE-A C-RNTI must equal 1001");
            NS_TEST_EXPECT_MSG_EQ(ueAMac->GetRaSuccessCount(), 1u, "UE-A RA success count must be 1");
        }
    }

    /**
     * @brief End-to-end 3-UE cell verification: connected UE-0 receives a DL SDU stream while
     * UE-1 runs initial 4-step RA and idle UE-2 is paged and receives DL traffic concurrently.
     */
    void VerifyMultiUeE2eConcurrentDlRaAndPaging()
    {
        std::array<SysDlSduObserver, 3> dlObs;
        SysUlSduObserver ulObs;
        SystemTestCleanupGuard cleanup;

        NodeContainer enbNodes;
        enbNodes.Create(1);
        NodeContainer ueNodes;
        ueNodes.Create(3);

        auto enbMob = CreateObject<ConstantPositionMobilityModel>();
        enbMob->SetPosition(Vector(0.0, 0.0, 25.0));
        enbNodes.Get(0)->AggregateObject(enbMob);

        for (uint32_t i = 0; i < 3; ++i)
        {
            auto ueMob = CreateObject<ConstantPositionMobilityModel>();
            ueMob->SetPosition(Vector(300.0 + 15.0 * i, 0.0, 1.5));
            ueNodes.Get(i)->AggregateObject(ueMob);
        }

        auto helper = CreateObject<NbIotHelper>();
        helper->ConfigureTerrestrial(925.0e6, 880.0e6, NbIotDeploymentMode::STANDALONE);
        NetDeviceContainer enbDevs = helper->InstallEnbDevice(enbNodes);
        NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
        helper->Attach(ueDevs, enbDevs.Get(0));
        helper->AssignStreams(enbDevs, ueDevs, 730);

        auto enbDev = DynamicCast<NbIotEnbNetDevice>(enbDevs.Get(0));
        std::array<Ptr<NbIotUeNetDevice>, 3> ues;
        for (uint32_t i = 0; i < 3; ++i)
        {
            ues[i] = DynamicCast<NbIotUeNetDevice>(ueDevs.Get(i));
            ues[i]->GetMac()->SetFixedPreambleId(static_cast<int32_t>(i));
            ues[i]->GetMac()->SetDlSduRxCallback(
                MakeCallback(&SysDlSduObserver::OnDlSdu, &dlObs[i]));
            cleanup.Track(ues[i]);
        }
        enbDev->GetMac()->SetUlSduRxCallback(MakeCallback(&SysUlSduObserver::OnUlSdu, &ulObs));
        cleanup.Track(enbDev);
        cleanup.Track(helper);

        // UE-0 connects first via UL SDU at t=0.2 s.
        Simulator::Schedule(Seconds(0.2),
                            &NbIotUeMac::EnqueueUlSdu,
                            ues[0]->GetMac(),
                            Create<Packet>(24));

        // At t=1.2 s: concurrently stream 4 DL SDUs to UE-0, start UE-1 initial RA, and page UE-2.
        for (uint32_t k = 0; k < 4; ++k)
        {
            Simulator::Schedule(Seconds(1.2) + MilliSeconds(25 * k),
                                &NbIotEnbMac::EnqueueDlSdu,
                                enbDev->GetMac(),
                                ues[0]->GetImsi(),
                                Create<Packet>(48));
        }
        Simulator::Schedule(Seconds(1.21),
                            &NbIotUeMac::EnqueueUlSdu,
                            ues[1]->GetMac(),
                            Create<Packet>(36));
        Simulator::Schedule(Seconds(1.22),
                            &NbIotEnbMac::EnqueueDlSdu,
                            enbDev->GetMac(),
                            ues[2]->GetImsi(),
                            Create<Packet>(52));

        Simulator::Stop(Seconds(5.0));
        Simulator::Run();

        const NbIotHarqStats dlStats = enbDev->GetMac()->GetAggregateDlHarqStats();

        NS_TEST_EXPECT_MSG_EQ(dlObs[0].rxPackets,
                              4u,
                              "UE-0 must receive all 4 DL SDUs during concurrent UE-1 RA and "
                              "UE-2 paging");
        NS_TEST_EXPECT_MSG_EQ(dlObs[0].rxBytes, 192u, "UE-0 DL bytes must match 4 * 48 bytes");
        NS_TEST_EXPECT_MSG_EQ(ulObs.rxPackets,
                              2u,
                              "eNB must receive UL SDUs from both UE-0 and UE-1");
        NS_TEST_EXPECT_MSG_EQ(ulObs.rxBytes, 60u, "eNB UL bytes must match 24 + 36 bytes");
        NS_TEST_EXPECT_MSG_EQ(dlObs[2].rxPackets,
                              1u,
                              "Idle UE-2 must wake on Paging DCI_N2 and receive its DL SDU");
        NS_TEST_EXPECT_MSG_EQ(dlObs[2].rxBytes, 52u, "UE-2 DL bytes must match 52 bytes");
        NS_TEST_EXPECT_MSG_EQ(dlStats.droppedCount,
                              0u,
                              "Concurrent multi-UE DL/RA/Paging must cause zero DL HARQ drops");
        NS_TEST_EXPECT_MSG_GT_OR_EQ(dlStats.ackCount,
                                    5u,
                                    "All 5 multi-UE DL SDUs must receive clean DL HARQ-ACKs");
    }

    void DoRun() override
    {
        VerifyConnectedUeDlDciIsolatedFromOtherUeControl();
        VerifyConnectedRaSrAndInitialRaCrossUeIsolation();
        VerifyMultiUeE2eConcurrentDlRaAndPaging();
    }
};

/**
 * @ingroup nb-iot-tests
 * @brief Verify 3GPP TS 36.304 Sec. 5.2.3 and TS 36.331 Sec. 5.2.2 synchronization between
 * NbIotUeRrc servingCellId and NbIotUePhy cellId across NbIotHelper::Attach() and direct
 * NbIotUePhy::SetCellId() for cells with cellId >= 2.
 *
 * Covers multi-cell/multi-satellite PHY/RRC split-brain prevention (serving satellite visibility
 * loss, strong neighbor handover, unrelated neighbor visibility loss) and suppression of spurious
 * self-cell reselection on the attached serving cell's first beacon during RA or active sessions.
 */
class NbIotAttachRrcServingCellSyncTestCase : public TestCase
{
  public:
    /**
     * @brief Constructor.
     */
    NbIotAttachRrcServingCellSyncTestCase()
        : TestCase("NB-IoT TS 36.304 and 36.331 RRC servingCellId sync with PHY on Attach and "
                   "SetCellId")
    {
    }

  private:
    /**
     * @brief Verify NbIotHelper::Attach() to cellId=2 prevents PHY/RRC split-brain when Cell 1's
     * beacon (-95 dBm) arrives before Cell 2's beacon (-92 dBm, < 6 dB hysteresis):
     * (1a) serving Satellite 2 visibility loss updates IsSatelliteVisible()/SatelliteVisibility and
     *      reselects PHY to visible Cell 1,
     * (1b) moving next to Cell 1 (+20 dB stronger) updates PHY to Cell 1,
     * (1c) unrelated neighbor Cell 1 visibility loss is ignored so serving Cell 2's next beacon
     *      never tears down an active Cell-2 session via spurious OnCellReselection(2).
     */
    void VerifyAttachMultiCellSplitBrainPrevention()
    {
        // Phase 1a: Serving Satellite 2 drops below MinElevationDeg after Cell 1 arrives first.
        {
            SysRrcObserver rrcObs;
            SystemTestCleanupGuard cleanup;

            NodeContainer enbNodes;
            enbNodes.Create(2);
            NodeContainer ueNodes;
            ueNodes.Create(1);

            for (uint32_t i = 0; i < 2; ++i)
            {
                auto mob = CreateObject<ConstantPositionMobilityModel>();
                mob->SetPosition(Vector(1000.0 * i, 0.0, 25.0));
                enbNodes.Get(i)->AggregateObject(mob);
            }
            auto ueMob = CreateObject<ConstantPositionMobilityModel>();
            ueMob->SetPosition(Vector(600.0, 0.0, 1.5));
            ueNodes.Get(0)->AggregateObject(ueMob);

            auto helper = CreateObject<NbIotHelper>();
            helper->ConfigureTerrestrial(925.0e6, 880.0e6, NbIotDeploymentMode::STANDALONE);
            helper->SetEnbPhyAttribute("BeaconPeriod", TimeValue(Seconds(0)));
            NetDeviceContainer enbDevs = helper->InstallEnbDevice(enbNodes);
            NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
            helper->Attach(ueDevs.Get(0), enbDevs.Get(1));

            auto enb0 = DynamicCast<NbIotEnbNetDevice>(enbDevs.Get(0));
            auto enb1 = DynamicCast<NbIotEnbNetDevice>(enbDevs.Get(1));
            auto ueDev = DynamicCast<NbIotUeNetDevice>(ueDevs.Get(0));
            cleanup.Track(enb0);
            cleanup.Track(enb1);
            cleanup.Track(ueDev);
            cleanup.Track(helper);

            NS_TEST_ASSERT_MSG_EQ(enb0->GetCellId(), 1u, "First installed eNB must have cellId 1");
            NS_TEST_ASSERT_MSG_EQ(enb1->GetCellId(), 2u, "Second installed eNB must have cellId 2");
            NS_TEST_ASSERT_MSG_EQ(ueDev->GetPhy()->GetCellId(),
                                  2u,
                                  "UE PHY must be attached to cellId 2");

            Ptr<NbIotUeRrc> ueRrc = ueDev->GetRrc();
            ueRrc->TraceConnectWithoutContext("SatelliteVisibility",
                                              MakeCallback(&SysRrcObserver::OnVisibility, &rrcObs));
            ueRrc->SetCellReselectionCallback(
                MakeCallback(&SysRrcObserver::OnReselection, &rrcObs));

            // Neighbor Cell 1 arrives first at -95 dBm, followed by attached Cell 2 at -92 dBm.
            ueRrc->HandleBeaconUpdate(1, -95.0, NbIotSib31Ntn{}, true);
            ueRrc->HandleBeaconUpdate(2, -92.0, NbIotSib31Ntn{}, true);

            NS_TEST_EXPECT_MSG_EQ(ueDev->GetPhy()->GetCellId(),
                                  2u,
                                  "Cell-2-attached UE must remain on Cell 2 when weaker Cell 1 "
                                  "arrives before Cell 2");
            NS_TEST_EXPECT_MSG_EQ(rrcObs.reselections.size(),
                                  0u,
                                  "No reselection must occur when weaker Cell 1 precedes serving "
                                  "Cell 2");
            NS_TEST_EXPECT_MSG_EQ(rrcObs.visibilityEvents.size(),
                                  0u,
                                  "No visibility change trace must fire while serving Cell 2 is "
                                  "visible");
            NS_TEST_EXPECT_MSG_EQ(ueRrc->IsSatelliteVisible(),
                                  true,
                                  "Serving Cell 2 must remain marked visible");

            // Serving Satellite 2 drops below MinElevationDeg (visible = false).
            ueRrc->HandleBeaconUpdate(2, -200.0, NbIotSib31Ntn{}, false);

            NS_TEST_EXPECT_MSG_EQ(ueRrc->IsSatelliteVisible(),
                                  false,
                                  "RRC must mark serving Cell 2 invisible when visible=false "
                                  "arrives");
            NS_TEST_EXPECT_MSG_EQ(rrcObs.visibilityEvents.size(),
                                  1u,
                                  "SatelliteVisibility trace must fire on serving Cell 2 loss");
            if (!rrcObs.visibilityEvents.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(rrcObs.visibilityEvents[0].cellId,
                                      2u,
                                      "Visibility loss trace must report serving cellId 2");
                NS_TEST_EXPECT_MSG_EQ(rrcObs.visibilityEvents[0].visible,
                                      false,
                                      "Visibility loss trace must report visible=false");
            }
            NS_TEST_EXPECT_MSG_EQ(rrcObs.reselections.size(),
                                  0u,
                                  "Serving visibility loss alone must not trigger reselection");

            // Visible neighbor Cell 1 arrives -> RRC must reselect PHY from Cell 2 to Cell 1.
            ueRrc->HandleBeaconUpdate(1, -95.0, NbIotSib31Ntn{}, true);

            NS_TEST_EXPECT_MSG_EQ(ueDev->GetPhy()->GetCellId(),
                                  1u,
                                  "RRC must reselect UE PHY to visible Cell 1 after serving Cell 2 "
                                  "loses visibility");
            NS_TEST_EXPECT_MSG_EQ(ueRrc->IsSatelliteVisible(),
                                  true,
                                  "UE must become visible again after reselecting to visible "
                                  "Cell 1");
            NS_TEST_EXPECT_MSG_EQ(rrcObs.reselections.size(),
                                  1u,
                                  "Exactly one cell reselection callback must fire");
            if (!rrcObs.reselections.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(rrcObs.reselections[0],
                                      1u,
                                      "Cell reselection target must be visible Cell 1");
            }
            NS_TEST_EXPECT_MSG_EQ(rrcObs.visibilityEvents.size(),
                                  2u,
                                  "SatelliteVisibility trace must fire again on reselection to "
                                  "Cell 1");
            if (rrcObs.visibilityEvents.size() >= 2u)
            {
                NS_TEST_EXPECT_MSG_EQ(rrcObs.visibilityEvents[1].cellId,
                                      1u,
                                      "Reselection visibility trace must report new cellId 1");
                NS_TEST_EXPECT_MSG_EQ(rrcObs.visibilityEvents[1].visible,
                                      true,
                                      "Reselection visibility trace must report visible=true");
            }
        }

        // Phase 1b: Moving next to Cell 1 (+20 dB stronger than Cell 2) updates PHY to Cell 1.
        {
            SysRrcObserver rrcObs;
            SystemTestCleanupGuard cleanup;

            NodeContainer enbNodes;
            enbNodes.Create(2);
            NodeContainer ueNodes;
            ueNodes.Create(1);

            for (uint32_t i = 0; i < 2; ++i)
            {
                auto mob = CreateObject<ConstantPositionMobilityModel>();
                mob->SetPosition(Vector(1000.0 * i, 0.0, 25.0));
                enbNodes.Get(i)->AggregateObject(mob);
            }
            auto ueMob = CreateObject<ConstantPositionMobilityModel>();
            ueMob->SetPosition(Vector(600.0, 0.0, 1.5));
            ueNodes.Get(0)->AggregateObject(ueMob);

            auto helper = CreateObject<NbIotHelper>();
            helper->ConfigureTerrestrial(925.0e6, 880.0e6, NbIotDeploymentMode::STANDALONE);
            helper->SetEnbPhyAttribute("BeaconPeriod", TimeValue(Seconds(0)));
            NetDeviceContainer enbDevs = helper->InstallEnbDevice(enbNodes);
            NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
            helper->Attach(ueDevs.Get(0), enbDevs.Get(1));

            auto enb0 = DynamicCast<NbIotEnbNetDevice>(enbDevs.Get(0));
            auto enb1 = DynamicCast<NbIotEnbNetDevice>(enbDevs.Get(1));
            auto ueDev = DynamicCast<NbIotUeNetDevice>(ueDevs.Get(0));
            cleanup.Track(enb0);
            cleanup.Track(enb1);
            cleanup.Track(ueDev);
            cleanup.Track(helper);

            Ptr<NbIotUeRrc> ueRrc = ueDev->GetRrc();
            ueRrc->TraceConnectWithoutContext("SatelliteVisibility",
                                              MakeCallback(&SysRrcObserver::OnVisibility, &rrcObs));
            ueRrc->SetCellReselectionCallback(
                MakeCallback(&SysRrcObserver::OnReselection, &rrcObs));

            ueRrc->HandleBeaconUpdate(1, -95.0, NbIotSib31Ntn{}, true);
            ueRrc->HandleBeaconUpdate(2, -92.0, NbIotSib31Ntn{}, true);

            NS_TEST_EXPECT_MSG_EQ(ueDev->GetPhy()->GetCellId(),
                                  2u,
                                  "UE PHY must stay on Cell 2 prior to moving toward Cell 1");
            NS_TEST_EXPECT_MSG_EQ(rrcObs.reselections.size(),
                                  0u,
                                  "Zero reselections must fire before Cell 1 exceeds +6 dB "
                                  "hysteresis");

            // UE moves right next to Cell 1 (+20 dB stronger than Cell 2's -92 dBm).
            ueRrc->HandleBeaconUpdate(1, -72.0, NbIotSib31Ntn{}, true);

            NS_TEST_EXPECT_MSG_EQ(ueDev->GetPhy()->GetCellId(),
                                  1u,
                                  "Moving next to Cell 1 (+20 dB stronger) must update UE PHY "
                                  "cellId from 2 to 1");
            NS_TEST_EXPECT_MSG_EQ(rrcObs.reselections.size(),
                                  1u,
                                  "Exactly one reselection callback must fire when Cell 1 is "
                                  "+20 dB stronger");
            if (!rrcObs.reselections.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(rrcObs.reselections[0],
                                      1u,
                                      "Reselection callback must target Cell 1");
            }
            NS_TEST_EXPECT_MSG_EQ(rrcObs.visibilityEvents.size(),
                                  1u,
                                  "SatelliteVisibility trace must report reselection to Cell 1");
        }

        // Phase 1c: Unrelated neighbor Cell 1 visibility loss must not tear down active Cell-2
        // session when serving Cell 2's next beacon arrives (real NbIotUeMac wired).
        {
            SysRrcObserver rrcObs;
            SysUlSduObserver enb2UlObs;
            SystemTestCleanupGuard cleanup;

            NodeContainer enbNodes;
            enbNodes.Create(2);
            NodeContainer ueNodes;
            ueNodes.Create(1);

            for (uint32_t i = 0; i < 2; ++i)
            {
                auto mob = CreateObject<ConstantPositionMobilityModel>();
                mob->SetPosition(Vector(1000.0 * i, 0.0, 25.0));
                enbNodes.Get(i)->AggregateObject(mob);
            }
            auto ueMob = CreateObject<ConstantPositionMobilityModel>();
            ueMob->SetPosition(Vector(700.0, 0.0, 1.5));
            ueNodes.Get(0)->AggregateObject(ueMob);

            auto helper = CreateObject<NbIotHelper>();
            helper->ConfigureTerrestrial(925.0e6, 880.0e6, NbIotDeploymentMode::STANDALONE);
            helper->SetEnbPhyAttribute("BeaconPeriod", TimeValue(Seconds(0)));
            NetDeviceContainer enbDevs = helper->InstallEnbDevice(enbNodes);
            NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
            helper->Attach(ueDevs.Get(0), enbDevs.Get(1));
            helper->AssignStreams(enbDevs, ueDevs, 801);

            auto enb0 = DynamicCast<NbIotEnbNetDevice>(enbDevs.Get(0));
            auto enb1 = DynamicCast<NbIotEnbNetDevice>(enbDevs.Get(1));
            auto ueDev = DynamicCast<NbIotUeNetDevice>(ueDevs.Get(0));
            cleanup.Track(enb0);
            cleanup.Track(enb1);
            cleanup.Track(ueDev);
            cleanup.Track(helper);

            // Suppress the automatic t=1 ms beacons so exact -95/-92 dBm beacons drive RRC while
            // keeping real NbIotUeMac <-> NbIotUeRrc callbacks intact.
            Ptr<MultiModelSpectrumChannel> dlChannel = helper->GetDownlinkChannel();
            enb0->GetPhy()->SetTxChannel(nullptr);
            enb1->GetPhy()->SetTxChannel(nullptr);
            Simulator::Schedule(MilliSeconds(5),
                                &NbIotPhy::SetTxChannel,
                                enb1->GetPhy(),
                                dlChannel);

            Ptr<NbIotUeRrc> ueRrc = ueDev->GetRrc();
            Ptr<NbIotUeMac> ueMac = ueDev->GetMac();
            ueMac->SetFixedPreambleId(1);
            ueRrc->TraceConnectWithoutContext("SatelliteVisibility",
                                              MakeCallback(&SysRrcObserver::OnVisibility, &rrcObs));
            enb1->GetMac()->SetUlSduRxCallback(
                MakeCallback(&SysUlSduObserver::OnUlSdu, &enb2UlObs));

            Simulator::Schedule(MilliSeconds(10),
                                &NbIotUeRrc::HandleBeaconUpdate,
                                ueRrc,
                                static_cast<uint16_t>(1),
                                -95.0,
                                NbIotSib31Ntn{},
                                true);
            Simulator::Schedule(MilliSeconds(15),
                                &NbIotUeRrc::HandleBeaconUpdate,
                                ueRrc,
                                static_cast<uint16_t>(2),
                                -92.0,
                                NbIotSib31Ntn{},
                                true);
            Simulator::Schedule(MilliSeconds(20),
                                &NbIotUeMac::EnqueueUlSdu,
                                ueMac,
                                Create<Packet>(24));

            bool connectedBefore = false;
            uint16_t rntiBefore = 0;
            NbIotRrcState rrcStateBefore = NbIotRrcState::RRC_IDLE;
            bool visibleAfterNeighborLoss = false;
            bool connectedAfter = false;
            uint16_t rntiAfter = 0;
            NbIotRrcState rrcStateAfter = NbIotRrcState::RRC_IDLE;
            uint16_t cellIdAfter = 0;

            Simulator::Schedule(MilliSeconds(600), [&]() {
                connectedBefore = ueMac->IsConnected();
                rntiBefore = ueMac->GetRnti();
                rrcStateBefore = ueRrc->GetState();
                // Unrelated neighbor Cell 1 drops below MinElevationDeg.
                ueRrc->HandleBeaconUpdate(1, -200.0, NbIotSib31Ntn{}, false);
                visibleAfterNeighborLoss = ueRrc->IsSatelliteVisible();
            });
            Simulator::Schedule(MilliSeconds(650), [&]() {
                // Serving Cell 2 sends its regular beacon.
                ueRrc->HandleBeaconUpdate(2, -92.0, NbIotSib31Ntn{}, true);
                connectedAfter = ueMac->IsConnected();
                rntiAfter = ueMac->GetRnti();
                rrcStateAfter = ueRrc->GetState();
                cellIdAfter = ueDev->GetPhy()->GetCellId();
            });
            Simulator::Schedule(MilliSeconds(700),
                                &NbIotUeMac::EnqueueUlSdu,
                                ueMac,
                                Create<Packet>(32));

            Simulator::Stop(MilliSeconds(1500));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(connectedBefore,
                                  true,
                                  "UE must establish RRC_CONNECTED session on Cell 2");
            NS_TEST_EXPECT_MSG_NE(rntiBefore, 0u, "UE must hold a valid C-RNTI on Cell 2");
            NS_TEST_EXPECT_MSG_EQ(rrcStateBefore,
                                  NbIotRrcState::RRC_CONNECTED,
                                  "UE RRC must be RRC_CONNECTED on Cell 2 prior to neighbor loss");
            NS_TEST_EXPECT_MSG_EQ(visibleAfterNeighborLoss,
                                  true,
                                  "Unrelated neighbor Cell 1 visibility loss must not flip "
                                  "IsSatelliteVisible() to false");
            NS_TEST_EXPECT_MSG_EQ(rrcObs.visibilityEvents.size(),
                                  0u,
                                  "Unrelated neighbor Cell 1 visibility loss and serving Cell 2 "
                                  "beacon must emit zero SatelliteVisibility traces");
            NS_TEST_EXPECT_MSG_EQ(connectedAfter,
                                  true,
                                  "Serving Cell 2 beacon after neighbor Cell 1 loss must not tear "
                                  "down MAC connection via spurious OnCellReselection(2)");
            NS_TEST_EXPECT_MSG_EQ(rntiAfter,
                                  rntiBefore,
                                  "Serving Cell 2 beacon must preserve active C-RNTI");
            NS_TEST_EXPECT_MSG_EQ(rrcStateAfter,
                                  NbIotRrcState::RRC_CONNECTED,
                                  "UE RRC must remain RRC_CONNECTED on Cell 2");
            NS_TEST_EXPECT_MSG_EQ(cellIdAfter, 2u, "UE PHY must remain on serving Cell 2");
            NS_TEST_EXPECT_MSG_EQ(enb2UlObs.rxPackets,
                                  2u,
                                  "Both UL SDUs must deliver cleanly to serving Cell 2");
            NS_TEST_EXPECT_MSG_EQ(enb2UlObs.rxBytes,
                                  56u,
                                  "Delivered UL bytes on Cell 2 must equal 24 + 32 bytes");
        }
    }

    /**
     * @brief Verify direct NbIotUePhy::SetCellId(cellId >= 2) after rrc->SetPhy(phy) synchronizes
     * NbIotUeRrc servingCellId without requiring NbIotHelper::Attach(), including resetting stale
     * RSRP and visibility state from a prior cell.
     */
    void VerifyDirectSetCellIdSync()
    {
        // Phase 2a: Direct uePhy->SetCellId(2) after SetPhy() while PHY defaulted to cellId=1.
        {
            SysRrcObserver rrcObs;
            SystemTestCleanupGuard cleanup;

            auto uePhy = CreateObject<NbIotUePhy>();
            auto ueRrc = CreateObject<NbIotUeRrc>();
            cleanup.Track(uePhy);
            cleanup.Track(ueRrc);

            NS_TEST_ASSERT_MSG_EQ(uePhy->GetCellId(), 1u, "NbIotUePhy defaults to cellId 1");
            ueRrc->SetPhy(uePhy);
            ueRrc->TraceConnectWithoutContext("SatelliteVisibility",
                                              MakeCallback(&SysRrcObserver::OnVisibility, &rrcObs));
            ueRrc->SetCellReselectionCallback(
                MakeCallback(&SysRrcObserver::OnReselection, &rrcObs));

            // Directly retune PHY to Cell 2 without calling NbIotHelper::Attach().
            uePhy->SetCellId(2);

            // Cell 2's own first beacon arrives first -> must NOT trigger spurious reselection.
            ueRrc->HandleBeaconUpdate(2, -92.0, NbIotSib31Ntn{}, true);

            NS_TEST_EXPECT_MSG_EQ(rrcObs.reselections.size(),
                                  0u,
                                  "Direct SetCellId(2) must not trigger spurious reselection on "
                                  "Cell 2's first beacon");
            NS_TEST_EXPECT_MSG_EQ(rrcObs.visibilityEvents.size(),
                                  0u,
                                  "Cell 2's first visible beacon must not emit visibility trace");
            NS_TEST_EXPECT_MSG_EQ(uePhy->GetCellId(), 2u, "UE PHY must remain on Cell 2");
            NS_TEST_EXPECT_MSG_EQ(ueRrc->IsSatelliteVisible(),
                                  true,
                                  "Serving Cell 2 must remain visible");

            // Unrelated neighbor Cell 1 visibility loss must be ignored.
            ueRrc->HandleBeaconUpdate(1, -200.0, NbIotSib31Ntn{}, false);

            NS_TEST_EXPECT_MSG_EQ(ueRrc->IsSatelliteVisible(),
                                  true,
                                  "Neighbor Cell 1 visibility loss must not affect Cell 2");
            NS_TEST_EXPECT_MSG_EQ(rrcObs.visibilityEvents.size(),
                                  0u,
                                  "Neighbor Cell 1 visibility loss must emit zero traces");

            // Serving Cell 2 loses visibility, then visible Cell 1 triggers handover to Cell 1.
            ueRrc->HandleBeaconUpdate(2, -200.0, NbIotSib31Ntn{}, false);

            NS_TEST_EXPECT_MSG_EQ(ueRrc->IsSatelliteVisible(),
                                  false,
                                  "Serving Cell 2 visibility loss must update IsSatelliteVisible");
            NS_TEST_EXPECT_MSG_EQ(rrcObs.visibilityEvents.size(),
                                  1u,
                                  "SatelliteVisibility(2, false) must fire");
            if (!rrcObs.visibilityEvents.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(rrcObs.visibilityEvents[0].cellId,
                                      2u,
                                      "Visibility trace must report cellId 2");
                NS_TEST_EXPECT_MSG_EQ(rrcObs.visibilityEvents[0].visible,
                                      false,
                                      "Visibility trace must report visible=false");
            }

            ueRrc->HandleBeaconUpdate(1, -95.0, NbIotSib31Ntn{}, true);

            NS_TEST_EXPECT_MSG_EQ(uePhy->GetCellId(),
                                  1u,
                                  "Visible Cell 1 must reselect PHY from invisible Cell 2 to 1");
            NS_TEST_EXPECT_MSG_EQ(ueRrc->IsSatelliteVisible(),
                                  true,
                                  "UE must be visible after reselecting to Cell 1");
            NS_TEST_EXPECT_MSG_EQ(rrcObs.reselections.size(),
                                  1u,
                                  "Exactly one reselection to Cell 1 must fire");
            if (!rrcObs.reselections.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(rrcObs.reselections[0],
                                      1u,
                                      "Reselection target must be Cell 1");
            }
        }

        // Phase 2b: Direct uePhy->SetCellId(3) after prior Cell 1 beacons and invisibility must
        // reset stale Cell-1 state and prevent Cell 1 (-95 dBm) from hijacking Cell 3 (-92 dBm).
        {
            SysRrcObserver rrcObs;
            SystemTestCleanupGuard cleanup;

            auto uePhy = CreateObject<NbIotUePhy>();
            auto ueRrc = CreateObject<NbIotUeRrc>();
            cleanup.Track(uePhy);
            cleanup.Track(ueRrc);

            ueRrc->SetPhy(uePhy);
            ueRrc->TraceConnectWithoutContext("SatelliteVisibility",
                                              MakeCallback(&SysRrcObserver::OnVisibility, &rrcObs));
            ueRrc->SetCellReselectionCallback(
                MakeCallback(&SysRrcObserver::OnReselection, &rrcObs));

            // Establish prior strong RSRP and then visibility loss on Cell 1.
            ueRrc->HandleBeaconUpdate(1, -80.0, NbIotSib31Ntn{}, true);
            ueRrc->HandleBeaconUpdate(1, -200.0, NbIotSib31Ntn{}, false);
            NS_TEST_ASSERT_MSG_EQ(ueRrc->IsSatelliteVisible(),
                                  false,
                                  "Precondition: Cell 1 marked invisible");
            rrcObs.Clear();

            // Retune PHY directly to Cell 3.
            uePhy->SetCellId(3);

            // Neighbor Cell 1 arrives first at -95 dBm before Cell 3's first beacon (-92 dBm).
            ueRrc->HandleBeaconUpdate(1, -95.0, NbIotSib31Ntn{}, true);
            NS_TEST_EXPECT_MSG_EQ(uePhy->GetCellId(),
                                  3u,
                                  "Stale Cell 1 visibility/RSRP must not hijack UE back from "
                                  "Cell 3 to Cell 1");
            NS_TEST_EXPECT_MSG_EQ(rrcObs.reselections.size(),
                                  0u,
                                  "No reselection must occur when Cell 1 arrives before Cell 3");
            NS_TEST_EXPECT_MSG_EQ(rrcObs.visibilityEvents.size(),
                                  0u,
                                  "Stale Cell 1 invisibility must not emit SatelliteVisibility on "
                                  "Cell 1 beacon after direct SetCellId(3)");

            // Serving Cell 3's first beacon arrives at -92 dBm.
            ueRrc->HandleBeaconUpdate(3, -92.0, NbIotSib31Ntn{}, true);
            NS_TEST_EXPECT_MSG_EQ(uePhy->GetCellId(),
                                  3u,
                                  "UE PHY must stay on Cell 3 on its own first beacon");
            NS_TEST_EXPECT_MSG_EQ(ueRrc->IsSatelliteVisible(),
                                  true,
                                  "Serving Cell 3 must be visible");
            NS_TEST_EXPECT_MSG_EQ(rrcObs.reselections.size(),
                                  0u,
                                  "Cell 3's own first beacon must not trigger reselection");
            NS_TEST_EXPECT_MSG_EQ(rrcObs.visibilityEvents.size(),
                                  0u,
                                  "Serving Cell 3's first visible beacon must emit zero "
                                  "SatelliteVisibility traces");

            // Neighbor Cell 1 becomes +20 dB stronger (-72 dBm > -92 + 6) -> reselect to Cell 1.
            ueRrc->HandleBeaconUpdate(1, -72.0, NbIotSib31Ntn{}, true);
            NS_TEST_EXPECT_MSG_EQ(uePhy->GetCellId(),
                                  1u,
                                  "Strong neighbor Cell 1 (-72 dBm) must reselect PHY from "
                                  "Cell 3 to Cell 1");
            NS_TEST_EXPECT_MSG_EQ(rrcObs.reselections.size(),
                                  1u,
                                  "Exactly one reselection callback must fire for strong Cell 1");
            if (!rrcObs.reselections.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(rrcObs.reselections[0],
                                      1u,
                                      "Reselection target must be Cell 1");
            }
        }
    }

    /**
     * @brief Verify Sub-bug (2): when Cell 2's own first beacon arrives first, RRC must never
     * treat the attached serving cell as a neighbor reselection or abort in-progress RA / active
     * RRC_CONNECTED sessions (tested in single-cell GEO Transparent NTN with cellId=2 where the
     * first beacon arrives at ~251 ms during active RA, and in an active connected Cell-2 session).
     */
    void VerifySingleCellCellId2FirstBeaconPreservesRaAndConnection()
    {
        // Phase 3a: Single-cell GEO Transparent NTN (cellId = 2) where first NPBCH arrives at
        // ~251 ms while initial 4-step RA (Msg1 sent at t=1 ms) is in progress.
        {
            SysRrcObserver rrcObs;
            SysUlSduObserver ulObs;
            SysUlTxObserver ulTxObs;
            SystemTestCleanupGuard cleanup;

            NodeContainer satNodes;
            satNodes.Create(1);
            NodeContainer gwNodes;
            gwNodes.Create(1);
            NodeContainer ueNodes;
            ueNodes.Create(1);

            NbIotHelper::InstallGeoSatelliteMobility(satNodes.Get(0), 128.0, 35786.0);
            NbIotHelper::InstallGroundGeocentricMobility(gwNodes.Get(0), 37.5, 127.0, 0.0);
            NbIotHelper::InstallGroundGeocentricMobility(ueNodes.Get(0), 35.1, 129.0, 0.0);

            auto helper = CreateObject<NbIotHelper>();
            helper->ConfigureNtn(NbIotNtnPayloadMode::NTN_TRANSPARENT,
                                 NbIotNtnOrbitType::GEO,
                                 "Rural",
                                 2170.0e6,
                                 1980.0e6,
                                 false);

            Ptr<NbIotEnbNetDevice> enbDev =
                helper->InstallTransparentNtnEnbDevice(gwNodes.Get(0), satNodes.Get(0));
            enbDev->SetCellId(2);

            NetDeviceContainer enbDevs;
            enbDevs.Add(enbDev);
            NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
            helper->Attach(ueDevs.Get(0), enbDev);
            helper->AssignStreams(enbDevs, ueDevs, 810);

            auto ueDev = DynamicCast<NbIotUeNetDevice>(ueDevs.Get(0));
            cleanup.Track(enbDev);
            cleanup.Track(ueDev);
            cleanup.Track(helper);

            NS_TEST_ASSERT_MSG_EQ(ueDev->GetPhy()->GetCellId(),
                                  2u,
                                  "GEO NTN UE must be attached to cellId 2");

            ueDev->GetMac()->SetFixedPreambleId(0);
            ueDev->GetRrc()->TraceConnectWithoutContext(
                "SatelliteVisibility",
                MakeCallback(&SysRrcObserver::OnVisibility, &rrcObs));
            enbDev->GetMac()->SetUlSduRxCallback(MakeCallback(&SysUlSduObserver::OnUlSdu, &ulObs));
            helper->GetUplinkChannel()->TraceConnectWithoutContext(
                "TxSigParams",
                MakeCallback(&SysUlTxObserver::OnTx, &ulTxObs));

            // Enqueue UL SDU at t=0 so NPRACH Msg1 starts at t=1 ms (ends ~77.8 ms), well before
            // the GEO cell's first NPBCH beacon arrives at the UE at ~251 ms.
            Simulator::Schedule(Seconds(0.0),
                                &NbIotUeMac::EnqueueUlSdu,
                                ueDev->GetMac(),
                                Create<Packet>(32));

            Simulator::Stop(Seconds(4.0));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(rrcObs.visibilityEvents.size(),
                                  0u,
                                  "Serving GEO cellId=2 first beacon at ~251 ms must not trigger "
                                  "spurious reselection SatelliteVisibility trace");
            NS_TEST_EXPECT_MSG_EQ(ueDev->GetMac()->GetTotalRaAttempts(),
                                  1u,
                                  "GEO cellId=2 first beacon at ~251 ms must not abort in-progress "
                                  "RA or force a second NPRACH attempt");
            NS_TEST_EXPECT_MSG_EQ(ulTxObs.nprachCount,
                                  1u,
                                  "Exactly one NPRACH preamble must be transmitted on GEO cell 2");
            NS_TEST_EXPECT_MSG_EQ(ueDev->GetMac()->GetRaSuccessCount(),
                                  1u,
                                  "Initial RA on GEO cellId=2 must succeed once");
            NS_TEST_EXPECT_MSG_EQ(ueDev->GetMac()->IsConnected(),
                                  true,
                                  "UE must finish RRC_CONNECTED on GEO cellId=2");
            NS_TEST_EXPECT_MSG_EQ(ulObs.rxPackets,
                                  1u,
                                  "UL SDU must deliver cleanly on GEO cellId=2");
            NS_TEST_EXPECT_MSG_EQ(ulObs.rxBytes, 32u, "Delivered UL SDU must equal 32 bytes");
        }

        // Phase 3b: Single-cell cellId=2 active RRC_CONNECTED session must not be torn down when
        // Cell 2's very first NPBCH beacon arrives over the RF channel.
        {
            SysRrcObserver rrcObs;
            SysDlSduObserver dlObs;
            SystemTestCleanupGuard cleanup;

            NodeContainer enbNodes;
            enbNodes.Create(1);
            NodeContainer ueNodes;
            ueNodes.Create(1);

            auto enbMob = CreateObject<ConstantPositionMobilityModel>();
            enbMob->SetPosition(Vector(0.0, 0.0, 25.0));
            enbNodes.Get(0)->AggregateObject(enbMob);

            auto ueMob = CreateObject<ConstantPositionMobilityModel>();
            ueMob->SetPosition(Vector(300.0, 0.0, 1.5));
            ueNodes.Get(0)->AggregateObject(ueMob);

            auto helper = CreateObject<NbIotHelper>();
            helper->ConfigureTerrestrial(925.0e6, 880.0e6, NbIotDeploymentMode::STANDALONE);
            helper->SetEnbPhyAttribute("BeaconPeriod", TimeValue(Seconds(0)));
            NetDeviceContainer enbDevs = helper->InstallEnbDevice(enbNodes);
            auto enbDev = DynamicCast<NbIotEnbNetDevice>(enbDevs.Get(0));
            enbDev->SetCellId(2);

            NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
            helper->Attach(ueDevs.Get(0), enbDev);
            helper->AssignStreams(enbDevs, ueDevs, 811);

            auto ueDev = DynamicCast<NbIotUeNetDevice>(ueDevs.Get(0));
            cleanup.Track(enbDev);
            cleanup.Track(ueDev);
            cleanup.Track(helper);

            // Suppress t=1 ms initial beacon so Cell 2's first beacon arrives after UE connects.
            Ptr<MultiModelSpectrumChannel> dlChannel = helper->GetDownlinkChannel();
            enbDev->GetPhy()->SetTxChannel(nullptr);
            Simulator::Schedule(MilliSeconds(5),
                                &NbIotPhy::SetTxChannel,
                                enbDev->GetPhy(),
                                dlChannel);

            ueDev->GetMac()->SetFixedPreambleId(2);
            ueDev->GetMac()->SetDlSduRxCallback(MakeCallback(&SysDlSduObserver::OnDlSdu, &dlObs));
            ueDev->GetRrc()->TraceConnectWithoutContext(
                "SatelliteVisibility",
                MakeCallback(&SysRrcObserver::OnVisibility, &rrcObs));

            Simulator::Schedule(MilliSeconds(20),
                                &NbIotUeMac::EnqueueUlSdu,
                                ueDev->GetMac(),
                                Create<Packet>(20));

            bool connectedBefore = false;
            uint16_t rntiBefore = 0;
            bool connectedAfter = false;
            uint16_t rntiAfter = 0;

            Simulator::Schedule(MilliSeconds(380), [&]() {
                connectedBefore = ueDev->GetMac()->IsConnected();
                rntiBefore = ueDev->GetMac()->GetRnti();
            });
            Simulator::Schedule(MilliSeconds(400),
                                &NbIotEnbPhy::SendBroadcastBeacon,
                                enbDev->GetPhy());
            Simulator::Schedule(MilliSeconds(430), [&]() {
                connectedAfter = ueDev->GetMac()->IsConnected();
                rntiAfter = ueDev->GetMac()->GetRnti();
            });
            Simulator::Schedule(MilliSeconds(450),
                                &NbIotEnbMac::EnqueueDlSdu,
                                enbDev->GetMac(),
                                ueDev->GetImsi(),
                                Create<Packet>(44));

            Simulator::Stop(MilliSeconds(1000));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(connectedBefore,
                                  true,
                                  "UE must be RRC_CONNECTED on Cell 2 before first beacon");
            NS_TEST_EXPECT_MSG_NE(rntiBefore, 0u, "UE must hold a valid C-RNTI before first beacon");
            NS_TEST_EXPECT_MSG_EQ(rrcObs.visibilityEvents.size(),
                                  0u,
                                  "Serving Cell 2's first beacon must not emit a spurious "
                                  "reselection SatelliteVisibility trace");
            NS_TEST_EXPECT_MSG_EQ(connectedAfter,
                                  true,
                                  "Serving Cell 2's first beacon must not disconnect active UE");
            NS_TEST_EXPECT_MSG_EQ(rntiAfter,
                                  rntiBefore,
                                  "Serving Cell 2's first beacon must preserve active C-RNTI");
            NS_TEST_EXPECT_MSG_EQ(dlObs.rxPackets,
                                  1u,
                                  "Active Cell-2 session must continue receiving DL SDUs after "
                                  "first beacon");
            NS_TEST_EXPECT_MSG_EQ(dlObs.rxBytes, 44u, "Delivered DL SDU must equal 44 bytes");
        }
    }

    /**
     * @brief End-to-end RF-channel verification over MultiModelSpectrumChannel:
     * (4a) 2-cell terrestrial deployment where UE attached to Cell 2 receives weaker Cell 1's
     *      beacon before stronger Cell 2's beacon (< 6 dB gap), moves next to Cell 1, reselects
     *      PHY to Cell 1, and delivers UL traffic to Cell 1.
     * (4b) 2-satellite LEO Regenerative NTN deployment where UE attached to Satellite 2 receives
     *      Satellite 1's beacon before Satellite 2's beacon (< 6 dB gap), then Satellite 2 drops
     *      below MinElevationDeg so RRC detects visibility loss and reselects PHY to Satellite 1.
     */
    void VerifyMultiCellAndMultiSatelliteRfReselection()
    {
        // Phase 4a: 2-cell Terrestrial E2E RF handover from Cell 2 to Cell 1 on moving near Cell 1.
        {
            SysRrcObserver rrcObs;
            SysUlSduObserver enb1UlObs;
            SysUlSduObserver enb2UlObs;
            SystemTestCleanupGuard cleanup;

            NodeContainer enbNodes;
            enbNodes.Create(2);
            NodeContainer ueNodes;
            ueNodes.Create(1);

            auto enb1Mob = CreateObject<ConstantPositionMobilityModel>();
            enb1Mob->SetPosition(Vector(0.0, 0.0, 25.0));
            enbNodes.Get(0)->AggregateObject(enb1Mob);

            auto enb2Mob = CreateObject<ConstantPositionMobilityModel>();
            enb2Mob->SetPosition(Vector(1000.0, 0.0, 25.0));
            enbNodes.Get(1)->AggregateObject(enb2Mob);

            // Distance 580 m to Cell 1 vs 420 m to Cell 2 -> Cell 2 is ~4.9 dB stronger (< 6 dB).
            auto ueMob = CreateObject<ConstantPositionMobilityModel>();
            ueMob->SetPosition(Vector(580.0, 0.0, 1.5));
            ueNodes.Get(0)->AggregateObject(ueMob);

            auto helper = CreateObject<NbIotHelper>();
            helper->ConfigureTerrestrial(925.0e6, 880.0e6, NbIotDeploymentMode::STANDALONE);
            helper->SetEnbPhyAttribute("BeaconPeriod", TimeValue(Seconds(0)));
            NetDeviceContainer enbDevs = helper->InstallEnbDevice(enbNodes);
            NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
            helper->Attach(ueDevs.Get(0), enbDevs.Get(1));
            helper->AssignStreams(enbDevs, ueDevs, 820);

            auto enb1 = DynamicCast<NbIotEnbNetDevice>(enbDevs.Get(0));
            auto enb2 = DynamicCast<NbIotEnbNetDevice>(enbDevs.Get(1));
            auto ueDev = DynamicCast<NbIotUeNetDevice>(ueDevs.Get(0));
            cleanup.Track(enb1);
            cleanup.Track(enb2);
            cleanup.Track(ueDev);
            cleanup.Track(helper);

            // Defer Cell 2's initial NPBCH until t=25 ms so Cell 1's real RF NPBCH at t=1 ms
            // arrives strictly before Cell 2's real RF NPBCH without co-channel overlap.
            enb2->GetPhy()->ReserveMacDlWindow(MilliSeconds(0), MilliSeconds(25));

            ueDev->GetMac()->SetFixedPreambleId(3);
            ueDev->GetRrc()->TraceConnectWithoutContext(
                "SatelliteVisibility",
                MakeCallback(&SysRrcObserver::OnVisibility, &rrcObs));
            enb1->GetMac()->SetUlSduRxCallback(
                MakeCallback(&SysUlSduObserver::OnUlSdu, &enb1UlObs));
            enb2->GetMac()->SetUlSduRxCallback(
                MakeCallback(&SysUlSduObserver::OnUlSdu, &enb2UlObs));

            uint16_t cellIdAfterInitialBeacons = 0;
            uint32_t visCountAfterInitialBeacons = 0;
            uint16_t cellIdAfterMoveToCell1 = 0;

            Simulator::Schedule(MilliSeconds(40), [&]() {
                cellIdAfterInitialBeacons = ueDev->GetPhy()->GetCellId();
                visCountAfterInitialBeacons =
                    static_cast<uint32_t>(rrcObs.visibilityEvents.size());
                // Move UE right next to Cell 1 (+36 dB stronger than Cell 2).
                ueMob->SetPosition(Vector(80.0, 0.0, 1.5));
            });
            Simulator::Schedule(MilliSeconds(50),
                                &NbIotEnbPhy::SendBroadcastBeacon,
                                enb1->GetPhy());
            Simulator::Schedule(MilliSeconds(60), [&]() {
                cellIdAfterMoveToCell1 = ueDev->GetPhy()->GetCellId();
            });
            Simulator::Schedule(MilliSeconds(80),
                                &NbIotUeMac::EnqueueUlSdu,
                                ueDev->GetMac(),
                                Create<Packet>(40));

            Simulator::Stop(MilliSeconds(1000));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(cellIdAfterInitialBeacons,
                                  2u,
                                  "UE must stay on Cell 2 after weaker Cell 1 and stronger Cell 2 "
                                  "real RF beacons");
            NS_TEST_EXPECT_MSG_EQ(visCountAfterInitialBeacons,
                                  0u,
                                  "Initial multi-cell RF beacons must trigger zero visibility "
                                  "reselection events");
            NS_TEST_EXPECT_MSG_EQ(cellIdAfterMoveToCell1,
                                  1u,
                                  "Moving next to Cell 1 must reselect UE PHY to Cell 1 over real "
                                  "RF channel");
            NS_TEST_EXPECT_MSG_EQ(enb1UlObs.rxPackets,
                                  1u,
                                  "After reselecting to Cell 1, UE must deliver UL SDU to Cell 1");
            NS_TEST_EXPECT_MSG_EQ(enb1UlObs.rxBytes, 40u, "Cell 1 UL SDU must equal 40 bytes");
            NS_TEST_EXPECT_MSG_EQ(enb2UlObs.rxPackets,
                                  0u,
                                  "Old serving Cell 2 must not receive UL SDU after reselection "
                                  "to Cell 1");
        }

        // Phase 4b: 2-satellite LEO Regenerative NTN RF-channel visibility-loss reselection from
        // Satellite 2 (cellId=2) to visible Satellite 1 (cellId=1).
        {
            SysRrcObserver rrcObs;
            SystemTestCleanupGuard cleanup;

            NodeContainer satNodes;
            satNodes.Create(2);
            NodeContainer ueNodes;
            ueNodes.Create(1);

            // Sat 1 at 2.5 deg lon (~64 deg elev, slightly weaker), Sat 2 at zenith (90 deg elev,
            // ~1-2 dB stronger, < 6 dB hysteresis). MinElevationDeg = 25 deg.
            auto sat1Mob = CreateObject<GeocentricEcefMobilityModel>();
            sat1Mob->SetGeographicPosition(Vector(0.0, 2.5, 600000.0));
            satNodes.Get(0)->AggregateObject(sat1Mob);

            auto sat2Mob = CreateObject<GeocentricEcefMobilityModel>();
            sat2Mob->SetGeographicPosition(Vector(0.0, 0.0, 600000.0));
            satNodes.Get(1)->AggregateObject(sat2Mob);

            NbIotHelper::InstallGroundGeocentricMobility(ueNodes.Get(0), 0.0, 0.0, 0.0);

            auto helper = CreateObject<NbIotHelper>();
            helper->ConfigureNtn(NbIotNtnPayloadMode::NTN_REGENERATIVE,
                                 NbIotNtnOrbitType::LEO,
                                 "Rural",
                                 2170.0e6,
                                 1980.0e6,
                                 false);
            helper->SetEnbPhyAttribute("BeaconPeriod", TimeValue(Seconds(0)));
            helper->SetNtnAttribute("MinElevationDeg", DoubleValue(25.0));
            helper->SetNtnAttribute("OscillatorDriftPpm", DoubleValue(0.0));

            NetDeviceContainer enbDevs = helper->InstallEnbDevice(satNodes);
            NetDeviceContainer ueDevs = helper->InstallUeDevice(ueNodes);
            helper->Attach(ueDevs.Get(0), enbDevs.Get(1));
            helper->AssignStreams(enbDevs, ueDevs, 821);

            auto sat1Dev = DynamicCast<NbIotEnbNetDevice>(enbDevs.Get(0));
            auto sat2Dev = DynamicCast<NbIotEnbNetDevice>(enbDevs.Get(1));
            auto ueDev = DynamicCast<NbIotUeNetDevice>(ueDevs.Get(0));
            cleanup.Track(sat1Dev);
            cleanup.Track(sat2Dev);
            cleanup.Track(ueDev);
            cleanup.Track(helper);

            // Defer Sat 2's initial NPBCH+SIB31 until t=30 ms so Sat 1's real RF beacon arrives
            // strictly before Sat 2's real RF beacon with zero co-channel overlap.
            sat2Dev->GetPhy()->ReserveMacDlWindow(MilliSeconds(0), MilliSeconds(30));

            ueDev->GetRrc()->TraceConnectWithoutContext(
                "SatelliteVisibility",
                MakeCallback(&SysRrcObserver::OnVisibility, &rrcObs));

            uint16_t cellIdBeforeLoss = 0;
            bool visibleBeforeLoss = false;
            uint32_t visEventsBeforeLoss = 0;
            bool visibleAfterSat2Drop = true;
            uint32_t visEventsAfterSat2Drop = 0;
            uint16_t cellIdAfterSat1Beacon = 0;
            bool visibleAfterSat1Beacon = false;

            Simulator::Schedule(MilliSeconds(60), [&]() {
                cellIdBeforeLoss = ueDev->GetPhy()->GetCellId();
                visibleBeforeLoss = ueDev->GetRrc()->IsSatelliteVisible();
                visEventsBeforeLoss = static_cast<uint32_t>(rrcObs.visibilityEvents.size());
                // Move Sat 2 to ~17.8 deg elevation (valid >= 10 deg PLM range, < 25 deg
                // MinElevationDeg -> visible=false).
                sat2Mob->SetGeographicPosition(Vector(0.0, 12.0, 600000.0));
            });
            Simulator::Schedule(MilliSeconds(70),
                                &NbIotEnbPhy::SendBroadcastBeacon,
                                sat2Dev->GetPhy());
            Simulator::Schedule(MilliSeconds(100), [&]() {
                visibleAfterSat2Drop = ueDev->GetRrc()->IsSatelliteVisible();
                visEventsAfterSat2Drop = static_cast<uint32_t>(rrcObs.visibilityEvents.size());
            });
            Simulator::Schedule(MilliSeconds(110),
                                &NbIotEnbPhy::SendBroadcastBeacon,
                                sat1Dev->GetPhy());
            Simulator::Schedule(MilliSeconds(140), [&]() {
                cellIdAfterSat1Beacon = ueDev->GetPhy()->GetCellId();
                visibleAfterSat1Beacon = ueDev->GetRrc()->IsSatelliteVisible();
            });

            Simulator::Stop(MilliSeconds(200));
            Simulator::Run();

            NS_TEST_EXPECT_MSG_EQ(cellIdBeforeLoss,
                                  2u,
                                  "UE must remain on Satellite 2 after initial Sat 1 + Sat 2 "
                                  "NTN beacons");
            NS_TEST_EXPECT_MSG_EQ(visibleBeforeLoss,
                                  true,
                                  "Satellite 2 must be marked visible prior to dropping below "
                                  "MinElevationDeg");
            NS_TEST_EXPECT_MSG_EQ(visEventsBeforeLoss,
                                  0u,
                                  "Initial Sat 1 + Sat 2 NTN beacons must emit zero visibility "
                                  "reselection traces");
            NS_TEST_EXPECT_MSG_EQ(visibleAfterSat2Drop,
                                  false,
                                  "RRC must report IsSatelliteVisible()=false when serving "
                                  "Satellite 2 drops below MinElevationDeg");
            NS_TEST_EXPECT_MSG_EQ(visEventsAfterSat2Drop,
                                  1u,
                                  "SatelliteVisibility(2, false) must fire once on Satellite 2 "
                                  "visibility loss");
            if (!rrcObs.visibilityEvents.empty())
            {
                NS_TEST_EXPECT_MSG_EQ(rrcObs.visibilityEvents[0].cellId,
                                      2u,
                                      "First NTN visibility event must report serving cellId 2");
                NS_TEST_EXPECT_MSG_EQ(rrcObs.visibilityEvents[0].visible,
                                      false,
                                      "First NTN visibility event must report visible=false");
            }
            NS_TEST_EXPECT_MSG_EQ(cellIdAfterSat1Beacon,
                                  1u,
                                  "Visible Satellite 1 beacon must reselect UE PHY from invisible "
                                  "Satellite 2 to Satellite 1");
            NS_TEST_EXPECT_MSG_EQ(visibleAfterSat1Beacon,
                                  true,
                                  "RRC must report visible=true after reselecting to Satellite 1");
            NS_TEST_EXPECT_MSG_EQ(rrcObs.visibilityEvents.size(),
                                  2u,
                                  "Second SatelliteVisibility event must fire on reselection to "
                                  "Satellite 1");
            if (rrcObs.visibilityEvents.size() >= 2u)
            {
                NS_TEST_EXPECT_MSG_EQ(rrcObs.visibilityEvents[1].cellId,
                                      1u,
                                      "Second NTN visibility event must report new cellId 1");
                NS_TEST_EXPECT_MSG_EQ(rrcObs.visibilityEvents[1].visible,
                                      true,
                                      "Second NTN visibility event must report visible=true");
            }
        }
    }

    void DoRun() override
    {
        VerifyAttachMultiCellSplitBrainPrevention();
        VerifyDirectSetCellIdSync();
        VerifySingleCellCellId2FirstBeaconPreservesRaAndConnection();
        VerifyMultiCellAndMultiSatelliteRfReselection();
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
        AddTestCase(new NbIotNpdcchGatedNpdschTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new NbIotCrossUeControlDciIsolationTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new NbIotAttachRrcServingCellSyncTestCase(), TestCase::Duration::QUICK);
    }
};

static NbIotSystemTestSuite g_nbIotSystemTestSuite;
