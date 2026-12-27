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
#include "ns3/nb-iot-ntn-model.h"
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

/**
 * @brief Tracker for reassembled DL SDUs delivered by NbIotUeMac.
 */
struct DlSduRxObserver
{
    uint32_t rxPackets{0};       ///< Count of delivered DL SDUs
    uint32_t rxBytes{0};         ///< Cumulative delivered DL SDU bytes
    std::vector<uint32_t> sizes; ///< Sizes of delivered DL SDUs in arrival order

    /**
     * @brief Record a delivered DL SDU from NbIotUeMac.
     *
     * @param pkt Reassembled DL SDU packet.
     */
    void HandleDlSdu(Ptr<Packet> pkt)
    {
        if (!pkt)
        {
            return;
        }
        rxPackets++;
        rxBytes += pkt->GetSize();
        sizes.push_back(pkt->GetSize());
    }
};

/**
 * @brief Recorded NPUSCH Format 2 DL HARQ-ACK/NACK feedback burst on the UL channel.
 */
struct HarqFeedbackRecord
{
    Time txTime;    ///< Transmission timestamp on UL channel
    uint16_t rnti;  ///< Transmitting UE C-RNTI
    uint8_t harqId; ///< Acknowledged DL HARQ process ID
    bool ack;       ///< True for ACK, false for NACK
};

/**
 * @brief Passive UL channel observer capturing NPUSCH Format 2 HARQ-ACK/NACK bursts,
 * NPRACH preambles, and Msg3 transmissions.
 */
struct HarqFeedbackObserver
{
    uint32_t nprachCount{0};                   ///< Observed NPRACH preamble bursts
    uint32_t msg3Count{0};                     ///< Observed Msg3 NPUSCH_F1 bursts
    std::vector<HarqFeedbackRecord> feedbacks; ///< Chronological NPUSCH_F2 feedbacks

    /**
     * @brief Observe an uplink SpectrumChannel transmission.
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
        if (nb->channelType == NbIotChannelType::NPRACH)
        {
            nprachCount++;
        }
        else if (nb->channelType == NbIotChannelType::NPUSCH_F1 && nb->dci.isMsg3)
        {
            msg3Count++;
        }
        else if (nb->channelType == NbIotChannelType::NPUSCH_F2)
        {
            feedbacks.push_back({Simulator::Now(), nb->rnti, nb->harqProcessId, nb->harqAck});
        }
    }
};

/**
 * @brief Passive DL channel observer capturing all scheduled DCI_N0 grants and RAR RNTIs.
 */
struct DlGrantListObserver
{
    uint16_t lastRarAssignedRnti{0}; ///< Most recent temporary/C-RNTI assigned in RAR
    std::vector<NbIotDci> dciN0s;    ///< Chronological DCI_N0 UL grants observed on NPDCCH

    /// Optional callback invoked each time a DCI_N0 UL grant is observed.
    std::function<void(size_t, const NbIotDci&)> onDciN0;

    /**
     * @brief Observe a downlink SpectrumChannel transmission.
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
            dciN0s.push_back(nb->dci);
            if (onDciN0)
            {
                onDciN0(dciN0s.size(), nb->dci);
            }
            return;
        }
        if (nb->channelType == NbIotChannelType::NPDSCH && nb->packet &&
            nb->packet->GetSize() >= NbIotMacHeader::GetMinSerializedSize())
        {
            Ptr<Packet> copy = nb->packet->Copy();
            NbIotMacHeader hdr;
            copy->RemoveHeader(hdr);
            if (hdr.GetPduType() == NbIotMacPduType::RAR)
            {
                lastRarAssignedRnti = hdr.GetAssignedRnti();
            }
        }
    }
};

/**
 * @brief Build a unicast DL-SCH DCI_N1 assignment for HARQ NDI tests.
 *
 * @param rnti Target UE C-RNTI.
 * @param harqId DL HARQ process ID.
 * @param ndi New Data Indicator bit.
 * @param mcs Downlink MCS index.
 * @param iSf Downlink subframe index I_SF.
 * @param k0Ms Scheduling delay k0 in ms.
 * @param harqFeedbackDisabled True to disable NPUSCH Format 2 feedback.
 * @return Populated NbIotDci structure.
 */
NbIotDci
MakeTestDlDataDci(uint16_t rnti,
                  uint8_t harqId,
                  bool ndi,
                  uint8_t mcs,
                  uint8_t iSf,
                  uint32_t k0Ms = 4,
                  bool harqFeedbackDisabled = false)
{
    NbIotDci dci;
    dci.format = NbIotDciFormat::DCI_N1;
    dci.rnti = rnti;
    dci.mcs = mcs;
    dci.resourceIndex = iSf;
    dci.numTones = NB_IOT_NUM_SUBCARRIERS_15KHZ;
    dci.scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
    dci.repetitions = 1;
    dci.schedulingDelayMs = k0Ms;
    dci.harqAckDelayMs = 12;
    dci.harqProcessId = harqId;
    dci.ndi = ndi;
    dci.harqFeedbackDisabled = harqFeedbackDisabled;
    dci.tbsBits = NbIotSpec::GetDlTbsBits(mcs, iSf);
    return dci;
}

/**
 * @brief Build a DL or UL DATA_SEGMENT MAC PDU with optional piggybacked Short BSR.
 *
 * @param rnti UE C-RNTI.
 * @param imsi UE IMSI.
 * @param sduId SDU sequence identifier.
 * @param segIdx Zero-based segment index.
 * @param isLast True if final segment of the SDU.
 * @param payloadBytes Segment payload length in bytes.
 * @param includeBsr True to include a piggybacked Short BSR MAC CE.
 * @param bsrBytes Pending UL buffer size in bytes (used when includeBsr is true).
 * @return MAC PDU packet with NbIotMacHeader attached.
 */
Ptr<Packet>
MakeTestDataSegmentPdu(uint16_t rnti,
                       uint64_t imsi,
                       uint32_t sduId,
                       uint16_t segIdx,
                       bool isLast,
                       uint32_t payloadBytes,
                       bool includeBsr = false,
                       uint32_t bsrBytes = 0)
{
    NbIotMacHeader hdr;
    hdr.SetPduType(NbIotMacPduType::DATA_SEGMENT);
    hdr.SetRnti(rnti);
    hdr.SetImsi(imsi);
    hdr.SetCeLevel(NbIotCoverageLevel::CE0);
    hdr.SetSduId(sduId);
    hdr.SetSegmentIndex(segIdx);
    hdr.SetIsLastSegment(isLast);
    hdr.SetPayloadBytes(static_cast<uint16_t>(payloadBytes));
    if (includeBsr)
    {
        hdr.SetBsrBytes(bsrBytes);
        hdr.SetHasBsr(true);
    }
    else
    {
        hdr.SetHasBsr(false);
    }
    Ptr<Packet> pkt = Create<Packet>(payloadBytes);
    pkt->AddHeader(hdr);
    return pkt;
}

/**
 * @brief Build a broadcast Paging MAC PDU and matching DCI_N2 assignment.
 *
 * @param imsi Paged UE IMSI.
 * @param outDci Output DCI_N2 assignment.
 * @return Paging MAC PDU packet.
 */
Ptr<Packet>
MakeTestPagingPduAndDci(uint64_t imsi, NbIotDci& outDci)
{
    NbIotMacHeader hdr;
    hdr.SetPduType(NbIotMacPduType::PAGING);
    hdr.SetRnti(0);
    hdr.SetImsi(imsi);
    Ptr<Packet> pkt = Create<Packet>(0);
    pkt->AddHeader(hdr);

    outDci = NbIotDci{};
    outDci.format = NbIotDciFormat::DCI_N2;
    outDci.rnti = 0;
    outDci.mcs = 2;
    outDci.resourceIndex = 1;
    outDci.numTones = NB_IOT_NUM_SUBCARRIERS_15KHZ;
    outDci.scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
    outDci.repetitions = 1;
    outDci.schedulingDelayMs = 4;
    outDci.harqFeedbackDisabled = true;
    outDci.tbsBits = NbIotSpec::GetDlTbsBits(outDci.mcs, outDci.resourceIndex);
    return pkt;
}

/**
 * @brief Build a Msg2 RAR MAC PDU and matching DCI_N1 assignment.
 *
 * @param assignedRnti Temporary C-RNTI assigned in RAR.
 * @param preambleId Echoed NPRACH preamble ID.
 * @param outDci Output RAR DCI_N1 assignment.
 * @return RAR MAC PDU packet.
 */
Ptr<Packet>
MakeTestRarPduAndDci(uint16_t assignedRnti, uint32_t preambleId, NbIotDci& outDci)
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

    outDci = NbIotDci{};
    outDci.format = NbIotDciFormat::DCI_N1;
    outDci.rnti = assignedRnti;
    outDci.mcs = 4;
    outDci.resourceIndex = 1;
    outDci.numTones = NB_IOT_NUM_SUBCARRIERS_15KHZ;
    outDci.scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
    outDci.repetitions = 1;
    outDci.schedulingDelayMs = 4;
    outDci.harqFeedbackDisabled = true;
    outDci.isRar = true;
    outDci.preambleId = preambleId;
    outDci.tbsBits = NbIotSpec::GetDlTbsBits(outDci.mcs, outDci.resourceIndex);
    return pkt;
}

/**
 * @brief Build a Msg4 Contention Resolution MAC PDU and matching DCI_N1 assignment.
 *
 * @param assignedRnti UE C-RNTI.
 * @param imsi UE IMSI.
 * @param outDci Output Msg4 DCI_N1 assignment.
 * @return Msg4 MAC PDU packet.
 */
Ptr<Packet>
MakeTestMsg4PduAndDci(uint16_t assignedRnti, uint64_t imsi, NbIotDci& outDci)
{
    NbIotMacHeader hdr;
    hdr.SetPduType(NbIotMacPduType::MSG4_CONTENTION_RES);
    hdr.SetRnti(assignedRnti);
    hdr.SetAssignedRnti(assignedRnti);
    hdr.SetImsi(imsi);
    hdr.SetCeLevel(NbIotCoverageLevel::CE0);
    Ptr<Packet> pkt = Create<Packet>(0);
    pkt->AddHeader(hdr);

    outDci = NbIotDci{};
    outDci.format = NbIotDciFormat::DCI_N1;
    outDci.rnti = assignedRnti;
    outDci.mcs = 4;
    outDci.resourceIndex = 2;
    outDci.numTones = NB_IOT_NUM_SUBCARRIERS_15KHZ;
    outDci.scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
    outDci.repetitions = 1;
    outDci.schedulingDelayMs = 4;
    outDci.harqFeedbackDisabled = true;
    outDci.isMsg4 = true;
    outDci.tbsBits = NbIotSpec::GetDlTbsBits(outDci.mcs, outDci.resourceIndex);
    return pkt;
}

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
 * @brief Verify 3GPP TS 36.321 Sec. 5.3.2.2 and Sec. 5.4.2.2 untoggled-NDI HARQ duplicate MAC PDU
 * suppression, ACK-after-success (never NACK-after-success), soft-buffer protection, Reset
 * cleanup, and NTN Transparent feeder-delay compatibility across NbIotHarqManager, PHY, and MAC.
 */
class NbIotHarqUntoggledNdiDuplicateAndAckTestCase : public TestCase
{
  public:
    NbIotHarqUntoggledNdiDuplicateAndAckTestCase()
        : TestCase("NB-IoT TS 36.321 Sec. 5.3.2.2 and 5.4.2.2 untoggled-NDI HARQ duplicate and "
                   "NACK-after-success suppression")
    {
    }

  private:
    /**
     * @brief Verify NbIotHarqManager receiver-side soft-buffer and NDI decoded-state invariants.
     */
    void VerifyHarqManagerRxNdiState()
    {
        SimulatorCleanupGuard cleanup;
        Ptr<NbIotHarqManager> harq = CreateObject<NbIotHarqManager>();
        harq->SetNumProcesses(2);
        cleanup.Track(harq);

        // 1. Process 0, NDI=true succeeds -> subsequent untoggled-NDI failures must NOT
        // re-populate failed Chase-combining soft SINR for the already-decoded TB.
        NS_TEST_EXPECT_MSG_EQ_TOL(harq->GetRxPriorSinrLinear(0, true),
                                  0.0,
                                  1e-9,
                                  "Initial prior SINR on process 0 must be 0");
        harq->UpdateRxCombiningState(0, true, 12.0, true);
        NS_TEST_EXPECT_MSG_EQ_TOL(harq->GetRxPriorSinrLinear(0, true),
                                  0.0,
                                  1e-9,
                                  "Prior SINR after successful decode must be 0");

        harq->UpdateRxCombiningState(0, true, 0.75, false);
        NS_TEST_EXPECT_MSG_EQ_TOL(
            harq->GetRxPriorSinrLinear(0, true),
            0.0,
            1e-9,
            "Untoggled-NDI failure after success must not populate failed soft buffer");

        harq->UpdateRxCombiningState(0, true, 0.9, false);
        NS_TEST_EXPECT_MSG_EQ_TOL(
            harq->GetRxPriorSinrLinear(0, true),
            0.0,
            1e-9,
            "Repeated untoggled-NDI failure after success must still keep soft buffer clear");

        // 2. Fresh process 1 starting with NDI=false must NOT falsely match default ndi=false.
        NS_TEST_EXPECT_MSG_EQ_TOL(harq->GetRxPriorSinrLinear(1, false),
                                  0.0,
                                  1e-9,
                                  "Initial prior SINR on process 1 (ndi=false) must be 0");
        harq->UpdateRxCombiningState(1, false, 0.8, false);
        NS_TEST_EXPECT_MSG_EQ_TOL(
            harq->GetRxPriorSinrLinear(1, false),
            0.8,
            1e-9,
            "First failed attempt with ndi=false must store soft SINR normally");
        harq->UpdateRxCombiningState(1, false, 2.0, true);
        harq->UpdateRxCombiningState(1, false, 0.5, false);
        NS_TEST_EXPECT_MSG_EQ_TOL(
            harq->GetRxPriorSinrLinear(1, false),
            0.0,
            1e-9,
            "Untoggled ndi=false failure after success on process 1 must not populate soft buffer");

        // 3. Toggled NDI on process 0 (true -> false) starts a fresh TB and accumulates soft SINR
        // without disturbing independent process 1.
        NS_TEST_EXPECT_MSG_EQ_TOL(harq->GetRxPriorSinrLinear(0, false),
                                  0.0,
                                  1e-9,
                                  "Toggled NDI on process 0 must start with 0 prior SINR");
        harq->UpdateRxCombiningState(0, false, 0.6, false);
        NS_TEST_EXPECT_MSG_EQ_TOL(
            harq->GetRxPriorSinrLinear(0, false),
            0.6,
            1e-9,
            "Toggled NDI new TB on process 0 must accumulate failed soft SINR");

        harq->UpdateRxCombiningState(1, false, 0.4, false);
        NS_TEST_EXPECT_MSG_EQ_TOL(
            harq->GetRxPriorSinrLinear(1, false),
            0.0,
            1e-9,
            "Process 1 decoded state must remain unaffected by process 0 NDI toggle");

        // 4. Direct toggled-NDI UpdateRxCombiningState (without prior GetRxPriorSinrLinear) must
        // also clear prior decoded state for that process.
        harq->UpdateRxCombiningState(0, false, 5.0, true);
        harq->UpdateRxCombiningState(0, true, 0.7, false);
        NS_TEST_EXPECT_MSG_EQ_TOL(
            harq->GetRxPriorSinrLinear(0, true),
            0.7,
            1e-9,
            "Direct toggled-NDI UpdateRxCombiningState must start a fresh TB soft buffer");

        // 5. Reset() must clear RX decoded state so the same (processId, ndi) is treated as new.
        harq->Reset();
        harq->UpdateRxCombiningState(1, false, 0.9, false);
        NS_TEST_EXPECT_MSG_EQ_TOL(
            harq->GetRxPriorSinrLinear(1, false),
            0.9,
            1e-9,
            "Reset() must clear decoded state so same (process 1, ndi=false) starts fresh");
    }

    /**
     * @brief Verify UE PHY+MAC+RRC suppresses duplicate DL MAC PDU delivery and NACK-after-success
     * across clean retx, failed retx, parallel HARQ processes, toggled NDI, feedback-disabled
     * mode, multi-segment SDUs, and RRC release reset.
     */
    void VerifyDlUntoggledNdiSuppressesDuplicatesAndNackAfterSuccess()
    {
        DlSduRxObserver dlSduObs;
        HarqFeedbackObserver ulFbObs;
        PhyRxObserver ueRxObs;
        SimulatorCleanupGuard cleanup;

        constexpr uint64_t ueImsi = 1;
        constexpr uint16_t ueRnti = 1001;
        constexpr uint32_t fixedPreamble = 5;
        constexpr double dlFreqHz = 925.0e6;
        constexpr double ulFreqHz = 880.0e6;
        constexpr double enbTxDbm = 43.0;
        constexpr double ueNfDb = 7.0;
        const double noise180kDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + ueNfDb +
                                    10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double highSnrLossDb = enbTxDbm - (noise180kDbm + 20.0);
        const double seedFailLossDb = enbTxDbm - (noise180kDbm - 3.0);
        const double deepFadeLossDb = enbTxDbm - (noise180kDbm - 25.0);
        const double singleRepSeedLin = NbIotSpec::DbToLinear(-3.0);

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
                                              MakeCallback(&HarqFeedbackObserver::OnUlTx,
                                                           &ulFbObs));

        auto enbPhy = CreateObject<NbIotEnbPhy>();
        enbPhy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
        enbPhy->SetCellId(1);
        enbPhy->SetDlCenterFrequencyHz(dlFreqHz);
        enbPhy->SetUlCenterFrequencyHz(ulFreqHz);
        enbPhy->SetTxPowerDbm(enbTxDbm);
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
        uePhy->GetErrorModel()->AssignStreams(910);
        uePhy->TraceConnectWithoutContext("RxTrace", MakeCallback(&PhyRxObserver::OnRx, &ueRxObs));

        auto ueRrc = CreateObject<NbIotUeRrc>();
        ueRrc->SetPhy(uePhy);
        ueRrc->SetPsmEnabled(false);
        ueRrc->SetEdrxEnabled(false);

        auto ueMac = CreateObject<NbIotUeMac>();
        ueMac->SetImsi(ueImsi);
        ueMac->SetForcedCeLevel(NbIotCoverageLevel::CE0);
        ueMac->SetFixedPreambleId(static_cast<int32_t>(fixedPreamble));
        ueMac->SetPhy(uePhy);
        ueMac->SetRrc(ueRrc);
        ueMac->AssignStreams(911);
        ueMac->SetDlSduRxCallback(MakeCallback(&DlSduRxObserver::HandleDlSdu, &dlSduObs));

        cleanup.Track(enbPhy);
        cleanup.Track(ueMac);
        cleanup.Track(ueRrc);
        cleanup.Track(uePhy);
        cleanup.Track(dlChannel);
        cleanup.Track(ulChannel);

        uePhy->StartOperation();
        enbPhy->StartOperation();

        // Helper to schedule NPDCCH (R=2) at tMs and paired NPDSCH at tMs+6 ms with custom
        // NPDSCH pathloss (NPDCCH always receives +20 dB SNR).
        auto scheduleDlAttempt = [&](uint64_t tMs,
                                     const NbIotDci& dci,
                                     Ptr<Packet> pdu,
                                     double pdschLossDb) {
            Simulator::Schedule(MilliSeconds(tMs),
                                &NbIotEnbPhy::SendNpdcch,
                                enbPhy,
                                dci,
                                static_cast<uint16_t>(2));
            if (pdschLossDb != highSnrLossDb)
            {
                Simulator::Schedule(MilliSeconds(tMs + 4),
                                    [dlLoss, pdschLossDb]() {
                                        dlLoss->SetDefaultLoss(pdschLossDb);
                                    });
                Simulator::Schedule(MilliSeconds(tMs + 12),
                                    [dlLoss, highSnrLossDb]() {
                                        dlLoss->SetDefaultLoss(highSnrLossDb);
                                    });
            }
            Simulator::Schedule(MilliSeconds(tMs + 6),
                                &NbIotEnbPhy::SendNpdsch,
                                enbPhy,
                                dci,
                                pdu);
        };

        // Initial 4-step RA to connect UE (rnti = 1001) by t = 230 ms.
        NbIotDci pageDci;
        Ptr<Packet> pagePkt = MakeTestPagingPduAndDci(ueImsi, pageDci);
        NbIotDci rarDci;
        Ptr<Packet> rarPkt = MakeTestRarPduAndDci(ueRnti, fixedPreamble, rarDci);
        NbIotDci msg4Dci;
        Ptr<Packet> msg4Pkt = MakeTestMsg4PduAndDci(ueRnti, ueImsi, msg4Dci);

        scheduleDlAttempt(10, pageDci, pagePkt->Copy(), highSnrLossDb);
        scheduleDlAttempt(180, rarDci, rarPkt->Copy(), highSnrLossDb);
        scheduleDlAttempt(215, msg4Dci, msg4Pkt->Copy(), highSnrLossDb);

        // Snapshots collected at deterministic checkpoints.
        uint32_t sduAfter1 = 99;
        uint32_t bytesAfter1 = 99;
        size_t fbAfter1 = 99;
        uint32_t sduAfter2 = 99;
        uint32_t bytesAfter2 = 99;
        size_t fbAfter2 = 99;
        uint32_t sduAfter3 = 99;
        size_t fbAfter3 = 99;
        uint32_t sduAfter4 = 99;
        size_t fbAfter4 = 99;
        uint32_t sduAfter5a = 99;
        uint32_t sduAfter5b = 99;
        uint32_t sduAfter5c = 99;
        size_t rxCountBefore6a = 0;
        size_t rxCountAfter6a = 0;
        size_t rxCountAfter6b = 0;
        uint32_t sduAfter6c = 99;
        uint32_t sduAfter6d = 99;
        uint32_t sduAfter7a = 99;
        size_t fbAfter7a = 99;
        uint32_t sduAfter7b = 99;
        size_t fbAfter7b = 99;
        uint32_t sduAfter8a = 99;
        uint32_t sduAfter8b = 99;
        uint32_t bytesAfter8b = 99;
        uint32_t sduAfter8d = 99;
        uint32_t bytesAfter8d = 99;
        bool connectedBeforeReconnect = true;
        bool connectedAfterReconnect = false;
        uint32_t sduAfter9a = 99;

        // Step 1 (t=260 ms): Initial TB on (HARQ 0, NDI=true), SDU 1 (20 B) succeeds.
        const NbIotDci h0NdiTrue = MakeTestDlDataDci(ueRnti, 0, true, 6, 3);
        Ptr<Packet> sdu1Pdu = MakeTestDataSegmentPdu(ueRnti, ueImsi, 1, 0, true, 20);
        scheduleDlAttempt(260, h0NdiTrue, sdu1Pdu->Copy(), highSnrLossDb);
        Simulator::Schedule(MilliSeconds(305), [&]() {
            sduAfter1 = dlSduObs.rxPackets;
            bytesAfter1 = dlSduObs.rxBytes;
            fbAfter1 = ulFbObs.feedbacks.size();
        });

        // Step 2 (t=320 ms): Untoggled-NDI retx (HARQ 0, NDI=true) decodes cleanly (+20 dB).
        // Must suppress duplicate SDU delivery while still transmitting ACK.
        scheduleDlAttempt(320, h0NdiTrue, sdu1Pdu->Copy(), highSnrLossDb);
        Simulator::Schedule(MilliSeconds(365), [&]() {
            sduAfter2 = dlSduObs.rxPackets;
            bytesAfter2 = dlSduObs.rxBytes;
            fbAfter2 = ulFbObs.feedbacks.size();
        });

        // Step 3 (t=380 ms): Untoggled-NDI retx (HARQ 0, NDI=true) fails PHY decoding (-25 dB).
        // Must transmit ACK (never NACK-after-success) and not clear decoded state.
        scheduleDlAttempt(380, h0NdiTrue, sdu1Pdu->Copy(), deepFadeLossDb);
        Simulator::Schedule(MilliSeconds(425), [&]() {
            sduAfter3 = dlSduObs.rxPackets;
            fbAfter3 = ulFbObs.feedbacks.size();
        });

        // Step 4 (t=440 ms): Third untoggled-NDI retx (HARQ 0, NDI=true) decodes cleanly (+20 dB).
        // Must still suppress duplicate delivery and send ACK (Step 3 did not erase decoded state).
        scheduleDlAttempt(440, h0NdiTrue, sdu1Pdu->Copy(), highSnrLossDb);
        Simulator::Schedule(MilliSeconds(485), [&]() {
            sduAfter4 = dlSduObs.rxPackets;
            fbAfter4 = ulFbObs.feedbacks.size();
        });

        // Step 5 (t=500, 560, 620 ms): Parallel (HARQ 1, NDI=true) is independent of HARQ 0.
        const NbIotDci h1NdiTrue = MakeTestDlDataDci(ueRnti, 1, true, 6, 3);
        Ptr<Packet> sdu2Pdu = MakeTestDataSegmentPdu(ueRnti, ueImsi, 2, 0, true, 24);
        scheduleDlAttempt(500, h1NdiTrue, sdu2Pdu->Copy(), deepFadeLossDb);
        Simulator::Schedule(MilliSeconds(545), [&]() { sduAfter5a = dlSduObs.rxPackets; });
        scheduleDlAttempt(560, h1NdiTrue, sdu2Pdu->Copy(), highSnrLossDb);
        Simulator::Schedule(MilliSeconds(605), [&]() { sduAfter5b = dlSduObs.rxPackets; });
        scheduleDlAttempt(620, h1NdiTrue, sdu2Pdu->Copy(), deepFadeLossDb);
        Simulator::Schedule(MilliSeconds(665), [&]() { sduAfter5c = dlSduObs.rxPackets; });

        // Step 6 (t=680, 740, 800, 860 ms): Toggled NDI on (HARQ 0, NDI=false) starts a fresh TB
        // with unpolluted Chase combining (-3 dB -> +0.01 dB), delivers once on success, and
        // suppresses its own subsequent untoggled-NDI duplicate.
        const NbIotDci h0NdiFalseSeed = MakeTestDlDataDci(ueRnti, 0, false, 13, 0);
        const NbIotDci h0NdiFalseClean = MakeTestDlDataDci(ueRnti, 0, false, 6, 3);
        Ptr<Packet> sdu3SeedPdu = MakeTestDataSegmentPdu(ueRnti, ueImsi, 3, 0, true, 16);
        Ptr<Packet> sdu3Pdu = MakeTestDataSegmentPdu(ueRnti, ueImsi, 3, 0, true, 28);
        Simulator::Schedule(MilliSeconds(678), [&]() { rxCountBefore6a = ueRxObs.outcomes.size(); });
        scheduleDlAttempt(680, h0NdiFalseSeed, sdu3SeedPdu->Copy(), seedFailLossDb);
        Simulator::Schedule(MilliSeconds(725), [&]() { rxCountAfter6a = ueRxObs.outcomes.size(); });
        scheduleDlAttempt(740, h0NdiFalseSeed, sdu3SeedPdu->Copy(), seedFailLossDb);
        Simulator::Schedule(MilliSeconds(785), [&]() { rxCountAfter6b = ueRxObs.outcomes.size(); });
        scheduleDlAttempt(800, h0NdiFalseClean, sdu3Pdu->Copy(), highSnrLossDb);
        Simulator::Schedule(MilliSeconds(845), [&]() { sduAfter6c = dlSduObs.rxPackets; });
        scheduleDlAttempt(860, h0NdiFalseClean, sdu3Pdu->Copy(), highSnrLossDb);
        Simulator::Schedule(MilliSeconds(905), [&]() { sduAfter6d = dlSduObs.rxPackets; });

        // Step 7 (t=920, 960 ms): Rel-17 NTN feedback-disabled DL-SCH TBs always carry brand-new
        // data (no retransmissions) and bypass MAC NDI duplicate suppression without mutating
        // HARQ 1's feedback-enabled delivery state or transmitting any NPUSCH_F2 feedback
        // (3GPP TS 36.321 Sec. 5.3.2.2 / TR 36.763 Sec. 6.2.2).
        const NbIotDci h1FbDis = MakeTestDlDataDci(ueRnti, 1, false, 6, 3, 4, true);
        Ptr<Packet> sdu4Pdu = MakeTestDataSegmentPdu(ueRnti, ueImsi, 4, 0, true, 16);
        Ptr<Packet> sdu4bPdu = MakeTestDataSegmentPdu(ueRnti, ueImsi, 40, 0, true, 16);
        scheduleDlAttempt(920, h1FbDis, sdu4Pdu->Copy(), highSnrLossDb);
        Simulator::Schedule(MilliSeconds(950), [&]() {
            sduAfter7a = dlSduObs.rxPackets;
            fbAfter7a = ulFbObs.feedbacks.size();
        });
        scheduleDlAttempt(960, h1FbDis, sdu4bPdu->Copy(), highSnrLossDb);
        Simulator::Schedule(MilliSeconds(990), [&]() {
            sduAfter7b = dlSduObs.rxPackets;
            fbAfter7b = ulFbObs.feedbacks.size();
        });

        // Step 8 (t=1000, 1060, 1120, 1180 ms): Multi-segment SDU 5 (15 B + 15 B = 30 B) on
        // toggled feedback-enabled (HARQ 0, NDI=true) + (HARQ 1, NDI=false) relative to Steps 6
        // and 5 (Step 7 feedback-disabled TBs did not mutate HARQ 1 state); untoggled retx of
        // both segments must not re-deliver SDU 5 while still sending ACKs.
        const NbIotDci h1NdiFalse = MakeTestDlDataDci(ueRnti, 1, false, 6, 3);
        Ptr<Packet> sdu5Seg0 = MakeTestDataSegmentPdu(ueRnti, ueImsi, 5, 0, false, 15);
        Ptr<Packet> sdu5Seg1 = MakeTestDataSegmentPdu(ueRnti, ueImsi, 5, 1, true, 15);
        scheduleDlAttempt(1000, h0NdiTrue, sdu5Seg0->Copy(), highSnrLossDb);
        Simulator::Schedule(MilliSeconds(1045), [&]() { sduAfter8a = dlSduObs.rxPackets; });
        scheduleDlAttempt(1060, h1NdiFalse, sdu5Seg1->Copy(), highSnrLossDb);
        Simulator::Schedule(MilliSeconds(1105), [&]() {
            sduAfter8b = dlSduObs.rxPackets;
            bytesAfter8b = dlSduObs.rxBytes;
        });
        scheduleDlAttempt(1120, h0NdiTrue, sdu5Seg0->Copy(), highSnrLossDb);
        scheduleDlAttempt(1180, h1NdiFalse, sdu5Seg1->Copy(), highSnrLossDb);
        Simulator::Schedule(MilliSeconds(1225), [&]() {
            sduAfter8d = dlSduObs.rxPackets;
            bytesAfter8d = dlSduObs.rxBytes;
        });

        // Step 9 (t=1240..1500 ms): RRC release resets decoded HARQ state so reconnecting and
        // receiving the same (HARQ 0, NDI=true) NACKs on failure and delivers once on success.
        Simulator::Schedule(MilliSeconds(1240), &NbIotUeRrc::ReleaseToIdle, ueRrc);
        Simulator::Schedule(MilliSeconds(1245),
                            [&]() { connectedBeforeReconnect = ueMac->IsConnected(); });
        scheduleDlAttempt(1250, pageDci, pagePkt->Copy(), highSnrLossDb);
        scheduleDlAttempt(1300, rarDci, rarPkt->Copy(), highSnrLossDb);
        scheduleDlAttempt(1340, msg4Dci, msg4Pkt->Copy(), highSnrLossDb);
        Simulator::Schedule(MilliSeconds(1365),
                            [&]() { connectedAfterReconnect = ueMac->IsConnected(); });

        Ptr<Packet> sdu6Pdu = MakeTestDataSegmentPdu(ueRnti, ueImsi, 6, 0, true, 22);
        scheduleDlAttempt(1380, h0NdiTrue, sdu6Pdu->Copy(), deepFadeLossDb);
        Simulator::Schedule(MilliSeconds(1425), [&]() { sduAfter9a = dlSduObs.rxPackets; });
        scheduleDlAttempt(1440, h0NdiTrue, sdu6Pdu->Copy(), highSnrLossDb);

        Simulator::Stop(MilliSeconds(1520));
        Simulator::Run();

        // Extract NPDSCH RxTrace outcomes recorded during Step 6a and Step 6b.
        auto findNpdschSinrDb = [&](size_t startIdx, size_t endIdx, bool& outFound) -> double {
            outFound = false;
            for (size_t i = startIdx; i < endIdx && i < ueRxObs.outcomes.size(); ++i)
            {
                if (ueRxObs.outcomes[i].channelType == NbIotChannelType::NPDSCH &&
                    ueRxObs.outcomes[i].rnti == ueRnti)
                {
                    outFound = true;
                    return ueRxObs.outcomes[i].combinedSinrDb;
                }
            }
            return -999.0;
        };

        bool found6a = false;
        bool found6b = false;
        const double sinr6aDb = findNpdschSinrDb(rxCountBefore6a, rxCountAfter6a, found6a);
        const double sinr6bDb = findNpdschSinrDb(rxCountAfter6a, rxCountAfter6b, found6b);

        NS_TEST_ASSERT_MSG_EQ(ulFbObs.nprachCount,
                              2u,
                              "UE must perform initial RA and post-release reconnect RA");
        NS_TEST_ASSERT_MSG_EQ(connectedBeforeReconnect,
                              false,
                              "RRC ReleaseToIdle must transition UE MAC to disconnected state");
        NS_TEST_ASSERT_MSG_EQ(connectedAfterReconnect,
                              true,
                              "UE must reconnect via 4-step RA after RRC release");

        // Step 1-4 checks (HARQ 0, NDI=true)
        NS_TEST_EXPECT_MSG_EQ(sduAfter1, 1u, "Step 1 initial DL TB must deliver SDU 1 once");
        NS_TEST_EXPECT_MSG_EQ(bytesAfter1, 20u, "Step 1 delivered bytes must equal 20");
        NS_TEST_EXPECT_MSG_EQ(fbAfter1, 1u, "Step 1 must transmit 1 HARQ-ACK");
        NS_TEST_EXPECT_MSG_EQ(
            sduAfter2,
            1u,
            "Step 2 untoggled-NDI clean retx must suppress duplicate MAC PDU delivery");
        NS_TEST_EXPECT_MSG_EQ(bytesAfter2, 20u, "Step 2 delivered bytes must remain 20");
        NS_TEST_EXPECT_MSG_EQ(
            fbAfter2,
            2u,
            "Step 2 untoggled-NDI clean retx must still transmit HARQ-ACK");
        NS_TEST_EXPECT_MSG_EQ(sduAfter3, 1u, "Step 3 failed untoggled retx must not deliver SDU");
        NS_TEST_EXPECT_MSG_EQ(
            fbAfter3,
            3u,
            "Step 3 failed untoggled retx must still transmit NPUSCH_F2 feedback");
        NS_TEST_EXPECT_MSG_EQ(
            sduAfter4,
            1u,
            "Step 4 untoggled retx after failed Step 3 must still suppress duplicate delivery");
        NS_TEST_EXPECT_MSG_EQ(fbAfter4, 4u, "Step 4 must transmit 4th HARQ-ACK");

        // Step 5 checks (independent HARQ 1, NDI=true)
        NS_TEST_EXPECT_MSG_EQ(sduAfter5a, 1u, "Step 5a failing HARQ 1 attempt must not deliver");
        NS_TEST_EXPECT_MSG_EQ(sduAfter5b, 2u, "Step 5b HARQ 1 decode must deliver SDU 2 once");
        NS_TEST_EXPECT_MSG_EQ(sduAfter5c,
                              2u,
                              "Step 5c failed untoggled HARQ 1 retx must not deliver");

        // Step 6 checks (toggled HARQ 0, NDI=false + unpolluted Chase combining)
        NS_TEST_EXPECT_MSG_EQ(found6a, true, "Step 6a toggled-NDI NPDSCH must be traced");
        NS_TEST_EXPECT_MSG_EQ(found6b, true, "Step 6b toggled-NDI retx NPDSCH must be traced");
        if (found6a && found6b)
        {
            NS_TEST_EXPECT_MSG_EQ_TOL(
                sinr6aDb,
                -3.0,
                0.05,
                "Step 6a toggled-NDI TB must start at exact -3.0 dB (unpolluted by Step 3)");
            NS_TEST_EXPECT_MSG_EQ_TOL(
                sinr6bDb,
                NbIotSpec::LinearToDb(2.0 * singleRepSeedLin),
                0.05,
                "Step 6b retx must achieve exact +3.01 dB Chase combining");
        }
        NS_TEST_EXPECT_MSG_EQ(sduAfter6c, 3u, "Step 6c toggled-NDI TB must deliver SDU 3 once");
        NS_TEST_EXPECT_MSG_EQ(
            sduAfter6d,
            3u,
            "Step 6d untoggled retx of toggled-NDI TB must suppress duplicate delivery");

        // Step 7 checks (harqFeedbackDisabled=true)
        NS_TEST_EXPECT_MSG_EQ(
            sduAfter7a,
            4u,
            "Step 7a feedback-disabled TB must deliver SDU 4 once");
        NS_TEST_EXPECT_MSG_EQ(fbAfter7a,
                              11u,
                              "Step 7a feedback-disabled TB must not send NPUSCH_F2");
        NS_TEST_EXPECT_MSG_EQ(
            sduAfter7b,
            5u,
            "Step 7b brand-new same-NDI feedback-disabled TB must deliver without NDI duplicate "
            "suppression");
        NS_TEST_EXPECT_MSG_EQ(fbAfter7b,
                              11u,
                              "Step 7b feedback-disabled TB must not send NPUSCH_F2");

        // Step 8 checks (multi-segment SDU)
        NS_TEST_EXPECT_MSG_EQ(sduAfter8a, 5u, "Step 8a first segment alone must not complete SDU");
        NS_TEST_EXPECT_MSG_EQ(sduAfter8b, 6u, "Step 8b second segment must complete SDU 5 once");
        NS_TEST_EXPECT_MSG_EQ(bytesAfter8b, 134u, "Step 8b total bytes must equal 134");
        NS_TEST_EXPECT_MSG_EQ(
            sduAfter8d,
            6u,
            "Step 8c/8d untoggled retx of both segments must not re-deliver multi-segment SDU");
        NS_TEST_EXPECT_MSG_EQ(bytesAfter8d, 134u, "Step 8d total bytes must remain 134");

        // Step 9 checks (post-RRC-release reset)
        NS_TEST_EXPECT_MSG_EQ(sduAfter9a, 6u, "Step 9a failing post-release TB must not deliver");
        NS_TEST_EXPECT_MSG_EQ(
            dlSduObs.rxPackets,
            7u,
            "Step 9b post-release TB with same (HARQ 0, NDI=true) must deliver SDU 6 once");
        NS_TEST_EXPECT_MSG_EQ(dlSduObs.rxBytes, 156u, "Final delivered DL bytes must equal 156");

        // Exact NPUSCH_F2 ACK/NACK verification across all 17 feedback-enabled transmissions.
        const std::vector<std::pair<uint8_t, bool>> expectedFeedbacks = {
            {0, true},  // Step 1: initial (0, true) decode -> ACK
            {0, true},  // Step 2: untoggled clean retx -> ACK
            {0, true},  // Step 3: untoggled failed PHY retx -> ACK (never NACK-after-success!)
            {0, true},  // Step 4: 3rd untoggled clean retx -> ACK
            {1, false}, // Step 5a: fresh parallel (1, true) fail -> NACK
            {1, true},  // Step 5b: parallel (1, true) succeed -> ACK
            {1, true},  // Step 5c: parallel (1, true) failed PHY retx -> ACK (never NACK!)
            {0, false}, // Step 6a: toggled (0, false) fail -> NACK
            {0, false}, // Step 6b: toggled (0, false) 2nd fail -> NACK
            {0, true},  // Step 6c: toggled (0, false) succeed -> ACK
            {0, true},  // Step 6d: untoggled (0, false) clean retx -> ACK
            {0, true},  // Step 8a: seg 0 (0, true) succeed -> ACK
            {1, true},  // Step 8b: seg 1 (1, true) succeed -> ACK
            {0, true},  // Step 8c: untoggled seg 0 retx -> ACK
            {1, true},  // Step 8d: untoggled seg 1 retx -> ACK
            {0, false}, // Step 9a: post-release (0, true) fail -> real NACK (state was reset!)
            {0, true},  // Step 9b: post-release (0, true) succeed -> ACK
        };

        NS_TEST_ASSERT_MSG_EQ(ulFbObs.feedbacks.size(),
                              expectedFeedbacks.size(),
                              "Total NPUSCH_F2 feedback count must equal 17");
        for (size_t i = 0; i < expectedFeedbacks.size(); ++i)
        {
            NS_TEST_EXPECT_MSG_EQ(ulFbObs.feedbacks[i].rnti,
                                  ueRnti,
                                  "NPUSCH_F2 feedback RNTI must match UE");
            NS_TEST_EXPECT_MSG_EQ(ulFbObs.feedbacks[i].harqId,
                                  expectedFeedbacks[i].first,
                                  "NPUSCH_F2 HARQ process ID mismatch at feedback index " << i);
            NS_TEST_EXPECT_MSG_EQ(ulFbObs.feedbacks[i].ack,
                                  expectedFeedbacks[i].second,
                                  "NPUSCH_F2 ACK/NACK bit mismatch at feedback index " << i);
        }
    }

    /**
     * @brief Verify E2E NbIotEnbMac + NbIotUeMac recovery after a lost NPUSCH_F2 HARQ-ACK when
     * the eNB's untoggled-NDI retransmission either decodes cleanly or fails PHY decoding.
     *
     * @param jamRetxNpdsch True to also jam Attempt 2's NPDSCH burst (testing NACK-after-success
     * suppression with MaxHarqRetx=1 so a spurious NACK would cause TB drop).
     */
    void VerifyE2eDlLostAckRecovery(bool jamRetxNpdsch)
    {
        DlSduRxObserver dlSduObs;
        HarqFeedbackObserver ulFbObs;
        SimulatorCleanupGuard cleanup;

        constexpr uint64_t ueImsi = 1;
        constexpr uint32_t dlPayloadBytes = 40;
        constexpr double dlFreqHz = 925.0e6;
        constexpr double ulFreqHz = 880.0e6;
        constexpr double enbTxDbm = 43.0;
        constexpr double ueTxDbm = 23.0;
        constexpr double ueNfDb = 7.0;
        constexpr double enbNfDb = 5.0;
        const double dlNoiseDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + ueNfDb +
                                  10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double ulNoiseDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + enbNfDb +
                                  10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double dlNormalLossDb = enbTxDbm - (dlNoiseDbm + 20.0);
        const double dlJamLossDb = enbTxDbm - (dlNoiseDbm - 30.0);
        const double ulNormalLossDb = ueTxDbm - (ulNoiseDbm + 20.0);
        const double ulJamLossDb = ueTxDbm - (ulNoiseDbm - 35.0);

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
        dlLoss->SetDefaultLoss(dlNormalLossDb);
        ulLoss->SetDefaultLoss(ulNormalLossDb);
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
        enbPhy->SetNoiseFigureDb(enbNfDb);
        enbPhy->SetMobility(enbMob);
        enbPhy->SetTxChannel(dlChannel);
        enbPhy->SetChannel(ulChannel);
        enbPhy->GetErrorModel()->AssignStreams(920);

        auto enbMac = CreateObject<NbIotEnbMac>();
        enbMac->SetNumHarqProcesses(1);
        enbMac->SetMaxHarqRetx(jamRetxNpdsch ? 1 : 2);
        enbMac->SetPhy(enbPhy);

        auto uePhy = CreateObject<NbIotUePhy>();
        uePhy->SetCellId(1);
        uePhy->SetImsi(ueImsi);
        uePhy->SetDlCenterFrequencyHz(dlFreqHz);
        uePhy->SetUlCenterFrequencyHz(ulFreqHz);
        uePhy->SetTxPowerDbm(ueTxDbm);
        uePhy->SetNoiseFigureDb(ueNfDb);
        uePhy->SetMobility(ueMob);
        uePhy->SetChannel(dlChannel);
        uePhy->SetTxChannel(ulChannel);
        uePhy->GetErrorModel()->AssignStreams(921);

        auto ueRrc = CreateObject<NbIotUeRrc>();
        ueRrc->SetPhy(uePhy);

        auto ueMac = CreateObject<NbIotUeMac>();
        ueMac->SetImsi(ueImsi);
        ueMac->SetForcedCeLevel(NbIotCoverageLevel::CE0);
        ueMac->SetPhy(uePhy);
        ueMac->SetRrc(ueRrc);
        ueMac->AssignStreams(922);
        ueMac->SetDlSduRxCallback(MakeCallback(&DlSduRxObserver::HandleDlSdu, &dlSduObs));

        // Jammer intercepts ONLY the first NPUSCH_F2 HARQ-ACK and (when jamRetxNpdsch is true)
        // ONLY the resulting untoggled-NDI Attempt 2 NPDSCH burst (leaving Attempt 2 NPDCCH clean).
        struct LostAckAndRetxJammer
        {
            Ptr<MatrixPropagationLossModel> ulLossModel;
            Ptr<MatrixPropagationLossModel> dlLossModel;
            double ulNormalDb;
            double ulJamDb;
            double dlNormalDb;
            double dlJamDb;
            bool shouldJamRetxPdsch;
            bool f2Jammed{false};
            bool retxPdschJammed{false};
            uint32_t dataNpdschCount{0};

            void OnUlTx(Ptr<SpectrumSignalParameters> params)
            {
                auto nb = DynamicCast<NbIotSpectrumSignalParameters>(params);
                if (!nb)
                {
                    return;
                }
                if (!f2Jammed && nb->channelType == NbIotChannelType::NPUSCH_F2)
                {
                    f2Jammed = true;
                    ulLossModel->SetDefaultLoss(ulJamDb);
                    Simulator::Schedule(nb->duration, [this]() {
                        ulLossModel->SetDefaultLoss(ulNormalDb);
                    });
                }
            }

            void OnDlTx(Ptr<SpectrumSignalParameters> params)
            {
                auto nb = DynamicCast<NbIotSpectrumSignalParameters>(params);
                if (!nb)
                {
                    return;
                }
                if (nb->channelType == NbIotChannelType::NPDSCH &&
                    nb->dci.format == NbIotDciFormat::DCI_N1 && !nb->dci.isRar && !nb->dci.isMsg4 &&
                    nb->rnti != 0 && nb->rnti != NB_IOT_SI_RNTI)
                {
                    dataNpdschCount++;
                    if (shouldJamRetxPdsch && f2Jammed && !retxPdschJammed &&
                        dataNpdschCount == 2u)
                    {
                        retxPdschJammed = true;
                        dlLossModel->SetDefaultLoss(dlJamDb);
                        Simulator::Schedule(nb->duration, [this]() {
                            dlLossModel->SetDefaultLoss(dlNormalDb);
                        });
                    }
                }
            }
        };

        LostAckAndRetxJammer jammer;
        jammer.ulLossModel = ulLoss;
        jammer.dlLossModel = dlLoss;
        jammer.ulNormalDb = ulNormalLossDb;
        jammer.ulJamDb = ulJamLossDb;
        jammer.dlNormalDb = dlNormalLossDb;
        jammer.dlJamDb = dlJamLossDb;
        jammer.shouldJamRetxPdsch = jamRetxNpdsch;

        cleanup.Track(enbMac);
        cleanup.Track(enbPhy);
        cleanup.Track(ueMac);
        cleanup.Track(ueRrc);
        cleanup.Track(uePhy);
        cleanup.Track(dlChannel);
        cleanup.Track(ulChannel);

        ulChannel->TraceConnectWithoutContext("TxSigParams",
                                              MakeCallback(&HarqFeedbackObserver::OnUlTx,
                                                           &ulFbObs));
        ulChannel->TraceConnectWithoutContext("TxSigParams",
                                              MakeCallback(&LostAckAndRetxJammer::OnUlTx, &jammer));
        dlChannel->TraceConnectWithoutContext("TxSigParams",
                                              MakeCallback(&LostAckAndRetxJammer::OnDlTx, &jammer));

        uePhy->StartOperation();
        enbPhy->StartOperation();

        // Connect UE via an initial UL SDU, then enqueue two 40-byte DL SDUs on HARQ 0.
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
                              "UE must complete initial RA before E2E DL HARQ transfer");
        NS_TEST_ASSERT_MSG_EQ(jammer.f2Jammed,
                              true,
                              "Test jammer must corrupt Attempt 1 NPUSCH_F2 HARQ-ACK");
        if (jamRetxNpdsch)
        {
            NS_TEST_ASSERT_MSG_EQ(jammer.retxPdschJammed,
                                  true,
                                  "Test jammer must corrupt Attempt 2 untoggled-NDI NPDSCH");
        }

        NS_TEST_EXPECT_MSG_EQ(dlStats.retxCount,
                              1u,
                              "eNB must perform exactly 1 DL HARQ retransmission after lost ACK");
        NS_TEST_EXPECT_MSG_EQ(dlStats.droppedCount,
                              0u,
                              "Untoggled-NDI retx after already-decoded Attempt 1 must not NACK "
                              "and cause eNB HARQ drop");
        NS_TEST_EXPECT_MSG_EQ(dlStats.ackCount,
                              2u,
                              "eNB must receive clean ACKs for both DL SDUs");
        NS_TEST_EXPECT_MSG_EQ(
            dlSduObs.rxPackets,
            2u,
            "Both DL SDUs must be delivered exactly once (no duplicate on untoggled-NDI retx)");
        NS_TEST_EXPECT_MSG_EQ(dlSduObs.rxBytes,
                              2u * dlPayloadBytes,
                              "Delivered DL byte count must equal 2 * 40 bytes");
        NS_TEST_EXPECT_MSG_EQ(ulFbObs.feedbacks.size(),
                              3u,
                              "UE must transmit 3 NPUSCH_F2 feedbacks (Attempt 1, retx, SDU 2)");
        for (size_t i = 0; i < ulFbObs.feedbacks.size(); ++i)
        {
            NS_TEST_EXPECT_MSG_EQ(
                ulFbObs.feedbacks[i].ack,
                true,
                "All NPUSCH_F2 feedbacks must be positive ACK (never NACK-after-success) at " << i);
        }
    }

    /**
     * @brief Verify terrestrial NbIotEnbPhy + NbIotEnbMac suppresses duplicate UL MAC PDUs and
     * stale BSRs on untoggled-NDI retransmissions, preserves decoded state across failed untoggled
     * attempts, keeps parallel HARQ processes and toggled NDIs independent, suppresses multi-
     * segment duplicates, and resets decoded state on UE inactivity release.
     */
    void VerifyTerrestrialUlUntoggledNdi()
    {
        DlGrantListObserver dlObs;
        UlSduRxObserver ulRx;
        PhyRxObserver enbRxObs;
        SimulatorCleanupGuard cleanup;

        constexpr uint64_t ueImsi = 1;
        constexpr double enbNfDb = 5.0;
        constexpr double ueTxDbm = 23.0;
        const double ulNoiseDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + enbNfDb +
                                  10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double highSnrLossDb = ueTxDbm - (ulNoiseDbm + 20.0);
        constexpr double highSnrTxDbm = ueTxDbm;
        constexpr double seedFailTxDbm = ueTxDbm - 32.0; // -12.0 dB UL SINR
        constexpr double deepFadeTxDbm = ueTxDbm - 45.0; // -25.0 dB UL SINR
        const double singleRepSeedLin = NbIotSpec::DbToLinear(-12.0);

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
        dlLoss->SetDefaultLoss(100.0);
        ulLoss->SetDefaultLoss(highSnrLossDb);
        dlChannel->SetPropagationDelayModel(delayModel);
        dlChannel->AddPropagationLossModel(dlLoss);
        ulChannel->SetPropagationDelayModel(delayModel);
        ulChannel->AddPropagationLossModel(ulLoss);

        auto enbPhy = CreateObject<NbIotEnbPhy>();
        enbPhy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
        enbPhy->SetCellId(1);
        enbPhy->SetNoiseFigureDb(enbNfDb);
        enbPhy->SetMobility(enbMob);
        enbPhy->SetTxChannel(dlChannel);
        enbPhy->SetChannel(ulChannel);
        enbPhy->GetErrorModel()->AssignStreams(930);
        enbPhy->TraceConnectWithoutContext("RxTrace", MakeCallback(&PhyRxObserver::OnRx, &enbRxObs));

        auto enbMac = CreateObject<NbIotEnbMac>();
        enbMac->SetNumHarqProcesses(2);
        enbMac->SetMaxHarqRetx(3);
        enbMac->SetAttribute("UeInactivityTimer", TimeValue(MilliSeconds(500)));
        enbMac->SetPhy(enbPhy);
        enbMac->SetUlSduRxCallback(MakeCallback(&UlSduRxObserver::HandleUlSdu, &ulRx));

        auto uePhy = CreateObject<NbIotUePhy>();
        uePhy->SetCellId(1);
        uePhy->SetImsi(ueImsi);
        uePhy->SetRaRnti(1);
        uePhy->SetTxPowerDbm(ueTxDbm);
        uePhy->SetMobility(ueMob);
        uePhy->SetTxChannel(ulChannel);
        uePhy->SetChannel(dlChannel);

        cleanup.Track(enbMac);
        cleanup.Track(enbPhy);
        cleanup.Track(uePhy);
        cleanup.Track(dlChannel);
        cleanup.Track(ulChannel);

        dlChannel->TraceConnectWithoutContext("TxSigParams",
                                              MakeCallback(&DlGrantListObserver::OnDlTx, &dlObs));

        enbPhy->StartOperation();
        uePhy->StartOperation();

        auto sendMsg3 = [&](uint16_t rnti, uint32_t bsrBytes) {
            NbIotMacHeader hdr;
            hdr.SetPduType(NbIotMacPduType::MSG3_RRC_REQ);
            hdr.SetRnti(rnti);
            hdr.SetImsi(ueImsi);
            hdr.SetCeLevel(NbIotCoverageLevel::CE0);
            if (bsrBytes > 0)
            {
                hdr.SetBsrBytes(bsrBytes);
                hdr.SetHasBsr(true);
            }
            else
            {
                hdr.SetHasBsr(false);
            }
            Ptr<Packet> pkt = Create<Packet>(0);
            pkt->AddHeader(hdr);

            NbIotDci msg3Dci;
            msg3Dci.format = NbIotDciFormat::DCI_N0;
            msg3Dci.rnti = rnti;
            msg3Dci.mcs = 0;
            msg3Dci.resourceIndex = 3;
            msg3Dci.numTones = 12;
            msg3Dci.scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
            msg3Dci.repetitions = 1;
            msg3Dci.harqProcessId = 0;
            msg3Dci.ndi = false;
            msg3Dci.isMsg3 = true;
            msg3Dci.tbsBits = NbIotSpec::GetUlTbsBits(msg3Dci.mcs, msg3Dci.resourceIndex);
            uePhy->SendNpuschF1(msg3Dci, pkt);
        };

        auto sendUlData = [&](const NbIotDci& grant, Ptr<Packet> pdu, double txPowerDbm) {
            uePhy->SetTxPowerDbm(txPowerDbm);
            NbIotDci dci = grant;
            dci.isMsg3 = false;
            uePhy->SendNpuschF1(dci, pdu);
            uePhy->SetTxPowerDbm(ueTxDbm);
        };

        // Checkpoints
        uint16_t ueRnti = 0;
        NbIotDci grant1{};
        NbIotDci grant2{};
        NbIotDci grant3{};
        NbIotDci grantSeg0{};
        NbIotDci grantSeg1{};

        uint32_t rxAfter1 = 99;
        uint32_t bytesAfter1 = 99;
        NbIotHarqStats statsAfter1{};
        size_t grantsAfter1 = 99;

        uint32_t rxAfter2 = 99;
        uint32_t bytesAfter2 = 99;
        size_t grantsAfter2 = 99;

        uint32_t rxAfter3 = 99;
        uint32_t bytesAfter3 = 99;
        NbIotHarqStats statsAfter3{};
        size_t grantsAfter3 = 99;

        uint32_t rxAfter4b = 99;
        uint32_t bytesAfter4b = 99;
        NbIotHarqStats statsAfter4b{};
        uint32_t rxAfter4c = 99;

        size_t rxTraceBefore4d = 0;
        size_t rxTraceAfter4d = 0;
        size_t rxTraceAfter4e = 0;
        uint32_t rxAfter4f = 99;
        uint32_t bytesAfter4f = 99;
        NbIotHarqStats statsAfter4f{};
        uint32_t rxAfter4g = 99;

        uint32_t rxAfter5a = 99;
        uint32_t rxAfter5b = 99;
        uint32_t bytesAfter5b = 99;
        uint32_t rxAfter5d = 99;
        uint32_t bytesAfter5d = 99;

        uint64_t raCountBefore6 = 0;
        uint64_t raCountAfter6 = 0;
        uint32_t rxAfter6a = 99;
        uint32_t bytesAfter6a = 99;

        // Initial RA: NPRACH at t=10 ms, Msg3 (BSR=60 B -> single Grant #1 on HARQ 0, NDI=true).
        Simulator::Schedule(MilliSeconds(10), [&]() {
            uePhy->SendNprachPreamble(0,
                                      NbIotCoverageLevel::CE0,
                                      NbIotNprachFormat::NPRACH_FORMAT_0,
                                      1,
                                      1);
        });
        Simulator::Schedule(MilliSeconds(40), [&]() {
            ueRnti = dlObs.lastRarAssignedRnti;
            uePhy->SetRnti(ueRnti);
            sendMsg3(ueRnti, 60);
        });

        // Step 1 (t=80 ms): Initial UL TB on Grant #1 (HARQ 0, NDI=true) succeeds (40 B, BS=0).
        Simulator::Schedule(MilliSeconds(80), [&]() {
            if (!dlObs.dciN0s.empty())
            {
                grant1 = dlObs.dciN0s[0];
                sendUlData(grant1,
                           MakeTestDataSegmentPdu(ueRnti, ueImsi, 1, 0, true, 40, true, 0),
                           highSnrTxDbm);
            }
        });
        Simulator::Schedule(MilliSeconds(105), [&]() {
            rxAfter1 = ulRx.rxPackets;
            bytesAfter1 = ulRx.rxBytes;
            statsAfter1 = enbMac->GetAggregateUlHarqStats();
            grantsAfter1 = dlObs.dciN0s.size();
        });

        // Step 2 (t=115 ms): Untoggled-NDI duplicate on (HARQ 0, NDI=true) carrying stale BSR=60.
        // Must suppress duplicate SDU delivery AND suppress stale BSR re-application.
        Simulator::Schedule(MilliSeconds(115), [&]() {
            sendUlData(grant1,
                       MakeTestDataSegmentPdu(ueRnti, ueImsi, 1, 0, true, 40, true, 60),
                       highSnrTxDbm);
        });
        Simulator::Schedule(MilliSeconds(145), [&]() {
            rxAfter2 = ulRx.rxPackets;
            bytesAfter2 = ulRx.rxBytes;
            grantsAfter2 = dlObs.dciN0s.size();
        });

        // Step 3 (t=155, 185 ms): Untoggled-NDI failure (-25 dB) followed by clean untoggled retx
        // (+20 dB) must not NACK, pollute soft buffer, or re-deliver SDU 1.
        Simulator::Schedule(MilliSeconds(155), [&]() {
            sendUlData(grant1,
                       MakeTestDataSegmentPdu(ueRnti, ueImsi, 1, 0, true, 40, true, 0),
                       deepFadeTxDbm);
        });
        Simulator::Schedule(MilliSeconds(185), [&]() {
            sendUlData(grant1,
                       MakeTestDataSegmentPdu(ueRnti, ueImsi, 1, 0, true, 40, true, 0),
                       highSnrTxDbm);
        });
        Simulator::Schedule(MilliSeconds(215), [&]() {
            rxAfter3 = ulRx.rxPackets;
            bytesAfter3 = ulRx.rxBytes;
            statsAfter3 = enbMac->GetAggregateUlHarqStats();
            grantsAfter3 = dlObs.dciN0s.size();
        });

        // Step 4 (t=225 ms): Connected-mode RA-SR Msg3 (BSR=120 B -> 129 B > 80 B) triggers
        // Grant #2 (HARQ 1, NDI=true) and Grant #3 (HARQ 0, NDI=false).
        Simulator::Schedule(MilliSeconds(225), [&]() { sendMsg3(ueRnti, 120); });

        // 4a (t=255 ms): Parallel (HARQ 1, NDI=true) fails -> real NACK + retx grant.
        Simulator::Schedule(MilliSeconds(255), [&]() {
            if (dlObs.dciN0s.size() >= 3u)
            {
                grant2 = dlObs.dciN0s[1];
                grant3 = dlObs.dciN0s[2];
                sendUlData(grant2,
                           MakeTestDataSegmentPdu(ueRnti, ueImsi, 2, 0, true, 32, true, 0),
                           deepFadeTxDbm);
            }
        });
        // 4b (t=280 ms): Parallel (HARQ 1, NDI=true) succeeds -> delivers SDU 2 once.
        Simulator::Schedule(MilliSeconds(280), [&]() {
            sendUlData(grant2,
                       MakeTestDataSegmentPdu(ueRnti, ueImsi, 2, 0, true, 32, true, 0),
                       highSnrTxDbm);
        });
        Simulator::Schedule(MilliSeconds(295), [&]() {
            rxAfter4b = ulRx.rxPackets;
            bytesAfter4b = ulRx.rxBytes;
            statsAfter4b = enbMac->GetAggregateUlHarqStats();
        });
        // 4c (t=300 ms): Untoggled duplicate on (HARQ 1, NDI=true) -> suppressed.
        Simulator::Schedule(MilliSeconds(300), [&]() {
            sendUlData(grant2,
                       MakeTestDataSegmentPdu(ueRnti, ueImsi, 2, 0, true, 32, true, 0),
                       highSnrTxDbm);
        });
        Simulator::Schedule(MilliSeconds(312), [&]() { rxAfter4c = ulRx.rxPackets; });

        // 4d/4e (t=315, 345 ms): Toggled (HARQ 0, NDI=false) fails twice at -12 dB (proving
        // Step 3a failed untoggled attempt on NDI=true did not leak into NDI=false soft buffer).
        Simulator::Schedule(MilliSeconds(314), [&]() { rxTraceBefore4d = enbRxObs.outcomes.size(); });
        Simulator::Schedule(MilliSeconds(315), [&]() {
            sendUlData(grant3,
                       MakeTestDataSegmentPdu(ueRnti, ueImsi, 3, 0, true, 28, true, 0),
                       seedFailTxDbm);
        });
        Simulator::Schedule(MilliSeconds(340), [&]() { rxTraceAfter4d = enbRxObs.outcomes.size(); });
        Simulator::Schedule(MilliSeconds(345), [&]() {
            sendUlData(grant3,
                       MakeTestDataSegmentPdu(ueRnti, ueImsi, 3, 0, true, 28, true, 0),
                       seedFailTxDbm);
        });
        Simulator::Schedule(MilliSeconds(370), [&]() { rxTraceAfter4e = enbRxObs.outcomes.size(); });
        // 4f (t=375 ms): Toggled (HARQ 0, NDI=false) succeeds -> delivers SDU 3 once.
        Simulator::Schedule(MilliSeconds(375), [&]() {
            sendUlData(grant3,
                       MakeTestDataSegmentPdu(ueRnti, ueImsi, 3, 0, true, 28, true, 0),
                       highSnrTxDbm);
        });
        Simulator::Schedule(MilliSeconds(390), [&]() {
            rxAfter4f = ulRx.rxPackets;
            bytesAfter4f = ulRx.rxBytes;
            statsAfter4f = enbMac->GetAggregateUlHarqStats();
        });
        // 4g (t=395 ms): Untoggled duplicate on (HARQ 0, NDI=false) -> suppressed.
        Simulator::Schedule(MilliSeconds(395), [&]() {
            sendUlData(grant3,
                       MakeTestDataSegmentPdu(ueRnti, ueImsi, 3, 0, true, 28, true, 0),
                       highSnrTxDbm);
        });
        Simulator::Schedule(MilliSeconds(415), [&]() { rxAfter4g = ulRx.rxPackets; });

        // Step 5 (t=425..565 ms): Multi-segment UL SDU 4 (15 B + 15 B = 30 B) across
        // toggled (HARQ 1, NDI=false) + (HARQ 0, NDI=true), followed by untoggled duplicates.
        size_t grantsBeforeStep5 = 0;
        Simulator::Schedule(MilliSeconds(425), [&]() {
            grantsBeforeStep5 = dlObs.dciN0s.size();
            sendMsg3(ueRnti, 120);
        });
        Simulator::Schedule(MilliSeconds(460), [&]() {
            if (dlObs.dciN0s.size() >= grantsBeforeStep5 + 2u)
            {
                grantSeg0 = dlObs.dciN0s[grantsBeforeStep5];
                grantSeg1 = dlObs.dciN0s[grantsBeforeStep5 + 1u];
                sendUlData(grantSeg0,
                           MakeTestDataSegmentPdu(ueRnti, ueImsi, 4, 0, false, 15, true, 0),
                           highSnrTxDbm);
            }
        });
        Simulator::Schedule(MilliSeconds(475), [&]() { rxAfter5a = ulRx.rxPackets; });
        Simulator::Schedule(MilliSeconds(485), [&]() {
            sendUlData(grantSeg1,
                       MakeTestDataSegmentPdu(ueRnti, ueImsi, 4, 1, true, 15, true, 0),
                       highSnrTxDbm);
        });
        Simulator::Schedule(MilliSeconds(505), [&]() {
            rxAfter5b = ulRx.rxPackets;
            bytesAfter5b = ulRx.rxBytes;
        });
        Simulator::Schedule(MilliSeconds(515), [&]() {
            sendUlData(grantSeg0,
                       MakeTestDataSegmentPdu(ueRnti, ueImsi, 4, 0, false, 15, true, 0),
                       highSnrTxDbm);
        });
        Simulator::Schedule(MilliSeconds(535), [&]() {
            sendUlData(grantSeg1,
                       MakeTestDataSegmentPdu(ueRnti, ueImsi, 4, 1, true, 15, true, 0),
                       highSnrTxDbm);
        });
        Simulator::Schedule(MilliSeconds(560), [&]() {
            rxAfter5d = ulRx.rxPackets;
            bytesAfter5d = ulRx.rxBytes;
            raCountBefore6 = enbMac->GetCompletedRaCount();
        });

        // Step 6 (t=1120..1270 ms): After 500 ms UeInactivityTimer expires and calls ulHarq->Reset(),
        // reconnect and transmit fresh SDU 5 using the same (HARQ 0, NDI=true) decoded in Step 5b.
        Simulator::Schedule(MilliSeconds(1120), [&]() {
            uePhy->SendNprachPreamble(0,
                                      NbIotCoverageLevel::CE0,
                                      NbIotNprachFormat::NPRACH_FORMAT_0,
                                      1,
                                      2);
        });
        Simulator::Schedule(MilliSeconds(1150), [&]() { sendMsg3(ueRnti, 0); });
        Simulator::Schedule(MilliSeconds(1170),
                            [&]() { raCountAfter6 = enbMac->GetCompletedRaCount(); });
        Simulator::Schedule(MilliSeconds(1185), [&]() {
            sendUlData(grantSeg1,
                       MakeTestDataSegmentPdu(ueRnti, ueImsi, 5, 0, true, 20, true, 0),
                       highSnrTxDbm);
        });
        Simulator::Schedule(MilliSeconds(1210), [&]() {
            rxAfter6a = ulRx.rxPackets;
            bytesAfter6a = ulRx.rxBytes;
        });
        Simulator::Schedule(MilliSeconds(1225), [&]() {
            sendUlData(grantSeg1,
                       MakeTestDataSegmentPdu(ueRnti, ueImsi, 5, 0, true, 20, true, 0),
                       highSnrTxDbm);
        });

        Simulator::Stop(MilliSeconds(1270));
        Simulator::Run();

        auto findUlF1SinrDb = [&](size_t startIdx, size_t endIdx, bool& outFound) -> double {
            outFound = false;
            for (size_t i = startIdx; i < endIdx && i < enbRxObs.outcomes.size(); ++i)
            {
                if (enbRxObs.outcomes[i].channelType == NbIotChannelType::NPUSCH_F1 &&
                    enbRxObs.outcomes[i].rnti == ueRnti)
                {
                    outFound = true;
                    return enbRxObs.outcomes[i].combinedSinrDb;
                }
            }
            return -999.0;
        };

        bool found4d = false;
        bool found4e = false;
        const double sinr4dDb = findUlF1SinrDb(rxTraceBefore4d, rxTraceAfter4d, found4d);
        const double sinr4eDb = findUlF1SinrDb(rxTraceAfter4d, rxTraceAfter4e, found4e);

        NS_TEST_ASSERT_MSG_NE(ueRnti, 0u, "eNB must assign a temporary C-RNTI in initial RAR");
        NS_TEST_ASSERT_MSG_EQ(grant1.harqProcessId, 0u, "Grant #1 must use HARQ process 0");
        NS_TEST_ASSERT_MSG_EQ(grant1.ndi, true, "Grant #1 must toggle initial NDI to true");
        NS_TEST_ASSERT_MSG_EQ(grant2.harqProcessId, 1u, "Grant #2 must use HARQ process 1");
        NS_TEST_ASSERT_MSG_EQ(grant2.ndi, true, "Grant #2 must toggle HARQ 1 NDI to true");
        NS_TEST_ASSERT_MSG_EQ(grant3.harqProcessId, 0u, "Grant #3 must reuse HARQ process 0");
        NS_TEST_ASSERT_MSG_EQ(grant3.ndi, false, "Grant #3 must toggle HARQ 0 NDI to false");
        NS_TEST_ASSERT_MSG_EQ(grantSeg0.harqProcessId, 1u, "Step 5 seg 0 grant must use HARQ 1");
        NS_TEST_ASSERT_MSG_EQ(grantSeg0.ndi, false, "Step 5 seg 0 grant must toggle HARQ 1 NDI");
        NS_TEST_ASSERT_MSG_EQ(grantSeg1.harqProcessId, 0u, "Step 5 seg 1 grant must use HARQ 0");
        NS_TEST_ASSERT_MSG_EQ(grantSeg1.ndi, true, "Step 5 seg 1 grant must toggle HARQ 0 NDI");

        // Step 1-3 checks
        NS_TEST_EXPECT_MSG_EQ(rxAfter1, 1u, "Step 1 initial UL TB must deliver SDU 1 once");
        NS_TEST_EXPECT_MSG_EQ(bytesAfter1, 40u, "Step 1 delivered bytes must equal 40");
        NS_TEST_EXPECT_MSG_EQ(statsAfter1.ackCount, 1u, "Step 1 must ACK UL HARQ 0");
        NS_TEST_EXPECT_MSG_EQ(grantsAfter1, 1u, "Step 1 with BS=0 must not trigger extra UL grant");
        NS_TEST_EXPECT_MSG_EQ(
            rxAfter2,
            1u,
            "Step 2 untoggled-NDI UL duplicate must not re-deliver MAC PDU to upper layer");
        NS_TEST_EXPECT_MSG_EQ(bytesAfter2, 40u, "Step 2 delivered UL bytes must remain 40");
        NS_TEST_EXPECT_MSG_EQ(
            grantsAfter2,
            1u,
            "Step 2 untoggled-NDI UL duplicate must not re-apply stale BSR=60");
        NS_TEST_EXPECT_MSG_EQ(
            rxAfter3,
            1u,
            "Step 3 untoggled UL retx after failed attempt must still suppress duplicate delivery");
        NS_TEST_EXPECT_MSG_EQ(bytesAfter3, 40u, "Step 3 delivered UL bytes must remain 40");
        NS_TEST_EXPECT_MSG_EQ(statsAfter3.nackCount,
                              0u,
                              "Step 3 failed untoggled UL retx must not trigger NACK");
        NS_TEST_EXPECT_MSG_EQ(statsAfter3.retxCount,
                              0u,
                              "Step 3 failed untoggled UL retx must not trigger retx");
        NS_TEST_EXPECT_MSG_EQ(grantsAfter3, 1u, "Step 3 must not schedule any spurious UL grant");

        // Step 4 checks (parallel HARQ 1 + toggled HARQ 0)
        NS_TEST_EXPECT_MSG_EQ(rxAfter4b, 2u, "Step 4b parallel HARQ 1 must deliver SDU 2 once");
        NS_TEST_EXPECT_MSG_EQ(bytesAfter4b, 72u, "Step 4b total UL bytes must equal 72");
        NS_TEST_EXPECT_MSG_EQ(statsAfter4b.nackCount,
                              1u,
                              "Step 4a failing parallel HARQ 1 must trigger real NACK");
        NS_TEST_EXPECT_MSG_EQ(statsAfter4b.ackCount, 2u, "Step 4b must ACK HARQ 1");
        NS_TEST_EXPECT_MSG_EQ(rxAfter4c,
                              2u,
                              "Step 4c untoggled HARQ 1 duplicate must be suppressed");

        NS_TEST_EXPECT_MSG_EQ(found4d, true, "Step 4d toggled-NDI UL TB must be traced");
        NS_TEST_EXPECT_MSG_EQ(found4e, true, "Step 4e toggled-NDI UL retx must be traced");
        if (found4d && found4e)
        {
            NS_TEST_EXPECT_MSG_EQ_TOL(
                sinr4dDb,
                -12.0,
                0.05,
                "Step 4d toggled-NDI UL TB must start at exact -12.0 dB (unpolluted by Step 3)");
            NS_TEST_EXPECT_MSG_EQ_TOL(
                sinr4eDb,
                NbIotSpec::LinearToDb(2.0 * singleRepSeedLin),
                0.05,
                "Step 4e UL retx must achieve exact +3.01 dB Chase combining");
        }
        NS_TEST_EXPECT_MSG_EQ(rxAfter4f, 3u, "Step 4f toggled HARQ 0 must deliver SDU 3 once");
        NS_TEST_EXPECT_MSG_EQ(bytesAfter4f, 100u, "Step 4f total UL bytes must equal 100");
        NS_TEST_EXPECT_MSG_EQ(statsAfter4f.nackCount,
                              3u,
                              "Steps 4d and 4e must trigger 2 real NACKs on toggled HARQ 0");
        NS_TEST_EXPECT_MSG_EQ(statsAfter4f.ackCount, 3u, "Step 4f must ACK HARQ 0");
        NS_TEST_EXPECT_MSG_EQ(rxAfter4g,
                              3u,
                              "Step 4g untoggled HARQ 0 duplicate must be suppressed");

        // Step 5 checks (multi-segment UL SDU)
        NS_TEST_EXPECT_MSG_EQ(rxAfter5a, 3u, "Step 5a seg 0 alone must not complete SDU 4");
        NS_TEST_EXPECT_MSG_EQ(rxAfter5b, 4u, "Step 5b seg 1 must reassemble SDU 4 once");
        NS_TEST_EXPECT_MSG_EQ(bytesAfter5b, 130u, "Step 5b total UL bytes must equal 130");
        NS_TEST_EXPECT_MSG_EQ(
            rxAfter5d,
            4u,
            "Step 5c/5d untoggled retx of both UL segments must not re-deliver SDU 4");
        NS_TEST_EXPECT_MSG_EQ(bytesAfter5d, 130u, "Step 5d total UL bytes must remain 130");

        // Step 6 checks (UeInactivityTimer -> ulHarq->Reset())
        NS_TEST_ASSERT_MSG_GT(raCountAfter6,
                              raCountBefore6,
                              "Step 6 reconnect Msg3 must complete after inactivity timeout");
        NS_TEST_EXPECT_MSG_EQ(
            rxAfter6a,
            5u,
            "Step 6a post-Reset UL TB with same (HARQ 0, NDI=true) must deliver SDU 5 once");
        NS_TEST_EXPECT_MSG_EQ(bytesAfter6a, 150u, "Step 6a total UL bytes must equal 150");
        NS_TEST_EXPECT_MSG_EQ(
            ulRx.rxPackets,
            5u,
            "Step 6b untoggled duplicate after Reset must again be suppressed");
        NS_TEST_EXPECT_MSG_EQ(ulRx.rxBytes, 150u, "Final UL bytes must remain 150");
    }

    /**
     * @brief Verify NTN Transparent mode (feederDelay > 100 ms) delivers the first UL TB cleanly
     * despite PHY UpdateUlHarqSinr running feederDelay before DeliverNpuschF1ToMac, while still
     * suppressing subsequent untoggled-NDI duplicates and protecting soft-combining state.
     */
    void VerifyNtnTransparentUlDeliveryAndDeduplication()
    {
        DlGrantListObserver dlObs;
        UlSduRxObserver ulRx;
        SimulatorCleanupGuard cleanup;

        constexpr uint64_t ueImsi = 1;
        constexpr double dlFreqHz = 2170.0e6;
        constexpr double ulFreqHz = 1980.0e6;
        constexpr double enbNfDb = 5.0;
        constexpr double ueTxDbm = 23.0;
        const double ulNoiseDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + enbNfDb +
                                  10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double highSnrLossDb = ueTxDbm - (ulNoiseDbm + 20.0);
        constexpr double deepFadeTxDbm = ueTxDbm - 45.0; // -25.0 dB UL SINR

        auto satNode = CreateObject<Node>();
        auto gwNode = CreateObject<Node>();
        auto ueNode = CreateObject<Node>();
        NbIotHelper::InstallGeoSatelliteMobility(satNode, 128.0, 35786.0);
        NbIotHelper::InstallGroundGeocentricMobility(gwNode, 37.5, 127.0, 0.0);
        NbIotHelper::InstallGroundGeocentricMobility(ueNode, 35.1, 129.0, 0.0);

        auto satMob = satNode->GetObject<MobilityModel>();
        auto gwMob = gwNode->GetObject<MobilityModel>();
        auto ueMob = ueNode->GetObject<MobilityModel>();

        auto ntnModel = CreateObject<NbIotNtnModel>();
        ntnModel->SetPayloadMode(NbIotNtnPayloadMode::NTN_TRANSPARENT);
        ntnModel->SetOrbitType(NbIotNtnOrbitType::GEO);
        ntnModel->SetSatelliteMobility(satMob);
        ntnModel->SetGatewayMobility(gwMob);
        ntnModel->SetCarrierFrequencyHz(ulFreqHz);
        ntnModel->SetGnssPreCompensationEnabled(true);
        ntnModel->AssignStreams(940);

        const Time feederDelay = ntnModel->ComputeFeederOneWayDelay();

        auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
        auto ulChannel = CreateObject<MultiModelSpectrumChannel>();
        auto delayModel = CreateObject<ConstantSpeedPropagationDelayModel>();
        auto dlLoss = CreateObject<MatrixPropagationLossModel>();
        auto ulLoss = CreateObject<MatrixPropagationLossModel>();
        dlLoss->SetDefaultLoss(100.0);
        ulLoss->SetDefaultLoss(highSnrLossDb);
        dlChannel->SetPropagationDelayModel(delayModel);
        dlChannel->AddPropagationLossModel(dlLoss);
        ulChannel->SetPropagationDelayModel(delayModel);
        ulChannel->AddPropagationLossModel(ulLoss);

        auto enbPhy = CreateObject<NbIotEnbPhy>();
        enbPhy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
        enbPhy->SetCellId(1);
        enbPhy->SetDlCenterFrequencyHz(dlFreqHz);
        enbPhy->SetUlCenterFrequencyHz(ulFreqHz);
        enbPhy->SetNoiseFigureDb(enbNfDb);
        enbPhy->SetMobility(gwMob);
        enbPhy->SetNtnModel(ntnModel);
        enbPhy->SetTxChannel(dlChannel);
        enbPhy->SetChannel(ulChannel);
        enbPhy->GetErrorModel()->AssignStreams(941);

        auto enbMac = CreateObject<NbIotEnbMac>();
        enbMac->SetNumHarqProcesses(2);
        enbMac->SetMaxHarqRetx(3);
        enbMac->SetPhy(enbPhy);
        enbMac->SetUlSduRxCallback(MakeCallback(&UlSduRxObserver::HandleUlSdu, &ulRx));

        auto uePhy = CreateObject<NbIotUePhy>();
        uePhy->SetCellId(1);
        uePhy->SetImsi(ueImsi);
        uePhy->SetRaRnti(1);
        uePhy->SetDlCenterFrequencyHz(dlFreqHz);
        uePhy->SetUlCenterFrequencyHz(ulFreqHz);
        uePhy->SetTxPowerDbm(ueTxDbm);
        uePhy->SetMobility(ueMob);
        uePhy->SetNtnModel(ntnModel);
        uePhy->SetTxChannel(ulChannel);
        uePhy->SetChannel(dlChannel);

        cleanup.Track(enbMac);
        cleanup.Track(enbPhy);
        cleanup.Track(uePhy);
        cleanup.Track(ntnModel);
        cleanup.Track(dlChannel);
        cleanup.Track(ulChannel);

        dlChannel->TraceConnectWithoutContext("TxSigParams",
                                              MakeCallback(&DlGrantListObserver::OnDlTx, &dlObs));

        enbPhy->StartOperation();
        uePhy->StartOperation();

        uint16_t ueRnti = 0;
        bool scheduledAttempts = false;
        uint32_t rxAfterAttempt1 = 99;
        uint32_t bytesAfterAttempt1 = 99;
        NbIotHarqStats statsAfterAttempt1{};
        uint32_t rxAfterAttempt2 = 99;
        uint32_t rxAfterAttempt4 = 99;
        NbIotHarqStats statsAfterAttempt4{};

        dlObs.onDciN0 = [&](size_t count, const NbIotDci& grant) {
            if (count != 1u || scheduledAttempts)
            {
                return;
            }
            scheduledAttempts = true;

            // Attempt 1 (+150 ms): Initial UL TB must deliver once after ~124 ms feeder delay.
            Simulator::Schedule(MilliSeconds(150), [&, grant]() {
                ulLoss->SetDefaultLoss(highSnrLossDb);
                NbIotDci dci = grant;
                dci.isMsg3 = false;
                uePhy->SendNpuschF1(dci,
                                    MakeTestDataSegmentPdu(ueRnti, ueImsi, 1, 0, true, 40, true, 0));
            });
            Simulator::Schedule(MilliSeconds(500), [&]() {
                rxAfterAttempt1 = ulRx.rxPackets;
                bytesAfterAttempt1 = ulRx.rxBytes;
                statsAfterAttempt1 = enbMac->GetAggregateUlHarqStats();
            });

            // Attempt 2 (+550 ms): Untoggled-NDI duplicate at +20 dB must be suppressed.
            Simulator::Schedule(MilliSeconds(550), [&, grant]() {
                ulLoss->SetDefaultLoss(highSnrLossDb);
                NbIotDci dci = grant;
                dci.isMsg3 = false;
                uePhy->SendNpuschF1(dci,
                                    MakeTestDataSegmentPdu(ueRnti, ueImsi, 1, 0, true, 40, true, 0));
            });
            Simulator::Schedule(MilliSeconds(900), [&]() { rxAfterAttempt2 = ulRx.rxPackets; });

            // Attempt 3 (+950 ms): Failed untoggled-NDI attempt at -25 dB must not erase decoded
            // state or trigger NACK; Attempt 4 (+1050 ms) at +20 dB must still be suppressed.
            Simulator::Schedule(MilliSeconds(950), [&, grant]() {
                uePhy->SetTxPowerDbm(deepFadeTxDbm);
                NbIotDci dci = grant;
                dci.isMsg3 = false;
                uePhy->SendNpuschF1(dci,
                                    MakeTestDataSegmentPdu(ueRnti, ueImsi, 1, 0, true, 40, true, 0));
                uePhy->SetTxPowerDbm(ueTxDbm);
            });
            Simulator::Schedule(MilliSeconds(1050), [&, grant]() {
                NbIotDci dci = grant;
                dci.isMsg3 = false;
                uePhy->SendNpuschF1(dci,
                                    MakeTestDataSegmentPdu(ueRnti, ueImsi, 1, 0, true, 40, true, 0));
            });
            Simulator::Schedule(MilliSeconds(1450), [&]() {
                rxAfterAttempt4 = ulRx.rxPackets;
                statsAfterAttempt4 = enbMac->GetAggregateUlHarqStats();
            });
        };

        // Initial GEO Transparent RA (NPRACH at 10 ms, Msg3 at 600 ms -> Grant #1 around 980 ms).
        Simulator::Schedule(MilliSeconds(10), [&]() {
            uePhy->SendNprachPreamble(0,
                                      NbIotCoverageLevel::CE0,
                                      NbIotNprachFormat::NPRACH_FORMAT_0,
                                      1,
                                      1);
        });
        Simulator::Schedule(MilliSeconds(600), [&]() {
            ueRnti = dlObs.lastRarAssignedRnti;
            uePhy->SetRnti(ueRnti);

            NbIotMacHeader hdr;
            hdr.SetPduType(NbIotMacPduType::MSG3_RRC_REQ);
            hdr.SetRnti(ueRnti);
            hdr.SetImsi(ueImsi);
            hdr.SetCeLevel(NbIotCoverageLevel::CE0);
            hdr.SetBsrBytes(60);
            hdr.SetHasBsr(true);
            Ptr<Packet> pkt = Create<Packet>(0);
            pkt->AddHeader(hdr);

            NbIotDci msg3Dci;
            msg3Dci.format = NbIotDciFormat::DCI_N0;
            msg3Dci.rnti = ueRnti;
            msg3Dci.mcs = 0;
            msg3Dci.resourceIndex = 3;
            msg3Dci.numTones = 12;
            msg3Dci.scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
            msg3Dci.repetitions = 1;
            msg3Dci.harqProcessId = 0;
            msg3Dci.ndi = false;
            msg3Dci.isMsg3 = true;
            msg3Dci.tbsBits = NbIotSpec::GetUlTbsBits(msg3Dci.mcs, msg3Dci.resourceIndex);
            uePhy->SendNpuschF1(msg3Dci, pkt);
        });

        Simulator::Stop(Seconds(3.0));
        Simulator::Run();
        dlObs.onDciN0 = nullptr;

        NS_TEST_ASSERT_MSG_GT(feederDelay,
                              MilliSeconds(100),
                              "GEO NTN Transparent feeder one-way delay must exceed 100 ms");
        NS_TEST_ASSERT_MSG_NE(ueRnti, 0u, "GEO NTN eNB must assign temporary C-RNTI in RAR");
        NS_TEST_ASSERT_MSG_EQ(scheduledAttempts,
                              true,
                              "GEO NTN eNB must schedule initial UL data grant");

        NS_TEST_EXPECT_MSG_EQ(
            rxAfterAttempt1,
            1u,
            "GEO NTN Transparent Attempt 1 must deliver UL SDU once across feeder delay");
        NS_TEST_EXPECT_MSG_EQ(bytesAfterAttempt1,
                              40u,
                              "GEO NTN Transparent Attempt 1 byte count must equal 40");
        NS_TEST_EXPECT_MSG_EQ(statsAfterAttempt1.ackCount,
                              1u,
                              "GEO NTN Transparent Attempt 1 must ACK UL HARQ 0");
        NS_TEST_EXPECT_MSG_EQ(
            rxAfterAttempt2,
            1u,
            "GEO NTN Transparent untoggled-NDI duplicate must not re-deliver UL SDU");
        NS_TEST_EXPECT_MSG_EQ(
            rxAfterAttempt4,
            1u,
            "GEO NTN Transparent untoggled retx after failed attempt must still suppress duplicate");
        NS_TEST_EXPECT_MSG_EQ(statsAfterAttempt4.nackCount,
                              0u,
                              "GEO NTN Transparent failed untoggled retx must not NACK");
        NS_TEST_EXPECT_MSG_EQ(statsAfterAttempt4.retxCount,
                              0u,
                              "GEO NTN Transparent failed untoggled retx must not trigger retx");
    }

    void DoRun() override
    {
        VerifyHarqManagerRxNdiState();
        VerifyDlUntoggledNdiSuppressesDuplicatesAndNackAfterSuccess();
        VerifyE2eDlLostAckRecovery(false);
        VerifyE2eDlLostAckRecovery(true);
        VerifyTerrestrialUlUntoggledNdi();
        VerifyNtnTransparentUlDeliveryAndDeduplication();
    }
};

/**
 * @ingroup nb-iot-tests
 * @brief Verify Rel-17 NTN feedback-disabled UL bursts are excluded from eNB PHY HARQ Chase
 * combining and eNB MAC untoggled-NDI duplicate suppression (3GPP TS 36.321 Sec. 5.4.2.2,
 * TS 36.331 / TR 36.763 Sec. 6.2.2).
 */
class NbIotFeedbackDisabledUlHarqExclusionTestCase : public TestCase
{
  public:
    NbIotFeedbackDisabledUlHarqExclusionTestCase()
        : TestCase("NB-IoT feedback-disabled UL exclusion from eNB HARQ Chase combining and "
                   "untoggled-NDI duplicate suppression")
    {
    }

  private:
    /**
     * @brief Counting UL HARQ adapter verifying NbIotEnbPhy skips HARQ callbacks for
     * feedback-disabled UL bursts.
     */
    struct CountingUlHarqAdapter
    {
        Ptr<NbIotHarqManager> harq;  ///< Backing HARQ manager
        uint32_t getPriorCalls{0};   ///< Number of GetPriorSinr calls
        uint32_t updateSinrCalls{0}; ///< Number of UpdateSinr calls

        /**
         * @brief Forward prior UL HARQ SINR lookup and count invocations.
         *
         * @param rnti UE C-RNTI.
         * @param harqId HARQ process ID.
         * @param ndi NDI bit.
         * @return Stored prior linear SINR.
         */
        double GetPriorSinr(uint16_t /* rnti */, uint8_t harqId, bool ndi)
        {
            getPriorCalls++;
            return harq ? harq->GetRxPriorSinrLinear(harqId, ndi) : 0.0;
        }

        /**
         * @brief Forward UL HARQ soft-buffer update and count invocations.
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
            updateSinrCalls++;
            if (harq)
            {
                harq->UpdateRxCombiningState(harqId, ndi, combinedSinrLin, success);
            }
        }
    };

    /**
     * @brief Verify standalone NbIotEnbPhy excludes feedback-disabled UL bursts
     * (dci.harqFeedbackDisabled=true) from Chase combining and HARQ soft-buffer callbacks.
     */
    void VerifyEnbPhyExcludesFeedbackDisabledUlNoCombining()
    {
        PhyRxObserver rxObs;
        CountingUlHarqAdapter harqAdapter;
        bool txOk[4] = {false, false, false, false};

        constexpr double targetSinrDb = -3.0;
        constexpr uint16_t ueRnti = 1001;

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

        NbIotDci fbDisabledH0True;
        fbDisabledH0True.format = NbIotDciFormat::DCI_N0;
        fbDisabledH0True.rnti = ueRnti;
        fbDisabledH0True.mcs = 13;
        fbDisabledH0True.resourceIndex = 0;
        fbDisabledH0True.numTones = 12;
        fbDisabledH0True.scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
        fbDisabledH0True.repetitions = 1;
        fbDisabledH0True.harqProcessId = 0;
        fbDisabledH0True.ndi = true;
        fbDisabledH0True.isMsg3 = false;
        fbDisabledH0True.harqFeedbackDisabled = true;
        fbDisabledH0True.tbsBits =
            NbIotSpec::GetUlTbsBits(fbDisabledH0True.mcs, fbDisabledH0True.resourceIndex);

        NbIotDci fbDisabledH1False = fbDisabledH0True;
        fbDisabledH1False.harqProcessId = 1;
        fbDisabledH1False.ndi = false;

        Ptr<Packet> pdu = MakeTestDataSegmentPdu(ueRnti, 1, 1, 0, true, 4, false, 0);

        SimulatorCleanupGuard cleanup;
        cleanup.Track(enbPhy);
        cleanup.Track(uePhy);
        cleanup.Track(ulHarq);
        cleanup.Track(ulChannel);

        enbMob->SetPosition(Vector(0.0, 0.0, 0.0));
        ueMob->SetPosition(Vector(300.0, 0.0, 0.0));

        // Calibrate exact -3.0 dB single-repetition UL SINR over 12 tones (MCS 13 R=1 fails).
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
        enbPhy->GetErrorModel()->AssignStreams(950);

        // Keep ulHarq feedbackDisabled=false to verify NbIotEnbPhy::EndRx itself checks
        // !p->dci.harqFeedbackDisabled before invoking UL HARQ Chase-combining callbacks.
        ulHarq->SetNumProcesses(2);
        harqAdapter.harq = ulHarq;
        enbPhy->SetGetUlHarqPriorSinrCallback(
            MakeCallback(&CountingUlHarqAdapter::GetPriorSinr, &harqAdapter));
        enbPhy->SetUpdateUlHarqSinrCallback(
            MakeCallback(&CountingUlHarqAdapter::UpdateSinr, &harqAdapter));
        enbPhy->TraceConnectWithoutContext("RxTrace", MakeCallback(&PhyRxObserver::OnRx, &rxObs));
        enbPhy->StartOperation();

        uePhy->SetCellId(1);
        uePhy->SetImsi(1);
        uePhy->SetRnti(ueRnti);
        uePhy->SetMobility(ueMob);
        uePhy->SetTxChannel(ulChannel);

        Simulator::Schedule(MilliSeconds(10),
                            [&]() { txOk[0] = uePhy->SendNpuschF1(fbDisabledH0True, pdu->Copy()); });
        Simulator::Schedule(MilliSeconds(40),
                            [&]() { txOk[1] = uePhy->SendNpuschF1(fbDisabledH0True, pdu->Copy()); });
        Simulator::Schedule(MilliSeconds(70), [&]() {
            txOk[2] = uePhy->SendNpuschF1(fbDisabledH1False, pdu->Copy());
        });
        Simulator::Schedule(MilliSeconds(100), [&]() {
            txOk[3] = uePhy->SendNpuschF1(fbDisabledH1False, pdu->Copy());
        });

        Simulator::Stop(MilliSeconds(140));
        Simulator::Run();

        const double priorH0 = ulHarq->GetRxPriorSinrLinear(0, true);
        const double priorH1 = ulHarq->GetRxPriorSinrLinear(1, false);

        for (size_t i = 0; i < 4u; ++i)
        {
            NS_TEST_ASSERT_MSG_EQ(txOk[i],
                                  true,
                                  "Feedback-disabled UL burst " << i << " must transmit");
        }
        NS_TEST_ASSERT_MSG_EQ(rxObs.outcomes.size(),
                              4u,
                              "eNB PHY must observe all 4 feedback-disabled UL bursts");
        for (size_t i = 0; i < 4u; ++i)
        {
            NS_TEST_EXPECT_MSG_EQ(rxObs.outcomes[i].success,
                                  false,
                                  "MCS 13 R=1 at -3 dB must fail deterministically at burst " << i);
            NS_TEST_EXPECT_MSG_EQ_TOL(
                rxObs.outcomes[i].combinedSinrDb,
                targetSinrDb,
                0.05,
                "Feedback-disabled UL burst " << i
                                              << " must not Chase-combine with prior failed TB "
                                                 "(no +3.01 dB phantom SINR)");
        }
        NS_TEST_EXPECT_MSG_EQ(harqAdapter.getPriorCalls,
                              0u,
                              "NbIotEnbPhy must not query UL HARQ prior SINR for feedback-disabled "
                              "UL bursts");
        NS_TEST_EXPECT_MSG_EQ(harqAdapter.updateSinrCalls,
                              0u,
                              "NbIotEnbPhy must not update UL HARQ soft buffer for "
                              "feedback-disabled UL bursts");
        NS_TEST_EXPECT_MSG_EQ_TOL(priorH0,
                                  0.0,
                                  1e-9,
                                  "UL HARQ 0 soft buffer must remain empty after failed "
                                  "feedback-disabled bursts");
        NS_TEST_EXPECT_MSG_EQ_TOL(priorH1,
                                  0.0,
                                  1e-9,
                                  "UL HARQ 1 soft buffer must remain empty after failed "
                                  "feedback-disabled bursts");
    }

    /**
     * @brief Verify intervening feedback-disabled UL bursts neither consume nor wipe an active
     * feedback-enabled UL HARQ 0 soft buffer at NbIotEnbPhy.
     *
     * @param dataNdi NDI bit of the active feedback-enabled UL data HARQ 0 TB.
     */
    void VerifyEnbPhyFeedbackDisabledIsolationFromActiveSoftBuffer(bool dataNdi)
    {
        PhyRxObserver rxObs;
        CountingUlHarqAdapter harqAdapter;
        bool txOk[4] = {false, false, false, false};

        constexpr double targetSinrDb = -3.0;
        constexpr uint16_t ueRnti = 1001;
        const double singleRepSinrLin = NbIotSpec::DbToLinear(targetSinrDb);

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

        NbIotDci fbEnabledDci;
        fbEnabledDci.format = NbIotDciFormat::DCI_N0;
        fbEnabledDci.rnti = ueRnti;
        fbEnabledDci.mcs = 13;
        fbEnabledDci.resourceIndex = 0;
        fbEnabledDci.numTones = 12;
        fbEnabledDci.scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
        fbEnabledDci.repetitions = 1;
        fbEnabledDci.harqProcessId = 0;
        fbEnabledDci.ndi = dataNdi;
        fbEnabledDci.isMsg3 = false;
        fbEnabledDci.harqFeedbackDisabled = false;
        fbEnabledDci.tbsBits = NbIotSpec::GetUlTbsBits(fbEnabledDci.mcs, fbEnabledDci.resourceIndex);

        NbIotDci fbDisabledSameNdiFail = fbEnabledDci;
        fbDisabledSameNdiFail.harqFeedbackDisabled = true;

        NbIotDci fbDisabledOppNdiSucc = fbEnabledDci;
        fbDisabledOppNdiSucc.harqFeedbackDisabled = true;
        fbDisabledOppNdiSucc.ndi = !dataNdi;
        fbDisabledOppNdiSucc.mcs = 0;
        fbDisabledOppNdiSucc.resourceIndex = 3;
        fbDisabledOppNdiSucc.repetitions = 4;
        fbDisabledOppNdiSucc.tbsBits =
            NbIotSpec::GetUlTbsBits(fbDisabledOppNdiSucc.mcs, fbDisabledOppNdiSucc.resourceIndex);

        Ptr<Packet> pdu = MakeTestDataSegmentPdu(ueRnti, 1, 1, 0, true, 4, false, 0);

        SimulatorCleanupGuard cleanup;
        cleanup.Track(enbPhy);
        cleanup.Track(uePhy);
        cleanup.Track(ulHarq);
        cleanup.Track(ulChannel);

        enbMob->SetPosition(Vector(0.0, 0.0, 0.0));
        ueMob->SetPosition(Vector(300.0, 0.0, 0.0));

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
        enbPhy->GetErrorModel()->AssignStreams(951);

        ulHarq->SetNumProcesses(2);
        harqAdapter.harq = ulHarq;
        enbPhy->SetGetUlHarqPriorSinrCallback(
            MakeCallback(&CountingUlHarqAdapter::GetPriorSinr, &harqAdapter));
        enbPhy->SetUpdateUlHarqSinrCallback(
            MakeCallback(&CountingUlHarqAdapter::UpdateSinr, &harqAdapter));
        enbPhy->TraceConnectWithoutContext("RxTrace", MakeCallback(&PhyRxObserver::OnRx, &rxObs));
        enbPhy->StartOperation();

        uePhy->SetCellId(1);
        uePhy->SetImsi(1);
        uePhy->SetRnti(ueRnti);
        uePhy->SetMobility(ueMob);
        uePhy->SetTxChannel(ulChannel);

        Simulator::Schedule(MilliSeconds(10),
                            [&]() { txOk[0] = uePhy->SendNpuschF1(fbEnabledDci, pdu->Copy()); });
        Simulator::Schedule(MilliSeconds(40), [&]() {
            txOk[1] = uePhy->SendNpuschF1(fbDisabledSameNdiFail, pdu->Copy());
        });
        Simulator::Schedule(MilliSeconds(70), [&]() {
            txOk[2] = uePhy->SendNpuschF1(fbDisabledOppNdiSucc, pdu->Copy());
        });
        Simulator::Schedule(MilliSeconds(110),
                            [&]() { txOk[3] = uePhy->SendNpuschF1(fbEnabledDci, pdu->Copy()); });

        Simulator::Stop(MilliSeconds(150));
        Simulator::Run();

        const double priorAfterRetx = ulHarq->GetRxPriorSinrLinear(0, dataNdi);
        const double expectedOppSuccSinrDb =
            NbIotSpec::LinearToDb(singleRepSinrLin * std::pow(4.0, 0.90));
        const double expectedRetxSinrDb = NbIotSpec::LinearToDb(2.0 * singleRepSinrLin);

        for (size_t i = 0; i < 4u; ++i)
        {
            NS_TEST_ASSERT_MSG_EQ(txOk[i], true, "Isolation burst " << i << " must transmit");
        }
        NS_TEST_ASSERT_MSG_EQ(rxObs.outcomes.size(),
                              4u,
                              "eNB PHY must observe all 4 isolation bursts");
        NS_TEST_EXPECT_MSG_EQ(rxObs.outcomes[0].success,
                              false,
                              "Feedback-enabled attempt 1 must fail to seed soft buffer");
        NS_TEST_EXPECT_MSG_EQ_TOL(rxObs.outcomes[0].combinedSinrDb,
                                  targetSinrDb,
                                  0.05,
                                  "Feedback-enabled attempt 1 must match -3.0 dB");
        NS_TEST_EXPECT_MSG_EQ(rxObs.outcomes[1].success,
                              false,
                              "Intervening feedback-disabled same-NDI burst must fail");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            rxObs.outcomes[1].combinedSinrDb,
            targetSinrDb,
            0.05,
            "Intervening feedback-disabled same-NDI burst must not combine with active soft "
            "buffer");
        NS_TEST_EXPECT_MSG_EQ(rxObs.outcomes[2].success,
                              true,
                              "Intervening feedback-disabled opposite-NDI MCS 0 R=4 must succeed");
        NS_TEST_EXPECT_MSG_EQ_TOL(rxObs.outcomes[2].combinedSinrDb,
                                  expectedOppSuccSinrDb,
                                  0.05,
                                  "Intervening feedback-disabled opposite-NDI burst must match "
                                  "repetition-only SINR");
        NS_TEST_EXPECT_MSG_EQ_TOL(
            rxObs.outcomes[3].combinedSinrDb,
            expectedRetxSinrDb,
            0.05,
            "Feedback-enabled retx must retain full +3.01 dB Chase combining after intervening "
            "feedback-disabled bursts");
        NS_TEST_EXPECT_MSG_EQ(harqAdapter.getPriorCalls,
                              2u,
                              "Only the 2 feedback-enabled bursts must query UL HARQ prior SINR");
        NS_TEST_EXPECT_MSG_EQ(harqAdapter.updateSinrCalls,
                              2u,
                              "Only the 2 feedback-enabled bursts must update UL HARQ soft buffer");
        NS_TEST_EXPECT_MSG_EQ_TOL(priorAfterRetx,
                                  2.0 * singleRepSinrLin,
                                  1e-3,
                                  "Active feedback-enabled UL HARQ 0 soft buffer must accumulate "
                                  "2x single-rep SINR");
    }

    /**
     * @brief Verify integrated NbIotEnbPhy + NbIotEnbMac with HarqFeedbackDisabled=true delivers
     * brand-new same-NDI DATA_SEGMENT, piggybacked BSR, standalone BSR, and multi-segment SAR
     * SDUs after a missed DCI_N0 NDI wraparound, does not Chase-combine unrelated failing UL TBs,
     * and does not mutate MAC RX delivery state across any of the 4 HandleNpuschF1Rx paths
     * (failed, undersized, BSR, DATA_SEGMENT).
     */
    void VerifyEnbMacAndPhyFeedbackDisabledUlMissedDciWraparound()
    {
        DlGrantListObserver dlObs;
        UlSduRxObserver ulRx;
        PhyRxObserver enbRxObs;

        constexpr uint64_t ueImsi = 1;
        constexpr double enbNfDb = 5.0;
        constexpr double ueTxDbm = 23.0;
        const double ulNoiseDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + enbNfDb +
                                  10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double highSnrLossDb = ueTxDbm - (ulNoiseDbm + 20.0);
        constexpr double highSnrTxDbm = ueTxDbm;
        constexpr double seedFailTxDbm = ueTxDbm - 32.0; // -12.0 dB UL SINR

        uint16_t ueRnti = 0;
        NbIotDci grant1{};
        NbIotDci grant2{};
        NbIotDci grant3{};
        NbIotDci grant4{};
        NbIotDci grant5{};
        uint32_t rxAfter1 = 99;
        uint32_t bytesAfter1 = 99;
        size_t grantsAfter1 = 99;
        uint32_t rxAfter2a = 99;
        uint32_t bytesAfter2a = 99;
        size_t grantsAfter2a = 99;
        uint32_t rxAfter2b = 99;
        uint32_t bytesAfter2b = 99;
        size_t grantsAfter2b = 99;
        uint32_t rxAfter3Prep = 99;
        size_t grantsBeforeStandaloneBsr = 99;
        size_t grantsAfterStandaloneBsr = 99;
        uint32_t rxAfterSeg0 = 99;
        uint32_t rxAfterSeg1 = 99;
        uint32_t bytesAfterSeg1 = 99;
        size_t rxTraceBefore5a = 0;
        size_t rxTraceAfter5a = 0;
        size_t rxTraceAfter5b = 0;
        NbIotHarqStats statsAfterFbDisabled{};
        uint32_t rxAfter6a = 99;
        uint32_t bytesAfter6a = 99;
        uint32_t rxAfter6b = 99;
        uint32_t rxAfter6c = 99;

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
        dlLoss->SetDefaultLoss(100.0);
        ulLoss->SetDefaultLoss(highSnrLossDb);
        dlChannel->SetPropagationDelayModel(delayModel);
        dlChannel->AddPropagationLossModel(dlLoss);
        ulChannel->SetPropagationDelayModel(delayModel);
        ulChannel->AddPropagationLossModel(ulLoss);

        auto enbPhy = CreateObject<NbIotEnbPhy>();
        enbPhy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
        enbPhy->SetCellId(1);
        enbPhy->SetNoiseFigureDb(enbNfDb);
        enbPhy->SetMobility(enbMob);
        enbPhy->SetTxChannel(dlChannel);
        enbPhy->SetChannel(ulChannel);
        enbPhy->GetErrorModel()->AssignStreams(952);
        enbPhy->TraceConnectWithoutContext("RxTrace", MakeCallback(&PhyRxObserver::OnRx, &enbRxObs));

        auto enbMac = CreateObject<NbIotEnbMac>();
        enbMac->SetNumHarqProcesses(2);
        enbMac->SetMaxHarqRetx(3);
        enbMac->SetHarqFeedbackDisabled(true);
        enbMac->SetAttribute("UeInactivityTimer", TimeValue(Seconds(10.0)));
        enbMac->SetPhy(enbPhy);
        enbMac->SetUlSduRxCallback(MakeCallback(&UlSduRxObserver::HandleUlSdu, &ulRx));

        auto uePhy = CreateObject<NbIotUePhy>();
        uePhy->SetCellId(1);
        uePhy->SetImsi(ueImsi);
        uePhy->SetRaRnti(1);
        uePhy->SetTxPowerDbm(ueTxDbm);
        uePhy->SetMobility(ueMob);
        uePhy->SetTxChannel(ulChannel);
        uePhy->SetChannel(dlChannel);

        auto sendMsg3 = [&](uint16_t rnti, uint32_t bsrBytes) {
            NbIotMacHeader hdr;
            hdr.SetPduType(NbIotMacPduType::MSG3_RRC_REQ);
            hdr.SetRnti(rnti);
            hdr.SetImsi(ueImsi);
            hdr.SetCeLevel(NbIotCoverageLevel::CE0);
            if (bsrBytes > 0)
            {
                hdr.SetBsrBytes(bsrBytes);
                hdr.SetHasBsr(true);
            }
            else
            {
                hdr.SetHasBsr(false);
            }
            Ptr<Packet> pkt = Create<Packet>(0);
            pkt->AddHeader(hdr);

            NbIotDci msg3Dci;
            msg3Dci.format = NbIotDciFormat::DCI_N0;
            msg3Dci.rnti = rnti;
            msg3Dci.mcs = 0;
            msg3Dci.resourceIndex = 3;
            msg3Dci.numTones = 12;
            msg3Dci.scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
            msg3Dci.repetitions = 1;
            msg3Dci.harqProcessId = 0;
            msg3Dci.ndi = false;
            msg3Dci.isMsg3 = true;
            msg3Dci.tbsBits = NbIotSpec::GetUlTbsBits(msg3Dci.mcs, msg3Dci.resourceIndex);
            uePhy->SendNpuschF1(msg3Dci, pkt);
        };

        auto sendUlPdu = [&](const NbIotDci& grant, Ptr<Packet> pdu, double txPowerDbm) {
            NbIotDci dci = grant;
            dci.isMsg3 = false;
            uePhy->SetTxPowerDbm(txPowerDbm);
            uePhy->SendNpuschF1(dci, pdu);
            uePhy->SetTxPowerDbm(highSnrTxDbm);
        };

        SimulatorCleanupGuard cleanup;
        cleanup.Track(enbMac);
        cleanup.Track(enbPhy);
        cleanup.Track(uePhy);
        cleanup.Track(dlChannel);
        cleanup.Track(ulChannel);

        dlChannel->TraceConnectWithoutContext("TxSigParams",
                                              MakeCallback(&DlGrantListObserver::OnDlTx, &dlObs));

        enbPhy->StartOperation();
        uePhy->StartOperation();

        // Step 1 (t=10..90 ms): Initial RA + Grant #1 (HARQ 0, NDI=true, fbDisabled=true).
        Simulator::Schedule(MilliSeconds(10), [&]() {
            uePhy->SendNprachPreamble(0,
                                      NbIotCoverageLevel::CE0,
                                      NbIotNprachFormat::NPRACH_FORMAT_0,
                                      1,
                                      1);
        });
        Simulator::Schedule(MilliSeconds(40), [&]() {
            ueRnti = dlObs.lastRarAssignedRnti;
            uePhy->SetRnti(ueRnti);
            sendMsg3(ueRnti, 60);
        });
        Simulator::Schedule(MilliSeconds(70), [&]() {
            if (!dlObs.dciN0s.empty())
            {
                grant1 = dlObs.dciN0s[0];
                sendUlPdu(grant1,
                          MakeTestDataSegmentPdu(ueRnti, ueImsi, 1, 0, true, 40, true, 0),
                          highSnrTxDbm);
            }
        });
        Simulator::Schedule(MilliSeconds(90), [&]() {
            rxAfter1 = ulRx.rxPackets;
            bytesAfter1 = ulRx.rxBytes;
            grantsAfter1 = dlObs.dciN0s.size();
        });

        // Step 2 (t=240..580 ms): Trigger 4 grants (BSR=250 -> 274 B -> 4 * 80 B grants):
        // Grant #2 (HARQ 1, NDI=true), Grant #3 (HARQ 0, NDI=false, missed!),
        // Grant #4 (HARQ 1, NDI=false, missed!), Grant #5 (HARQ 0, NDI=true, wrapped!).
        Simulator::Schedule(MilliSeconds(240), [&]() { sendMsg3(ueRnti, 250); });
        Simulator::Schedule(MilliSeconds(520), [&]() {
            if (dlObs.dciN0s.size() >= 5u)
            {
                grant2 = dlObs.dciN0s[1];
                grant3 = dlObs.dciN0s[2];
                grant4 = dlObs.dciN0s[3];
                grant5 = dlObs.dciN0s[4];
                sendUlPdu(grant5,
                          MakeTestDataSegmentPdu(ueRnti, ueImsi, 2, 0, true, 32, true, 0),
                          highSnrTxDbm);
            }
        });
        Simulator::Schedule(MilliSeconds(545), [&]() {
            rxAfter2a = ulRx.rxPackets;
            bytesAfter2a = ulRx.rxBytes;
            grantsAfter2a = dlObs.dciN0s.size();
        });
        // 2b: Same-NDI (HARQ 0, NDI=true) brand-new DATA_SEGMENT carrying piggybacked BSR=60
        // must both deliver SDU 3 and unlock Grant #6.
        Simulator::Schedule(MilliSeconds(550), [&]() {
            sendUlPdu(grant5,
                      MakeTestDataSegmentPdu(ueRnti, ueImsi, 3, 0, true, 28, true, 60),
                      highSnrTxDbm);
        });
        Simulator::Schedule(MilliSeconds(580), [&]() {
            rxAfter2b = ulRx.rxPackets;
            bytesAfter2b = ulRx.rxBytes;
            grantsAfter2b = dlObs.dciN0s.size();
        });

        // Step 3 (t=760..820 ms): Drain Grant #6 inFlight bytes, clear reportedBsrBytes to 0 via
        // SDU 4 on Grant #2 (HARQ 1, NDI=true so HARQ 0 state is untouched), then send standalone
        // Short BSR MAC CE on same-NDI (HARQ 0, NDI=true).
        Simulator::Schedule(MilliSeconds(760), [&]() {
            sendUlPdu(grant2,
                      MakeTestDataSegmentPdu(ueRnti, ueImsi, 4, 0, true, 20, true, 0),
                      highSnrTxDbm);
        });
        Simulator::Schedule(MilliSeconds(785), [&]() {
            rxAfter3Prep = ulRx.rxPackets;
            grantsBeforeStandaloneBsr = dlObs.dciN0s.size();

            NbIotMacHeader bsrHdr;
            bsrHdr.SetPduType(NbIotMacPduType::BSR);
            bsrHdr.SetRnti(ueRnti);
            bsrHdr.SetBsrBytes(60);
            Ptr<Packet> bsrPkt = Create<Packet>(0);
            bsrPkt->AddHeader(bsrHdr);
            sendUlPdu(grant5, bsrPkt, highSnrTxDbm);
        });
        Simulator::Schedule(MilliSeconds(820),
                            [&]() { grantsAfterStandaloneBsr = dlObs.dciN0s.size(); });

        // Step 4 (t=830..885 ms): Multi-segment SAR SDU 5 (15 B + 15 B = 30 B) delivered on
        // consecutive same-NDI (HARQ 0, NDI=true, fbDisabled=true) bursts.
        Simulator::Schedule(MilliSeconds(830), [&]() {
            sendUlPdu(grant5,
                      MakeTestDataSegmentPdu(ueRnti, ueImsi, 5, 0, false, 15, true, 0),
                      highSnrTxDbm);
        });
        Simulator::Schedule(MilliSeconds(850), [&]() { rxAfterSeg0 = ulRx.rxPackets; });
        Simulator::Schedule(MilliSeconds(860), [&]() {
            sendUlPdu(grant5,
                      MakeTestDataSegmentPdu(ueRnti, ueImsi, 5, 1, true, 15, true, 0),
                      highSnrTxDbm);
        });
        Simulator::Schedule(MilliSeconds(885), [&]() {
            rxAfterSeg1 = ulRx.rxPackets;
            bytesAfterSeg1 = ulRx.rxBytes;
        });

        // Step 5 (t=899..955 ms): Two unrelated failing feedback-disabled UL TBs on fresh same
        // (HARQ 1, NDI=false) at -12.0 dB must not Chase-combine (+3.01 dB phantom SINR) and
        // leave HARQ 0 state untouched for Step 6.
        Simulator::Schedule(MilliSeconds(899),
                            [&]() { rxTraceBefore5a = enbRxObs.outcomes.size(); });
        Simulator::Schedule(MilliSeconds(900), [&]() {
            sendUlPdu(grant4,
                      MakeTestDataSegmentPdu(ueRnti, ueImsi, 10, 0, true, 20, true, 0),
                      seedFailTxDbm);
        });
        Simulator::Schedule(MilliSeconds(925), [&]() { rxTraceAfter5a = enbRxObs.outcomes.size(); });
        Simulator::Schedule(MilliSeconds(930), [&]() {
            sendUlPdu(grant4,
                      MakeTestDataSegmentPdu(ueRnti, ueImsi, 11, 0, true, 20, true, 0),
                      seedFailTxDbm);
        });
        Simulator::Schedule(MilliSeconds(955), [&]() {
            rxTraceAfter5b = enbRxObs.outcomes.size();
            statsAfterFbDisabled = enbMac->GetAggregateUlHarqStats();
        });

        // Step 6 (t=980..1150 ms): Verify none of the 4 HandleNpuschF1Rx RecordRxMacOutcome sites
        // mutate m_rxDeliveryStates[0] while IsProcessFeedbackDisabled(0) is true.
        // 6a: Re-enable feedback -> brand-new (HARQ 0, NDI=true) SDU 6 must deliver cleanly
        // (proving Steps 1-4 did not record decoded=true while feedback was disabled).
        Simulator::Schedule(MilliSeconds(980), [&]() {
            enbMac->SetHarqFeedbackDisabled(false);
            NbIotDci fbEnabledH0True = grant5;
            fbEnabledH0True.harqFeedbackDisabled = false;
            sendUlPdu(fbEnabledH0True,
                      MakeTestDataSegmentPdu(ueRnti, ueImsi, 6, 0, true, 24, true, 0),
                      highSnrTxDbm);
        });
        Simulator::Schedule(MilliSeconds(1005), [&]() {
            rxAfter6a = ulRx.rxPackets;
            bytesAfter6a = ulRx.rxBytes;
        });

        // 6b: Temporarily disable feedback, inject failed (!success) burst on (HARQ 0, NDI=false),
        // re-enable feedback, and verify untoggled (HARQ 0, NDI=true) duplicate is still suppressed.
        Simulator::Schedule(MilliSeconds(1015), [&]() {
            enbMac->SetHarqFeedbackDisabled(true);
            sendUlPdu(grant3,
                      MakeTestDataSegmentPdu(ueRnti, ueImsi, 12, 0, true, 20, true, 0),
                      seedFailTxDbm);
        });
        Simulator::Schedule(MilliSeconds(1045), [&]() {
            enbMac->SetHarqFeedbackDisabled(false);
            NbIotDci fbEnabledH0True = grant5;
            fbEnabledH0True.harqFeedbackDisabled = false;
            sendUlPdu(fbEnabledH0True,
                      MakeTestDataSegmentPdu(ueRnti, ueImsi, 6, 0, true, 24, true, 0),
                      highSnrTxDbm);
        });
        Simulator::Schedule(MilliSeconds(1070), [&]() { rxAfter6b = ulRx.rxPackets; });

        // 6c: Temporarily disable feedback, inject undersized (1 B < min header) burst on
        // (HARQ 0, NDI=false) at +20 dB, re-enable feedback, and verify untoggled (HARQ 0,
        // NDI=true) duplicate is still suppressed.
        Simulator::Schedule(MilliSeconds(1080), [&]() {
            enbMac->SetHarqFeedbackDisabled(true);
            sendUlPdu(grant3, Create<Packet>(1), highSnrTxDbm);
        });
        Simulator::Schedule(MilliSeconds(1110), [&]() {
            enbMac->SetHarqFeedbackDisabled(false);
            NbIotDci fbEnabledH0True = grant5;
            fbEnabledH0True.harqFeedbackDisabled = false;
            sendUlPdu(fbEnabledH0True,
                      MakeTestDataSegmentPdu(ueRnti, ueImsi, 6, 0, true, 24, true, 0),
                      highSnrTxDbm);
        });
        Simulator::Schedule(MilliSeconds(1140), [&]() { rxAfter6c = ulRx.rxPackets; });

        Simulator::Stop(MilliSeconds(1160));
        Simulator::Run();

        auto findUlF1Outcome =
            [&](size_t startIdx, size_t endIdx, bool& outFound) -> PhyRxOutcome {
            outFound = false;
            for (size_t i = startIdx; i < endIdx && i < enbRxObs.outcomes.size(); ++i)
            {
                if (enbRxObs.outcomes[i].channelType == NbIotChannelType::NPUSCH_F1 &&
                    enbRxObs.outcomes[i].rnti == ueRnti)
                {
                    outFound = true;
                    return enbRxObs.outcomes[i];
                }
            }
            return {0, NbIotChannelType::NPUSCH_F1, -999.0, 1.0, false};
        };

        bool found5a = false;
        bool found5b = false;
        const PhyRxOutcome out5a = findUlF1Outcome(rxTraceBefore5a, rxTraceAfter5a, found5a);
        const PhyRxOutcome out5b = findUlF1Outcome(rxTraceAfter5a, rxTraceAfter5b, found5b);

        NS_TEST_ASSERT_MSG_NE(ueRnti, 0u, "eNB must assign a temporary C-RNTI in initial RAR");
        NS_TEST_ASSERT_MSG_EQ(grant1.harqProcessId, 0u, "Grant #1 must use HARQ process 0");
        NS_TEST_ASSERT_MSG_EQ(grant1.ndi, true, "Grant #1 must toggle initial NDI to true");
        NS_TEST_ASSERT_MSG_EQ(grant1.harqFeedbackDisabled,
                              true,
                              "Grant #1 must advertise harqFeedbackDisabled=true");
        NS_TEST_ASSERT_MSG_EQ(grant2.harqProcessId, 1u, "Grant #2 must use HARQ process 1");
        NS_TEST_ASSERT_MSG_EQ(grant2.ndi, true, "Grant #2 must toggle HARQ 1 NDI to true");
        NS_TEST_ASSERT_MSG_EQ(grant3.harqProcessId, 0u, "Missed Grant #3 must use HARQ process 0");
        NS_TEST_ASSERT_MSG_EQ(grant3.ndi, false, "Missed Grant #3 must toggle HARQ 0 NDI to false");
        NS_TEST_ASSERT_MSG_EQ(grant3.harqFeedbackDisabled,
                              true,
                              "Missed Grant #3 must advertise harqFeedbackDisabled=true");
        NS_TEST_ASSERT_MSG_EQ(grant4.harqProcessId, 1u, "Missed Grant #4 must use HARQ process 1");
        NS_TEST_ASSERT_MSG_EQ(grant4.ndi, false, "Missed Grant #4 must toggle HARQ 1 NDI to false");
        NS_TEST_ASSERT_MSG_EQ(grant4.harqFeedbackDisabled,
                              true,
                              "Missed Grant #4 must advertise harqFeedbackDisabled=true");
        NS_TEST_ASSERT_MSG_EQ(grant5.harqProcessId, 0u, "Grant #5 must wrap back to HARQ 0");
        NS_TEST_ASSERT_MSG_EQ(grant5.ndi,
                              true,
                              "Grant #5 must wrap 1-bit NDI back to true after missed Grant #3");
        NS_TEST_ASSERT_MSG_EQ(grant5.harqFeedbackDisabled,
                              true,
                              "Grant #5 must advertise harqFeedbackDisabled=true");

        // Step 1-2 checks (DATA_SEGMENT + piggybacked BSR)
        NS_TEST_EXPECT_MSG_EQ(rxAfter1, 1u, "Step 1 initial feedback-disabled UL TB must deliver");
        NS_TEST_EXPECT_MSG_EQ(bytesAfter1, 40u, "Step 1 delivered bytes must equal 40");
        NS_TEST_EXPECT_MSG_EQ(grantsAfter1, 1u, "Step 1 with BS=0 must not trigger extra grant");
        NS_TEST_EXPECT_MSG_EQ(
            rxAfter2a,
            2u,
            "Step 2a brand-new same-NDI UL DATA_SEGMENT after missed DCI_N0 must not be dropped");
        NS_TEST_EXPECT_MSG_EQ(bytesAfter2a, 72u, "Step 2a delivered UL bytes must equal 72");
        NS_TEST_EXPECT_MSG_EQ(grantsAfter2a,
                              5u,
                              "Step 2a with BS=0 must not schedule extra grant beyond Grant #5");
        NS_TEST_EXPECT_MSG_EQ(
            rxAfter2b,
            3u,
            "Step 2b brand-new same-NDI UL DATA_SEGMENT with piggybacked BSR must deliver SDU 3");
        NS_TEST_EXPECT_MSG_EQ(bytesAfter2b, 100u, "Step 2b delivered UL bytes must equal 100");
        NS_TEST_EXPECT_MSG_EQ(
            grantsAfter2b,
            6u,
            "Step 2b piggybacked Short BSR on same-NDI feedback-disabled TB must unlock Grant #6");

        // Step 3 checks (standalone Short BSR MAC CE)
        NS_TEST_EXPECT_MSG_EQ(rxAfter3Prep, 4u, "Step 3 prep SDU 4 on Grant #2 must deliver");
        NS_TEST_EXPECT_MSG_EQ(grantsBeforeStandaloneBsr,
                              6u,
                              "Grant count before standalone BSR must equal 6");
        NS_TEST_EXPECT_MSG_EQ(
            grantsAfterStandaloneBsr,
            grantsBeforeStandaloneBsr + 1u,
            "Step 3 standalone BSR MAC CE on same-NDI feedback-disabled TB must unlock 1 new "
            "DCI_N0 grant");
        NS_TEST_EXPECT_MSG_EQ(
            grantsAfterStandaloneBsr,
            7u,
            "Step 3 cumulative DCI_N0 grant count after standalone BSR must equal 7");

        // Step 4 checks (multi-segment SAR SDU across same-NDI feedback-disabled bursts)
        NS_TEST_EXPECT_MSG_EQ(rxAfterSeg0, 4u, "Step 4 seg 0 alone must not complete SDU 5");
        NS_TEST_EXPECT_MSG_EQ(
            rxAfterSeg1,
            5u,
            "Step 4 seg 1 on same-NDI feedback-disabled TB must complete multi-segment SDU 5");
        NS_TEST_EXPECT_MSG_EQ(bytesAfterSeg1, 150u, "Step 4 total UL bytes must equal 150");

        // Step 5 checks (no illegal PHY Chase combining across unrelated failed bursts)
        NS_TEST_EXPECT_MSG_EQ(found5a, true, "Step 5a failing UL burst must be traced");
        NS_TEST_EXPECT_MSG_EQ(found5b, true, "Step 5b failing UL burst must be traced");
        if (found5a && found5b)
        {
            NS_TEST_EXPECT_MSG_EQ(out5a.success, false, "Step 5a at -12 dB must fail");
            NS_TEST_EXPECT_MSG_EQ(out5b.success, false, "Step 5b at -12 dB must fail");
            NS_TEST_EXPECT_MSG_EQ_TOL(out5a.combinedSinrDb,
                                      -12.0,
                                      0.05,
                                      "Step 5a failing feedback-disabled TB must be at -12.0 dB");
            NS_TEST_EXPECT_MSG_EQ_TOL(
                out5b.combinedSinrDb,
                -12.0,
                0.05,
                "Step 5b unrelated failing same-NDI feedback-disabled TB must remain at -12.0 dB "
                "(no +3.01 dB phantom Chase combining)");
        }
        NS_TEST_EXPECT_MSG_EQ(statsAfterFbDisabled.nackCount,
                              0u,
                              "Feedback-disabled UL failures must not trigger NACK");
        NS_TEST_EXPECT_MSG_EQ(statsAfterFbDisabled.ackCount,
                              0u,
                              "Feedback-disabled UL successes must not increment HARQ ACK count");
        NS_TEST_EXPECT_MSG_EQ(statsAfterFbDisabled.retxCount,
                              0u,
                              "Feedback-disabled UL mode must never schedule UL retransmissions");

        // Step 6 checks (none of the 4 HandleNpuschF1Rx RecordRxMacOutcome sites pollute
        // m_rxDeliveryStates while feedback is disabled)
        NS_TEST_EXPECT_MSG_EQ(
            rxAfter6a,
            6u,
            "Step 6a first feedback-enabled TB on (HARQ 0, NDI=true) must deliver cleanly "
            "(prior feedback-disabled TBs must not pollute MAC decoded state)");
        NS_TEST_EXPECT_MSG_EQ(bytesAfter6a, 174u, "Step 6a total UL bytes must equal 174");
        NS_TEST_EXPECT_MSG_EQ(
            rxAfter6b,
            rxAfter6a,
            "Step 6b failed feedback-disabled burst on opposite NDI must not clobber active "
            "feedback-enabled MAC decoded state");
        NS_TEST_EXPECT_MSG_EQ(
            rxAfter6c,
            rxAfter6b,
            "Step 6c undersized feedback-disabled burst on opposite NDI must not clobber active "
            "feedback-enabled MAC decoded state");
    }

    /**
     * @brief Verify end-to-end NbIotUeMac + NbIotEnbMac recovery in feedback-disabled UL mode
     * when a single DCI_N0 UL grant is missed (transient fade / interference), causing the next
     * UL grant on the same HARQ process to wrap 1-bit NDI back to the previous decoded NDI.
     */
    void VerifyE2eFeedbackDisabledUlMissedDciRecovery()
    {
        UlSduRxObserver ulRx;

        struct MissedDciN0Jammer
        {
            Ptr<MatrixPropagationLossModel> dlLossModel;
            double dlNormalDb{0.0};
            double dlJamDb{0.0};
            std::vector<NbIotDci> dciN0s;
            bool jammedGrant2{false};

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
                    dciN0s.push_back(nb->dci);
                    if (!jammedGrant2 && dciN0s.size() == 2u)
                    {
                        jammedGrant2 = true;
                        dlLossModel->SetDefaultLoss(dlJamDb);
                        Simulator::Schedule(nb->duration, [this]() {
                            dlLossModel->SetDefaultLoss(dlNormalDb);
                        });
                    }
                }
            }
        };

        struct UlDataBurstObserver
        {
            std::vector<NbIotDci> dataBursts;

            void OnUlTx(Ptr<SpectrumSignalParameters> params)
            {
                auto nb = DynamicCast<NbIotSpectrumSignalParameters>(params);
                if (!nb || nb->channelType != NbIotChannelType::NPUSCH_F1 || nb->dci.isMsg3 ||
                    !nb->packet || nb->packet->GetSize() < NbIotMacHeader::GetMinSerializedSize())
                {
                    return;
                }
                Ptr<Packet> copy = nb->packet->Copy();
                NbIotMacHeader hdr;
                copy->RemoveHeader(hdr);
                if (hdr.GetPduType() == NbIotMacPduType::DATA_SEGMENT)
                {
                    dataBursts.push_back(nb->dci);
                }
            }
        };

        MissedDciN0Jammer jammer;
        UlDataBurstObserver ulDataObs;

        constexpr uint64_t ueImsi = 1;
        constexpr double dlFreqHz = 925.0e6;
        constexpr double ulFreqHz = 880.0e6;
        constexpr double enbTxDbm = 43.0;
        constexpr double ueTxDbm = 23.0;
        constexpr double ueNfDb = 7.0;
        constexpr double enbNfDb = 5.0;
        const double dlNoiseDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + ueNfDb +
                                  10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double ulNoiseDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + enbNfDb +
                                  10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double dlNormalLossDb = enbTxDbm - (dlNoiseDbm + 20.0);
        const double dlJamLossDb = enbTxDbm - (dlNoiseDbm - 30.0);
        const double ulNormalLossDb = ueTxDbm - (ulNoiseDbm + 20.0);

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
        dlLoss->SetDefaultLoss(dlNormalLossDb);
        ulLoss->SetDefaultLoss(ulNormalLossDb);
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
        enbPhy->SetNoiseFigureDb(enbNfDb);
        enbPhy->SetMobility(enbMob);
        enbPhy->SetTxChannel(dlChannel);
        enbPhy->SetChannel(ulChannel);
        enbPhy->GetErrorModel()->AssignStreams(953);

        auto enbMac = CreateObject<NbIotEnbMac>();
        enbMac->SetNumHarqProcesses(1);
        enbMac->SetMaxHarqRetx(3);
        enbMac->SetHarqFeedbackDisabled(true);
        enbMac->SetPhy(enbPhy);
        enbMac->SetUlSduRxCallback(MakeCallback(&UlSduRxObserver::HandleUlSdu, &ulRx));

        auto uePhy = CreateObject<NbIotUePhy>();
        uePhy->SetCellId(1);
        uePhy->SetImsi(ueImsi);
        uePhy->SetDlCenterFrequencyHz(dlFreqHz);
        uePhy->SetUlCenterFrequencyHz(ulFreqHz);
        uePhy->SetTxPowerDbm(ueTxDbm);
        uePhy->SetNoiseFigureDb(ueNfDb);
        uePhy->SetMobility(ueMob);
        uePhy->SetChannel(dlChannel);
        uePhy->SetTxChannel(ulChannel);
        uePhy->GetErrorModel()->AssignStreams(954);

        auto ueRrc = CreateObject<NbIotUeRrc>();
        ueRrc->SetPhy(uePhy);

        auto ueMac = CreateObject<NbIotUeMac>();
        ueMac->SetImsi(ueImsi);
        ueMac->SetForcedCeLevel(NbIotCoverageLevel::CE0);
        ueMac->SetPhy(uePhy);
        ueMac->SetRrc(ueRrc);
        ueMac->AssignStreams(955);

        jammer.dlLossModel = dlLoss;
        jammer.dlNormalDb = dlNormalLossDb;
        jammer.dlJamDb = dlJamLossDb;

        SimulatorCleanupGuard cleanup;
        cleanup.Track(enbMac);
        cleanup.Track(enbPhy);
        cleanup.Track(ueMac);
        cleanup.Track(ueRrc);
        cleanup.Track(uePhy);
        cleanup.Track(dlChannel);
        cleanup.Track(ulChannel);

        dlChannel->TraceConnectWithoutContext("TxSigParams",
                                              MakeCallback(&MissedDciN0Jammer::OnDlTx, &jammer));
        ulChannel->TraceConnectWithoutContext("TxSigParams",
                                              MakeCallback(&UlDataBurstObserver::OnUlTx,
                                                           &ulDataObs));

        uePhy->StartOperation();
        enbPhy->StartOperation();

        // SDU 1 (40 B) uses Grant #1 (HARQ 0, NDI=true).
        // SDU 2 (50 B) triggers Grant #2 (HARQ 0, NDI=false, jammed!), then UE BSR safety timer
        // recovers via RA-SR -> Grant #3 (HARQ 0, NDI=true) delivers brand-new SDU 2.
        // SDU 3 (36 B) uses Grant #4 (HARQ 0, NDI=false).
        Simulator::Schedule(MilliSeconds(50),
                            &NbIotUeMac::EnqueueUlSdu,
                            ueMac,
                            Create<Packet>(40));
        Simulator::Schedule(MilliSeconds(400),
                            &NbIotUeMac::EnqueueUlSdu,
                            ueMac,
                            Create<Packet>(50));
        Simulator::Schedule(MilliSeconds(1200),
                            &NbIotUeMac::EnqueueUlSdu,
                            ueMac,
                            Create<Packet>(36));

        Simulator::Stop(Seconds(2.0));
        Simulator::Run();

        const NbIotHarqStats ulStats = enbMac->GetAggregateUlHarqStats();

        NS_TEST_ASSERT_MSG_EQ(ueMac->IsConnected(),
                              true,
                              "UE must connect and stay connected during E2E UL transfer");
        NS_TEST_ASSERT_MSG_EQ(jammer.jammedGrant2,
                              true,
                              "Test jammer must drop Grant #2 DCI_N0 (HARQ 0, NDI=false)");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(jammer.dciN0s.size(),
                                    4u,
                                    "eNB must issue at least 4 DCI_N0 grants (including jammed #2)");
        NS_TEST_EXPECT_MSG_EQ(jammer.dciN0s[0].ndi, true, "Grant #1 NDI must be true");
        NS_TEST_EXPECT_MSG_EQ(jammer.dciN0s[1].ndi, false, "Jammed Grant #2 NDI must be false");
        NS_TEST_EXPECT_MSG_EQ(jammer.dciN0s[2].ndi,
                              true,
                              "Recovery Grant #3 NDI must wrap back to true");
        NS_TEST_EXPECT_MSG_EQ(jammer.dciN0s[2].harqFeedbackDisabled,
                              true,
                              "Recovery Grant #3 must advertise harqFeedbackDisabled=true");
        NS_TEST_ASSERT_MSG_EQ(
            ulDataObs.dataBursts.size(),
            3u,
            "UE must transmit 3 brand-new UL DATA_SEGMENT bursts (skipping missed Grant #2)");
        NS_TEST_EXPECT_MSG_EQ(ulDataObs.dataBursts[0].ndi, true, "UE UL TB #1 must use NDI=true");
        NS_TEST_EXPECT_MSG_EQ(ulDataObs.dataBursts[1].ndi,
                              true,
                              "UE UL TB #2 (after missed Grant #2) must also use NDI=true");
        NS_TEST_EXPECT_MSG_EQ(ulDataObs.dataBursts[1].harqFeedbackDisabled,
                              true,
                              "UE UL TB #2 must preserve dci.harqFeedbackDisabled=true");
        NS_TEST_EXPECT_MSG_EQ(ulDataObs.dataBursts[2].ndi, false, "UE UL TB #3 must use NDI=false");

        NS_TEST_EXPECT_MSG_EQ(
            ulRx.rxPackets,
            3u,
            "eNB MAC must deliver all 3 UL SDUs including same-NDI SDU 2 after missed DCI_N0");
        NS_TEST_EXPECT_MSG_EQ(ulRx.rxBytes,
                              126u,
                              "Total delivered UL SDU bytes must equal 40 + 50 + 36 = 126");
        NS_TEST_EXPECT_MSG_EQ(ulStats.nackCount,
                              0u,
                              "Feedback-disabled UL mode must not record NACKs");
        NS_TEST_EXPECT_MSG_EQ(ulStats.retxCount,
                              0u,
                              "Feedback-disabled UL mode must never schedule UL retransmissions");
        NS_TEST_EXPECT_MSG_EQ(ulStats.ackCount,
                              0u,
                              "Feedback-disabled UL mode must not record HARQ ACKs");
        NS_TEST_EXPECT_MSG_EQ(ulStats.droppedCount,
                              0u,
                              "Feedback-disabled UL mode must not drop TBs via HARQ");
    }

    /**
     * @brief Verify Rel-17 NTN GEO Transparent mode (feederDelay > 100 ms) with
     * HarqFeedbackDisabled=true delivers same-NDI brand-new UL TBs and piggybacked BSRs cleanly
     * and does not Chase-combine unrelated failing UL TBs.
     */
    void VerifyNtnTransparentGeoFeedbackDisabledUl()
    {
        DlGrantListObserver dlObs;
        UlSduRxObserver ulRx;
        PhyRxObserver enbRxObs;

        constexpr uint64_t ueImsi = 1;
        constexpr double dlFreqHz = 2170.0e6;
        constexpr double ulFreqHz = 1980.0e6;
        constexpr double enbNfDb = 5.0;
        constexpr double ueTxDbm = 23.0;
        const double ulNoiseDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + enbNfDb +
                                  10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double highSnrLossDb = ueTxDbm - (ulNoiseDbm + 20.0);
        constexpr double seedFailTxDbm = ueTxDbm - 32.0;

        uint16_t ueRnti = 0;
        bool scheduledAttempts = false;
        NbIotDci grant1{};
        uint32_t rxAfter1 = 99;
        uint32_t bytesAfter1 = 99;
        size_t grantsAfter1 = 99;
        uint32_t rxAfter2 = 99;
        uint32_t bytesAfter2 = 99;
        size_t grantsAfter2 = 99;
        size_t rxTraceBefore3a = 0;
        size_t rxTraceAfter3a = 0;
        size_t rxTraceAfter3b = 0;
        NbIotHarqStats statsFinal{};

        auto satNode = CreateObject<Node>();
        auto gwNode = CreateObject<Node>();
        auto ueNode = CreateObject<Node>();
        NbIotHelper::InstallGeoSatelliteMobility(satNode, 128.0, 35786.0);
        NbIotHelper::InstallGroundGeocentricMobility(gwNode, 37.5, 127.0, 0.0);
        NbIotHelper::InstallGroundGeocentricMobility(ueNode, 35.1, 129.0, 0.0);

        auto satMob = satNode->GetObject<MobilityModel>();
        auto gwMob = gwNode->GetObject<MobilityModel>();
        auto ueMob = ueNode->GetObject<MobilityModel>();

        auto ntnModel = CreateObject<NbIotNtnModel>();
        ntnModel->SetPayloadMode(NbIotNtnPayloadMode::NTN_TRANSPARENT);
        ntnModel->SetOrbitType(NbIotNtnOrbitType::GEO);
        ntnModel->SetSatelliteMobility(satMob);
        ntnModel->SetGatewayMobility(gwMob);
        ntnModel->SetCarrierFrequencyHz(ulFreqHz);
        ntnModel->SetGnssPreCompensationEnabled(true);
        ntnModel->AssignStreams(956);

        const Time feederDelay = ntnModel->ComputeFeederOneWayDelay();

        auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
        auto ulChannel = CreateObject<MultiModelSpectrumChannel>();
        auto delayModel = CreateObject<ConstantSpeedPropagationDelayModel>();
        auto dlLoss = CreateObject<MatrixPropagationLossModel>();
        auto ulLoss = CreateObject<MatrixPropagationLossModel>();
        dlLoss->SetDefaultLoss(100.0);
        ulLoss->SetDefaultLoss(highSnrLossDb);
        dlChannel->SetPropagationDelayModel(delayModel);
        dlChannel->AddPropagationLossModel(dlLoss);
        ulChannel->SetPropagationDelayModel(delayModel);
        ulChannel->AddPropagationLossModel(ulLoss);

        auto enbPhy = CreateObject<NbIotEnbPhy>();
        enbPhy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
        enbPhy->SetCellId(1);
        enbPhy->SetDlCenterFrequencyHz(dlFreqHz);
        enbPhy->SetUlCenterFrequencyHz(ulFreqHz);
        enbPhy->SetNoiseFigureDb(enbNfDb);
        enbPhy->SetMobility(gwMob);
        enbPhy->SetNtnModel(ntnModel);
        enbPhy->SetTxChannel(dlChannel);
        enbPhy->SetChannel(ulChannel);
        enbPhy->GetErrorModel()->AssignStreams(957);
        enbPhy->TraceConnectWithoutContext("RxTrace", MakeCallback(&PhyRxObserver::OnRx, &enbRxObs));

        auto enbMac = CreateObject<NbIotEnbMac>();
        enbMac->SetNumHarqProcesses(2);
        enbMac->SetMaxHarqRetx(3);
        enbMac->SetHarqFeedbackDisabled(true);
        enbMac->SetPhy(enbPhy);
        enbMac->SetUlSduRxCallback(MakeCallback(&UlSduRxObserver::HandleUlSdu, &ulRx));

        auto uePhy = CreateObject<NbIotUePhy>();
        uePhy->SetCellId(1);
        uePhy->SetImsi(ueImsi);
        uePhy->SetRaRnti(1);
        uePhy->SetDlCenterFrequencyHz(dlFreqHz);
        uePhy->SetUlCenterFrequencyHz(ulFreqHz);
        uePhy->SetTxPowerDbm(ueTxDbm);
        uePhy->SetMobility(ueMob);
        uePhy->SetNtnModel(ntnModel);
        uePhy->SetTxChannel(ulChannel);
        uePhy->SetChannel(dlChannel);

        SimulatorCleanupGuard cleanup;
        cleanup.Track(enbMac);
        cleanup.Track(enbPhy);
        cleanup.Track(uePhy);
        cleanup.Track(ntnModel);
        cleanup.Track(dlChannel);
        cleanup.Track(ulChannel);

        dlChannel->TraceConnectWithoutContext("TxSigParams",
                                              MakeCallback(&DlGrantListObserver::OnDlTx, &dlObs));

        enbPhy->StartOperation();
        uePhy->StartOperation();

        dlObs.onDciN0 = [&](size_t count, const NbIotDci& grant) {
            if (count != 1u || scheduledAttempts)
            {
                return;
            }
            scheduledAttempts = true;
            grant1 = grant;

            // Attempt 1 (+100 ms): Initial feedback-disabled UL TB on (HARQ 0, NDI=true).
            Simulator::Schedule(MilliSeconds(100), [&, grant]() {
                NbIotDci dci = grant;
                dci.isMsg3 = false;
                uePhy->SendNpuschF1(dci,
                                    MakeTestDataSegmentPdu(ueRnti, ueImsi, 1, 0, true, 36, true, 0));
            });
            Simulator::Schedule(MilliSeconds(500), [&]() {
                rxAfter1 = ulRx.rxPackets;
                bytesAfter1 = ulRx.rxBytes;
                grantsAfter1 = dlObs.dciN0s.size();
            });

            // Attempt 2 (+1400 ms, well after GEO ulAckTimeout ~1.2 s drains inFlightUlGrantedBytes
            // to 0): brand-new same-NDI (HARQ 0, NDI=true) DATA_SEGMENT with piggybacked BSR=60
            // must deliver SDU 2 across >100 ms feeder delay and unlock Grant #2.
            Simulator::Schedule(MilliSeconds(1400), [&, grant]() {
                NbIotDci dci = grant;
                dci.isMsg3 = false;
                uePhy->SendNpuschF1(
                    dci,
                    MakeTestDataSegmentPdu(ueRnti, ueImsi, 2, 0, true, 28, true, 60));
            });
            Simulator::Schedule(MilliSeconds(1900), [&]() {
                rxAfter2 = ulRx.rxPackets;
                bytesAfter2 = ulRx.rxBytes;
                grantsAfter2 = dlObs.dciN0s.size();
            });

            // Attempt 3a/3b (+2000, +2220 ms): Two unrelated failing feedback-disabled UL bursts
            // on (HARQ 1, NDI=true) must not Chase-combine (+3.01 dB phantom SINR). Allow >150 ms
            // per burst for GEO service-link propagation (~124 ms) plus NPUSCH_F1 duration.
            Simulator::Schedule(MilliSeconds(1995),
                                [&]() { rxTraceBefore3a = enbRxObs.outcomes.size(); });
            Simulator::Schedule(MilliSeconds(2000), [&, grant]() {
                NbIotDci failDci = grant;
                failDci.isMsg3 = false;
                failDci.harqProcessId = 1;
                failDci.ndi = true;
                failDci.harqFeedbackDisabled = true;
                uePhy->SetTxPowerDbm(seedFailTxDbm);
                uePhy->SendNpuschF1(
                    failDci,
                    MakeTestDataSegmentPdu(ueRnti, ueImsi, 3, 0, true, 20, true, 0));
                uePhy->SetTxPowerDbm(ueTxDbm);
            });
            Simulator::Schedule(MilliSeconds(2200),
                                [&]() { rxTraceAfter3a = enbRxObs.outcomes.size(); });
            Simulator::Schedule(MilliSeconds(2220), [&, grant]() {
                NbIotDci failDci = grant;
                failDci.isMsg3 = false;
                failDci.harqProcessId = 1;
                failDci.ndi = true;
                failDci.harqFeedbackDisabled = true;
                uePhy->SetTxPowerDbm(seedFailTxDbm);
                uePhy->SendNpuschF1(
                    failDci,
                    MakeTestDataSegmentPdu(ueRnti, ueImsi, 4, 0, true, 20, true, 0));
                uePhy->SetTxPowerDbm(ueTxDbm);
            });
            Simulator::Schedule(MilliSeconds(2420),
                                [&]() { rxTraceAfter3b = enbRxObs.outcomes.size(); });
            Simulator::Schedule(MilliSeconds(2700),
                                [&]() { statsFinal = enbMac->GetAggregateUlHarqStats(); });
        };

        // Initial GEO Transparent RA (NPRACH at 10 ms, Msg3 at 600 ms).
        Simulator::Schedule(MilliSeconds(10), [&]() {
            uePhy->SendNprachPreamble(0,
                                      NbIotCoverageLevel::CE0,
                                      NbIotNprachFormat::NPRACH_FORMAT_0,
                                      1,
                                      1);
        });
        Simulator::Schedule(MilliSeconds(600), [&]() {
            ueRnti = dlObs.lastRarAssignedRnti;
            uePhy->SetRnti(ueRnti);

            NbIotMacHeader hdr;
            hdr.SetPduType(NbIotMacPduType::MSG3_RRC_REQ);
            hdr.SetRnti(ueRnti);
            hdr.SetImsi(ueImsi);
            hdr.SetCeLevel(NbIotCoverageLevel::CE0);
            hdr.SetBsrBytes(60);
            hdr.SetHasBsr(true);
            Ptr<Packet> pkt = Create<Packet>(0);
            pkt->AddHeader(hdr);

            NbIotDci msg3Dci;
            msg3Dci.format = NbIotDciFormat::DCI_N0;
            msg3Dci.rnti = ueRnti;
            msg3Dci.mcs = 0;
            msg3Dci.resourceIndex = 3;
            msg3Dci.numTones = 12;
            msg3Dci.scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
            msg3Dci.repetitions = 1;
            msg3Dci.harqProcessId = 0;
            msg3Dci.ndi = false;
            msg3Dci.isMsg3 = true;
            msg3Dci.tbsBits = NbIotSpec::GetUlTbsBits(msg3Dci.mcs, msg3Dci.resourceIndex);
            uePhy->SendNpuschF1(msg3Dci, pkt);
        });

        Simulator::Stop(Seconds(4.5));
        Simulator::Run();
        dlObs.onDciN0 = nullptr;

        auto findUlF1Outcome =
            [&](size_t startIdx, size_t endIdx, bool& outFound) -> PhyRxOutcome {
            outFound = false;
            for (size_t i = startIdx; i < endIdx && i < enbRxObs.outcomes.size(); ++i)
            {
                if (enbRxObs.outcomes[i].channelType == NbIotChannelType::NPUSCH_F1 &&
                    enbRxObs.outcomes[i].rnti == ueRnti)
                {
                    outFound = true;
                    return enbRxObs.outcomes[i];
                }
            }
            return {0, NbIotChannelType::NPUSCH_F1, -999.0, 1.0, false};
        };

        bool found3a = false;
        bool found3b = false;
        const PhyRxOutcome out3a = findUlF1Outcome(rxTraceBefore3a, rxTraceAfter3a, found3a);
        const PhyRxOutcome out3b = findUlF1Outcome(rxTraceAfter3a, rxTraceAfter3b, found3b);

        NS_TEST_ASSERT_MSG_GT(feederDelay,
                              MilliSeconds(100),
                              "GEO NTN Transparent feeder one-way delay must exceed 100 ms");
        NS_TEST_ASSERT_MSG_NE(ueRnti, 0u, "GEO NTN eNB must assign temporary C-RNTI in RAR");
        NS_TEST_ASSERT_MSG_EQ(scheduledAttempts,
                              true,
                              "GEO NTN eNB must schedule initial feedback-disabled UL grant");
        NS_TEST_EXPECT_MSG_EQ(grant1.harqFeedbackDisabled,
                              true,
                              "GEO NTN Grant #1 must advertise harqFeedbackDisabled=true");

        NS_TEST_EXPECT_MSG_EQ(rxAfter1, 1u, "GEO Attempt 1 must deliver UL SDU 1 once");
        NS_TEST_EXPECT_MSG_EQ(bytesAfter1, 36u, "GEO Attempt 1 delivered bytes must equal 36");
        NS_TEST_EXPECT_MSG_EQ(grantsAfter1, 1u, "GEO Attempt 1 with BS=0 must not trigger grant");
        NS_TEST_EXPECT_MSG_EQ(
            rxAfter2,
            2u,
            "GEO same-NDI brand-new feedback-disabled UL SDU 2 must deliver across feeder delay");
        NS_TEST_EXPECT_MSG_EQ(bytesAfter2, 64u, "GEO Attempt 2 total UL bytes must equal 64");
        NS_TEST_EXPECT_MSG_EQ(
            grantsAfter2,
            2u,
            "GEO same-NDI piggybacked Short BSR must unlock Grant #2");

        NS_TEST_EXPECT_MSG_EQ(found3a, true, "GEO failing UL burst 3a must be traced");
        NS_TEST_EXPECT_MSG_EQ(found3b, true, "GEO failing UL burst 3b must be traced");
        if (found3a && found3b)
        {
            NS_TEST_EXPECT_MSG_EQ(out3a.success, false, "GEO burst 3a must fail at low SNR");
            NS_TEST_EXPECT_MSG_EQ(out3b.success, false, "GEO burst 3b must fail at low SNR");
            NS_TEST_EXPECT_MSG_EQ_TOL(
                out3b.combinedSinrDb,
                out3a.combinedSinrDb,
                0.1,
                "GEO unrelated failing same-NDI feedback-disabled UL bursts must not "
                "Chase-combine (+3.01 dB phantom SINR)");
        }
        NS_TEST_EXPECT_MSG_EQ(statsFinal.nackCount,
                              0u,
                              "GEO feedback-disabled UL mode must not record NACKs");
        NS_TEST_EXPECT_MSG_EQ(statsFinal.ackCount,
                              0u,
                              "GEO feedback-disabled UL mode must not record HARQ ACKs");
        NS_TEST_EXPECT_MSG_EQ(statsFinal.retxCount,
                              0u,
                              "GEO feedback-disabled UL mode must never schedule UL retxs");
    }

    void DoRun() override
    {
        VerifyEnbPhyExcludesFeedbackDisabledUlNoCombining();
        VerifyEnbPhyFeedbackDisabledIsolationFromActiveSoftBuffer(true);
        VerifyEnbPhyFeedbackDisabledIsolationFromActiveSoftBuffer(false);
        VerifyEnbMacAndPhyFeedbackDisabledUlMissedDciWraparound();
        VerifyE2eFeedbackDisabledUlMissedDciRecovery();
        VerifyNtnTransparentGeoFeedbackDisabledUl();
    }
};

/**
 * @ingroup nb-iot-tests
 * @brief Verify 3GPP TS 36.321 Sec. 5.3.1 and TS 36.213 Sec. 16.4.2 DL HARQ ACK timeout timing
 * after post-reservation slot deferral (UE HD-FDD UL TX windows and booked PHY broadcast slots).
 *
 * Covers both DL new-TX and DL retransmission paths in NbIotEnbMac::RunScheduler across:
 * - Default CE2 (1,536 ms 3.75 kHz single-tone UL burst vs 408 ms pre-deferral timeout)
 * - Pure DL multi-segment CE2 (Seg 0 NPUSCH Format 2 ACK window deferring Seg 1)
 * - Default CE1 with two stacked queued UL bursts (512 ms UL vs ~188-236 ms timeout)
 * - MaxHarqRetx=0 premature drop, zombie NPDCCH/NPDSCH bursts, and false ACK of a subsequent TB
 * - DL retransmission deferred by UE HD-FDD UL TX window (MaxHarqRetx=1 and MaxHarqRetx=3)
 * - DL new-TX and retx deferred by booked PHY broadcast slots (FindNextFreeDlTime / SIB31-NB)
 * - Rel-17 NTN LEO/GEO CE1 and CE2 deferred by UL TX bursts
 * - Post-reservation timeout liveness on genuine DL NPDCCH DTX loss
 */
class NbIotDlHarqPostReservationAckTimeoutTestCase : public TestCase
{
  public:
    NbIotDlHarqPostReservationAckTimeoutTestCase()
        : TestCase("NB-IoT DL HARQ ACK timeout computed from post-reservation txStart")
    {
    }

  private:
    /**
     * @brief Observer for unicast DL-SCH NPDCCH/NPDSCH, UL DCI_N0 grants, and optional surgical
     * jamming of a target unicast DL NPDCCH or NPDSCH burst.
     */
    struct DlAirAndJamObserver
    {
        Ptr<MatrixPropagationLossModel> dlLoss{nullptr}; ///< DL loss model for optional jamming
        double dlNormalDb{0.0};                          ///< Nominal 0% BLER DL loss (dB)
        double dlJamDb{0.0};                             ///< Jamming DL loss (dB)
        uint32_t jamNpdcchOrdinal{0};                    ///< 1-based unicast DL NPDCCH to jam (0=off)
        uint32_t jamNpdschOrdinal{0};                    ///< 1-based unicast DL NPDSCH to jam (0=off)
        bool jammedNpdcch{false};                        ///< True once target NPDCCH was jammed
        bool jammedNpdsch{false};                        ///< True once target NPDSCH was jammed
        std::vector<Time> dciN0Times;                    ///< Chronological DCI_N0 TX timestamps
        std::vector<Time> unicastDlNpdcchTimes;          ///< Chronological unicast DL NPDCCH times
        std::vector<Time> unicastDlNpdschTimes;          ///< Chronological unicast DL NPDSCH times
        std::vector<NbIotDci> unicastDlDcis;             ///< Chronological unicast DL-SCH DCIs

        /// Optional hook invoked on every DCI_N0 transmission (1-based count, txTime).
        std::function<void(size_t, Time)> onDciN0;
        /// Optional hook invoked on every unicast DL-SCH NPDCCH TX (1-based count, txTime, dci).
        std::function<void(size_t, Time, const NbIotDci&)> onUnicastDlNpdcch;

        /**
         * @brief Observe downlink SpectrumChannel transmissions.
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
            const Time now = Simulator::Now();

            if (nb->channelType == NbIotChannelType::NPDCCH &&
                nb->dci.format == NbIotDciFormat::DCI_N0 && nb->dci.rnti != 0)
            {
                dciN0Times.push_back(now);
                if (onDciN0)
                {
                    onDciN0(dciN0Times.size(), now);
                }
                return;
            }

            const bool isUnicastDlData = (nb->dci.format == NbIotDciFormat::DCI_N1) &&
                                         !nb->dci.isRar && !nb->dci.isMsg4 && (nb->rnti != 0) &&
                                         (nb->rnti != NB_IOT_SI_RNTI);
            if (!isUnicastDlData)
            {
                return;
            }

            if (nb->channelType == NbIotChannelType::NPDCCH)
            {
                unicastDlNpdcchTimes.push_back(now);
                unicastDlDcis.push_back(nb->dci);
                if (onUnicastDlNpdcch)
                {
                    onUnicastDlNpdcch(unicastDlNpdcchTimes.size(), now, nb->dci);
                }
                if (jamNpdcchOrdinal > 0 && unicastDlNpdcchTimes.size() == jamNpdcchOrdinal &&
                    dlLoss)
                {
                    jammedNpdcch = true;
                    dlLoss->SetDefaultLoss(dlJamDb);
                    Ptr<MatrixPropagationLossModel> lossPtr = dlLoss;
                    const double restoreDb = dlNormalDb;
                    Simulator::Schedule(nb->duration,
                                        [lossPtr, restoreDb]() {
                                            lossPtr->SetDefaultLoss(restoreDb);
                                        });
                }
            }
            else if (nb->channelType == NbIotChannelType::NPDSCH)
            {
                unicastDlNpdschTimes.push_back(now);
                if (jamNpdschOrdinal > 0 && unicastDlNpdschTimes.size() == jamNpdschOrdinal &&
                    dlLoss)
                {
                    jammedNpdsch = true;
                    dlLoss->SetDefaultLoss(dlJamDb);
                    Ptr<MatrixPropagationLossModel> lossPtr = dlLoss;
                    const double restoreDb = dlNormalDb;
                    Simulator::Schedule(nb->duration,
                                        [lossPtr, restoreDb]() {
                                            lossPtr->SetDefaultLoss(restoreDb);
                                        });
                }
            }
        }
    };

    /**
     * @brief Observer for UL channel Msg3, NPUSCH Format 1 data, and NPUSCH Format 2 HARQ-ACK.
     */
    struct UlAirObserver
    {
        std::vector<Time> msg3StartTimes;           ///< Msg3 NPUSCH_F1 TX start timestamps
        std::vector<Time> ulDataStartTimes;         ///< UL data NPUSCH_F1 TX start timestamps
        std::vector<Time> ulDataEndTimes;           ///< UL data NPUSCH_F1 TX end timestamps
        std::vector<HarqFeedbackRecord> feedbacks;  ///< Chronological NPUSCH_F2 feedbacks
        std::vector<Time> feedbackEndTimes;         ///< End timestamps of NPUSCH_F2 feedbacks

        /// Optional hook invoked when Msg3 NPUSCH_F1 begins transmission.
        std::function<void(size_t, Time)> onMsg3Start;
        /// Optional hook invoked when NPUSCH_F2 HARQ-ACK/NACK begins transmission.
        std::function<void(size_t, Time, Time, bool)> onFeedbackStart;

        /**
         * @brief Observe uplink SpectrumChannel transmissions.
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
            const Time now = Simulator::Now();
            if (nb->channelType == NbIotChannelType::NPUSCH_F1)
            {
                if (nb->dci.isMsg3)
                {
                    msg3StartTimes.push_back(now);
                    if (onMsg3Start)
                    {
                        onMsg3Start(msg3StartTimes.size(), now);
                    }
                }
                else
                {
                    ulDataStartTimes.push_back(now);
                    ulDataEndTimes.push_back(now + nb->duration);
                }
            }
            else if (nb->channelType == NbIotChannelType::NPUSCH_F2)
            {
                feedbacks.push_back({now, nb->rnti, nb->harqProcessId, nb->harqAck});
                feedbackEndTimes.push_back(now + nb->duration);
                if (onFeedbackStart)
                {
                    onFeedbackStart(feedbacks.size(), now, now + nb->duration, nb->harqAck);
                }
            }
        }
    };

    /**
     * @brief Reusable single-UE Terrestrial NB-IoT MAC+PHY test rig with deterministic 0% BLER
     * channel and optional DL jamming support.
     */
    struct TerrestrialRig
    {
        Ptr<Node> enbNode;                     ///< eNB node
        Ptr<Node> ueNode;                      ///< UE node
        Ptr<MultiModelSpectrumChannel> dlChan; ///< Downlink spectrum channel
        Ptr<MultiModelSpectrumChannel> ulChan; ///< Uplink spectrum channel
        Ptr<MatrixPropagationLossModel> dlLoss;///< Downlink propagation loss model
        Ptr<MatrixPropagationLossModel> ulLoss;///< Uplink propagation loss model
        Ptr<NbIotEnbPhy> enbPhy;               ///< eNB PHY
        Ptr<NbIotEnbMac> enbMac;               ///< eNB MAC
        Ptr<NbIotUePhy> uePhy;                 ///< UE PHY
        Ptr<NbIotUeRrc> ueRrc;                 ///< UE RRC
        Ptr<NbIotUeMac> ueMac;                 ///< UE MAC
        double dlNormalLossDb{0.0};            ///< Nominal 0% BLER DL loss (dB)
        double dlJamLossDb{0.0};               ///< Jamming DL loss (dB, -45 dB single-rep SNR)
    };

    /**
     * @brief Construct and wire a Terrestrial eNB+UE MAC/PHY rig tracked by a cleanup guard.
     *
     * @param ueImsi UE IMSI.
     * @param ceLevel Forced UE CE level.
     * @param numHarqProcesses Number of HARQ processes per UE.
     * @param maxHarqRetx Maximum HARQ retransmissions.
     * @param seedBase Base RNG stream seed.
     * @param dlRx DL SDU observer (must outlive cleanup guard).
     * @param ulRx UL SDU observer (must outlive cleanup guard).
     * @param dlObs DL channel observer (must outlive cleanup guard).
     * @param ulObs UL channel observer (must outlive cleanup guard).
     * @param cleanup RAII cleanup guard that disposes objects before observers exit scope.
     * @return Populated TerrestrialRig.
     */
    static TerrestrialRig BuildTerrestrialRig(uint64_t ueImsi,
                                              NbIotCoverageLevel ceLevel,
                                              uint8_t numHarqProcesses,
                                              uint8_t maxHarqRetx,
                                              int64_t seedBase,
                                              DlSduRxObserver& dlRx,
                                              UlSduRxObserver& ulRx,
                                              DlAirAndJamObserver& dlObs,
                                              UlAirObserver& ulObs,
                                              SimulatorCleanupGuard& cleanup)
    {
        TerrestrialRig rig;
        constexpr double dlFreqHz = 925.0e6;
        constexpr double ulFreqHz = 880.0e6;
        constexpr double enbTxDbm = 43.0;
        constexpr double ueTxDbm = 23.0;
        constexpr double ueNfDb = 7.0;
        constexpr double enbNfDb = 5.0;
        const double dlNoiseDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + ueNfDb +
                                  10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double ulNoiseDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + enbNfDb +
                                  10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        rig.dlNormalLossDb = enbTxDbm - (dlNoiseDbm + 20.0);
        rig.dlJamLossDb = enbTxDbm - (dlNoiseDbm - 45.0);
        const double ulNormalLossDb = ueTxDbm - (ulNoiseDbm + 20.0);

        rig.enbNode = CreateObject<Node>();
        rig.ueNode = CreateObject<Node>();
        auto enbMob = CreateObject<ConstantPositionMobilityModel>();
        auto ueMob = CreateObject<ConstantPositionMobilityModel>();
        enbMob->SetPosition(Vector(0.0, 0.0, 25.0));
        ueMob->SetPosition(Vector(300.0, 0.0, 1.5));
        rig.enbNode->AggregateObject(enbMob);
        rig.ueNode->AggregateObject(ueMob);

        rig.dlChan = CreateObject<MultiModelSpectrumChannel>();
        rig.ulChan = CreateObject<MultiModelSpectrumChannel>();
        auto delayModel = CreateObject<ConstantSpeedPropagationDelayModel>();
        rig.dlLoss = CreateObject<MatrixPropagationLossModel>();
        rig.ulLoss = CreateObject<MatrixPropagationLossModel>();
        rig.dlLoss->SetDefaultLoss(rig.dlNormalLossDb);
        rig.ulLoss->SetDefaultLoss(ulNormalLossDb);
        rig.dlChan->SetPropagationDelayModel(delayModel);
        rig.dlChan->AddPropagationLossModel(rig.dlLoss);
        rig.ulChan->SetPropagationDelayModel(delayModel);
        rig.ulChan->AddPropagationLossModel(rig.ulLoss);

        rig.enbPhy = CreateObject<NbIotEnbPhy>();
        rig.enbPhy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
        rig.enbPhy->SetCellId(1);
        rig.enbPhy->SetDlCenterFrequencyHz(dlFreqHz);
        rig.enbPhy->SetUlCenterFrequencyHz(ulFreqHz);
        rig.enbPhy->SetTxPowerDbm(enbTxDbm);
        rig.enbPhy->SetNoiseFigureDb(enbNfDb);
        rig.enbPhy->SetMobility(enbMob);
        rig.enbPhy->SetTxChannel(rig.dlChan);
        rig.enbPhy->SetChannel(rig.ulChan);
        rig.enbPhy->GetErrorModel()->AssignStreams(seedBase);

        rig.enbMac = CreateObject<NbIotEnbMac>();
        rig.enbMac->SetNumHarqProcesses(numHarqProcesses);
        rig.enbMac->SetMaxHarqRetx(maxHarqRetx);
        rig.enbMac->SetPhy(rig.enbPhy);
        rig.enbMac->SetUlSduRxCallback(MakeCallback(&UlSduRxObserver::HandleUlSdu, &ulRx));

        rig.uePhy = CreateObject<NbIotUePhy>();
        rig.uePhy->SetCellId(1);
        rig.uePhy->SetImsi(ueImsi);
        rig.uePhy->SetDlCenterFrequencyHz(dlFreqHz);
        rig.uePhy->SetUlCenterFrequencyHz(ulFreqHz);
        rig.uePhy->SetTxPowerDbm(ueTxDbm);
        rig.uePhy->SetNoiseFigureDb(ueNfDb);
        rig.uePhy->SetMobility(ueMob);
        rig.uePhy->SetChannel(rig.dlChan);
        rig.uePhy->SetTxChannel(rig.ulChan);
        rig.uePhy->GetErrorModel()->AssignStreams(seedBase + 1);

        rig.ueRrc = CreateObject<NbIotUeRrc>();
        rig.ueRrc->SetPhy(rig.uePhy);

        rig.ueMac = CreateObject<NbIotUeMac>();
        rig.ueMac->SetImsi(ueImsi);
        rig.ueMac->SetForcedCeLevel(ceLevel);
        rig.ueMac->SetPhy(rig.uePhy);
        rig.ueMac->SetRrc(rig.ueRrc);
        rig.ueMac->AssignStreams(seedBase + 2);
        rig.ueMac->SetDlSduRxCallback(MakeCallback(&DlSduRxObserver::HandleDlSdu, &dlRx));

        cleanup.Track(rig.enbMac);
        cleanup.Track(rig.enbPhy);
        cleanup.Track(rig.ueMac);
        cleanup.Track(rig.ueRrc);
        cleanup.Track(rig.uePhy);
        cleanup.Track(rig.dlChan);
        cleanup.Track(rig.ulChan);

        dlObs.dlLoss = rig.dlLoss;
        dlObs.dlNormalDb = rig.dlNormalLossDb;
        dlObs.dlJamDb = rig.dlJamLossDb;

        rig.dlChan->TraceConnectWithoutContext("TxSigParams",
                                               MakeCallback(&DlAirAndJamObserver::OnDlTx, &dlObs));
        rig.ulChan->TraceConnectWithoutContext("TxSigParams",
                                               MakeCallback(&UlAirObserver::OnUlTx, &ulObs));
        return rig;
    }

    /**
     * @brief Verify default CE2 DL new-TX deferred by a 1,536 ms UL burst does not fire a
     * premature ACK timeout (~408 ms) under default MaxHarqRetx=3 on a 0% BLER channel.
     */
    void VerifyCe2DlNewTxDeferredByUlBurstNoPrematureTimeout()
    {
        DlSduRxObserver dlRx;
        UlSduRxObserver ulRx;
        DlAirAndJamObserver dlObs;
        UlAirObserver ulObs;
        SimulatorCleanupGuard cleanup;

        constexpr uint64_t ueImsi = 1;
        constexpr uint32_t ulPayloadBytes = 12;
        constexpr uint32_t dlPayloadBytes = 16;

        TerrestrialRig rig = BuildTerrestrialRig(ueImsi,
                                                 NbIotCoverageLevel::CE2,
                                                 2,
                                                 3,
                                                 960,
                                                 dlRx,
                                                 ulRx,
                                                 dlObs,
                                                 ulObs,
                                                 cleanup);

        bool dlQueued = false;
        Time dlEnqueueTime = Seconds(0);
        bool sampledBeforeAirTx = false;
        NbIotHarqStats statsBeforeAirTx{};

        // Once the UE's CE2 UL grant DCI_N0 begins (booking a 1,536 ms UL burst in
        // ueUlTxWindows), enqueue a 16-byte DL SDU 25 ms later after m_dlBusyUntil has elapsed.
        dlObs.onDciN0 = [&](size_t count, Time /* txTime */) {
            if (count != 1u || dlQueued)
            {
                return;
            }
            dlQueued = true;
            Simulator::Schedule(MilliSeconds(25), [&]() {
                dlEnqueueTime = Simulator::Now();
                rig.enbMac->EnqueueDlSdu(ueImsi, Create<Packet>(dlPayloadBytes));
            });
            // Sample >1 s after DL enqueue (well past the 408 ms pre-deferral timeout), still
            // before the deferred SendNpdcch starts after the 1,536 ms UL burst finishes.
            Simulator::Schedule(MilliSeconds(1500), [&]() {
                sampledBeforeAirTx = true;
                statsBeforeAirTx = rig.enbMac->GetAggregateDlHarqStats();
            });
        };

        rig.uePhy->StartOperation();
        rig.enbPhy->StartOperation();

        Simulator::Schedule(MilliSeconds(50),
                            &NbIotUeMac::EnqueueUlSdu,
                            rig.ueMac,
                            Create<Packet>(ulPayloadBytes));

        Simulator::Stop(Seconds(8.0));
        Simulator::Run();
        dlObs.onDciN0 = nullptr;

        const NbIotHarqStats dlStats = rig.enbMac->GetAggregateDlHarqStats();

        NS_TEST_ASSERT_MSG_EQ(rig.ueMac->IsConnected(),
                              true,
                              "CE2 UE must complete initial RA and stay connected");
        NS_TEST_ASSERT_MSG_EQ(dlQueued,
                              true,
                              "CE2 eNB must schedule DCI_N0 UL grant triggering DL enqueue");
        NS_TEST_ASSERT_MSG_EQ(sampledBeforeAirTx,
                              true,
                              "Pre-TX HARQ snapshot must execute before deferred DL transmission");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(ulObs.ulDataEndTimes.size(),
                                    1u,
                                    "CE2 UE must transmit 1,536 ms NPUSCH_F1 UL burst");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(dlObs.unicastDlNpdcchTimes.size(),
                                    1u,
                                    "eNB must transmit deferred CE2 unicast DL NPDCCH");

        if (!dlObs.unicastDlNpdcchTimes.empty() && !ulObs.ulDataEndTimes.empty())
        {
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                dlObs.unicastDlNpdcchTimes[0],
                ulObs.ulDataEndTimes[0],
                "Deferred CE2 DL NPDCCH must start after the 1,536 ms UL burst ends");
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                dlObs.unicastDlNpdcchTimes[0] - dlEnqueueTime,
                MilliSeconds(1500),
                "CE2 DL transmission must be deferred by >= 1,500 ms past the 1,536 ms UL burst");
        }

        NS_TEST_EXPECT_MSG_EQ(statsBeforeAirTx.newTxCount,
                              1u,
                              "Exactly 1 DL TB must be queued before air TX");
        NS_TEST_EXPECT_MSG_EQ(
            statsBeforeAirTx.nackCount,
            0u,
            "OnAckTimeout must NOT fire before deferred CE2 DL SendNpdcch transmits on the air");
        NS_TEST_EXPECT_MSG_EQ(
            statsBeforeAirTx.retxCount,
            0u,
            "No spurious DL HARQ retx may be scheduled before deferred CE2 DL transmits");
        NS_TEST_EXPECT_MSG_EQ(statsBeforeAirTx.droppedCount,
                              0u,
                              "Deferred CE2 DL TB must not be dropped before air TX");

        NS_TEST_EXPECT_MSG_EQ(ulRx.rxPackets, 1u, "CE2 UL SDU must be delivered intact");
        NS_TEST_EXPECT_MSG_EQ(ulRx.rxBytes, ulPayloadBytes, "CE2 UL SDU byte count must match");
        NS_TEST_EXPECT_MSG_EQ(dlRx.rxPackets, 1u, "CE2 DL SDU must be delivered exactly once");
        NS_TEST_EXPECT_MSG_EQ(dlRx.rxBytes, dlPayloadBytes, "CE2 DL SDU byte count must match");
        NS_TEST_EXPECT_MSG_EQ(dlObs.unicastDlNpdcchTimes.size(),
                              1u,
                              "0% BLER CE2 DL transfer must transmit exactly 1 unicast NPDCCH");
        NS_TEST_EXPECT_MSG_EQ(dlObs.unicastDlNpdschTimes.size(),
                              1u,
                              "0% BLER CE2 DL transfer must transmit exactly 1 unicast NPDSCH");
        NS_TEST_EXPECT_MSG_EQ(ulObs.feedbacks.size(),
                              1u,
                              "0% BLER CE2 DL transfer must trigger exactly 1 NPUSCH_F2 ACK");
        if (!ulObs.feedbacks.empty())
        {
            NS_TEST_EXPECT_MSG_EQ(ulObs.feedbacks[0].ack,
                                  true,
                                  "UE NPUSCH_F2 feedback for CE2 DL TB must be ACK");
        }
        NS_TEST_EXPECT_MSG_EQ(dlStats.newTxCount, 1u, "CE2 DL newTxCount must be 1");
        NS_TEST_EXPECT_MSG_EQ(dlStats.ackCount, 1u, "CE2 DL ackCount must be 1");
        NS_TEST_EXPECT_MSG_EQ(dlStats.nackCount,
                              0u,
                              "0% BLER deferred CE2 DL TB must record 0 spurious NACKs");
        NS_TEST_EXPECT_MSG_EQ(dlStats.retxCount,
                              0u,
                              "0% BLER deferred CE2 DL TB must record 0 spurious retransmissions");
        NS_TEST_EXPECT_MSG_EQ(dlStats.droppedCount, 0u, "CE2 DL droppedCount must be 0");
    }

    /**
     * @brief Verify pure-DL multi-segment transfer in CE2 (no concurrent UL data) does not suffer
     * a premature ACK timeout on Segment 1 when Segment 0's predicted 128 ms NPUSCH Format 2 ACK
     * window defers Segment 1 by ~145 ms past m_dlBusyUntil (> 120 ms margin).
     */
    void VerifyCe2PureDlMultiSegmentAckWindowDeferralNoPrematureTimeout()
    {
        DlSduRxObserver dlRx;
        UlSduRxObserver ulRx;
        DlAirAndJamObserver dlObs;
        UlAirObserver ulObs;
        SimulatorCleanupGuard cleanup;

        constexpr uint64_t ueImsi = 1;
        constexpr uint32_t dlPayloadBytes = 32; // Splits into 2 CE2 DL segments (18 B + 14 B)

        TerrestrialRig rig = BuildTerrestrialRig(ueImsi,
                                                 NbIotCoverageLevel::CE2,
                                                 2,
                                                 3,
                                                 963,
                                                 dlRx,
                                                 ulRx,
                                                 dlObs,
                                                 ulObs,
                                                 cleanup);

        rig.uePhy->StartOperation();
        rig.enbPhy->StartOperation();

        // Connect UE via an initial 12-byte UL SDU, then wait until UL finishes completely (~3.8 s)
        // before sending a pure-DL 2-segment 32-byte SDU at t = 4.5 s.
        Simulator::Schedule(MilliSeconds(50),
                            &NbIotUeMac::EnqueueUlSdu,
                            rig.ueMac,
                            Create<Packet>(12));
        Simulator::Schedule(MilliSeconds(4500),
                            &NbIotEnbMac::EnqueueDlSdu,
                            rig.enbMac,
                            ueImsi,
                            Create<Packet>(dlPayloadBytes));

        Simulator::Stop(Seconds(8.0));
        Simulator::Run();

        const NbIotHarqStats dlStats = rig.enbMac->GetAggregateDlHarqStats();

        NS_TEST_ASSERT_MSG_EQ(ulRx.rxPackets, 1u, "Initial CE2 UL SDU must finish before DL test");
        NS_TEST_EXPECT_MSG_EQ(dlRx.rxPackets,
                              1u,
                              "Pure-DL 2-segment CE2 SDU must reassemble cleanly");
        NS_TEST_EXPECT_MSG_EQ(dlRx.rxBytes, dlPayloadBytes, "Reassembled DL bytes must equal 32");
        NS_TEST_EXPECT_MSG_EQ(dlObs.unicastDlNpdschTimes.size(),
                              2u,
                              "2-segment CE2 DL SDU on 0% BLER channel must transmit 2 NPDSCHs");
        NS_TEST_EXPECT_MSG_EQ(ulObs.feedbacks.size(),
                              2u,
                              "2-segment CE2 DL SDU must generate exactly 2 NPUSCH_F2 ACKs");
        NS_TEST_EXPECT_MSG_EQ(dlStats.newTxCount, 2u, "Pure-DL 2-segment newTxCount must be 2");
        NS_TEST_EXPECT_MSG_EQ(dlStats.ackCount, 2u, "Pure-DL 2-segment ackCount must be 2");
        NS_TEST_EXPECT_MSG_EQ(
            dlStats.nackCount,
            0u,
            "Segment 1 deferred past Segment 0 NPUSCH_F2 ACK window must record 0 spurious NACKs");
        NS_TEST_EXPECT_MSG_EQ(
            dlStats.retxCount,
            0u,
            "Segment 1 deferred past Segment 0 NPUSCH_F2 ACK window must record 0 spurious retxs");
        NS_TEST_EXPECT_MSG_EQ(dlStats.droppedCount, 0u, "Pure-DL 2-segment droppedCount must be 0");
    }

    /**
     * @brief Verify default CE1 with two stacked queued UL bursts (2 * 256 ms = 512 ms UL vs
     * ~188-236 ms pre-deferral timeout) does not suffer premature DL ACK timeout under either
     * default MaxHarqRetx=3 or MaxHarqRetx=0.
     *
     * @param maxHarqRetx Maximum HARQ retransmissions configured at eNB MAC.
     */
    void RunCe1StackedUlBurstsScenario(uint8_t maxHarqRetx)
    {
        DlSduRxObserver dlRx;
        UlSduRxObserver ulRx;
        DlAirAndJamObserver dlObs;
        UlAirObserver ulObs;
        SimulatorCleanupGuard cleanup;

        constexpr uint64_t ueImsi = 1;
        constexpr uint32_t ulPayloadBytes = 40; // Splits into 2 CE1 UL segments (2 * 256 ms)
        constexpr uint32_t dlPayloadBytes = 20; // Fits in 1 CE1 DL TB (256 bits = 32 B)

        TerrestrialRig rig = BuildTerrestrialRig(ueImsi,
                                                 NbIotCoverageLevel::CE1,
                                                 2,
                                                 maxHarqRetx,
                                                 966 + 4 * maxHarqRetx,
                                                 dlRx,
                                                 ulRx,
                                                 dlObs,
                                                 ulObs,
                                                 cleanup);

        bool dlQueued = false;
        Time dlEnqueueTime = Seconds(0);
        bool sampledBeforeAirTx = false;
        NbIotHarqStats statsBeforeAirTx{};

        // In CE1 with NumHarqProcesses=2 and a 40 B UL SDU, eNB issues two back-to-back DCI_N0
        // grants 5 ms apart, stacking two 256 ms UL bursts (~512 ms total) in ueUlTxWindows.
        dlObs.onDciN0 = [&](size_t count, Time /* txTime */) {
            if (count != 2u || dlQueued)
            {
                return;
            }
            dlQueued = true;
            Simulator::Schedule(MilliSeconds(8), [&]() {
                dlEnqueueTime = Simulator::Now();
                rig.enbMac->EnqueueDlSdu(ueImsi, Create<Packet>(dlPayloadBytes));
            });
            // Sample 320 ms after 2nd DCI_N0 (past the ~188-236 ms pre-deferral timeout, still
            // before the deferred DL TB transmits at ~530 ms).
            Simulator::Schedule(MilliSeconds(320), [&]() {
                sampledBeforeAirTx = true;
                statsBeforeAirTx = rig.enbMac->GetAggregateDlHarqStats();
            });
        };

        rig.uePhy->StartOperation();
        rig.enbPhy->StartOperation();

        Simulator::Schedule(MilliSeconds(50),
                            &NbIotUeMac::EnqueueUlSdu,
                            rig.ueMac,
                            Create<Packet>(ulPayloadBytes));

        Simulator::Stop(Seconds(4.0));
        Simulator::Run();
        dlObs.onDciN0 = nullptr;

        const NbIotHarqStats dlStats = rig.enbMac->GetAggregateDlHarqStats();

        NS_TEST_ASSERT_MSG_EQ(dlQueued,
                              true,
                              "CE1 eNB must issue 2 stacked DCI_N0 grants for 40 B UL SDU");
        NS_TEST_ASSERT_MSG_EQ(sampledBeforeAirTx,
                              true,
                              "CE1 pre-TX snapshot must execute before deferred DL TX");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(dlObs.unicastDlNpdcchTimes.size(),
                                    1u,
                                    "CE1 eNB must transmit deferred unicast DL NPDCCH");
        if (!dlObs.unicastDlNpdcchTimes.empty())
        {
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                dlObs.unicastDlNpdcchTimes[0] - dlEnqueueTime,
                MilliSeconds(480),
                "CE1 DL TB must be deferred >= 480 ms past both stacked 256 ms UL bursts");
        }

        NS_TEST_EXPECT_MSG_EQ(statsBeforeAirTx.nackCount,
                              0u,
                              "CE1 OnAckTimeout must not fire before deferred DL transmits");
        NS_TEST_EXPECT_MSG_EQ(statsBeforeAirTx.retxCount,
                              0u,
                              "CE1 must not schedule spurious retx before deferred DL transmits");
        NS_TEST_EXPECT_MSG_EQ(statsBeforeAirTx.droppedCount,
                              0u,
                              "CE1 must not drop deferred DL TB before it transmits");

        NS_TEST_EXPECT_MSG_EQ(ulRx.rxPackets, 1u, "CE1 2-segment UL SDU must deliver intact");
        NS_TEST_EXPECT_MSG_EQ(ulRx.rxBytes, ulPayloadBytes, "CE1 UL bytes must equal 40");
        NS_TEST_EXPECT_MSG_EQ(dlRx.rxPackets, 1u, "CE1 DL SDU must deliver once");
        NS_TEST_EXPECT_MSG_EQ(dlRx.rxBytes, dlPayloadBytes, "CE1 DL bytes must equal 20");
        NS_TEST_EXPECT_MSG_EQ(dlObs.unicastDlNpdschTimes.size(),
                              1u,
                              "CE1 0% BLER deferred DL TB must transmit exactly 1 NPDSCH");
        NS_TEST_EXPECT_MSG_EQ(ulObs.feedbacks.size(),
                              1u,
                              "CE1 0% BLER deferred DL TB must trigger exactly 1 NPUSCH_F2 ACK");
        NS_TEST_EXPECT_MSG_EQ(dlStats.newTxCount, 1u, "CE1 DL newTxCount must be 1");
        NS_TEST_EXPECT_MSG_EQ(dlStats.ackCount, 1u, "CE1 DL ackCount must be 1");
        NS_TEST_EXPECT_MSG_EQ(dlStats.nackCount, 0u, "CE1 DL nackCount must be 0");
        NS_TEST_EXPECT_MSG_EQ(dlStats.retxCount, 0u, "CE1 DL retxCount must be 0");
        NS_TEST_EXPECT_MSG_EQ(dlStats.droppedCount, 0u, "CE1 DL droppedCount must be 0");
    }

    /**
     * @brief Verify MaxHarqRetx=0 under CE2 UL deferral neither prematurely drops TB A nor frees
     * HARQ 0 before TB A transmits, preventing zombie NPDCCH/NPDSCH bursts whose NPUSCH Format 2
     * HARQ-ACK (carrying harqId without NDI) would falsely ACK a subsequent TB B on HARQ 0.
     */
    void VerifyCe2MaxRetx0NoPrematureDropOrZombieFalseAck()
    {
        // Part A: Single CE2 DL SDU under MaxHarqRetx=0 on 0% BLER channel must not drop.
        {
            DlSduRxObserver dlRx;
            UlSduRxObserver ulRx;
            DlAirAndJamObserver dlObs;
            UlAirObserver ulObs;
            SimulatorCleanupGuard cleanup;

            constexpr uint64_t ueImsi = 1;
            TerrestrialRig rig = BuildTerrestrialRig(ueImsi,
                                                     NbIotCoverageLevel::CE2,
                                                     1,
                                                     0,
                                                     978,
                                                     dlRx,
                                                     ulRx,
                                                     dlObs,
                                                     ulObs,
                                                     cleanup);

            bool dlQueued = false;
            dlObs.onDciN0 = [&](size_t count, Time /* txTime */) {
                if (count != 1u || dlQueued)
                {
                    return;
                }
                dlQueued = true;
                Simulator::Schedule(MilliSeconds(25), [&]() {
                    rig.enbMac->EnqueueDlSdu(ueImsi, Create<Packet>(16));
                });
            };

            rig.uePhy->StartOperation();
            rig.enbPhy->StartOperation();

            Simulator::Schedule(MilliSeconds(50),
                                &NbIotUeMac::EnqueueUlSdu,
                                rig.ueMac,
                                Create<Packet>(12));

            Simulator::Stop(Seconds(8.0));
            Simulator::Run();
            dlObs.onDciN0 = nullptr;

            const NbIotHarqStats dlStats = rig.enbMac->GetAggregateDlHarqStats();

            NS_TEST_ASSERT_MSG_EQ(dlQueued, true, "Part A CE2 UL grant must fire");
            NS_TEST_EXPECT_MSG_EQ(dlRx.rxPackets, 1u, "Part A MaxHarqRetx=0 DL SDU must deliver");
            NS_TEST_EXPECT_MSG_EQ(dlStats.newTxCount, 1u, "Part A newTxCount must be 1");
            NS_TEST_EXPECT_MSG_EQ(dlStats.ackCount,
                                  1u,
                                  "Part A MaxHarqRetx=0 deferred DL TB must be cleanly ACKed");
            NS_TEST_EXPECT_MSG_EQ(dlStats.nackCount,
                                  0u,
                                  "Part A MaxHarqRetx=0 deferred DL TB must not time out");
            NS_TEST_EXPECT_MSG_EQ(
                dlStats.droppedCount,
                0u,
                "Part A MaxHarqRetx=0 deferred DL TB must not be dropped before air TX");
        }

        // Part B: 3 DL SDUs (TB A clean, TB B jammed NPDSCH -> genuine NACK, TB C clean) with
        // NumHarqProcesses=1 and MaxHarqRetx=0. Proves TB A does not drop early, HARQ 0 is not
        // reused for TB B prior to TB A's ACK, TB A's NPUSCH_F2 ACK cannot falsely ACK TB B and
        // allocate TB C early, and TB B's NACK drops TB B rather than falsely dropping TB C.
        {
            DlSduRxObserver dlRx;
            UlSduRxObserver ulRx;
            DlAirAndJamObserver dlObs;
            UlAirObserver ulObs;
            SimulatorCleanupGuard cleanup;

            constexpr uint64_t ueImsi = 1;
            TerrestrialRig rig = BuildTerrestrialRig(ueImsi,
                                                     NbIotCoverageLevel::CE2,
                                                     1,
                                                     0,
                                                     981,
                                                     dlRx,
                                                     ulRx,
                                                     dlObs,
                                                     ulObs,
                                                     cleanup);

            // Jam ONLY TB B's unicast DL-SCH NPDSCH (2nd unicast DL-SCH NPDSCH on the air, leaving
            // TB B's NPDCCH clean so UE tracks TB B's toggled NDI and sends an NPUSCH_F2 NACK).
            dlObs.jamNpdschOrdinal = 2;

            bool dlQueued = false;
            bool sampledBeforeTbA = false;
            bool sampledAtTbBStart = false;
            bool sampledDuringTbB = false;
            NbIotHarqStats statsBeforeTbA{};
            NbIotHarqStats statsAtTbBStart{};
            NbIotHarqStats statsDuringTbB{};

            dlObs.onDciN0 = [&](size_t count, Time /* txTime */) {
                if (count != 1u || dlQueued)
                {
                    return;
                }
                dlQueued = true;
                Simulator::Schedule(MilliSeconds(25), [&]() {
                    rig.enbMac->EnqueueDlSdu(ueImsi, Create<Packet>(14)); // TB A (clean)
                    rig.enbMac->EnqueueDlSdu(ueImsi, Create<Packet>(15)); // TB B (jammed NPDSCH)
                    rig.enbMac->EnqueueDlSdu(ueImsi, Create<Packet>(16)); // TB C (clean)
                });
                Simulator::Schedule(MilliSeconds(1500), [&]() {
                    sampledBeforeTbA = true;
                    statsBeforeTbA = rig.enbMac->GetAggregateDlHarqStats();
                });
            };

            dlObs.onUnicastDlNpdcch = [&](size_t count, Time /* txTime */, const NbIotDci& /* d */) {
                if (count == 2u)
                {
                    sampledAtTbBStart = true;
                    statsAtTbBStart = rig.enbMac->GetAggregateDlHarqStats();
                    Simulator::Schedule(MilliSeconds(50), [&]() {
                        sampledDuringTbB = true;
                        statsDuringTbB = rig.enbMac->GetAggregateDlHarqStats();
                    });
                }
            };

            rig.uePhy->StartOperation();
            rig.enbPhy->StartOperation();

            Simulator::Schedule(MilliSeconds(50),
                                &NbIotUeMac::EnqueueUlSdu,
                                rig.ueMac,
                                Create<Packet>(12));

            Simulator::Stop(Seconds(8.0));
            Simulator::Run();
            dlObs.onDciN0 = nullptr;
            dlObs.onUnicastDlNpdcch = nullptr;

            const NbIotHarqStats dlStats = rig.enbMac->GetAggregateDlHarqStats();

            NS_TEST_ASSERT_MSG_EQ(dlQueued, true, "Part B CE2 UL grant must fire");
            NS_TEST_ASSERT_MSG_EQ(sampledBeforeTbA,
                                  true,
                                  "Part B pre-TB-A snapshot must execute");
            NS_TEST_ASSERT_MSG_EQ(dlObs.jammedNpdsch,
                                  true,
                                  "Part B jammer must intercept TB B unicast DL NPDSCH");
            NS_TEST_ASSERT_MSG_EQ(sampledAtTbBStart,
                                  true,
                                  "Part B snapshot at TB B NPDCCH start must execute");
            NS_TEST_ASSERT_MSG_EQ(sampledDuringTbB,
                                  true,
                                  "Part B snapshot during TB B flight must execute");
            NS_TEST_ASSERT_MSG_EQ(dlObs.unicastDlNpdcchTimes.size(),
                                  3u,
                                  "Part B must transmit exactly 3 unicast DL NPDCCHs (A, B, C)");
            NS_TEST_ASSERT_MSG_EQ(ulObs.feedbacks.size(),
                                  3u,
                                  "UE must send 3 NPUSCH_F2 feedbacks (TB A ACK, TB B NACK, TB C "
                                  "ACK)");

            // Snapshot 1: Before TB A even starts transmitting, HARQ 0 must still hold TB A.
            NS_TEST_EXPECT_MSG_EQ(
                statsBeforeTbA.newTxCount,
                1u,
                "HARQ 0 must not be freed early to allocate TB B before TB A transmits");
            NS_TEST_EXPECT_MSG_EQ(statsBeforeTbA.droppedCount,
                                  0u,
                                  "TB A must not be prematurely dropped before air TX");
            NS_TEST_EXPECT_MSG_EQ(statsBeforeTbA.nackCount,
                                  0u,
                                  "TB A must not prematurely time out before air TX");

            // Snapshot 2: When TB B begins on air, TB A must be ACKed and TB C must not be
            // allocated yet (no zombie TB A ACK falsely ACKing TB B before TB B transmits).
            NS_TEST_EXPECT_MSG_EQ(
                statsAtTbBStart.newTxCount,
                2u,
                "TB C must not already be allocated when TB B starts transmitting on air");
            NS_TEST_EXPECT_MSG_EQ(statsAtTbBStart.ackCount,
                                  1u,
                                  "Only TB A must be ACKed when TB B starts transmitting");
            NS_TEST_EXPECT_MSG_EQ(statsAtTbBStart.droppedCount,
                                  0u,
                                  "Zero drops must have occurred before TB B fails");
            NS_TEST_EXPECT_MSG_EQ(statsAtTbBStart.nackCount,
                                  0u,
                                  "Zero NACKs must have occurred before TB B fails");

            // Snapshot 3: 50 ms into TB B, HARQ 0 must remain busy holding TB B (not freed by
            // a zombie ACK from TB A).
            NS_TEST_EXPECT_MSG_EQ(
                statsDuringTbB.newTxCount,
                2u,
                "HARQ 0 must remain busy with TB B until TB B's own NACK arrives");
            NS_TEST_EXPECT_MSG_EQ(statsDuringTbB.droppedCount,
                                  0u,
                                  "TB B must not drop before its NPDSCH fails");

            // Timing & feedback invariants: TB B starts strictly after TB A's ACK finishes, and
            // TB C starts strictly after TB B's NACK finishes.
            if (dlObs.unicastDlNpdcchTimes.size() >= 3u && ulObs.feedbackEndTimes.size() >= 2u)
            {
                NS_TEST_EXPECT_MSG_GT_OR_EQ(
                    dlObs.unicastDlNpdcchTimes[1],
                    ulObs.feedbackEndTimes[0],
                    "TB B must transmit only after TB A's NPUSCH_F2 HARQ-ACK completes");
                NS_TEST_EXPECT_MSG_GT_OR_EQ(
                    dlObs.unicastDlNpdcchTimes[2],
                    ulObs.feedbackEndTimes[1],
                    "TB C must transmit only after TB B's NPUSCH_F2 HARQ-NACK completes");
            }
            if (ulObs.feedbacks.size() >= 3u)
            {
                NS_TEST_EXPECT_MSG_EQ(ulObs.feedbacks[0].ack, true, "TB A feedback must be ACK");
                NS_TEST_EXPECT_MSG_EQ(ulObs.feedbacks[1].ack, false, "TB B feedback must be NACK");
                NS_TEST_EXPECT_MSG_EQ(ulObs.feedbacks[2].ack, true, "TB C feedback must be ACK");
            }

            NS_TEST_EXPECT_MSG_EQ(dlRx.rxPackets,
                                  2u,
                                  "UE must deliver TB A and TB C (and not jammed TB B)");
            if (dlRx.sizes.size() >= 2u)
            {
                NS_TEST_EXPECT_MSG_EQ(dlRx.sizes[0], 14u, "First delivered SDU must be TB A (14 B)");
                NS_TEST_EXPECT_MSG_EQ(dlRx.sizes[1],
                                      16u,
                                      "Second delivered SDU must be TB C (16 B)");
            }
            NS_TEST_EXPECT_MSG_EQ(dlStats.newTxCount, 3u, "Final newTxCount must be 3");
            NS_TEST_EXPECT_MSG_EQ(
                dlStats.ackCount,
                2u,
                "Final ackCount must be 2 (TB A and TB C; TB B NACK must not drop TB C)");
            NS_TEST_EXPECT_MSG_EQ(dlStats.nackCount, 1u, "Final nackCount must be 1 (jammed TB B)");
            NS_TEST_EXPECT_MSG_EQ(dlStats.droppedCount,
                                  1u,
                                  "Final droppedCount must be 1 (jammed TB B only)");
        }
    }

    /**
     * @brief Verify NbIotEnbMac::RunScheduler DL retransmission path (RecordRetx) computes
     * ackTimeout from post-reservation txStart when a CE2 UL burst defers DL Retx #1.
     *
     * @param maxHarqRetx Maximum HARQ retransmissions (tested for 1 and 3).
     */
    void RunDlRetxDeferredByUlBurstScenario(uint8_t maxHarqRetx)
    {
        DlSduRxObserver dlRx;
        UlSduRxObserver ulRx;
        DlAirAndJamObserver dlObs;
        UlAirObserver ulObs;
        SimulatorCleanupGuard cleanup;

        constexpr uint64_t ueImsi = 1;
        constexpr uint32_t ulPayloadBytes = 12;
        constexpr uint32_t dlPayloadBytes = 16;

        TerrestrialRig rig = BuildTerrestrialRig(ueImsi,
                                                 NbIotCoverageLevel::CE2,
                                                 2,
                                                 maxHarqRetx,
                                                 984 + 4 * maxHarqRetx,
                                                 dlRx,
                                                 ulRx,
                                                 dlObs,
                                                 ulObs,
                                                 cleanup);

        // Jam ONLY Attempt 1's unicast DL NPDSCH (leaving NPDCCH clean) so UE sends a genuine
        // NPUSCH_F2 NACK, triggering NbIotEnbMac::RunScheduler's RecordRetx branch while the
        // concurrent 1,536 ms CE2 UL burst is already reserved in ueUlTxWindows.
        dlObs.jamNpdschOrdinal = 1;

        bool queuedDuringMsg3 = false;
        bool sampledBeforeRetxAirTx = false;
        NbIotHarqStats statsBeforeRetxAirTx{};

        ulObs.onMsg3Start = [&](size_t count, Time /* txTime */) {
            if (count != 1u || queuedDuringMsg3)
            {
                return;
            }
            queuedDuringMsg3 = true;
            // Enqueue DL SDU while Msg3 is in flight: buffered in m_pendingDl and flushed on
            // Msg3 arrival so RunScheduler schedules DL Attempt 1 and the 1,536 ms UL grant in
            // the same tick (with UL burst queued right behind Attempt 1's NPUSCH_F2 window).
            Simulator::Schedule(MilliSeconds(20), [&]() {
                rig.enbMac->EnqueueDlSdu(ueImsi, Create<Packet>(dlPayloadBytes));
            });
        };

        ulObs.onFeedbackStart = [&](size_t count, Time /* start */, Time end, bool ack) {
            if (count == 1u && !ack)
            {
                // Sample 800 ms after Attempt 1's NACK finishes (well past the buggy ~430 ms retx
                // timeout, still before deferred DL Retx #1 starts at +1,570 ms).
                const Time delayToSample = (end - Simulator::Now()) + MilliSeconds(800);
                Simulator::Schedule(delayToSample, [&]() {
                    sampledBeforeRetxAirTx = true;
                    statsBeforeRetxAirTx = rig.enbMac->GetAggregateDlHarqStats();
                });
            }
        };

        rig.uePhy->StartOperation();
        rig.enbPhy->StartOperation();

        Simulator::Schedule(MilliSeconds(50),
                            &NbIotUeMac::EnqueueUlSdu,
                            rig.ueMac,
                            Create<Packet>(ulPayloadBytes));

        Simulator::Stop(Seconds(8.0));
        Simulator::Run();
        ulObs.onMsg3Start = nullptr;
        ulObs.onFeedbackStart = nullptr;

        const NbIotHarqStats dlStats = rig.enbMac->GetAggregateDlHarqStats();

        NS_TEST_ASSERT_MSG_EQ(queuedDuringMsg3, true, "Msg3 hook must enqueue DL SDU");
        NS_TEST_ASSERT_MSG_EQ(dlObs.jammedNpdsch,
                              true,
                              "Jammer must corrupt Attempt 1 unicast DL NPDSCH");
        NS_TEST_ASSERT_MSG_EQ(sampledBeforeRetxAirTx,
                              true,
                              "Pre-retx-TX snapshot must execute after Attempt 1 NACK");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(dlObs.unicastDlNpdcchTimes.size(),
                                    2u,
                                    "eNB must transmit Attempt 1 and deferred DL Retx #1");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(ulObs.feedbacks.size(),
                                    2u,
                                    "UE must send NACK for Attempt 1 and ACK for Retx #1");

        if (ulObs.feedbacks.size() >= 2u)
        {
            NS_TEST_EXPECT_MSG_EQ(ulObs.feedbacks[0].ack,
                                  false,
                                  "Attempt 1 jammed NPDSCH must produce genuine NPUSCH_F2 NACK");
            NS_TEST_EXPECT_MSG_EQ(ulObs.feedbacks[1].ack,
                                  true,
                                  "Retx #1 clean NPDSCH must produce NPUSCH_F2 ACK");
        }
        if (dlObs.unicastDlNpdcchTimes.size() >= 2u && !ulObs.feedbackEndTimes.empty())
        {
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                dlObs.unicastDlNpdcchTimes[1] - ulObs.feedbackEndTimes[0],
                MilliSeconds(1500),
                "DL Retx #1 must be deferred >= 1,500 ms past the 1,536 ms UL burst");
        }

        NS_TEST_EXPECT_MSG_EQ(statsBeforeRetxAirTx.retxCount,
                              1u,
                              "Exactly 1 retx must be scheduled before deferred Retx #1 transmits");
        NS_TEST_EXPECT_MSG_EQ(
            statsBeforeRetxAirTx.nackCount,
            1u,
            "RecordRetx ackTimeout must NOT fire prematurely before deferred Retx #1 transmits");
        NS_TEST_EXPECT_MSG_EQ(
            statsBeforeRetxAirTx.droppedCount,
            0u,
            "Deferred DL Retx #1 must NOT be dropped before transmitting on the air");

        NS_TEST_EXPECT_MSG_EQ(ulRx.rxPackets, 1u, "Concurrent CE2 UL SDU must deliver intact");
        NS_TEST_EXPECT_MSG_EQ(dlRx.rxPackets, 1u, "Retransmitted CE2 DL SDU must deliver once");
        NS_TEST_EXPECT_MSG_EQ(dlRx.rxBytes, dlPayloadBytes, "DL SDU byte count must match");
        NS_TEST_EXPECT_MSG_EQ(dlObs.unicastDlNpdcchTimes.size(),
                              2u,
                              "Only Attempt 1 and Retx #1 NPDCCH must transmit (no spurious Retx #2)");
        NS_TEST_EXPECT_MSG_EQ(dlObs.unicastDlNpdschTimes.size(),
                              2u,
                              "Only Attempt 1 and Retx #1 NPDSCH must transmit");
        NS_TEST_EXPECT_MSG_EQ(ulObs.feedbacks.size(),
                              2u,
                              "Exactly 2 NPUSCH_F2 feedbacks (1 NACK + 1 ACK) must transmit");
        NS_TEST_EXPECT_MSG_EQ(dlStats.newTxCount, 1u, "DL newTxCount must be 1");
        NS_TEST_EXPECT_MSG_EQ(dlStats.nackCount,
                              1u,
                              "Only Attempt 1 genuine NACK must be counted (no retx timeout NACK)");
        NS_TEST_EXPECT_MSG_EQ(dlStats.retxCount,
                              1u,
                              "Exactly 1 DL HARQ retransmission must be counted");
        NS_TEST_EXPECT_MSG_EQ(dlStats.droppedCount, 0u, "DL droppedCount must be 0");
        NS_TEST_EXPECT_MSG_EQ(dlStats.ackCount, 1u, "DL ackCount must be 1");
    }

    /**
     * @brief Verify ReserveDlSlot deferral by booked PHY broadcast slots (FindNextFreeDlTime /
     * long SIB31-NB broadcasts) arms post-reservation ackTimeout for both DL new-TX and DL retx
     * with zero overlapping UE UL TX windows.
     */
    void VerifyDlDeferredByBookedPhyBroadcastSlotNoPrematureTimeout()
    {
        DlSduRxObserver dlRx;
        UlSduRxObserver ulRx;
        DlAirAndJamObserver dlObs;
        UlAirObserver ulObs;
        SimulatorCleanupGuard cleanup;

        constexpr uint64_t ueImsi = 1;
        constexpr uint32_t dlPayloadBytes = 32;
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
        const double dlNormalLossDb = enbTxDbm - (dlNoiseDbm + 20.0);
        const double dlJamLossDb = enbTxDbm - (dlNoiseDbm - 45.0);
        const double ulNormalLossDb = ueTxDbm - (ulNoiseDbm + 20.0);

        auto satNode = CreateObject<Node>();
        auto ueNode = CreateObject<Node>();
        NbIotHelper::InstallLeoSatelliteMobility(satNode, 600.0, 53.0, 0.0, 0.0);
        NbIotHelper::InstallGroundGeocentricMobility(ueNode, 0.0, 0.0, 0.0);
        auto satMob = satNode->GetObject<MobilityModel>();
        auto ueMob = ueNode->GetObject<MobilityModel>();

        auto ntnModel = CreateObject<NbIotNtnModel>();
        ntnModel->SetPayloadMode(NbIotNtnPayloadMode::NTN_REGENERATIVE);
        ntnModel->SetOrbitType(NbIotNtnOrbitType::LEO);
        ntnModel->SetSatelliteMobility(satMob);
        ntnModel->SetCarrierFrequencyHz(ulFreqHz);
        ntnModel->SetGnssPreCompensationEnabled(true);
        ntnModel->SetAttribute("GnssPositionErrorStdM", DoubleValue(0.0));
        ntnModel->SetAttribute("OscillatorDriftPpm", DoubleValue(0.0));
        ntnModel->SetAttribute("UlSyncValidityDuration", TimeValue(Seconds(30.0)));
        ntnModel->AssignStreams(996);

        auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
        auto ulChannel = CreateObject<MultiModelSpectrumChannel>();
        auto delayModel = CreateObject<ConstantSpeedPropagationDelayModel>();
        auto dlLoss = CreateObject<MatrixPropagationLossModel>();
        auto ulLoss = CreateObject<MatrixPropagationLossModel>();
        dlLoss->SetDefaultLoss(dlNormalLossDb);
        ulLoss->SetDefaultLoss(ulNormalLossDb);
        dlChannel->SetPropagationDelayModel(delayModel);
        dlChannel->AddPropagationLossModel(dlLoss);
        ulChannel->SetPropagationDelayModel(delayModel);
        ulChannel->AddPropagationLossModel(ulLoss);

        // Configure 64 SIB31-NB repetitions -> 8 SF * 64 = 512 ms booked PHY broadcast slot
        // repeating every 1,000 ms (t = 1 ms, 1,001 ms, 2,001 ms).
        auto enbPhy = CreateObject<NbIotEnbPhy>();
        enbPhy->SetAttribute("BeaconPeriod", TimeValue(MilliSeconds(1000)));
        enbPhy->SetAttribute("Sib31Repetitions", UintegerValue(64));
        enbPhy->SetCellId(1);
        enbPhy->SetDlCenterFrequencyHz(dlFreqHz);
        enbPhy->SetUlCenterFrequencyHz(ulFreqHz);
        enbPhy->SetTxPowerDbm(enbTxDbm);
        enbPhy->SetNoiseFigureDb(enbNfDb);
        enbPhy->SetMobility(satMob);
        enbPhy->SetNtnModel(ntnModel);
        enbPhy->SetTxChannel(dlChannel);
        enbPhy->SetChannel(ulChannel);
        enbPhy->GetErrorModel()->AssignStreams(997);

        const auto ntnCeConfigs = NbIotSpec::GetDefaultNtnCeConfigs(NbIotNtnOrbitType::LEO);
        auto enbMac = CreateObject<NbIotEnbMac>();
        enbMac->SetCeConfigs(ntnCeConfigs);
        enbMac->SetNumHarqProcesses(2);
        enbMac->SetMaxHarqRetx(3);
        enbMac->SetPhy(enbPhy);
        enbMac->SetUlSduRxCallback(MakeCallback(&UlSduRxObserver::HandleUlSdu, &ulRx));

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
        uePhy->GetErrorModel()->AssignStreams(998);

        auto ueRrc = CreateObject<NbIotUeRrc>();
        ueRrc->SetPhy(uePhy);

        auto ueMac = CreateObject<NbIotUeMac>();
        ueMac->SetImsi(ueImsi);
        ueMac->SetCeConfigs(ntnCeConfigs);
        ueMac->SetForcedCeLevel(NbIotCoverageLevel::CE0);
        ueMac->SetPhy(uePhy);
        ueMac->SetRrc(ueRrc);
        ueMac->AssignStreams(999);
        ueMac->SetDlSduRxCallback(MakeCallback(&DlSduRxObserver::HandleDlSdu, &dlRx));

        cleanup.Track(enbMac);
        cleanup.Track(enbPhy);
        cleanup.Track(ueMac);
        cleanup.Track(ueRrc);
        cleanup.Track(uePhy);
        cleanup.Track(ntnModel);
        cleanup.Track(dlChannel);
        cleanup.Track(ulChannel);

        // Jam SDU #2 Attempt 1 NPDSCH (2nd unicast DL NPDSCH overall) so its NACK arrives right
        // after the t=2,001 ms 512 ms SIB31-NB broadcast books m_dlAirSlots.
        dlObs.dlLoss = dlLoss;
        dlObs.dlNormalDb = dlNormalLossDb;
        dlObs.dlJamDb = dlJamLossDb;
        dlObs.jamNpdschOrdinal = 2;

        dlChannel->TraceConnectWithoutContext("TxSigParams",
                                              MakeCallback(&DlAirAndJamObserver::OnDlTx, &dlObs));
        ulChannel->TraceConnectWithoutContext("TxSigParams",
                                              MakeCallback(&UlAirObserver::OnUlTx, &ulObs));

        uePhy->StartOperation();
        enbPhy->StartOperation();

        // 1) Initial RA + UL SDU completes well before t = 1,001 ms.
        Simulator::Schedule(MilliSeconds(540),
                            &NbIotUeMac::EnqueueUlSdu,
                            ueMac,
                            Create<Packet>(16));

        // 2) Part A (DL New TX): enqueue SDU #1 at t = 1,010 ms right after Beacon #2 books
        //    [1,002 ms, 1,514 ms] SIB31-NB in PHY m_dlAirSlots (buggy timeout ~156 ms vs 504 ms
        //    PHY broadcast deferral).
        NbIotHarqStats statsBeforeSdu1AirTx{};
        NbIotHarqStats statsAfterSdu1{};
        Simulator::Schedule(MilliSeconds(1010),
                            &NbIotEnbMac::EnqueueDlSdu,
                            enbMac,
                            ueImsi,
                            Create<Packet>(dlPayloadBytes));
        Simulator::Schedule(MilliSeconds(1400),
                            [&]() { statsBeforeSdu1AirTx = enbMac->GetAggregateDlHarqStats(); });
        Simulator::Schedule(MilliSeconds(1900),
                            [&]() { statsAfterSdu1 = enbMac->GetAggregateDlHarqStats(); });

        // 3) Part B (DL Retx): enqueue SDU #2 at t = 1,972 ms so Attempt 1 NPDSCH (jammed) ends at
        //    ~1,989 ms and its NPUSCH_F2 NACK reaches eNB at ~2,009 ms, right after Beacon #3
        //    books [2,002 ms, 2,514 ms] SIB31-NB in PHY m_dlAirSlots.
        NbIotHarqStats statsBeforeSdu2RetxAirTx{};
        Simulator::Schedule(MilliSeconds(1972),
                            &NbIotEnbMac::EnqueueDlSdu,
                            enbMac,
                            ueImsi,
                            Create<Packet>(dlPayloadBytes));
        Simulator::Schedule(MilliSeconds(2400),
                            [&]() { statsBeforeSdu2RetxAirTx = enbMac->GetAggregateDlHarqStats(); });

        Simulator::Stop(Seconds(3.0));
        Simulator::Run();

        const NbIotHarqStats dlStats = enbMac->GetAggregateDlHarqStats();

        NS_TEST_ASSERT_MSG_EQ(ulRx.rxPackets, 1u, "Initial LEO CE0 UL SDU must deliver");
        NS_TEST_ASSERT_MSG_EQ(dlObs.jammedNpdsch,
                              true,
                              "Jammer must corrupt SDU #2 Attempt 1 NPDSCH");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(dlObs.unicastDlNpdcchTimes.size(),
                                    3u,
                                    "SDU #1, SDU #2 Attempt 1, and SDU #2 Retx #1 must transmit");

        // Part A assertions (DL new-TX deferred by booked PHY broadcast slot)
        if (!dlObs.unicastDlNpdcchTimes.empty())
        {
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                dlObs.unicastDlNpdcchTimes[0],
                MilliSeconds(1500),
                "SDU #1 DL NPDCCH must be deferred past the 512 ms SIB31-NB broadcast slot");
        }
        NS_TEST_EXPECT_MSG_EQ(
            statsBeforeSdu1AirTx.nackCount,
            0u,
            "Booked PHY broadcast slot deferral must not trigger premature new-TX ACK timeout");
        NS_TEST_EXPECT_MSG_EQ(statsBeforeSdu1AirTx.retxCount,
                              0u,
                              "No spurious new-TX retx may occur during SIB31-NB deferral");
        NS_TEST_EXPECT_MSG_EQ(statsAfterSdu1.ackCount, 1u, "SDU #1 must be ACKed cleanly");
        NS_TEST_EXPECT_MSG_EQ(statsAfterSdu1.nackCount, 0u, "SDU #1 must have 0 NACKs");
        NS_TEST_EXPECT_MSG_EQ(statsAfterSdu1.retxCount, 0u, "SDU #1 must have 0 retxs");

        // Part B assertions (DL retx deferred by booked PHY broadcast slot)
        if (dlObs.unicastDlNpdcchTimes.size() >= 3u)
        {
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                dlObs.unicastDlNpdcchTimes[2],
                MilliSeconds(2500),
                "SDU #2 DL Retx #1 must be deferred past Beacon #3's 512 ms SIB31-NB slot");
        }
        NS_TEST_EXPECT_MSG_EQ(
            statsBeforeSdu2RetxAirTx.nackCount - statsAfterSdu1.nackCount,
            1u,
            "Booked PHY broadcast slot deferral must not trigger premature RecordRetx ACK timeout");
        NS_TEST_EXPECT_MSG_EQ(statsBeforeSdu2RetxAirTx.retxCount,
                              1u,
                              "Only 1 retx must be scheduled during Beacon #3 SIB31-NB deferral");
        NS_TEST_EXPECT_MSG_EQ(statsBeforeSdu2RetxAirTx.droppedCount,
                              0u,
                              "Deferred DL Retx #1 must not drop during SIB31-NB deferral");

        NS_TEST_EXPECT_MSG_EQ(dlRx.rxPackets, 2u, "Both DL SDUs must be delivered once");
        NS_TEST_EXPECT_MSG_EQ(dlRx.rxBytes, 2u * dlPayloadBytes, "Delivered DL bytes must match");
        NS_TEST_EXPECT_MSG_EQ(dlObs.unicastDlNpdschTimes.size(),
                              3u,
                              "Total unicast DL NPDSCH count must be exactly 3 (1 + 2)");
        NS_TEST_EXPECT_MSG_EQ(dlStats.newTxCount, 2u, "Final newTxCount must be 2");
        NS_TEST_EXPECT_MSG_EQ(dlStats.ackCount, 2u, "Final ackCount must be 2");
        NS_TEST_EXPECT_MSG_EQ(dlStats.nackCount,
                              1u,
                              "Final nackCount must equal 1 (only jammed SDU #2 Attempt 1)");
        NS_TEST_EXPECT_MSG_EQ(dlStats.retxCount, 1u, "Final retxCount must equal 1");
        NS_TEST_EXPECT_MSG_EQ(dlStats.droppedCount, 0u, "Final droppedCount must be 0");
    }

    /**
     * @brief Run a Rel-17 NTN Transparent CE1 or CE2 DL-deferred-by-UL-burst scenario and verify
     * zero premature DL HARQ ACK timeouts or spurious retransmissions on a 0% BLER channel.
     *
     * @param orbitType NTN orbit class (LEO or GEO).
     * @param ceLevel Coverage enhancement level (CE1 or CE2).
     * @param ulPayloadBytes UL SDU payload size (bytes).
     * @param dlPayloadBytes DL SDU payload size (bytes).
     * @param triggerGrantOrdinal 1-based DCI_N0 ordinal after which DL SDU is enqueued.
     * @param enqueueDelayAfterDciMs Delay after the trigger DCI_N0 satellite TX before enqueueing
     * the DL SDU (ms).
     * @param minExpectedDeferralMs Minimum expected deferral between DL enqueue and air TX (ms).
     * @param stopTime Simulation stop duration.
     * @param seedBase Base RNG stream seed for this run.
     */
    void RunNtnTransparentCeDeferredDlScenario(NbIotNtnOrbitType orbitType,
                                             NbIotCoverageLevel ceLevel,
                                             uint32_t ulPayloadBytes,
                                             uint32_t dlPayloadBytes,
                                             size_t triggerGrantOrdinal,
                                             uint32_t enqueueDelayAfterDciMs,
                                             uint32_t minExpectedDeferralMs,
                                             Time stopTime,
                                             int64_t seedBase)
    {
        DlSduRxObserver dlRx;
        UlSduRxObserver ulRx;
        DlAirAndJamObserver dlObs;
        UlAirObserver ulObs;
        SimulatorCleanupGuard cleanup;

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
        const double dlNormalLossDb = enbTxDbm - (dlNoiseDbm + 20.0);
        const double ulNormalLossDb = ueTxDbm - (ulNoiseDbm + 20.0);

        auto satNode = CreateObject<Node>();
        auto gwNode = CreateObject<Node>();
        auto ueNode = CreateObject<Node>();
        if (orbitType == NbIotNtnOrbitType::GEO)
        {
            NbIotHelper::InstallGeoSatelliteMobility(satNode, 128.0, 35786.0);
            NbIotHelper::InstallGroundGeocentricMobility(gwNode, 37.5, 127.0, 0.0);
            NbIotHelper::InstallGroundGeocentricMobility(ueNode, 35.1, 129.0, 0.0);
        }
        else
        {
            NbIotHelper::InstallLeoSatelliteMobility(satNode, 600.0, 53.0, 0.0, 0.0);
            NbIotHelper::InstallGroundGeocentricMobility(gwNode, 0.0, 0.0, 0.0);
            NbIotHelper::InstallGroundGeocentricMobility(ueNode, 1.0, 1.0, 0.0);
        }
        auto satMob = satNode->GetObject<MobilityModel>();
        auto gwMob = gwNode->GetObject<MobilityModel>();
        auto ueMob = ueNode->GetObject<MobilityModel>();

        auto ntnModel = CreateObject<NbIotNtnModel>();
        ntnModel->SetPayloadMode(NbIotNtnPayloadMode::NTN_TRANSPARENT);
        ntnModel->SetOrbitType(orbitType);
        ntnModel->SetSatelliteMobility(satMob);
        ntnModel->SetGatewayMobility(gwMob);
        ntnModel->SetCarrierFrequencyHz(ulFreqHz);
        ntnModel->SetGnssPreCompensationEnabled(true);
        ntnModel->SetAttribute("GnssPositionErrorStdM", DoubleValue(0.0));
        ntnModel->SetAttribute("OscillatorDriftPpm", DoubleValue(0.0));
        ntnModel->SetAttribute("UlSyncValidityDuration", TimeValue(Seconds(30.0)));
        ntnModel->AssignStreams(seedBase);

        auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
        auto ulChannel = CreateObject<MultiModelSpectrumChannel>();
        auto delayModel = CreateObject<ConstantSpeedPropagationDelayModel>();
        auto dlLoss = CreateObject<MatrixPropagationLossModel>();
        auto ulLoss = CreateObject<MatrixPropagationLossModel>();
        dlLoss->SetDefaultLoss(dlNormalLossDb);
        ulLoss->SetDefaultLoss(ulNormalLossDb);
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
        enbPhy->SetNoiseFigureDb(enbNfDb);
        enbPhy->SetMobility(gwMob);
        enbPhy->SetNtnModel(ntnModel);
        enbPhy->SetTxChannel(dlChannel);
        enbPhy->SetChannel(ulChannel);
        enbPhy->GetErrorModel()->AssignStreams(seedBase + 1);

        const auto ntnCeConfigs = NbIotSpec::GetDefaultNtnCeConfigs(orbitType);
        auto enbMac = CreateObject<NbIotEnbMac>();
        enbMac->SetCeConfigs(ntnCeConfigs);
        enbMac->SetNumHarqProcesses(2);
        enbMac->SetMaxHarqRetx(3);
        enbMac->SetHarqFeedbackDisabled(false);
        enbMac->SetAttribute("UeInactivityTimer", TimeValue(Seconds(30.0)));
        enbMac->SetPhy(enbPhy);
        enbMac->SetUlSduRxCallback(MakeCallback(&UlSduRxObserver::HandleUlSdu, &ulRx));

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
        ueMac->SetCeConfigs(ntnCeConfigs);
        ueMac->SetForcedCeLevel(ceLevel);
        ueMac->SetPhy(uePhy);
        ueMac->SetRrc(ueRrc);
        ueMac->AssignStreams(seedBase + 3);
        ueMac->SetDlSduRxCallback(MakeCallback(&DlSduRxObserver::HandleDlSdu, &dlRx));

        cleanup.Track(enbMac);
        cleanup.Track(enbPhy);
        cleanup.Track(ueMac);
        cleanup.Track(ueRrc);
        cleanup.Track(uePhy);
        cleanup.Track(ntnModel);
        cleanup.Track(dlChannel);
        cleanup.Track(ulChannel);

        const Time feederDelay = ntnModel->ComputeFeederOneWayDelay();
        bool dlQueued = false;
        Time dlEnqueueTime = Seconds(0);

        dlObs.onDciN0 = [&](size_t count, Time /* txTime */) {
            if (count != triggerGrantOrdinal || dlQueued)
            {
                return;
            }
            dlQueued = true;
            Simulator::Schedule(MilliSeconds(enqueueDelayAfterDciMs), [&]() {
                dlEnqueueTime = Simulator::Now();
                enbMac->EnqueueDlSdu(ueImsi, Create<Packet>(dlPayloadBytes));
            });
        };

        dlChannel->TraceConnectWithoutContext("TxSigParams",
                                              MakeCallback(&DlAirAndJamObserver::OnDlTx, &dlObs));
        ulChannel->TraceConnectWithoutContext("TxSigParams",
                                              MakeCallback(&UlAirObserver::OnUlTx, &ulObs));

        uePhy->StartOperation();
        enbPhy->StartOperation();

        // Allow initial t=1 ms NPBCH + SIB31-NB broadcast to reach UE before starting RA.
        const Time ulStartTime =
            (orbitType == NbIotNtnOrbitType::GEO) ? MilliSeconds(400) : MilliSeconds(100);
        Simulator::Schedule(ulStartTime,
                            &NbIotUeMac::EnqueueUlSdu,
                            ueMac,
                            Create<Packet>(ulPayloadBytes));

        Simulator::Stop(stopTime);
        Simulator::Run();
        dlObs.onDciN0 = nullptr;

        const NbIotHarqStats dlStats = enbMac->GetAggregateDlHarqStats();

        NS_TEST_ASSERT_MSG_EQ(ueMac->IsConnected(),
                              true,
                              "NTN CE1/CE2 UE must complete initial RA");
        NS_TEST_ASSERT_MSG_EQ(dlQueued,
                              true,
                              "NTN CE1/CE2 eNB must issue expected DCI_N0 grant(s)");
        NS_TEST_ASSERT_MSG_GT_OR_EQ(dlObs.unicastDlNpdcchTimes.size(),
                                    1u,
                                    "NTN CE1/CE2 eNB must transmit deferred unicast DL NPDCCH");

        // Subtract feederDelay from satellite TX timestamp to recover eNB txStart.
        if (!dlObs.unicastDlNpdcchTimes.empty())
        {
            const Time enbTxStart = dlObs.unicastDlNpdcchTimes[0] - feederDelay;
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                enbTxStart - dlEnqueueTime,
                MilliSeconds(minExpectedDeferralMs),
                "NTN CE1/CE2 DL txStart must be deferred past the active UE UL burst window(s)");
        }

        NS_TEST_EXPECT_MSG_EQ(ulRx.rxPackets, 1u, "NTN CE1/CE2 UL SDU must deliver intact");
        NS_TEST_EXPECT_MSG_EQ(ulRx.rxBytes, ulPayloadBytes, "NTN CE1/CE2 UL bytes must match");
        NS_TEST_EXPECT_MSG_EQ(dlRx.rxPackets, 1u, "NTN CE1/CE2 DL SDU must deliver once");
        NS_TEST_EXPECT_MSG_EQ(dlRx.rxBytes, dlPayloadBytes, "NTN CE1/CE2 DL bytes must match");
        NS_TEST_EXPECT_MSG_EQ(dlObs.unicastDlNpdschTimes.size(),
                              1u,
                              "0% BLER NTN CE1/CE2 deferred DL TB must transmit 1 NPDSCH");
        NS_TEST_EXPECT_MSG_EQ(ulObs.feedbacks.size(),
                              1u,
                              "0% BLER NTN CE1/CE2 deferred DL TB must trigger 1 NPUSCH_F2 ACK");
        NS_TEST_EXPECT_MSG_EQ(dlStats.newTxCount, 1u, "NTN CE1/CE2 DL newTxCount must be 1");
        NS_TEST_EXPECT_MSG_EQ(dlStats.ackCount, 1u, "NTN CE1/CE2 DL ackCount must be 1");
        NS_TEST_EXPECT_MSG_EQ(
            dlStats.nackCount,
            0u,
            "0% BLER NTN CE1/CE2 deferred DL TB must record 0 premature-timeout NACKs");
        NS_TEST_EXPECT_MSG_EQ(
            dlStats.retxCount,
            0u,
            "0% BLER NTN CE1/CE2 deferred DL TB must record 0 spurious retransmissions");
        NS_TEST_EXPECT_MSG_EQ(dlStats.droppedCount, 0u, "NTN CE1/CE2 DL droppedCount must be 0");
    }

    /**
     * @brief Verify post-reservation DL ACK timeout liveness: when a deferred CE2 DL TB's Attempt
     * 1 NPDCCH is genuinely jammed (UE DTX), OnAckTimeout must NOT fire before txStart, MUST fire
     * after txStart + DL + k1 + ACK, and must recover via exactly 1 HARQ retransmission.
     */
    void VerifyDeferredDlStillTimesOutAndRecoversOnGenuineDtx()
    {
        DlSduRxObserver dlRx;
        UlSduRxObserver ulRx;
        DlAirAndJamObserver dlObs;
        UlAirObserver ulObs;
        SimulatorCleanupGuard cleanup;

        constexpr uint64_t ueImsi = 1;
        TerrestrialRig rig = BuildTerrestrialRig(ueImsi,
                                                 NbIotCoverageLevel::CE2,
                                                 1,
                                                 3,
                                                 1010,
                                                 dlRx,
                                                 ulRx,
                                                 dlObs,
                                                 ulObs,
                                                 cleanup);

        // Jam Attempt 1 unicast DL NPDCCH of TB A (UE DTX -> zero NPUSCH_F2 feedback).
        dlObs.jamNpdcchOrdinal = 1;

        bool dlQueued = false;
        bool sampledBeforeAirTx = false;
        NbIotHarqStats statsBeforeAirTx{};

        dlObs.onDciN0 = [&](size_t count, Time /* txTime */) {
            if (count != 1u || dlQueued)
            {
                return;
            }
            dlQueued = true;
            // Enqueue 2 SDUs on a 1-process HARQ manager so TB B keeps RunScheduler ticking across
            // TB A's post-reservation DTX ACK timeout to dispatch TB A's retransmission cleanly.
            Simulator::Schedule(MilliSeconds(25), [&]() {
                rig.enbMac->EnqueueDlSdu(ueImsi, Create<Packet>(14));
                rig.enbMac->EnqueueDlSdu(ueImsi, Create<Packet>(16));
            });
            Simulator::Schedule(MilliSeconds(1500), [&]() {
                sampledBeforeAirTx = true;
                statsBeforeAirTx = rig.enbMac->GetAggregateDlHarqStats();
            });
        };

        rig.uePhy->StartOperation();
        rig.enbPhy->StartOperation();

        Simulator::Schedule(MilliSeconds(50),
                            &NbIotUeMac::EnqueueUlSdu,
                            rig.ueMac,
                            Create<Packet>(12));

        Simulator::Stop(Seconds(8.0));
        Simulator::Run();
        dlObs.onDciN0 = nullptr;

        const NbIotHarqStats dlStats = rig.enbMac->GetAggregateDlHarqStats();

        NS_TEST_ASSERT_MSG_EQ(dlQueued, true, "DTX liveness CE2 UL grant must fire");
        NS_TEST_ASSERT_MSG_EQ(sampledBeforeAirTx, true, "DTX liveness pre-TX snapshot must run");
        NS_TEST_ASSERT_MSG_EQ(dlObs.jammedNpdcch,
                              true,
                              "Jammer must intercept TB A Attempt 1 NPDCCH");
        NS_TEST_ASSERT_MSG_EQ(dlObs.unicastDlNpdcchTimes.size(),
                              3u,
                              "Must transmit TB A Attempt 1, TB A Retx #1, and TB B");

        NS_TEST_EXPECT_MSG_EQ(statsBeforeAirTx.nackCount,
                              0u,
                              "Timeout must not fire before deferred TB A transmits on the air");
        NS_TEST_EXPECT_MSG_EQ(statsBeforeAirTx.retxCount,
                              0u,
                              "Retx must not be scheduled before deferred TB A transmits");
        if (dlObs.unicastDlNpdcchTimes.size() >= 2u)
        {
            NS_TEST_EXPECT_MSG_GT_OR_EQ(
                dlObs.unicastDlNpdcchTimes[1] - dlObs.unicastDlNpdcchTimes[0],
                MilliSeconds(350),
                "Post-reservation ACK timeout must still fire after jammed Attempt 1 txStart and "
                "trigger Retx #1");
        }

        NS_TEST_EXPECT_MSG_EQ(dlRx.rxPackets,
                              2u,
                              "Both TB A (recovered via retx) and TB B must deliver intact");
        if (dlRx.sizes.size() >= 2u)
        {
            NS_TEST_EXPECT_MSG_EQ(dlRx.sizes[0], 14u, "First delivered SDU must be TB A (14 B)");
            NS_TEST_EXPECT_MSG_EQ(dlRx.sizes[1], 16u, "Second delivered SDU must be TB B (16 B)");
        }
        NS_TEST_EXPECT_MSG_EQ(ulObs.feedbacks.size(),
                              2u,
                              "Only Retx #1 of TB A and TB B must send NPUSCH_F2 ACKs");
        NS_TEST_EXPECT_MSG_EQ(dlStats.newTxCount, 2u, "DTX liveness newTxCount must be 2");
        NS_TEST_EXPECT_MSG_EQ(dlStats.nackCount, 1u, "DTX liveness nackCount must be 1");
        NS_TEST_EXPECT_MSG_EQ(dlStats.retxCount, 1u, "DTX liveness retxCount must be 1");
        NS_TEST_EXPECT_MSG_EQ(dlStats.ackCount, 2u, "DTX liveness ackCount must be 2");
        NS_TEST_EXPECT_MSG_EQ(dlStats.droppedCount, 0u, "DTX liveness droppedCount must be 0");
    }

    void DoRun() override
    {
        VerifyCe2DlNewTxDeferredByUlBurstNoPrematureTimeout();
        VerifyCe2PureDlMultiSegmentAckWindowDeferralNoPrematureTimeout();
        RunCe1StackedUlBurstsScenario(3);
        RunCe1StackedUlBurstsScenario(0);
        VerifyCe2MaxRetx0NoPrematureDropOrZombieFalseAck();
        RunDlRetxDeferredByUlBurstScenario(1);
        RunDlRetxDeferredByUlBurstScenario(3);
        VerifyDlDeferredByBookedPhyBroadcastSlotNoPrematureTimeout();
        // NTN LEO Transparent CE2: 2 stacked 384 ms UL bursts (768 ms) + K_offset (~56 ms)
        RunNtnTransparentCeDeferredDlScenario(NbIotNtnOrbitType::LEO,
                                              NbIotCoverageLevel::CE2,
                                              4,
                                              6,
                                              2,
                                              25,
                                              700,
                                              Seconds(6.0),
                                              1000);
        // NTN GEO Transparent CE1: 2 stacked 256 ms UL bursts (512 ms) after ~560 ms K_offset
        RunNtnTransparentCeDeferredDlScenario(NbIotNtnOrbitType::GEO,
                                              NbIotCoverageLevel::CE1,
                                              30,
                                              16,
                                              2,
                                              460,
                                              450,
                                              Seconds(10.0),
                                              1004);
        // NTN GEO Transparent CE2: 1,536 ms 3.75 kHz UL burst after ~560 ms K_offset
        RunNtnTransparentCeDeferredDlScenario(NbIotNtnOrbitType::GEO,
                                              NbIotCoverageLevel::CE2,
                                              2,
                                              6,
                                              1,
                                              460,
                                              1400,
                                              Seconds(12.0),
                                              1008);
        VerifyDeferredDlStillTimesOutAndRecoversOnGenuineDtx();
    }
};

/**
 * @ingroup nb-iot-tests
 * @brief Verify Rel-17 NTN feedback-disabled DL-SCH TBs are excluded from UE PHY HARQ Chase
 * combining and UE MAC untoggled-NDI duplicate suppression (3GPP TS 36.321 Sec. 5.3.2.2,
 * TR 36.763 Sec. 6.2.2).
 */
class NbIotFeedbackDisabledDlHarqExclusionTestCase : public TestCase
{
  public:
    NbIotFeedbackDisabledDlHarqExclusionTestCase()
        : TestCase("NB-IoT feedback-disabled DL exclusion from UE HARQ Chase combining and "
                   "untoggled-NDI duplicate suppression")
    {
    }

  private:
    /**
     * @brief Counting DL HARQ adapter verifying NbIotUePhy skips HARQ soft-buffer callbacks for
     * feedback-disabled DL-SCH bursts.
     */
    struct CountingDlHarqAdapter
    {
        Ptr<NbIotHarqManager> harq;  ///< Backing HARQ manager
        uint32_t getPriorCalls{0};   ///< Number of GetPriorSinr calls
        uint32_t updateSinrCalls{0}; ///< Number of UpdateSinr calls

        /**
         * @brief Forward prior DL HARQ SINR lookup and count invocations.
         *
         * @param harqId HARQ process ID.
         * @param ndi NDI bit.
         * @return Stored prior linear SINR.
         */
        double GetPriorSinr(uint8_t harqId, bool ndi)
        {
            getPriorCalls++;
            return harq ? harq->GetRxPriorSinrLinear(harqId, ndi) : 0.0;
        }

        /**
         * @brief Forward DL HARQ soft-buffer update and count invocations.
         *
         * @param harqId HARQ process ID.
         * @param ndi NDI bit.
         * @param combinedSinrLin Combined linear SINR.
         * @param success Decoding outcome.
         */
        void UpdateSinr(uint8_t harqId, bool ndi, double combinedSinrLin, bool success)
        {
            updateSinrCalls++;
            if (harq)
            {
                harq->UpdateRxCombiningState(harqId, ndi, combinedSinrLin, success);
            }
        }
    };

    /**
     * @brief Verify standalone NbIotUePhy excludes feedback-disabled DL-SCH bursts
     * (dci.harqFeedbackDisabled=true) from Chase combining, BLER distortion, and soft-buffer
     * callbacks.
     */
    void VerifyUePhyExcludesFeedbackDisabledDlNoCombining()
    {
        // Part A: Low-SNR (-3.0 dB) failing bursts across HARQ 0 and HARQ 1 must not accumulate
        // Chase-combining soft SINR (+3.01 dB phantom gain) or touch HARQ callbacks.
        {
            PhyRxObserver rxObs;
            CountingDlHarqAdapter harqAdapter;

            constexpr double targetSinrDb = -3.0;
            constexpr uint16_t ueRnti = 1001;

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

            const NbIotDci fbDisabledH0True = MakeTestDlDataDci(ueRnti, 0, true, 13, 0, 4, true);
            const NbIotDci fbDisabledH1False = MakeTestDlDataDci(ueRnti, 1, false, 13, 0, 4, true);
            Ptr<Packet> pdu = MakeTestDataSegmentPdu(ueRnti, 1, 1, 0, true, 4);

            SimulatorCleanupGuard cleanup;
            cleanup.Track(enbPhy);
            cleanup.Track(uePhy);
            cleanup.Track(dlHarq);
            cleanup.Track(dlChannel);

            enbMob->SetPosition(Vector(0.0, 0.0, 0.0));
            ueMob->SetPosition(Vector(300.0, 0.0, 0.0));

            // Calibrate exact -3.0 dB single-repetition DL SINR over 12 tones:
            // NPDCCH R=16 gets +7.84 dB (BLER=0), while NPDSCH MCS 13 R=1 fails deterministically.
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

            // Keep dlHarq feedbackDisabled=false to verify NbIotUePhy::EndRx itself gates
            // Chase-combining callbacks on !p->dci.harqFeedbackDisabled.
            dlHarq->SetNumProcesses(2);
            harqAdapter.harq = dlHarq;
            uePhy->SetCellId(1);
            uePhy->SetImsi(1);
            uePhy->SetRnti(ueRnti);
            uePhy->SetMobility(ueMob);
            uePhy->SetChannel(dlChannel);
            uePhy->GetErrorModel()->AssignStreams(960);
            uePhy->SetGetDlHarqPriorSinrCallback(
                MakeCallback(&CountingDlHarqAdapter::GetPriorSinr, &harqAdapter));
            uePhy->SetUpdateDlHarqSinrCallback(
                MakeCallback(&CountingDlHarqAdapter::UpdateSinr, &harqAdapter));
            uePhy->TraceConnectWithoutContext("RxTrace", MakeCallback(&PhyRxObserver::OnRx, &rxObs));
            uePhy->StartOperation();

            auto scheduleBurst = [&](uint64_t tMs, const NbIotDci& dci) {
                Simulator::Schedule(MilliSeconds(tMs),
                                    &NbIotEnbPhy::SendNpdcch,
                                    enbPhy,
                                    dci,
                                    static_cast<uint16_t>(16));
                Simulator::Schedule(MilliSeconds(tMs + 20),
                                    &NbIotEnbPhy::SendNpdsch,
                                    enbPhy,
                                    dci,
                                    pdu->Copy());
            };

            scheduleBurst(10, fbDisabledH0True);
            scheduleBurst(40, fbDisabledH0True);
            scheduleBurst(70, fbDisabledH1False);
            scheduleBurst(100, fbDisabledH1False);

            Simulator::Stop(MilliSeconds(140));
            Simulator::Run();

            const double priorH0 = dlHarq->GetRxPriorSinrLinear(0, true);
            const double priorH1 = dlHarq->GetRxPriorSinrLinear(1, false);

            std::vector<PhyRxOutcome> npdschOutcomes;
            for (const auto& rec : rxObs.outcomes)
            {
                if (rec.channelType == NbIotChannelType::NPDSCH && rec.rnti == ueRnti)
                {
                    npdschOutcomes.push_back(rec);
                }
            }

            NS_TEST_ASSERT_MSG_EQ(npdschOutcomes.size(),
                                  4u,
                                  "UE PHY must evaluate all 4 feedback-disabled DL NPDSCH bursts");
            for (size_t i = 0; i < npdschOutcomes.size() && i < 4u; ++i)
            {
                NS_TEST_EXPECT_MSG_EQ(
                    npdschOutcomes[i].success,
                    false,
                    "MCS 13 R=1 at -3.0 dB must fail deterministically at burst " << i);
                NS_TEST_EXPECT_MSG_EQ_TOL(
                    npdschOutcomes[i].combinedSinrDb,
                    targetSinrDb,
                    0.05,
                    "Feedback-disabled DL burst " << i
                                                  << " must not Chase-combine with prior failed TB "
                                                     "(no +3.01 dB phantom SINR)");
            }
            NS_TEST_EXPECT_MSG_EQ(harqAdapter.getPriorCalls,
                                  0u,
                                  "NbIotUePhy must not query DL HARQ prior SINR for "
                                  "feedback-disabled DL bursts");
            NS_TEST_EXPECT_MSG_EQ(harqAdapter.updateSinrCalls,
                                  0u,
                                  "NbIotUePhy must not update DL HARQ soft buffer for "
                                  "feedback-disabled DL bursts");
            NS_TEST_EXPECT_MSG_EQ_TOL(priorH0,
                                      0.0,
                                      1e-9,
                                      "DL HARQ 0 soft buffer must remain empty after failed "
                                      "feedback-disabled bursts");
            NS_TEST_EXPECT_MSG_EQ_TOL(priorH1,
                                      0.0,
                                      1e-9,
                                      "DL HARQ 1 soft buffer must remain empty after failed "
                                      "feedback-disabled bursts");
        }

        // Part B: Marginal SNR (+5.5 dB, MCS 13 R=1, sinr50=+8.3 dB) verifies zero BLER distortion
        // across consecutive unrelated same-NDI feedback-disabled DL bursts (true BLER ~0.989 vs
        // illegally combined BLER ~0.417 / ~0.041).
        {
            PhyRxObserver rxObs;
            CountingDlHarqAdapter harqAdapter;

            constexpr double marginalSinrDb = 5.5;
            constexpr uint16_t ueRnti = 1001;
            const double expectedSingleTbBler =
                1.0 / (1.0 + std::exp(1.6 * (marginalSinrDb - 8.3)));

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

            const NbIotDci fbDisabledH0True = MakeTestDlDataDci(ueRnti, 0, true, 13, 0, 4, true);
            Ptr<Packet> pdu = MakeTestDataSegmentPdu(ueRnti, 1, 1, 0, true, 4);

            SimulatorCleanupGuard cleanup;
            cleanup.Track(enbPhy);
            cleanup.Track(uePhy);
            cleanup.Track(dlHarq);
            cleanup.Track(dlChannel);

            enbMob->SetPosition(Vector(0.0, 0.0, 0.0));
            ueMob->SetPosition(Vector(300.0, 0.0, 0.0));

            const double noiseDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + uePhy->GetNoiseFigureDb() +
                                    10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
            const double lossDb = enbPhy->GetTxPowerDbm() - (noiseDbm + marginalSinrDb);
            lossModel->SetDefaultLoss(lossDb);

            dlChannel->SetPropagationDelayModel(delayModel);
            dlChannel->AddPropagationLossModel(lossModel);

            enbPhy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
            enbPhy->SetCellId(1);
            enbPhy->SetMobility(enbMob);
            enbPhy->SetTxChannel(dlChannel);
            enbPhy->StartOperation();

            dlHarq->SetNumProcesses(2);
            harqAdapter.harq = dlHarq;
            uePhy->SetCellId(1);
            uePhy->SetImsi(1);
            uePhy->SetRnti(ueRnti);
            uePhy->SetMobility(ueMob);
            uePhy->SetChannel(dlChannel);
            uePhy->GetErrorModel()->AssignStreams(961);
            uePhy->SetGetDlHarqPriorSinrCallback(
                MakeCallback(&CountingDlHarqAdapter::GetPriorSinr, &harqAdapter));
            uePhy->SetUpdateDlHarqSinrCallback(
                MakeCallback(&CountingDlHarqAdapter::UpdateSinr, &harqAdapter));
            uePhy->TraceConnectWithoutContext("RxTrace", MakeCallback(&PhyRxObserver::OnRx, &rxObs));
            uePhy->StartOperation();

            for (uint64_t i = 0; i < 3; ++i)
            {
                const uint64_t tMs = 10 + i * 25;
                Simulator::Schedule(MilliSeconds(tMs),
                                    &NbIotEnbPhy::SendNpdcch,
                                    enbPhy,
                                    fbDisabledH0True,
                                    static_cast<uint16_t>(4));
                Simulator::Schedule(MilliSeconds(tMs + 8),
                                    &NbIotEnbPhy::SendNpdsch,
                                    enbPhy,
                                    fbDisabledH0True,
                                    pdu->Copy());
            }

            Simulator::Stop(MilliSeconds(100));
            Simulator::Run();

            std::vector<PhyRxOutcome> npdschOutcomes;
            for (const auto& rec : rxObs.outcomes)
            {
                if (rec.channelType == NbIotChannelType::NPDSCH && rec.rnti == ueRnti)
                {
                    npdschOutcomes.push_back(rec);
                }
            }

            NS_TEST_ASSERT_MSG_EQ(npdschOutcomes.size(),
                                  3u,
                                  "UE PHY must evaluate all 3 marginal-SNR feedback-disabled TBs");
            for (size_t i = 0; i < npdschOutcomes.size() && i < 3u; ++i)
            {
                NS_TEST_EXPECT_MSG_EQ_TOL(
                    npdschOutcomes[i].combinedSinrDb,
                    marginalSinrDb,
                    0.05,
                    "Marginal feedback-disabled TB " << i << " must remain at +5.5 dB");
                NS_TEST_EXPECT_MSG_EQ_TOL(
                    npdschOutcomes[i].bler,
                    expectedSingleTbBler,
                    0.005,
                    "Marginal feedback-disabled TB "
                        << i << " BLER must not collapse due to illegal Chase combining");
            }
            NS_TEST_EXPECT_MSG_EQ(harqAdapter.getPriorCalls,
                                  0u,
                                  "Marginal feedback-disabled bursts must not query HARQ prior");
            NS_TEST_EXPECT_MSG_EQ(harqAdapter.updateSinrCalls,
                                  0u,
                                  "Marginal feedback-disabled bursts must not mutate HARQ buffer");
        }
    }

    /**
     * @brief Verify intervening feedback-disabled DL-SCH bursts neither consume nor wipe an active
     * feedback-enabled DL HARQ 0 soft buffer at NbIotUePhy.
     *
     * @param dataNdi NDI bit of the active feedback-enabled DL data HARQ 0 TB.
     */
    void VerifyUePhyFeedbackDisabledIsolationFromActiveSoftBuffer(bool dataNdi)
    {
        PhyRxObserver rxObs;
        CountingDlHarqAdapter harqAdapter;

        constexpr double targetSinrDb = -3.0;
        constexpr uint16_t ueRnti = 1001;
        const double singleRepSinrLin = NbIotSpec::DbToLinear(targetSinrDb);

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

        const NbIotDci fbEnabledDci = MakeTestDlDataDci(ueRnti, 0, dataNdi, 13, 0, 4, false);
        const NbIotDci fbDisabledSameNdiFail = MakeTestDlDataDci(ueRnti, 0, dataNdi, 13, 0, 4, true);
        NbIotDci fbDisabledOppNdiSucc = MakeTestDlDataDci(ueRnti, 0, !dataNdi, 0, 3, 4, true);
        fbDisabledOppNdiSucc.repetitions = 4;

        Ptr<Packet> pdu = MakeTestDataSegmentPdu(ueRnti, 1, 1, 0, true, 4);

        SimulatorCleanupGuard cleanup;
        cleanup.Track(enbPhy);
        cleanup.Track(uePhy);
        cleanup.Track(dlHarq);
        cleanup.Track(dlChannel);

        enbMob->SetPosition(Vector(0.0, 0.0, 0.0));
        ueMob->SetPosition(Vector(300.0, 0.0, 0.0));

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
        harqAdapter.harq = dlHarq;
        uePhy->SetCellId(1);
        uePhy->SetImsi(1);
        uePhy->SetRnti(ueRnti);
        uePhy->SetMobility(ueMob);
        uePhy->SetChannel(dlChannel);
        uePhy->GetErrorModel()->AssignStreams(962);
        uePhy->SetGetDlHarqPriorSinrCallback(
            MakeCallback(&CountingDlHarqAdapter::GetPriorSinr, &harqAdapter));
        uePhy->SetUpdateDlHarqSinrCallback(
            MakeCallback(&CountingDlHarqAdapter::UpdateSinr, &harqAdapter));
        uePhy->TraceConnectWithoutContext("RxTrace", MakeCallback(&PhyRxObserver::OnRx, &rxObs));
        uePhy->StartOperation();

        auto scheduleBurst = [&](uint64_t tMs, const NbIotDci& dci) {
            Simulator::Schedule(MilliSeconds(tMs),
                                &NbIotEnbPhy::SendNpdcch,
                                enbPhy,
                                dci,
                                static_cast<uint16_t>(16));
            Simulator::Schedule(MilliSeconds(tMs + 20),
                                &NbIotEnbPhy::SendNpdsch,
                                enbPhy,
                                dci,
                                pdu->Copy());
        };

        scheduleBurst(10, fbEnabledDci);
        scheduleBurst(40, fbDisabledSameNdiFail);
        scheduleBurst(70, fbDisabledOppNdiSucc);
        scheduleBurst(120, fbEnabledDci);

        Simulator::Stop(MilliSeconds(160));
        Simulator::Run();

        const double priorAfterRetx = dlHarq->GetRxPriorSinrLinear(0, dataNdi);
        const double expectedOppSuccSinrDb =
            NbIotSpec::LinearToDb(singleRepSinrLin * std::pow(4.0, 0.90));
        const double expectedRetxSinrDb = NbIotSpec::LinearToDb(2.0 * singleRepSinrLin);

        std::vector<PhyRxOutcome> npdschOutcomes;
        for (const auto& rec : rxObs.outcomes)
        {
            if (rec.channelType == NbIotChannelType::NPDSCH && rec.rnti == ueRnti)
            {
                npdschOutcomes.push_back(rec);
            }
        }

        NS_TEST_ASSERT_MSG_EQ(npdschOutcomes.size(),
                              4u,
                              "UE PHY must observe all 4 isolation NPDSCH bursts");
        if (npdschOutcomes.size() >= 4u)
        {
            NS_TEST_EXPECT_MSG_EQ(npdschOutcomes[0].success,
                                  false,
                                  "Feedback-enabled attempt 1 must fail to seed soft buffer");
            NS_TEST_EXPECT_MSG_EQ_TOL(npdschOutcomes[0].combinedSinrDb,
                                      targetSinrDb,
                                      0.05,
                                      "Feedback-enabled attempt 1 must match -3.0 dB");
            NS_TEST_EXPECT_MSG_EQ(npdschOutcomes[1].success,
                                  false,
                                  "Intervening feedback-disabled same-NDI burst must fail");
            NS_TEST_EXPECT_MSG_EQ_TOL(
                npdschOutcomes[1].combinedSinrDb,
                targetSinrDb,
                0.05,
                "Intervening feedback-disabled same-NDI burst must not combine with active soft "
                "buffer");
            NS_TEST_EXPECT_MSG_EQ(
                npdschOutcomes[2].success,
                true,
                "Intervening feedback-disabled opposite-NDI MCS 0 R=4 must succeed");
            NS_TEST_EXPECT_MSG_EQ_TOL(npdschOutcomes[2].combinedSinrDb,
                                      expectedOppSuccSinrDb,
                                      0.05,
                                      "Intervening feedback-disabled opposite-NDI burst must match "
                                      "repetition-only SINR");
            NS_TEST_EXPECT_MSG_EQ_TOL(
                npdschOutcomes[3].combinedSinrDb,
                expectedRetxSinrDb,
                0.05,
                "Feedback-enabled retx must retain full +3.01 dB Chase combining after intervening "
                "feedback-disabled bursts");
        }
        NS_TEST_EXPECT_MSG_EQ(harqAdapter.getPriorCalls,
                              2u,
                              "Only the 2 feedback-enabled bursts must query DL HARQ prior SINR");
        NS_TEST_EXPECT_MSG_EQ(harqAdapter.updateSinrCalls,
                              2u,
                              "Only the 2 feedback-enabled bursts must update DL HARQ soft buffer");
        NS_TEST_EXPECT_MSG_EQ_TOL(priorAfterRetx,
                                  2.0 * singleRepSinrLin,
                                  1e-3,
                                  "Active feedback-enabled DL HARQ 0 soft buffer must accumulate "
                                  "2x single-rep SINR");
    }

    /**
     * @brief Verify integrated NbIotUePhy + NbIotUeMac delivers brand-new same-NDI single-segment
     * and multi-segment DL SDUs after missed NPDCCH or HD-FDD UL TX blocking, does not illegally
     * Chase-combine unrelated failing feedback-disabled DL TBs, and never pollutes active
     * feedback-enabled DL MAC delivery state across clean, failed, or undersized feedback-disabled
     * bursts.
     */
    void VerifyUeMacAndPhyFeedbackDisabledDlMissedDciAndMixedIsolation()
    {
        DlSduRxObserver dlSduObs;
        HarqFeedbackObserver ulFbObs;
        PhyRxObserver ueRxObs;
        SimulatorCleanupGuard cleanup;

        constexpr uint64_t ueImsi = 1;
        constexpr uint16_t ueRnti = 1001;
        constexpr uint32_t fixedPreamble = 7;
        constexpr double dlFreqHz = 925.0e6;
        constexpr double ulFreqHz = 880.0e6;
        constexpr double enbTxDbm = 43.0;
        constexpr double ueNfDb = 7.0;
        const double dlNoiseDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + ueNfDb +
                                  10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double highSnrLossDb = enbTxDbm - (dlNoiseDbm + 20.0);
        const double seedFailLossDb = enbTxDbm - (dlNoiseDbm - 3.0);
        const double deepFadeLossDb = enbTxDbm - (dlNoiseDbm - 25.0);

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
                                              MakeCallback(&HarqFeedbackObserver::OnUlTx,
                                                           &ulFbObs));

        auto enbPhy = CreateObject<NbIotEnbPhy>();
        enbPhy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
        enbPhy->SetCellId(1);
        enbPhy->SetDlCenterFrequencyHz(dlFreqHz);
        enbPhy->SetUlCenterFrequencyHz(ulFreqHz);
        enbPhy->SetTxPowerDbm(enbTxDbm);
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
        uePhy->GetErrorModel()->AssignStreams(963);
        uePhy->TraceConnectWithoutContext("RxTrace", MakeCallback(&PhyRxObserver::OnRx, &ueRxObs));

        auto ueRrc = CreateObject<NbIotUeRrc>();
        ueRrc->SetAttribute("InactivityTimer", TimeValue(Seconds(10.0)));
        ueRrc->SetPhy(uePhy);
        ueRrc->SetPsmEnabled(false);
        ueRrc->SetEdrxEnabled(false);

        auto ueMac = CreateObject<NbIotUeMac>();
        ueMac->SetImsi(ueImsi);
        ueMac->SetForcedCeLevel(NbIotCoverageLevel::CE0);
        ueMac->SetFixedPreambleId(static_cast<int32_t>(fixedPreamble));
        ueMac->SetPhy(uePhy);
        ueMac->SetRrc(ueRrc);
        ueMac->AssignStreams(964);
        ueMac->SetDlSduRxCallback(MakeCallback(&DlSduRxObserver::HandleDlSdu, &dlSduObs));

        cleanup.Track(enbPhy);
        cleanup.Track(ueMac);
        cleanup.Track(ueRrc);
        cleanup.Track(uePhy);
        cleanup.Track(dlChannel);
        cleanup.Track(ulChannel);

        uePhy->StartOperation();
        enbPhy->StartOperation();

        auto scheduleDlAttempt = [&](uint64_t tMs,
                                     const NbIotDci& dci,
                                     Ptr<Packet> pdu,
                                     double pdschLossDb,
                                     double pdcchLossDb = -1.0) {
            const double actualPdcchLoss = (pdcchLossDb >= 0.0) ? pdcchLossDb : highSnrLossDb;
            if (actualPdcchLoss != highSnrLossDb)
            {
                Simulator::Schedule(MilliSeconds(tMs - 1), [dlLoss, actualPdcchLoss]() {
                    dlLoss->SetDefaultLoss(actualPdcchLoss);
                });
                Simulator::Schedule(MilliSeconds(tMs + 3), [dlLoss, highSnrLossDb]() {
                    dlLoss->SetDefaultLoss(highSnrLossDb);
                });
            }
            Simulator::Schedule(MilliSeconds(tMs),
                                &NbIotEnbPhy::SendNpdcch,
                                enbPhy,
                                dci,
                                static_cast<uint16_t>(2));
            if (pdschLossDb != highSnrLossDb)
            {
                Simulator::Schedule(MilliSeconds(tMs + 4),
                                    [dlLoss, pdschLossDb]() {
                                        dlLoss->SetDefaultLoss(pdschLossDb);
                                    });
                Simulator::Schedule(MilliSeconds(tMs + 12),
                                    [dlLoss, highSnrLossDb]() {
                                        dlLoss->SetDefaultLoss(highSnrLossDb);
                                    });
            }
            Simulator::Schedule(MilliSeconds(tMs + 6),
                                &NbIotEnbPhy::SendNpdsch,
                                enbPhy,
                                dci,
                                pdu);
        };

        // Initial 4-step RA to connect UE (rnti = 1001) by t = 230 ms.
        NbIotDci pageDci;
        Ptr<Packet> pagePkt = MakeTestPagingPduAndDci(ueImsi, pageDci);
        NbIotDci rarDci;
        Ptr<Packet> rarPkt = MakeTestRarPduAndDci(ueRnti, fixedPreamble, rarDci);
        NbIotDci msg4Dci;
        Ptr<Packet> msg4Pkt = MakeTestMsg4PduAndDci(ueRnti, ueImsi, msg4Dci);
        scheduleDlAttempt(10, pageDci, pagePkt->Copy(), highSnrLossDb);
        scheduleDlAttempt(180, rarDci, rarPkt->Copy(), highSnrLossDb);
        scheduleDlAttempt(215, msg4Dci, msg4Pkt->Copy(), highSnrLossDb);

        const NbIotDci h0TrueFbDis = MakeTestDlDataDci(ueRnti, 0, true, 6, 3, 4, true);
        const NbIotDci h0FalseFbDis = MakeTestDlDataDci(ueRnti, 0, false, 6, 3, 4, true);
        const NbIotDci h0TrueFbEn = MakeTestDlDataDci(ueRnti, 0, true, 6, 3, 4, false);
        const NbIotDci h1TrueFbDis = MakeTestDlDataDci(ueRnti, 1, true, 6, 3, 4, true);
        const NbIotDci h1FalseFbDis = MakeTestDlDataDci(ueRnti, 1, false, 6, 3, 4, true);
        const NbIotDci h2TrueFbDisSeed = MakeTestDlDataDci(ueRnti, 2, true, 13, 0, 4, true);
        const NbIotDci h2FalseFbDis = MakeTestDlDataDci(ueRnti, 2, false, 6, 3, 4, true);

        NbIotDci ulBlockDci;
        ulBlockDci.format = NbIotDciFormat::DCI_N0;
        ulBlockDci.rnti = ueRnti;
        ulBlockDci.mcs = 6;
        ulBlockDci.resourceIndex = 6; // 8 ms UL TX
        ulBlockDci.numTones = NB_IOT_NUM_SUBCARRIERS_15KHZ;
        ulBlockDci.scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
        ulBlockDci.repetitions = 1;
        ulBlockDci.harqProcessId = 0;
        ulBlockDci.ndi = true;
        ulBlockDci.tbsBits = NbIotSpec::GetUlTbsBits(ulBlockDci.mcs, ulBlockDci.resourceIndex);

        uint32_t rxAfter1 = 99;
        uint32_t bytesAfter1 = 99;
        uint32_t rxAfter2a = 99;
        uint32_t bytesAfter2a = 99;
        uint32_t rxAfter2b = 99;
        uint32_t bytesAfter2b = 99;
        uint32_t rxAfter3Seg0 = 99;
        uint32_t rxAfter3Seg1 = 99;
        uint32_t bytesAfter3Seg1 = 99;
        bool hdFddTx1Started = false;
        uint32_t rxAfter4a = 99;
        uint32_t bytesAfter4a = 99;
        bool hdFddTx2Started = false;
        size_t rxTraceBefore4b1 = 0;
        size_t rxTraceAfter4b1 = 0;
        size_t rxTraceBefore4b2 = 0;
        size_t rxTraceAfter4b2 = 0;
        size_t fbBeforeStep5 = 99;
        uint32_t rxAfter5a = 99;
        uint32_t bytesAfter5a = 99;
        size_t fbAfter5a = 99;
        uint32_t rxAfter5bDis = 99;
        size_t fbAfter5bDis = 99;
        uint32_t rxAfter5bRetx = 99;
        size_t fbAfter5bRetx = 99;
        uint32_t rxAfter5cDis = 99;
        size_t fbAfter5cDis = 99;
        uint32_t rxAfter5cRetx = 99;
        size_t fbAfter5cRetx = 99;
        uint32_t rxAfter5dDis = 99;
        size_t fbAfter5dDis = 99;
        uint32_t rxAfter5dRetx = 99;
        size_t fbAfter5dRetx = 99;

        // Step 1 (t=260 ms): Initial feedback-disabled DL TB #1 on (HARQ 0, NDI=true).
        scheduleDlAttempt(260,
                          h0TrueFbDis,
                          MakeTestDataSegmentPdu(ueRnti, ueImsi, 1, 0, true, 40),
                          highSnrLossDb);
        Simulator::Schedule(MilliSeconds(285), [&]() {
            rxAfter1 = dlSduObs.rxPackets;
            bytesAfter1 = dlSduObs.rxBytes;
        });

        // Step 2 (t=300..420 ms): TB #2 (HARQ 0, NDI=false) misses NPDCCH (-25 dB), followed by
        // brand-new TB #3 (HARQ 0, NDI=true) and TB #4 (HARQ 0, NDI=true).
        scheduleDlAttempt(300,
                          h0FalseFbDis,
                          MakeTestDataSegmentPdu(ueRnti, ueImsi, 99, 0, true, 20),
                          highSnrLossDb,
                          deepFadeLossDb);
        scheduleDlAttempt(340,
                          h0TrueFbDis,
                          MakeTestDataSegmentPdu(ueRnti, ueImsi, 2, 0, true, 32),
                          highSnrLossDb);
        Simulator::Schedule(MilliSeconds(365), [&]() {
            rxAfter2a = dlSduObs.rxPackets;
            bytesAfter2a = dlSduObs.rxBytes;
        });
        scheduleDlAttempt(380,
                          h0TrueFbDis,
                          MakeTestDataSegmentPdu(ueRnti, ueImsi, 3, 0, true, 28),
                          highSnrLossDb);
        Simulator::Schedule(MilliSeconds(405), [&]() {
            rxAfter2b = dlSduObs.rxPackets;
            bytesAfter2b = dlSduObs.rxBytes;
        });

        // Step 3 (t=420..500 ms): Multi-segment SAR SDU 4 (15 B + 15 B = 30 B) delivered on
        // consecutive same-NDI (HARQ 0, NDI=true, fbDisabled=true) bursts.
        scheduleDlAttempt(420,
                          h0TrueFbDis,
                          MakeTestDataSegmentPdu(ueRnti, ueImsi, 4, 0, false, 15),
                          highSnrLossDb);
        Simulator::Schedule(MilliSeconds(445), [&]() { rxAfter3Seg0 = dlSduObs.rxPackets; });
        scheduleDlAttempt(460,
                          h0TrueFbDis,
                          MakeTestDataSegmentPdu(ueRnti, ueImsi, 4, 1, true, 15),
                          highSnrLossDb);
        Simulator::Schedule(MilliSeconds(485), [&]() {
            rxAfter3Seg1 = dlSduObs.rxPackets;
            bytesAfter3Seg1 = dlSduObs.rxBytes;
        });

        // Step 4a (t=510..630 ms): HD-FDD UL TX blocks TB #2 (HARQ 1, NDI=false), causing NDI
        // wraparound on brand-new TB #3 (HARQ 1, NDI=true).
        scheduleDlAttempt(510,
                          h1TrueFbDis,
                          MakeTestDataSegmentPdu(ueRnti, ueImsi, 5, 0, true, 24),
                          highSnrLossDb);
        Simulator::Schedule(MilliSeconds(548), [&]() {
            hdFddTx1Started = uePhy->SendNpuschF1(ulBlockDci, Create<Packet>(16));
        });
        scheduleDlAttempt(550,
                          h1FalseFbDis,
                          MakeTestDataSegmentPdu(ueRnti, ueImsi, 98, 0, true, 20),
                          highSnrLossDb);
        scheduleDlAttempt(590,
                          h1TrueFbDis,
                          MakeTestDataSegmentPdu(ueRnti, ueImsi, 6, 0, true, 26),
                          highSnrLossDb);
        Simulator::Schedule(MilliSeconds(615), [&]() {
            rxAfter4a = dlSduObs.rxPackets;
            bytesAfter4a = dlSduObs.rxBytes;
        });

        // Step 4b (t=640..760 ms): Failing feedback-disabled TB #1 on fresh (HARQ 2, NDI=true) at
        // -3.0 dB, HD-FDD UL TX blocking TB #2 (HARQ 2, NDI=false), then unrelated failing TB #3
        // on (HARQ 2, NDI=true) at -3.0 dB -> must not Chase-combine (+3.01 dB phantom SINR).
        Simulator::Schedule(MilliSeconds(639), [&]() { rxTraceBefore4b1 = ueRxObs.outcomes.size(); });
        scheduleDlAttempt(640,
                          h2TrueFbDisSeed,
                          MakeTestDataSegmentPdu(ueRnti, ueImsi, 90, 0, true, 10),
                          seedFailLossDb);
        Simulator::Schedule(MilliSeconds(665), [&]() { rxTraceAfter4b1 = ueRxObs.outcomes.size(); });
        Simulator::Schedule(MilliSeconds(678), [&]() {
            hdFddTx2Started = uePhy->SendNpuschF1(ulBlockDci, Create<Packet>(16));
        });
        scheduleDlAttempt(680,
                          h2FalseFbDis,
                          MakeTestDataSegmentPdu(ueRnti, ueImsi, 97, 0, true, 20),
                          highSnrLossDb);
        Simulator::Schedule(MilliSeconds(719), [&]() { rxTraceBefore4b2 = ueRxObs.outcomes.size(); });
        scheduleDlAttempt(720,
                          h2TrueFbDisSeed,
                          MakeTestDataSegmentPdu(ueRnti, ueImsi, 91, 0, true, 10),
                          seedFailLossDb);
        Simulator::Schedule(MilliSeconds(745), [&]() {
            rxTraceAfter4b2 = ueRxObs.outcomes.size();
            fbBeforeStep5 = ulFbObs.feedbacks.size();
        });

        // Step 5 (t=760..1180 ms): Mixed feedback-disabled / feedback-enabled MAC delivery-state
        // and ACK/NACK isolation on HARQ 0.
        // 5a: First feedback-enabled TB on (HARQ 0, NDI=true) must deliver cleanly (Steps 1-3 did
        // not pollute HARQ 0 MAC delivery state) and transmit 1st ACK.
        scheduleDlAttempt(760,
                          h0TrueFbEn,
                          MakeTestDataSegmentPdu(ueRnti, ueImsi, 7, 0, true, 22),
                          highSnrLossDb);
        Simulator::Schedule(MilliSeconds(805), [&]() {
            rxAfter5a = dlSduObs.rxPackets;
            bytesAfter5a = dlSduObs.rxBytes;
            fbAfter5a = ulFbObs.feedbacks.size();
        });

        // 5b: Intervening CLEAN feedback-disabled TB on opposite NDI (HARQ 0, NDI=false) must
        // deliver SDU 8 with 0 new feedbacks and leave feedback-enabled (HARQ 0, NDI=true)
        // decoded state intact for subsequent untoggled clean retx.
        scheduleDlAttempt(820,
                          h0FalseFbDis,
                          MakeTestDataSegmentPdu(ueRnti, ueImsi, 8, 0, true, 18),
                          highSnrLossDb);
        Simulator::Schedule(MilliSeconds(855), [&]() {
            rxAfter5bDis = dlSduObs.rxPackets;
            fbAfter5bDis = ulFbObs.feedbacks.size();
        });
        scheduleDlAttempt(870,
                          h0TrueFbEn,
                          MakeTestDataSegmentPdu(ueRnti, ueImsi, 7, 0, true, 22),
                          highSnrLossDb);
        Simulator::Schedule(MilliSeconds(915), [&]() {
            rxAfter5bRetx = dlSduObs.rxPackets;
            fbAfter5bRetx = ulFbObs.feedbacks.size();
        });

        // 5c: Intervening FAILED (-25 dB) feedback-disabled TB on opposite NDI (HARQ 0,
        // NDI=false) must not clobber (HARQ 0, NDI=true) decoded state -> failing untoggled
        // feedback-enabled retx must still transmit ACK (never NACK-after-success).
        scheduleDlAttempt(930,
                          h0FalseFbDis,
                          MakeTestDataSegmentPdu(ueRnti, ueImsi, 92, 0, true, 18),
                          deepFadeLossDb);
        Simulator::Schedule(MilliSeconds(965), [&]() {
            rxAfter5cDis = dlSduObs.rxPackets;
            fbAfter5cDis = ulFbObs.feedbacks.size();
        });
        scheduleDlAttempt(980,
                          h0TrueFbEn,
                          MakeTestDataSegmentPdu(ueRnti, ueImsi, 7, 0, true, 22),
                          deepFadeLossDb);
        Simulator::Schedule(MilliSeconds(1025), [&]() {
            rxAfter5cRetx = dlSduObs.rxPackets;
            fbAfter5cRetx = ulFbObs.feedbacks.size();
        });

        // 5d: Intervening UNDERSIZED (1 B < min MAC header, +20 dB so HandleNpdschRx is always
        // invoked with success=true and decodedData=false) feedback-disabled TB on opposite NDI
        // (HARQ 0, NDI=false) must not clobber (HARQ 0, NDI=true) decoded state.
        scheduleDlAttempt(1040, h0FalseFbDis, Create<Packet>(1), highSnrLossDb);
        Simulator::Schedule(MilliSeconds(1075), [&]() {
            rxAfter5dDis = dlSduObs.rxPackets;
            fbAfter5dDis = ulFbObs.feedbacks.size();
        });
        scheduleDlAttempt(1090,
                          h0TrueFbEn,
                          MakeTestDataSegmentPdu(ueRnti, ueImsi, 7, 0, true, 22),
                          highSnrLossDb);
        Simulator::Schedule(MilliSeconds(1135), [&]() {
            rxAfter5dRetx = dlSduObs.rxPackets;
            fbAfter5dRetx = ulFbObs.feedbacks.size();
        });

        Simulator::Stop(MilliSeconds(1160));
        Simulator::Run();

        auto findNpdschOutcome =
            [&](size_t startIdx, size_t endIdx, bool& outFound) -> PhyRxOutcome {
            outFound = false;
            for (size_t i = startIdx; i < endIdx && i < ueRxObs.outcomes.size(); ++i)
            {
                if (ueRxObs.outcomes[i].channelType == NbIotChannelType::NPDSCH &&
                    ueRxObs.outcomes[i].rnti == ueRnti)
                {
                    outFound = true;
                    return ueRxObs.outcomes[i];
                }
            }
            return {0, NbIotChannelType::NPDSCH, -999.0, 1.0, false};
        };

        bool found4b1 = false;
        bool found4b2 = false;
        const PhyRxOutcome out4b1 = findNpdschOutcome(rxTraceBefore4b1, rxTraceAfter4b1, found4b1);
        const PhyRxOutcome out4b2 = findNpdschOutcome(rxTraceBefore4b2, rxTraceAfter4b2, found4b2);

        NS_TEST_ASSERT_MSG_EQ(ueMac->IsConnected(), true, "UE must remain connected");
        NS_TEST_ASSERT_MSG_EQ(hdFddTx1Started, true, "Step 4a blocking HD-FDD UL TX must start");
        NS_TEST_ASSERT_MSG_EQ(hdFddTx2Started, true, "Step 4b blocking HD-FDD UL TX must start");

        // Steps 1-4 checks
        NS_TEST_EXPECT_MSG_EQ(rxAfter1, 1u, "Step 1 initial feedback-disabled DL TB must deliver");
        NS_TEST_EXPECT_MSG_EQ(bytesAfter1, 40u, "Step 1 delivered bytes must equal 40");
        NS_TEST_EXPECT_MSG_EQ(
            rxAfter2a,
            2u,
            "Step 2a brand-new same-NDI DL TB after missed NPDCCH must not be dropped");
        NS_TEST_EXPECT_MSG_EQ(bytesAfter2a, 72u, "Step 2a delivered DL bytes must equal 72");
        NS_TEST_EXPECT_MSG_EQ(
            rxAfter2b,
            3u,
            "Step 2b consecutive same-NDI feedback-disabled DL TB must deliver SDU 3");
        NS_TEST_EXPECT_MSG_EQ(bytesAfter2b, 100u, "Step 2b delivered DL bytes must equal 100");
        NS_TEST_EXPECT_MSG_EQ(rxAfter3Seg0, 3u, "Step 3 seg 0 alone must not complete SDU 4");
        NS_TEST_EXPECT_MSG_EQ(
            rxAfter3Seg1,
            4u,
            "Step 3 seg 1 on same-NDI feedback-disabled TB must complete multi-segment SDU 4");
        NS_TEST_EXPECT_MSG_EQ(bytesAfter3Seg1, 130u, "Step 3 delivered DL bytes must equal 130");
        NS_TEST_EXPECT_MSG_EQ(
            rxAfter4a,
            6u,
            "Step 4a brand-new same-NDI DL TB after HD-FDD UL TX block must deliver SDU 6");
        NS_TEST_EXPECT_MSG_EQ(bytesAfter4a, 180u, "Step 4a delivered DL bytes must equal 180");

        NS_TEST_EXPECT_MSG_EQ(found4b1, true, "Step 4b failing DL burst 1 must be traced");
        NS_TEST_EXPECT_MSG_EQ(found4b2, true, "Step 4b failing DL burst 2 must be traced");
        if (found4b1 && found4b2)
        {
            NS_TEST_EXPECT_MSG_EQ(out4b1.success, false, "Step 4b burst 1 at -3.0 dB must fail");
            NS_TEST_EXPECT_MSG_EQ(out4b2.success, false, "Step 4b burst 2 at -3.0 dB must fail");
            NS_TEST_EXPECT_MSG_EQ_TOL(out4b1.combinedSinrDb,
                                      -3.0,
                                      0.05,
                                      "Step 4b burst 1 must measure -3.0 dB");
            NS_TEST_EXPECT_MSG_EQ_TOL(
                out4b2.combinedSinrDb,
                -3.0,
                0.05,
                "Step 4b unrelated failing same-NDI TB after HD-FDD block must remain at -3.0 dB "
                "(no +3.01 dB phantom Chase combining)");
        }
        NS_TEST_EXPECT_MSG_EQ(fbBeforeStep5,
                              0u,
                              "Feedback-disabled DL Steps 1-4 must transmit 0 NPUSCH_F2 feedbacks");

        // Step 5 checks (mixed feedback-disabled / feedback-enabled MAC state isolation)
        NS_TEST_EXPECT_MSG_EQ(
            rxAfter5a,
            7u,
            "Step 5a first feedback-enabled TB on (HARQ 0, NDI=true) must deliver cleanly "
            "(prior feedback-disabled TBs must not pollute MAC delivery state)");
        NS_TEST_EXPECT_MSG_EQ(bytesAfter5a, 202u, "Step 5a delivered DL bytes must equal 202");
        NS_TEST_EXPECT_MSG_EQ(fbAfter5a, 1u, "Step 5a must transmit 1st NPUSCH_F2 HARQ-ACK");

        NS_TEST_EXPECT_MSG_EQ(
            rxAfter5bDis,
            8u,
            "Step 5b intervening clean feedback-disabled TB must deliver SDU 8");
        NS_TEST_EXPECT_MSG_EQ(fbAfter5bDis,
                              1u,
                              "Step 5b feedback-disabled TB must not transmit NPUSCH_F2");
        NS_TEST_EXPECT_MSG_EQ(
            rxAfter5bRetx,
            rxAfter5bDis,
            "Step 5b clean feedback-disabled opposite-NDI TB must not clobber active "
            "feedback-enabled duplicate suppression");
        NS_TEST_EXPECT_MSG_EQ(rxAfter5bRetx, 8u, "Step 5b cumulative DL SDU count must remain 8");
        NS_TEST_EXPECT_MSG_EQ(fbAfter5bRetx, 2u, "Step 5b untoggled retx must send 2nd HARQ-ACK");

        NS_TEST_EXPECT_MSG_EQ(rxAfter5cDis,
                              8u,
                              "Step 5c failed feedback-disabled TB must not deliver SDU");
        NS_TEST_EXPECT_MSG_EQ(fbAfter5cDis,
                              2u,
                              "Step 5c failed feedback-disabled TB must not transmit NPUSCH_F2");
        NS_TEST_EXPECT_MSG_EQ(rxAfter5cRetx,
                              8u,
                              "Step 5c failed untoggled retx must not deliver duplicate SDU");
        NS_TEST_EXPECT_MSG_EQ(fbAfter5cRetx, 3u, "Step 5c failed untoggled retx must send 3rd ACK");

        NS_TEST_EXPECT_MSG_EQ(rxAfter5dDis,
                              8u,
                              "Step 5d undersized feedback-disabled TB must not deliver SDU");
        NS_TEST_EXPECT_MSG_EQ(fbAfter5dDis,
                              3u,
                              "Step 5d undersized feedback-disabled TB must not transmit NPUSCH_F2");
        NS_TEST_EXPECT_MSG_EQ(
            rxAfter5dRetx,
            rxAfter5dDis,
            "Step 5d undersized feedback-disabled opposite-NDI TB must not clobber active "
            "feedback-enabled duplicate suppression");
        NS_TEST_EXPECT_MSG_EQ(rxAfter5dRetx, 8u, "Step 5d cumulative DL SDU count must remain 8");
        NS_TEST_EXPECT_MSG_EQ(fbAfter5dRetx, 4u, "Step 5d untoggled retx must send 4th HARQ-ACK");

        NS_TEST_ASSERT_MSG_EQ(ulFbObs.feedbacks.size(),
                              4u,
                              "Exactly 4 feedback-enabled NPUSCH_F2 ACKs must be transmitted");
        for (size_t i = 0; i < ulFbObs.feedbacks.size(); ++i)
        {
            NS_TEST_EXPECT_MSG_EQ(ulFbObs.feedbacks[i].harqId,
                                  0u,
                                  "Feedback " << i << " must target HARQ 0");
            NS_TEST_EXPECT_MSG_EQ(ulFbObs.feedbacks[i].ack,
                                  true,
                                  "Feedback " << i
                                              << " must be ACK (never NACK-after-success after "
                                                 "intervening feedback-disabled bursts)");
        }
    }

    /**
     * @brief Verify end-to-end NbIotEnbMac + NbIotUeMac with HarqFeedbackDisabled=true when
     * DL TB #2 misses NPDCCH (transient jam), wrapping 1-bit NDI on brand-new TB #3 back to
     * TB #1's NDI: UE MAC must deliver TB #3 without silent duplicate suppression.
     */
    void VerifyE2eFeedbackDisabledDlMissedNpdcchWraparound()
    {
        DlSduRxObserver dlRx;
        HarqFeedbackObserver ulFbObs;

        struct MissedDlNpdcchJammer
        {
            Ptr<MatrixPropagationLossModel> dlLossModel;
            double dlNormalDb{0.0};
            double dlJamDb{0.0};
            std::vector<NbIotDci> unicastDlDcis;
            bool jammedGrant2{false};

            void OnDlTx(Ptr<SpectrumSignalParameters> params)
            {
                auto nb = DynamicCast<NbIotSpectrumSignalParameters>(params);
                if (!nb)
                {
                    return;
                }
                const bool isUnicastDlData = (nb->channelType == NbIotChannelType::NPDCCH) &&
                                             (nb->dci.format == NbIotDciFormat::DCI_N1) &&
                                             !nb->dci.isRar && !nb->dci.isMsg4 &&
                                             (nb->rnti != 0) && (nb->rnti != NB_IOT_SI_RNTI);
                if (isUnicastDlData)
                {
                    unicastDlDcis.push_back(nb->dci);
                    if (!jammedGrant2 && unicastDlDcis.size() == 2u)
                    {
                        jammedGrant2 = true;
                        dlLossModel->SetDefaultLoss(dlJamDb);
                        Ptr<MatrixPropagationLossModel> lossPtr = dlLossModel;
                        const double restoreDb = dlNormalDb;
                        Simulator::Schedule(nb->duration, [lossPtr, restoreDb]() {
                            lossPtr->SetDefaultLoss(restoreDb);
                        });
                    }
                }
            }
        };

        MissedDlNpdcchJammer jammer;

        constexpr uint64_t ueImsi = 1;
        constexpr double dlFreqHz = 925.0e6;
        constexpr double ulFreqHz = 880.0e6;
        constexpr double enbTxDbm = 43.0;
        constexpr double ueTxDbm = 23.0;
        constexpr double ueNfDb = 7.0;
        constexpr double enbNfDb = 5.0;
        const double dlNoiseDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + ueNfDb +
                                  10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double ulNoiseDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + enbNfDb +
                                  10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double dlNormalLossDb = enbTxDbm - (dlNoiseDbm + 20.0);
        const double dlJamLossDb = enbTxDbm - (dlNoiseDbm - 30.0);
        const double ulNormalLossDb = ueTxDbm - (ulNoiseDbm + 20.0);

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
        dlLoss->SetDefaultLoss(dlNormalLossDb);
        ulLoss->SetDefaultLoss(ulNormalLossDb);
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
        enbPhy->SetNoiseFigureDb(enbNfDb);
        enbPhy->SetMobility(enbMob);
        enbPhy->SetTxChannel(dlChannel);
        enbPhy->SetChannel(ulChannel);
        enbPhy->GetErrorModel()->AssignStreams(965);

        auto enbMac = CreateObject<NbIotEnbMac>();
        enbMac->SetNumHarqProcesses(1);
        enbMac->SetMaxHarqRetx(3);
        enbMac->SetHarqFeedbackDisabled(true);
        enbMac->SetAttribute("UeInactivityTimer", TimeValue(Seconds(10.0)));
        enbMac->SetPhy(enbPhy);

        auto uePhy = CreateObject<NbIotUePhy>();
        uePhy->SetCellId(1);
        uePhy->SetImsi(ueImsi);
        uePhy->SetDlCenterFrequencyHz(dlFreqHz);
        uePhy->SetUlCenterFrequencyHz(ulFreqHz);
        uePhy->SetTxPowerDbm(ueTxDbm);
        uePhy->SetNoiseFigureDb(ueNfDb);
        uePhy->SetMobility(ueMob);
        uePhy->SetChannel(dlChannel);
        uePhy->SetTxChannel(ulChannel);
        uePhy->GetErrorModel()->AssignStreams(966);

        auto ueRrc = CreateObject<NbIotUeRrc>();
        ueRrc->SetAttribute("InactivityTimer", TimeValue(Seconds(10.0)));
        ueRrc->SetPhy(uePhy);

        auto ueMac = CreateObject<NbIotUeMac>();
        ueMac->SetImsi(ueImsi);
        ueMac->SetForcedCeLevel(NbIotCoverageLevel::CE0);
        ueMac->SetPhy(uePhy);
        ueMac->SetRrc(ueRrc);
        ueMac->AssignStreams(967);
        ueMac->SetDlSduRxCallback(MakeCallback(&DlSduRxObserver::HandleDlSdu, &dlRx));

        jammer.dlLossModel = dlLoss;
        jammer.dlNormalDb = dlNormalLossDb;
        jammer.dlJamDb = dlJamLossDb;

        SimulatorCleanupGuard cleanup;
        cleanup.Track(enbMac);
        cleanup.Track(enbPhy);
        cleanup.Track(ueMac);
        cleanup.Track(ueRrc);
        cleanup.Track(uePhy);
        cleanup.Track(dlChannel);
        cleanup.Track(ulChannel);

        dlChannel->TraceConnectWithoutContext("TxSigParams",
                                              MakeCallback(&MissedDlNpdcchJammer::OnDlTx, &jammer));
        ulChannel->TraceConnectWithoutContext("TxSigParams",
                                              MakeCallback(&HarqFeedbackObserver::OnUlTx,
                                                           &ulFbObs));

        uePhy->StartOperation();
        enbPhy->StartOperation();

        // Connect UE via initial UL SDU, then stream 4 DL SDUs on HARQ 0 (NDI: T, F[jam], T, F).
        Simulator::Schedule(MilliSeconds(50),
                            &NbIotUeMac::EnqueueUlSdu,
                            ueMac,
                            Create<Packet>(32));
        Simulator::Schedule(MilliSeconds(400),
                            &NbIotEnbMac::EnqueueDlSdu,
                            enbMac,
                            ueImsi,
                            Create<Packet>(40));
        Simulator::Schedule(MilliSeconds(550),
                            &NbIotEnbMac::EnqueueDlSdu,
                            enbMac,
                            ueImsi,
                            Create<Packet>(50));
        Simulator::Schedule(MilliSeconds(700),
                            &NbIotEnbMac::EnqueueDlSdu,
                            enbMac,
                            ueImsi,
                            Create<Packet>(36));
        Simulator::Schedule(MilliSeconds(850),
                            &NbIotEnbMac::EnqueueDlSdu,
                            enbMac,
                            ueImsi,
                            Create<Packet>(44));

        Simulator::Stop(Seconds(1.2));
        Simulator::Run();

        const NbIotHarqStats dlStats = enbMac->GetAggregateDlHarqStats();

        NS_TEST_ASSERT_MSG_EQ(ueMac->IsConnected(),
                              true,
                              "UE must connect and remain connected during E2E DL transfer");
        NS_TEST_ASSERT_MSG_EQ(jammer.jammedGrant2,
                              true,
                              "Test jammer must drop DL TB #2 NPDCCH (HARQ 0, NDI=false)");
        NS_TEST_ASSERT_MSG_EQ(jammer.unicastDlDcis.size(),
                              4u,
                              "eNB must transmit 4 unicast DL DCI_N1 assignments");
        if (jammer.unicastDlDcis.size() >= 4u)
        {
            NS_TEST_EXPECT_MSG_EQ(jammer.unicastDlDcis[0].ndi, true, "DL TB #1 NDI must be true");
            NS_TEST_EXPECT_MSG_EQ(jammer.unicastDlDcis[1].ndi,
                                  false,
                                  "Jammed DL TB #2 NDI must be false");
            NS_TEST_EXPECT_MSG_EQ(jammer.unicastDlDcis[2].ndi,
                                  true,
                                  "DL TB #3 NDI must wrap back to true");
            NS_TEST_EXPECT_MSG_EQ(jammer.unicastDlDcis[3].ndi, false, "DL TB #4 NDI must be false");
        }
        for (size_t i = 0; i < jammer.unicastDlDcis.size(); ++i)
        {
            NS_TEST_EXPECT_MSG_EQ(jammer.unicastDlDcis[i].harqFeedbackDisabled,
                                  true,
                                  "DL DCI " << i << " must advertise harqFeedbackDisabled=true");
        }

        NS_TEST_EXPECT_MSG_EQ(
            dlRx.rxPackets,
            3u,
            "UE MAC must deliver SDU #1, wrapped same-NDI SDU #3, and SDU #4 (skipping jammed #2)");
        NS_TEST_EXPECT_MSG_EQ(dlRx.rxBytes,
                              120u,
                              "Total delivered DL SDU bytes must equal 40 + 36 + 44 = 120");
        if (dlRx.sizes.size() == 3u)
        {
            NS_TEST_EXPECT_MSG_EQ(dlRx.sizes[0], 40u, "First delivered DL SDU must be 40 B");
            NS_TEST_EXPECT_MSG_EQ(dlRx.sizes[1],
                                  36u,
                                  "Second delivered DL SDU must be wrapped same-NDI 36 B TB #3");
            NS_TEST_EXPECT_MSG_EQ(dlRx.sizes[2], 44u, "Third delivered DL SDU must be 44 B");
        }
        NS_TEST_EXPECT_MSG_EQ(ulFbObs.feedbacks.size(),
                              0u,
                              "Feedback-disabled DL mode must transmit 0 NPUSCH_F2 feedbacks");
        NS_TEST_EXPECT_MSG_EQ(dlStats.newTxCount, 4u, "DL newTxCount must equal 4");
        NS_TEST_EXPECT_MSG_EQ(dlStats.feedbackDisabledTxCount,
                              4u,
                              "DL feedbackDisabledTxCount must equal 4");
        NS_TEST_EXPECT_MSG_EQ(dlStats.ackCount, 0u, "DL ackCount must be 0");
        NS_TEST_EXPECT_MSG_EQ(dlStats.nackCount, 0u, "DL nackCount must be 0");
        NS_TEST_EXPECT_MSG_EQ(dlStats.retxCount, 0u, "DL retxCount must be 0");
        NS_TEST_EXPECT_MSG_EQ(dlStats.droppedCount, 0u, "DL droppedCount must be 0");
    }

    /**
     * @brief Verify end-to-end converse under HarqFeedbackDisabled=true: when DL TB #1 fails on
     * NPDSCH (-3.0 dB) and TB #2 misses NPDCCH, NbIotUePhy::EndRx must not illegally Chase-combine
     * TB #1's soft SINR into unrelated brand-new TB #3 (same HARQ process & wrapped NDI).
     */
    void VerifyE2eFeedbackDisabledDlNoChaseCombiningAfterMissedNpdcch()
    {
        DlSduRxObserver dlRx;
        HarqFeedbackObserver ulFbObs;
        PhyRxObserver ueRxObs;

        struct E2eDlFadeAndJamController
        {
            Ptr<MatrixPropagationLossModel> dlLossModel;
            double dlNormalDb{0.0};
            double dlFailPdschDb{0.0};
            double dlJamPdcchDb{0.0};
            std::vector<NbIotDci> unicastDlDcis;
            uint32_t unicastNpdschCount{0};

            void OnDlTx(Ptr<SpectrumSignalParameters> params)
            {
                auto nb = DynamicCast<NbIotSpectrumSignalParameters>(params);
                if (!nb)
                {
                    return;
                }
                const bool isUnicastDlData = (nb->dci.format == NbIotDciFormat::DCI_N1) &&
                                             !nb->dci.isRar && !nb->dci.isMsg4 &&
                                             (nb->rnti != 0) && (nb->rnti != NB_IOT_SI_RNTI);
                if (!isUnicastDlData)
                {
                    return;
                }
                if (nb->channelType == NbIotChannelType::NPDCCH)
                {
                    unicastDlDcis.push_back(nb->dci);
                    if (unicastDlDcis.size() == 2u)
                    {
                        dlLossModel->SetDefaultLoss(dlJamPdcchDb);
                        Ptr<MatrixPropagationLossModel> lossPtr = dlLossModel;
                        const double restoreDb = dlNormalDb;
                        Simulator::Schedule(nb->duration, [lossPtr, restoreDb]() {
                            lossPtr->SetDefaultLoss(restoreDb);
                        });
                    }
                }
                else if (nb->channelType == NbIotChannelType::NPDSCH)
                {
                    unicastNpdschCount++;
                    if (unicastNpdschCount == 1u || unicastNpdschCount == 3u)
                    {
                        dlLossModel->SetDefaultLoss(dlFailPdschDb);
                        Ptr<MatrixPropagationLossModel> lossPtr = dlLossModel;
                        const double restoreDb = dlNormalDb;
                        Simulator::Schedule(nb->duration, [lossPtr, restoreDb]() {
                            lossPtr->SetDefaultLoss(restoreDb);
                        });
                    }
                }
            }
        };

        E2eDlFadeAndJamController ctrl;

        constexpr uint64_t ueImsi = 1;
        constexpr double dlFreqHz = 925.0e6;
        constexpr double ulFreqHz = 880.0e6;
        constexpr double enbTxDbm = 43.0;
        constexpr double ueTxDbm = 23.0;
        constexpr double ueNfDb = 7.0;
        constexpr double enbNfDb = 5.0;
        const double dlNoiseDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + ueNfDb +
                                  10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double ulNoiseDbm = NB_IOT_THERMAL_NOISE_DBM_HZ + enbNfDb +
                                  10.0 * std::log10(NB_IOT_CARRIER_BANDWIDTH_HZ);
        const double dlNormalLossDb = enbTxDbm - (dlNoiseDbm + 20.0);
        const double dlFailPdschLossDb = enbTxDbm - (dlNoiseDbm - 3.0);
        const double dlJamPdcchLossDb = enbTxDbm - (dlNoiseDbm - 30.0);
        const double ulNormalLossDb = ueTxDbm - (ulNoiseDbm + 20.0);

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
        dlLoss->SetDefaultLoss(dlNormalLossDb);
        ulLoss->SetDefaultLoss(ulNormalLossDb);
        dlChannel->SetPropagationDelayModel(delayModel);
        dlChannel->AddPropagationLossModel(dlLoss);
        ulChannel->SetPropagationDelayModel(delayModel);
        ulChannel->AddPropagationLossModel(ulLoss);

        auto ceConfigs = NbIotSpec::GetDefaultTerrestrialCeConfigs();
        ceConfigs[0].npdcchRepetitions = 2;
        ceConfigs[0].npdschRepetitions = 1;
        ceConfigs[0].defaultDlMcs = 13;
        ceConfigs[0].defaultDlSfIndex = 3;

        auto enbPhy = CreateObject<NbIotEnbPhy>();
        enbPhy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
        enbPhy->SetCellId(1);
        enbPhy->SetDlCenterFrequencyHz(dlFreqHz);
        enbPhy->SetUlCenterFrequencyHz(ulFreqHz);
        enbPhy->SetTxPowerDbm(enbTxDbm);
        enbPhy->SetNoiseFigureDb(enbNfDb);
        enbPhy->SetMobility(enbMob);
        enbPhy->SetTxChannel(dlChannel);
        enbPhy->SetChannel(ulChannel);
        enbPhy->GetErrorModel()->AssignStreams(968);

        auto enbMac = CreateObject<NbIotEnbMac>();
        enbMac->SetCeConfigs(ceConfigs);
        enbMac->SetNumHarqProcesses(1);
        enbMac->SetMaxHarqRetx(3);
        enbMac->SetHarqFeedbackDisabled(true);
        enbMac->SetAttribute("UeInactivityTimer", TimeValue(Seconds(10.0)));
        enbMac->SetPhy(enbPhy);

        auto uePhy = CreateObject<NbIotUePhy>();
        uePhy->SetCellId(1);
        uePhy->SetImsi(ueImsi);
        uePhy->SetDlCenterFrequencyHz(dlFreqHz);
        uePhy->SetUlCenterFrequencyHz(ulFreqHz);
        uePhy->SetTxPowerDbm(ueTxDbm);
        uePhy->SetNoiseFigureDb(ueNfDb);
        uePhy->SetMobility(ueMob);
        uePhy->SetChannel(dlChannel);
        uePhy->SetTxChannel(ulChannel);
        uePhy->GetErrorModel()->AssignStreams(969);
        uePhy->TraceConnectWithoutContext("RxTrace", MakeCallback(&PhyRxObserver::OnRx, &ueRxObs));

        auto ueRrc = CreateObject<NbIotUeRrc>();
        ueRrc->SetAttribute("InactivityTimer", TimeValue(Seconds(10.0)));
        ueRrc->SetPhy(uePhy);

        auto ueMac = CreateObject<NbIotUeMac>();
        ueMac->SetImsi(ueImsi);
        ueMac->SetCeConfigs(ceConfigs);
        ueMac->SetForcedCeLevel(NbIotCoverageLevel::CE0);
        ueMac->SetPhy(uePhy);
        ueMac->SetRrc(ueRrc);
        ueMac->AssignStreams(970);
        ueMac->SetDlSduRxCallback(MakeCallback(&DlSduRxObserver::HandleDlSdu, &dlRx));

        ctrl.dlLossModel = dlLoss;
        ctrl.dlNormalDb = dlNormalLossDb;
        ctrl.dlFailPdschDb = dlFailPdschLossDb;
        ctrl.dlJamPdcchDb = dlJamPdcchLossDb;

        SimulatorCleanupGuard cleanup;
        cleanup.Track(enbMac);
        cleanup.Track(enbPhy);
        cleanup.Track(ueMac);
        cleanup.Track(ueRrc);
        cleanup.Track(uePhy);
        cleanup.Track(dlChannel);
        cleanup.Track(ulChannel);

        dlChannel->TraceConnectWithoutContext("TxSigParams",
                                              MakeCallback(&E2eDlFadeAndJamController::OnDlTx,
                                                           &ctrl));
        ulChannel->TraceConnectWithoutContext("TxSigParams",
                                              MakeCallback(&HarqFeedbackObserver::OnUlTx,
                                                           &ulFbObs));

        uePhy->StartOperation();
        enbPhy->StartOperation();

        Simulator::Schedule(MilliSeconds(50),
                            &NbIotUeMac::EnqueueUlSdu,
                            ueMac,
                            Create<Packet>(32));
        Simulator::Schedule(MilliSeconds(400),
                            &NbIotEnbMac::EnqueueDlSdu,
                            enbMac,
                            ueImsi,
                            Create<Packet>(24));
        Simulator::Schedule(MilliSeconds(550),
                            &NbIotEnbMac::EnqueueDlSdu,
                            enbMac,
                            ueImsi,
                            Create<Packet>(24));
        Simulator::Schedule(MilliSeconds(700),
                            &NbIotEnbMac::EnqueueDlSdu,
                            enbMac,
                            ueImsi,
                            Create<Packet>(24));

        Simulator::Stop(Seconds(1.0));
        Simulator::Run();

        const uint16_t ueRnti = ueMac->GetRnti();
        const NbIotHarqStats dlStats = enbMac->GetAggregateDlHarqStats();

        std::vector<PhyRxOutcome> dataNpdschOutcomes;
        for (const auto& rec : ueRxObs.outcomes)
        {
            if (rec.channelType == NbIotChannelType::NPDSCH && rec.rnti == ueRnti &&
                rec.combinedSinrDb < 10.0)
            {
                dataNpdschOutcomes.push_back(rec);
            }
        }

        NS_TEST_ASSERT_MSG_EQ(ueMac->IsConnected(), true, "UE must remain connected");
        NS_TEST_ASSERT_MSG_EQ(ctrl.unicastDlDcis.size(),
                              3u,
                              "eNB must transmit 3 unicast DL DCI_N1 assignments");
        if (ctrl.unicastDlDcis.size() >= 3u)
        {
            NS_TEST_EXPECT_MSG_EQ(ctrl.unicastDlDcis[0].ndi, true, "TB #1 NDI must be true");
            NS_TEST_EXPECT_MSG_EQ(ctrl.unicastDlDcis[1].ndi,
                                  false,
                                  "Missed TB #2 NDI must be false");
            NS_TEST_EXPECT_MSG_EQ(ctrl.unicastDlDcis[2].ndi,
                                  true,
                                  "TB #3 NDI must wrap back to true");
        }
        NS_TEST_ASSERT_MSG_EQ(
            dataNpdschOutcomes.size(),
            2u,
            "UE PHY must trace only failing TB #1 and TB #3 NPDSCH (TB #2 NPDCCH was missed)");
        if (dataNpdschOutcomes.size() >= 2u)
        {
            NS_TEST_EXPECT_MSG_EQ(dataNpdschOutcomes[0].success, false, "TB #1 at -3.0 dB must fail");
            NS_TEST_EXPECT_MSG_EQ(dataNpdschOutcomes[1].success, false, "TB #3 at -3.0 dB must fail");
            NS_TEST_EXPECT_MSG_EQ_TOL(dataNpdschOutcomes[0].combinedSinrDb,
                                      -3.0,
                                      0.1,
                                      "TB #1 must measure -3.0 dB");
            NS_TEST_EXPECT_MSG_EQ_TOL(
                dataNpdschOutcomes[1].combinedSinrDb,
                -3.0,
                0.1,
                "Unrelated brand-new TB #3 after missed TB #2 must measure -3.0 dB "
                "(no +3.01 dB illegal Chase combining from TB #1)");
        }
        NS_TEST_EXPECT_MSG_EQ(dlRx.rxPackets, 0u, "No failing/missed DL SDU may be delivered");
        NS_TEST_EXPECT_MSG_EQ(ulFbObs.feedbacks.size(),
                              0u,
                              "Feedback-disabled failing DL TBs must send 0 NPUSCH_F2 feedbacks");
        NS_TEST_EXPECT_MSG_EQ(dlStats.retxCount, 0u, "Feedback-disabled DL must never retransmit");
        NS_TEST_EXPECT_MSG_EQ(dlStats.nackCount, 0u, "Feedback-disabled DL must record 0 NACKs");
        NS_TEST_EXPECT_MSG_EQ(dlStats.ackCount, 0u, "Feedback-disabled DL must record 0 ACKs");
    }

    /**
     * @brief Verify Rel-17 NTN GEO Transparent mode (feederDelay > 100 ms) with
     * HarqFeedbackDisabled=true across NTN visibility loss: delivers wrapped same-NDI brand-new
     * DL TB #3 cleanly and does not illegally Chase-combine unrelated failing DL TB #4 into TB #6.
     */
    void VerifyNtnTransparentGeoFeedbackDisabledDlAndVisibilityLoss()
    {
        DlSduRxObserver dlRx;
        HarqFeedbackObserver ulFbObs;
        PhyRxObserver ueRxObs;

        struct GeoVisibilityAndFadeController
        {
            Ptr<NbIotNtnModel> ntnModel;
            Ptr<MatrixPropagationLossModel> dlLossModel;
            Time serviceDelay{Seconds(0)};
            double dlNormalDb{0.0};
            double dlFailPdschDb{0.0};
            std::vector<NbIotDci> unicastDlDcis;
            uint32_t unicastNpdschCount{0};

            void OnDlTx(Ptr<SpectrumSignalParameters> params)
            {
                auto nb = DynamicCast<NbIotSpectrumSignalParameters>(params);
                if (!nb)
                {
                    return;
                }
                const bool isUnicastDlData = (nb->dci.format == NbIotDciFormat::DCI_N1) &&
                                             !nb->dci.isRar && !nb->dci.isMsg4 &&
                                             (nb->rnti != 0) && (nb->rnti != NB_IOT_SI_RNTI);
                if (!isUnicastDlData)
                {
                    return;
                }
                if (nb->channelType == NbIotChannelType::NPDCCH)
                {
                    unicastDlDcis.push_back(nb->dci);
                    // Simulate transient NTN visibility outage covering UE arrival/EndRx of
                    // TB #2 and TB #5 (after serviceDelay propagation on dlChannel).
                    if (unicastDlDcis.size() == 2u || unicastDlDcis.size() == 5u)
                    {
                        Ptr<NbIotNtnModel> ntnPtr = ntnModel;
                        const Time outageStart =
                            std::max(Seconds(0), serviceDelay - MilliSeconds(5));
                        Simulator::Schedule(outageStart,
                                            [ntnPtr]() { ntnPtr->SetMinElevationDeg(85.0); });
                        Simulator::Schedule(serviceDelay + MilliSeconds(40),
                                            [ntnPtr]() { ntnPtr->SetMinElevationDeg(10.0); });
                    }
                }
                else if (nb->channelType == NbIotChannelType::NPDSCH)
                {
                    unicastNpdschCount++;
                    // Fade TB #4 and TB #6 NPDSCH at StartRx (after serviceDelay, strictly after
                    // their paired NPDCCH finished at UE) so both fail deterministically at -3 dB.
                    if (unicastNpdschCount == 4u || unicastNpdschCount == 6u)
                    {
                        Ptr<MatrixPropagationLossModel> lossPtr = dlLossModel;
                        const double failDb = dlFailPdschDb;
                        const double restoreDb = dlNormalDb;
                        const Time fadeStart =
                            std::max(Seconds(0), serviceDelay - MilliSeconds(2));
                        Simulator::Schedule(fadeStart, [lossPtr, failDb]() {
                            lossPtr->SetDefaultLoss(failDb);
                        });
                        Simulator::Schedule(serviceDelay + nb->duration + MilliSeconds(5),
                                            [lossPtr, restoreDb]() {
                                                lossPtr->SetDefaultLoss(restoreDb);
                                            });
                    }
                }
            }
        };

        GeoVisibilityAndFadeController ctrl;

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
        const double dlNormalLossDb = enbTxDbm - (dlNoiseDbm + 20.0);
        const double dlFailPdschLossDb = enbTxDbm - (dlNoiseDbm - 3.0);
        const double ulNormalLossDb = ueTxDbm - (ulNoiseDbm + 20.0);

        auto satNode = CreateObject<Node>();
        auto gwNode = CreateObject<Node>();
        auto ueNode = CreateObject<Node>();
        NbIotHelper::InstallGeoSatelliteMobility(satNode, 128.0, 35786.0);
        NbIotHelper::InstallGroundGeocentricMobility(gwNode, 37.5, 127.0, 0.0);
        NbIotHelper::InstallGroundGeocentricMobility(ueNode, 35.1, 129.0, 0.0);

        auto satMob = satNode->GetObject<MobilityModel>();
        auto gwMob = gwNode->GetObject<MobilityModel>();
        auto ueMob = ueNode->GetObject<MobilityModel>();

        auto ntnModel = CreateObject<NbIotNtnModel>();
        ntnModel->SetPayloadMode(NbIotNtnPayloadMode::NTN_TRANSPARENT);
        ntnModel->SetOrbitType(NbIotNtnOrbitType::GEO);
        ntnModel->SetSatelliteMobility(satMob);
        ntnModel->SetGatewayMobility(gwMob);
        ntnModel->SetCarrierFrequencyHz(ulFreqHz);
        ntnModel->SetMinElevationDeg(10.0);
        ntnModel->SetGnssPreCompensationEnabled(true);
        ntnModel->SetAttribute("GnssPositionErrorStdM", DoubleValue(0.0));
        ntnModel->SetAttribute("OscillatorDriftPpm", DoubleValue(0.0));
        ntnModel->SetAttribute("UlSyncValidityDuration", TimeValue(Seconds(30.0)));
        ntnModel->AssignStreams(971);

        const Time feederDelay = ntnModel->ComputeFeederOneWayDelay();

        auto dlChannel = CreateObject<MultiModelSpectrumChannel>();
        auto ulChannel = CreateObject<MultiModelSpectrumChannel>();
        auto delayModel = CreateObject<ConstantSpeedPropagationDelayModel>();
        auto dlLoss = CreateObject<MatrixPropagationLossModel>();
        auto ulLoss = CreateObject<MatrixPropagationLossModel>();
        dlLoss->SetDefaultLoss(dlNormalLossDb);
        ulLoss->SetDefaultLoss(ulNormalLossDb);
        dlChannel->SetPropagationDelayModel(delayModel);
        dlChannel->AddPropagationLossModel(dlLoss);
        ulChannel->SetPropagationDelayModel(delayModel);
        ulChannel->AddPropagationLossModel(ulLoss);

        auto ntnCeConfigs = NbIotSpec::GetDefaultNtnCeConfigs(NbIotNtnOrbitType::GEO);
        ntnCeConfigs[0].npdcchRepetitions = 2;
        ntnCeConfigs[0].npdschRepetitions = 1;
        ntnCeConfigs[0].defaultDlMcs = 13;
        ntnCeConfigs[0].defaultDlSfIndex = 3;

        auto enbPhy = CreateObject<NbIotEnbPhy>();
        enbPhy->SetAttribute("BeaconPeriod", TimeValue(Seconds(0)));
        enbPhy->SetCellId(1);
        enbPhy->SetDlCenterFrequencyHz(dlFreqHz);
        enbPhy->SetUlCenterFrequencyHz(ulFreqHz);
        enbPhy->SetTxPowerDbm(enbTxDbm);
        enbPhy->SetNoiseFigureDb(enbNfDb);
        enbPhy->SetMobility(gwMob);
        enbPhy->SetNtnModel(ntnModel);
        enbPhy->SetTxChannel(dlChannel);
        enbPhy->SetChannel(ulChannel);
        enbPhy->GetErrorModel()->AssignStreams(972);

        auto enbMac = CreateObject<NbIotEnbMac>();
        enbMac->SetCeConfigs(ntnCeConfigs);
        enbMac->SetNumHarqProcesses(1);
        enbMac->SetMaxHarqRetx(3);
        enbMac->SetHarqFeedbackDisabled(true);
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
        uePhy->GetErrorModel()->AssignStreams(973);
        uePhy->TraceConnectWithoutContext("RxTrace", MakeCallback(&PhyRxObserver::OnRx, &ueRxObs));

        auto ueRrc = CreateObject<NbIotUeRrc>();
        ueRrc->SetAttribute("InactivityTimer", TimeValue(Seconds(30.0)));
        ueRrc->SetPhy(uePhy);

        auto ueMac = CreateObject<NbIotUeMac>();
        ueMac->SetImsi(ueImsi);
        ueMac->SetCeConfigs(ntnCeConfigs);
        ueMac->SetForcedCeLevel(NbIotCoverageLevel::CE0);
        ueMac->SetPhy(uePhy);
        ueMac->SetRrc(ueRrc);
        ueMac->AssignStreams(974);
        ueMac->SetDlSduRxCallback(MakeCallback(&DlSduRxObserver::HandleDlSdu, &dlRx));

        ctrl.ntnModel = ntnModel;
        ctrl.dlLossModel = dlLoss;
        ctrl.serviceDelay = delayModel->GetDelay(satMob, ueMob);
        ctrl.dlNormalDb = dlNormalLossDb;
        ctrl.dlFailPdschDb = dlFailPdschLossDb;

        SimulatorCleanupGuard cleanup;
        cleanup.Track(enbMac);
        cleanup.Track(enbPhy);
        cleanup.Track(ueMac);
        cleanup.Track(ueRrc);
        cleanup.Track(uePhy);
        cleanup.Track(ntnModel);
        cleanup.Track(dlChannel);
        cleanup.Track(ulChannel);

        dlChannel->TraceConnectWithoutContext("TxSigParams",
                                              MakeCallback(&GeoVisibilityAndFadeController::OnDlTx,
                                                           &ctrl));
        ulChannel->TraceConnectWithoutContext("TxSigParams",
                                              MakeCallback(&HarqFeedbackObserver::OnUlTx,
                                                           &ulFbObs));

        uePhy->StartOperation();
        enbPhy->StartOperation();

        // Connect UE via initial UL SDU after initial t=1 ms SIB31-NB arrives.
        Simulator::Schedule(MilliSeconds(400),
                            &NbIotUeMac::EnqueueUlSdu,
                            ueMac,
                            Create<Packet>(32));

        // Phase A (t=2.0, 2.6, 3.2 s): TB #1 (NDI=T, 42 B) delivers; TB #2 (NDI=F, 38 B) hits
        // NTN visibility outage; TB #3 (NDI=T, 46 B) wraps and must deliver cleanly.
        Simulator::Schedule(MilliSeconds(2000),
                            &NbIotEnbMac::EnqueueDlSdu,
                            enbMac,
                            ueImsi,
                            Create<Packet>(42));
        Simulator::Schedule(MilliSeconds(2600),
                            &NbIotEnbMac::EnqueueDlSdu,
                            enbMac,
                            ueImsi,
                            Create<Packet>(38));
        Simulator::Schedule(MilliSeconds(3200),
                            &NbIotEnbMac::EnqueueDlSdu,
                            enbMac,
                            ueImsi,
                            Create<Packet>(46));

        // Phase B (t=3.8, 4.4, 5.0 s): TB #4 (NDI=F) fails NPDSCH (-3 dB); TB #5 (NDI=T) hits
        // NTN visibility outage; TB #6 (NDI=F) fails NPDSCH (-3 dB) without Chase combining TB #4.
        Simulator::Schedule(MilliSeconds(3800),
                            &NbIotEnbMac::EnqueueDlSdu,
                            enbMac,
                            ueImsi,
                            Create<Packet>(24));
        Simulator::Schedule(MilliSeconds(4400),
                            &NbIotEnbMac::EnqueueDlSdu,
                            enbMac,
                            ueImsi,
                            Create<Packet>(24));
        Simulator::Schedule(MilliSeconds(5000),
                            &NbIotEnbMac::EnqueueDlSdu,
                            enbMac,
                            ueImsi,
                            Create<Packet>(24));

        Simulator::Stop(Seconds(6.0));
        Simulator::Run();

        const uint16_t ueRnti = ueMac->GetRnti();
        const NbIotHarqStats dlStats = enbMac->GetAggregateDlHarqStats();

        std::vector<PhyRxOutcome> failingNpdschOutcomes;
        for (const auto& rec : ueRxObs.outcomes)
        {
            if (rec.channelType == NbIotChannelType::NPDSCH && rec.rnti == ueRnti &&
                rec.combinedSinrDb < 10.0)
            {
                failingNpdschOutcomes.push_back(rec);
            }
        }

        NS_TEST_ASSERT_MSG_GT(feederDelay,
                              MilliSeconds(100),
                              "GEO NTN Transparent feeder one-way delay must exceed 100 ms");
        NS_TEST_ASSERT_MSG_EQ(ueMac->IsConnected(),
                              true,
                              "GEO NTN UE must complete initial RA and remain connected");
        NS_TEST_ASSERT_MSG_EQ(ctrl.unicastDlDcis.size(),
                              6u,
                              "GEO NTN eNB must transmit all 6 unicast DL DCI_N1 grants");
        for (size_t i = 0; i < ctrl.unicastDlDcis.size() && i < 6u; ++i)
        {
            NS_TEST_EXPECT_MSG_EQ(ctrl.unicastDlDcis[i].harqFeedbackDisabled,
                                  true,
                                  "GEO DL DCI " << i << " must advertise harqFeedbackDisabled=true");
            NS_TEST_EXPECT_MSG_EQ(ctrl.unicastDlDcis[i].ndi,
                                  (i % 2u == 0u),
                                  "GEO DL DCI " << i << " must toggle 1-bit NDI on HARQ 0");
        }

        NS_TEST_EXPECT_MSG_EQ(
            dlRx.rxPackets,
            2u,
            "GEO NTN UE MAC must deliver both SDU #1 and wrapped same-NDI SDU #3 after TB #2 "
            "visibility loss");
        NS_TEST_EXPECT_MSG_EQ(dlRx.rxBytes, 88u, "GEO delivered DL bytes must equal 42 + 46 = 88");
        if (dlRx.sizes.size() == 2u)
        {
            NS_TEST_EXPECT_MSG_EQ(dlRx.sizes[0], 42u, "GEO first delivered DL SDU must be 42 B");
            NS_TEST_EXPECT_MSG_EQ(dlRx.sizes[1],
                                  46u,
                                  "GEO second delivered DL SDU must be wrapped same-NDI 46 B TB #3");
        }

        NS_TEST_ASSERT_MSG_EQ(
            failingNpdschOutcomes.size(),
            2u,
            "GEO UE PHY must trace both failing NPDSCH bursts (TB #4 and TB #6)");
        if (failingNpdschOutcomes.size() >= 2u)
        {
            NS_TEST_EXPECT_MSG_EQ(failingNpdschOutcomes[0].success, false, "GEO TB #4 must fail");
            NS_TEST_EXPECT_MSG_EQ(failingNpdschOutcomes[1].success, false, "GEO TB #6 must fail");
            NS_TEST_EXPECT_MSG_EQ_TOL(
                failingNpdschOutcomes[1].combinedSinrDb,
                failingNpdschOutcomes[0].combinedSinrDb,
                0.1,
                "GEO unrelated failing same-NDI TB #6 after TB #5 visibility loss must not "
                "Chase-combine TB #4 (+3.01 dB phantom SINR)");
        }

        NS_TEST_EXPECT_MSG_EQ(ulFbObs.feedbacks.size(),
                              0u,
                              "GEO feedback-disabled DL mode must transmit 0 NPUSCH_F2 feedbacks");
        NS_TEST_EXPECT_MSG_EQ(dlStats.newTxCount, 6u, "GEO DL newTxCount must equal 6");
        NS_TEST_EXPECT_MSG_EQ(dlStats.feedbackDisabledTxCount,
                              6u,
                              "GEO DL feedbackDisabledTxCount must equal 6");
        NS_TEST_EXPECT_MSG_EQ(dlStats.ackCount, 0u, "GEO DL ackCount must be 0");
        NS_TEST_EXPECT_MSG_EQ(dlStats.nackCount, 0u, "GEO DL nackCount must be 0");
        NS_TEST_EXPECT_MSG_EQ(dlStats.retxCount, 0u, "GEO DL retxCount must be 0");
        NS_TEST_EXPECT_MSG_EQ(dlStats.droppedCount, 0u, "GEO DL droppedCount must be 0");
    }

    void DoRun() override
    {
        VerifyUePhyExcludesFeedbackDisabledDlNoCombining();
        VerifyUePhyFeedbackDisabledIsolationFromActiveSoftBuffer(true);
        VerifyUePhyFeedbackDisabledIsolationFromActiveSoftBuffer(false);
        VerifyUeMacAndPhyFeedbackDisabledDlMissedDciAndMixedIsolation();
        VerifyE2eFeedbackDisabledDlMissedNpdcchWraparound();
        VerifyE2eFeedbackDisabledDlNoChaseCombiningAfterMissedNpdcch();
        VerifyNtnTransparentGeoFeedbackDisabledDlAndVisibilityLoss();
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
        AddTestCase(new NbIotHarqUntoggledNdiDuplicateAndAckTestCase(),
                    TestCase::Duration::QUICK);
        AddTestCase(new NbIotFeedbackDisabledUlHarqExclusionTestCase(),
                    TestCase::Duration::QUICK);
        AddTestCase(new NbIotDlHarqPostReservationAckTimeoutTestCase(),
                    TestCase::Duration::QUICK);
        AddTestCase(new NbIotFeedbackDisabledDlHarqExclusionTestCase(),
                    TestCase::Duration::QUICK);
    }
};

static NbIotHarqAndEnergyTestSuite g_nbIotHarqAndEnergyTestSuite;
