/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "nb-iot-mac.h"

#include "ns3/boolean.h"
#include "ns3/log.h"
#include "ns3/simulator.h"
#include "ns3/uinteger.h"

#include <algorithm>
#include <cmath>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NbIotMac");

namespace
{

/**
 * @brief Select the smallest DL subframe index I_SF whose TS 36.213 TBS fits minBytes.
 *
 * @param mcs Downlink MCS index (0..13).
 * @param minBytes Minimum required MAC PDU size in bytes.
 * @return Subframe index I_SF in [0, 7].
 */
uint8_t
SelectMinDlSfIndex(uint8_t mcs, uint32_t minBytes)
{
    const uint32_t minBits = minBytes * 8;
    for (uint8_t iSf = 0; iSf <= 7; ++iSf)
    {
        if (NbIotSpec::GetDlTbsBits(mcs, iSf) >= minBits)
        {
            return iSf;
        }
    }
    return 7;
}

/**
 * @brief Select the smallest UL resource unit index I_RU whose TS 36.213 TBS fits minBytes.
 *
 * @param mcs Uplink MCS index (0..13).
 * @param minBytes Minimum required MAC PDU size in bytes.
 * @return Resource unit index I_RU in [0, 7].
 */
uint8_t
SelectMinUlRuIndex(uint8_t mcs, uint32_t minBytes)
{
    const uint32_t minBits = minBytes * 8;
    for (uint8_t iRu = 0; iRu <= 7; ++iRu)
    {
        if (NbIotSpec::GetUlTbsBits(mcs, iRu) >= minBits)
        {
            return iRu;
        }
    }
    return 7;
}

/**
 * @brief Compute max SDU payload bytes per DL TB after MAC/RLC header overhead.
 *
 * @param tbsBits Downlink transport block size in bits.
 * @return Maximum payload bytes per DL TB (>= 1).
 */
uint32_t
ComputeMaxDlPayloadBytes(uint32_t tbsBits)
{
    const uint32_t tbsBytes = tbsBits / 8;
    const uint32_t hdrBytes = NbIotMacHeader::GetDataHeaderSize(false);
    return (tbsBytes > hdrBytes) ? (tbsBytes - hdrBytes) : 1;
}

/**
 * @brief Compute max SDU payload bytes per UL TB reserving MAC/RLC + piggybacked Short BSR bytes.
 *
 * @param tbsBits Uplink transport block size in bits.
 * @return Maximum payload bytes per UL TB (>= 1).
 */
uint32_t
ComputeMaxUlPayloadBytes(uint32_t tbsBits)
{
    const uint32_t tbsBytes = tbsBits / 8;
    const uint32_t hdrWithBsr = NbIotMacHeader::GetDataHeaderSize(true);
    const uint32_t hdrNoBsr = NbIotMacHeader::GetDataHeaderSize(false);
    if (tbsBytes > hdrWithBsr)
    {
        return tbsBytes - hdrWithBsr;
    }
    return (tbsBytes > hdrNoBsr) ? (tbsBytes - hdrNoBsr) : 1;
}

} // namespace

// ========================================================================= //
// NbIotSarBuffer
// ========================================================================= //

std::vector<Ptr<Packet>>
NbIotSarBuffer::SegmentSdu(Ptr<Packet> sdu,
                           uint32_t sduId,
                           uint16_t rnti,
                           uint64_t imsi,
                           NbIotCoverageLevel ceLevel,
                           uint32_t maxPayloadBytes)
{
    std::vector<Ptr<Packet>> segments;
    if (!sdu || sdu->GetSize() == 0)
    {
        return segments;
    }

    const uint32_t chunkMax = std::max<uint32_t>(1u, maxPayloadBytes);
    const uint32_t totalBytes = sdu->GetSize();
    const uint16_t totalSegs =
        static_cast<uint16_t>((totalBytes + chunkMax - 1) / chunkMax);

    for (uint16_t idx = 0; idx < totalSegs; ++idx)
    {
        const uint32_t offset = static_cast<uint32_t>(idx) * chunkMax;
        const uint32_t len = std::min(chunkMax, totalBytes - offset);
        Ptr<Packet> frag = sdu->CreateFragment(offset, len);

        NbIotMacHeader hdr;
        hdr.SetPduType(NbIotMacPduType::DATA_SEGMENT);
        hdr.SetRnti(rnti);
        hdr.SetImsi(imsi);
        hdr.SetCeLevel(ceLevel);
        hdr.SetSduId(sduId);
        hdr.SetSegmentIndex(idx);
        hdr.SetTotalSegments(totalSegs);
        hdr.SetIsLastSegment(idx + 1 == totalSegs);
        hdr.SetPayloadBytes(static_cast<uint16_t>(len));
        frag->AddHeader(hdr);

        segments.push_back(frag);
    }

    return segments;
}

Ptr<Packet>
NbIotSarBuffer::AddSegment(const NbIotMacHeader& hdr, Ptr<Packet> payload)
{
    if (!payload)
    {
        return nullptr;
    }

    const uint16_t idx = hdr.GetSegmentIndex();
    const uint16_t hdrTotal = hdr.GetTotalSegments();
    if (hdrTotal > 0 && idx >= hdrTotal)
    {
        return nullptr;
    }

    const bool isLast = hdr.IsLastSegment() || (hdrTotal > 0 && idx + 1 == hdrTotal);
    if (isLast && idx == 0)
    {
        return payload->Copy();
    }

    const auto key = std::make_pair(hdr.GetRnti(), hdr.GetSduId());
    auto& entry = m_pending[key];
    if (isLast)
    {
        const uint16_t expectedTotal = static_cast<uint16_t>(idx + 1);
        if (entry.totalSegments > 0 && entry.totalSegments != expectedTotal)
        {
            entry.segments.clear();
            entry.receivedCount = 0;
        }
        entry.totalSegments = expectedTotal;
    }
    else if (hdrTotal > 0 && entry.totalSegments == 0)
    {
        entry.totalSegments = hdrTotal;
    }

    const uint16_t minSize =
        std::max<uint16_t>(static_cast<uint16_t>(idx + 1), entry.totalSegments);
    if (entry.segments.size() < minSize)
    {
        entry.segments.resize(minSize, nullptr);
    }
    entry.lastUpdate = Simulator::Now();

    if (!entry.segments[idx])
    {
        entry.segments[idx] = payload->Copy();
        entry.receivedCount++;
    }

    if (entry.totalSegments > 0 && entry.receivedCount == entry.totalSegments)
    {
        Ptr<Packet> assembled = Create<Packet>();
        for (uint16_t i = 0; i < entry.totalSegments; ++i)
        {
            if (!entry.segments[i])
            {
                return nullptr;
            }
            assembled->AddAtEnd(entry.segments[i]);
        }
        m_pending.erase(key);
        return assembled;
    }

    // Periodically prune stale incomplete SDUs (> 60 s old)
    if (m_pending.size() > 64)
    {
        const Time now = Simulator::Now();
        for (auto it = m_pending.begin(); it != m_pending.end();)
        {
            if (now - it->second.lastUpdate > Seconds(60.0))
            {
                it = m_pending.erase(it);
            }
            else
            {
                ++it;
            }
        }
    }

    return nullptr;
}

void
NbIotSarBuffer::Clear()
{
    m_pending.clear();
}

// ========================================================================= //
// NbIotEnbMac
// ========================================================================= //

NS_OBJECT_ENSURE_REGISTERED(NbIotEnbMac);

TypeId
NbIotEnbMac::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NbIotEnbMac")
            .SetParent<Object>()
            .SetGroupName("NbIot")
            .AddConstructor<NbIotEnbMac>()
            .AddAttribute("NumHarqProcesses",
                          "Number of parallel HARQ processes per UE (1..8; default 2).",
                          UintegerValue(2),
                          MakeUintegerAccessor(&NbIotEnbMac::m_numHarqProcesses),
                          MakeUintegerChecker<uint8_t>(1, 8))
            .AddAttribute("MaxHarqRetx",
                          "Maximum HARQ retransmissions per TB.",
                          UintegerValue(3),
                          MakeUintegerAccessor(&NbIotEnbMac::m_maxHarqRetx),
                          MakeUintegerChecker<uint8_t>(0, 16))
            .AddAttribute("HarqFeedbackDisabled",
                          "Rel-17 NTN mode: disable HARQ-ACK feedback for DL and UL.",
                          BooleanValue(false),
                          MakeBooleanAccessor(&NbIotEnbMac::SetHarqFeedbackDisabled,
                                              &NbIotEnbMac::IsHarqFeedbackDisabled),
                          MakeBooleanChecker())
            .AddAttribute("SchedulerPeriod",
                          "Scheduling tick interval at eNB MAC.",
                          TimeValue(MilliSeconds(5)),
                          MakeTimeAccessor(&NbIotEnbMac::m_schedulerPeriod),
                          MakeTimeChecker())
            .AddAttribute("UeInactivityTimer",
                          "Inactivity timeout after which eNB releases UE context to IDLE.",
                          TimeValue(Seconds(10.0)),
                          MakeTimeAccessor(&NbIotEnbMac::m_ueInactivityTimer),
                          MakeTimeChecker())
            .AddAttribute("PagingRetryInterval",
                          "Interval between paging retries for UEs in eDRX sleep.",
                          TimeValue(MilliSeconds(400)),
                          MakeTimeAccessor(&NbIotEnbMac::m_pagingRetryInterval),
                          MakeTimeChecker());
    return tid;
}

NbIotEnbMac::NbIotEnbMac()
    : m_phy(nullptr),
      m_ceConfigs(NbIotSpec::GetDefaultTerrestrialCeConfigs()),
      m_numHarqProcesses(2),
      m_maxHarqRetx(3),
      m_harqFeedbackDisabled(false),
      m_nextRnti(1001),
      m_nextDlSduId(1),
      m_schedulerPeriod(MilliSeconds(5)),
      m_ueInactivityTimer(Seconds(10.0)),
      m_pagingRetryInterval(MilliSeconds(400)),
      m_dlBusyUntil(Seconds(0)),
      m_ulBusyUntil(Seconds(0)),
      m_completedRaCount(0)
{
    NS_LOG_FUNCTION(this);
}

NbIotEnbMac::~NbIotEnbMac()
{
    NS_LOG_FUNCTION(this);
}

void
NbIotEnbMac::DoDispose()
{
    NS_LOG_FUNCTION(this);
    m_schedulerEvent.Cancel();
    for (auto& [rnti, ctx] : m_ueContexts)
    {
        ctx.inactivityEvent.Cancel();
        if (ctx.dlHarq)
        {
            ctx.dlHarq->Dispose();
        }
        if (ctx.ulHarq)
        {
            ctx.ulHarq->Dispose();
        }
    }
    m_ueContexts.clear();
    m_imsiToRnti.clear();
    m_pendingDl.clear();
    m_ulReassembly.Clear();
    m_phy = nullptr;
    m_ulSduRxCb = MakeNullCallback<void, uint64_t, uint16_t, Ptr<Packet>>();
    m_ueConnectedCb = MakeNullCallback<void, uint64_t, uint16_t>();
    Object::DoDispose();
}

void
NbIotEnbMac::SetPhy(Ptr<NbIotEnbPhy> phy)
{
    NS_LOG_FUNCTION(this << phy);
    m_phy = phy;
    if (m_phy)
    {
        m_phy->SetNprachRxCallback(MakeCallback(&NbIotEnbMac::HandleNprachRx, this));
        m_phy->SetNpuschF1RxCallback(MakeCallback(&NbIotEnbMac::HandleNpuschF1Rx, this));
        m_phy->SetNpuschF2RxCallback(MakeCallback(&NbIotEnbMac::HandleNpuschF2Rx, this));
        m_phy->SetGetUlHarqPriorSinrCallback(MakeCallback(&NbIotEnbMac::GetUlHarqPriorSinr, this));
        m_phy->SetUpdateUlHarqSinrCallback(MakeCallback(&NbIotEnbMac::UpdateUlHarqSinr, this));
    }
}

Ptr<NbIotEnbPhy>
NbIotEnbMac::GetPhy() const
{
    return m_phy;
}

void
NbIotEnbMac::SetCeConfigs(const std::array<NbIotCeConfig, 3>& configs)
{
    m_ceConfigs = configs;
}

const std::array<NbIotCeConfig, 3>&
NbIotEnbMac::GetCeConfigs() const
{
    return m_ceConfigs;
}

void
NbIotEnbMac::SetNumHarqProcesses(uint8_t numProcesses)
{
    m_numHarqProcesses = std::clamp<uint8_t>(numProcesses, 1, 8);
    for (auto& [rnti, ctx] : m_ueContexts)
    {
        if (ctx.dlHarq)
        {
            ctx.dlHarq->SetNumProcesses(m_numHarqProcesses);
        }
        if (ctx.ulHarq)
        {
            ctx.ulHarq->SetNumProcesses(m_numHarqProcesses);
        }
    }
}

void
NbIotEnbMac::SetMaxHarqRetx(uint8_t maxRetx)
{
    m_maxHarqRetx = maxRetx;
    for (auto& [rnti, ctx] : m_ueContexts)
    {
        if (ctx.dlHarq)
        {
            ctx.dlHarq->SetMaxRetx(m_maxHarqRetx);
        }
        if (ctx.ulHarq)
        {
            ctx.ulHarq->SetMaxRetx(m_maxHarqRetx);
        }
    }
}

void
NbIotEnbMac::SetHarqFeedbackDisabled(bool disabled)
{
    m_harqFeedbackDisabled = disabled;
    for (auto& [rnti, ctx] : m_ueContexts)
    {
        if (ctx.dlHarq)
        {
            ctx.dlHarq->SetAllFeedbackDisabled(disabled);
        }
        if (ctx.ulHarq)
        {
            ctx.ulHarq->SetAllFeedbackDisabled(disabled);
        }
    }
}

bool
NbIotEnbMac::IsHarqFeedbackDisabled() const
{
    return m_harqFeedbackDisabled;
}

Time
NbIotEnbMac::EstimateOneWayDelay() const
{
    if (!m_phy || !m_phy->GetNtnModel() || !m_phy->GetNtnModel()->IsNtnEnabled())
    {
        return Seconds(0);
    }
    auto ntn = m_phy->GetNtnModel();
    Time feederDelay = ntn->ComputeFeederOneWayDelay();
    double serviceOneWayS = 0.003; // ~900 km slant default for LEO
    if (auto satMob = ntn->GetSatelliteMobility())
    {
        double r = satMob->GetPosition().GetLength();
        double altM = std::max(100000.0, r - 6371000.0);
        serviceOneWayS = altM / NB_IOT_SPEED_OF_LIGHT;
    }
    else if (ntn->GetOrbitType() == NbIotNtnOrbitType::MEO)
    {
        serviceOneWayS = 0.030;
    }
    else if (ntn->GetOrbitType() == NbIotNtnOrbitType::GEO)
    {
        serviceOneWayS = 0.120;
    }
    return feederDelay + Seconds(serviceOneWayS);
}

uint32_t
NbIotEnbMac::GetActiveKOffsetMs() const
{
    if (!m_phy || !m_phy->GetNtnModel() || !m_phy->GetNtnModel()->IsNtnEnabled())
    {
        return 0;
    }
    return m_phy->GetNtnModel()->ComputeRecommendedKOffsetMs();
}

void
NbIotEnbMac::AddUeUlWindow(UeContext& ueCtx, Time ueTxStart, Time ueTxEnd)
{
    const Time now = Simulator::Now();
    ueCtx.ueUlTxWindows.erase(
        std::remove_if(ueCtx.ueUlTxWindows.begin(),
                       ueCtx.ueUlTxWindows.end(),
                       [now](const auto& w) { return w.second < now; }),
        ueCtx.ueUlTxWindows.end());
    ueCtx.ueUlTxWindows.emplace_back(ueTxStart, ueTxEnd);
}

Time
NbIotEnbMac::ReserveDlSlot(UeContext* ueCtx, double dlTotalDurationMs)
{
    const Time now = Simulator::Now();
    Time txStart = std::max(now, m_dlBusyUntil);
    const Time dur = MilliSeconds(dlTotalDurationMs);
    const Time oneWay = EstimateOneWayDelay();

    // Ensure the DL arrival window at the UE does not overlap any scheduled UE UL TX window
    // (HD-FDD Type B avoidance)
    if (ueCtx && !ueCtx->ueUlTxWindows.empty())
    {
        bool adjusted = true;
        int guard = 0;
        while (adjusted && guard < 32)
        {
            adjusted = false;
            guard++;
            Time ueRxStart = txStart + oneWay;
            Time ueRxEnd = ueRxStart + dur;
            for (const auto& win : ueCtx->ueUlTxWindows)
            {
                if (ueRxStart < win.second + MilliSeconds(2) &&
                    ueRxEnd > win.first - MilliSeconds(2))
                {
                    Time neededTxStart = win.second + MilliSeconds(3) - oneWay;
                    if (neededTxStart > txStart)
                    {
                        txStart = neededTxStart;
                        adjusted = true;
                    }
                }
            }
        }
    }

    m_dlBusyUntil = txStart + dur + MilliSeconds(1);
    return txStart;
}

void
NbIotEnbMac::ScheduleDlTransmission(UeContext& ueCtx,
                                    const NbIotDci& dci,
                                    Ptr<Packet> macPdu,
                                    uint16_t npdcchReps)
{
    if (!m_phy)
    {
        return;
    }

    const uint16_t pdcchRep = std::max<uint16_t>(1, npdcchReps);
    const double pdcchDurMs = static_cast<double>(pdcchRep) * NB_IOT_SUBFRAME_MS;
    const double pdschDurMs = NbIotSpec::GetNpdschDurationMs(dci.resourceIndex, dci.repetitions);
    const double k0Ms = static_cast<double>(std::max<uint32_t>(4, dci.schedulingDelayMs));
    const double totalDlMs = pdcchDurMs + k0Ms + pdschDurMs;

    const Time txStart = ReserveDlSlot(&ueCtx, totalDlMs);
    const Time now = Simulator::Now();
    const Time delayToPdcch = std::max(Seconds(0), txStart - now);
    const Time delayToPdsch = delayToPdcch + MilliSeconds(pdcchDurMs + k0Ms);

    Simulator::Schedule(delayToPdcch, &NbIotEnbPhy::SendNpdcch, m_phy, dci, pdcchRep);
    Simulator::Schedule(delayToPdsch, &NbIotEnbPhy::SendNpdsch, m_phy, dci, macPdu->Copy());

    // If HARQ-ACK feedback is enabled (and not RAR/Msg4 control), predict UE's NPUSCH F2 TX window
    if (!dci.harqFeedbackDisabled && !dci.isRar && !dci.isMsg4)
    {
        const auto& ceCfg = m_ceConfigs[static_cast<uint8_t>(ueCtx.ceLevel)];
        const Time oneWay = EstimateOneWayDelay();
        const double ackDurMs = NbIotSpec::GetNpuschF2DurationMs(ceCfg.ulScs) *
                                static_cast<double>(std::max<uint16_t>(1, ceCfg.npuschRepetitions));
        const Time ueAckStart =
            txStart + oneWay + MilliSeconds(totalDlMs + static_cast<double>(dci.harqAckDelayMs));
        const Time ueAckEnd = ueAckStart + MilliSeconds(ackDurMs + NB_IOT_HD_FDD_SWITCH_MS + 2.0);
        AddUeUlWindow(ueCtx, ueAckStart, ueAckEnd);
    }
}

void
NbIotEnbMac::HandleNprachRx(uint64_t imsi,
                            uint32_t preambleId,
                            NbIotCoverageLevel ceLevel,
                            double sinrDb,
                            double residualTimingErrorUs)
{
    NS_LOG_FUNCTION(this << imsi << preambleId << ceLevel << sinrDb);

    // Allocate temporary C-RNTI and initialize context
    uint16_t tempRnti = m_nextRnti++;
    if (auto itExisting = m_imsiToRnti.find(imsi); itExisting != m_imsiToRnti.end())
    {
        tempRnti = itExisting->second;
    }

    auto& ctx = m_ueContexts[tempRnti];
    ctx.rnti = tempRnti;
    ctx.ceLevel = ceLevel;
    ctx.lastActivity = Simulator::Now();
    if (!ctx.dlHarq)
    {
        ctx.dlHarq = CreateObject<NbIotHarqManager>();
        ctx.dlHarq->SetNumProcesses(m_numHarqProcesses);
        ctx.dlHarq->SetMaxRetx(m_maxHarqRetx);
        ctx.dlHarq->SetAllFeedbackDisabled(m_harqFeedbackDisabled);
    }
    if (!ctx.ulHarq)
    {
        ctx.ulHarq = CreateObject<NbIotHarqManager>();
        ctx.ulHarq->SetNumProcesses(m_numHarqProcesses);
        ctx.ulHarq->SetMaxRetx(m_maxHarqRetx);
        ctx.ulHarq->SetAllFeedbackDisabled(m_harqFeedbackDisabled);
    }

    const auto& ceCfg = m_ceConfigs[static_cast<uint8_t>(ceLevel)];

    // Build Msg2 RAR MAC PDU (TS 36.321 Sec. 6.1.5 / 6.2.2: 1B E/T/RAPID + 6B MAC RAR = 7B)
    NbIotMacHeader rarHdr;
    rarHdr.SetPduType(NbIotMacPduType::RAR);
    rarHdr.SetRnti(tempRnti);
    rarHdr.SetAssignedRnti(tempRnti);
    rarHdr.SetPreambleId(static_cast<uint16_t>(preambleId));
    rarHdr.SetCeLevel(ceLevel);
    rarHdr.SetTaCommandUs(static_cast<uint32_t>(std::max(0.0, residualTimingErrorUs)));

    Ptr<Packet> rarPkt = Create<Packet>(0);
    rarPkt->AddHeader(rarHdr);

    NbIotDci rarDci;
    rarDci.format = NbIotDciFormat::DCI_N1;
    rarDci.rnti = tempRnti;
    rarDci.mcs = std::min<uint8_t>(ceCfg.defaultDlMcs, 4); // Robust MCS for RAR
    rarDci.resourceIndex = SelectMinDlSfIndex(rarDci.mcs, rarPkt->GetSize());
    rarDci.repetitions = ceCfg.npdschRepetitions;
    rarDci.schedulingDelayMs = 4;
    rarDci.harqFeedbackDisabled = true; // RAR does not use HARQ-ACK
    rarDci.tbsBits = NbIotSpec::GetDlTbsBits(rarDci.mcs, rarDci.resourceIndex);
    rarDci.isRar = true;
    rarDci.preambleId = preambleId;

    ScheduleDlTransmission(ctx, rarDci, rarPkt, ceCfg.npdcchRepetitions);
}

void
NbIotEnbMac::HandleNpuschF1Rx(uint16_t rnti,
                              uint8_t harqId,
                              bool /* ndi */,
                              Ptr<Packet> packet,
                              bool success,
                              double sinrDb)
{
    NS_LOG_FUNCTION(this << rnti << static_cast<int>(harqId) << success << sinrDb);
    auto it = m_ueContexts.find(rnti);
    if (it == m_ueContexts.end())
    {
        return;
    }

    auto& ctx = it->second;
    RefreshUeActivity(ctx);

    auto reconcileUlGrant = [&ctx, harqId]() {
        auto grantIt = ctx.ulGrantBytesByHarq.find(harqId);
        if (grantIt != ctx.ulGrantBytesByHarq.end())
        {
            const uint32_t granted = grantIt->second;
            ctx.inFlightUlGrantedBytes =
                (ctx.inFlightUlGrantedBytes > granted) ? (ctx.inFlightUlGrantedBytes - granted) : 0;
            ctx.ulGrantBytesByHarq.erase(grantIt);
        }
    };

    if (!success || !packet)
    {
        reconcileUlGrant();
        if (ctx.ulHarq && !ctx.ulHarq->IsProcessFeedbackDisabled(harqId))
        {
            ctx.ulHarq->HandleNack(harqId);
            TriggerScheduler();
        }
        return;
    }

    if (packet->GetSize() < NbIotMacHeader::GetMinSerializedSize())
    {
        reconcileUlGrant();
        return;
    }
    NbIotMacHeader hdr;
    packet->RemoveHeader(hdr);

    if (hdr.GetPduType() == NbIotMacPduType::MSG3_RRC_REQ)
    {
        const uint64_t imsi = hdr.GetImsi();
        ctx.imsi = imsi;
        ctx.ceLevel = hdr.GetCeLevel();
        ctx.connected = true;
        RefreshUeActivity(ctx);
        ctx.reportedBsrBytes = hdr.GetBsrBytes();
        ctx.inFlightUlGrantedBytes = 0;
        ctx.ulGrantBytesByHarq.clear();
        m_imsiToRnti[imsi] = rnti;
        m_completedRaCount++;

        const auto& ceCfg = m_ceConfigs[static_cast<uint8_t>(ctx.ceLevel)];

        // Send Msg4 Contention Resolution
        NbIotMacHeader msg4Hdr;
        msg4Hdr.SetPduType(NbIotMacPduType::MSG4_CONTENTION_RES);
        msg4Hdr.SetRnti(rnti);
        msg4Hdr.SetAssignedRnti(rnti);
        msg4Hdr.SetImsi(imsi);
        msg4Hdr.SetCeLevel(ctx.ceLevel);

        Ptr<Packet> msg4Pkt = Create<Packet>(0);
        msg4Pkt->AddHeader(msg4Hdr);

        NbIotDci msg4Dci;
        msg4Dci.format = NbIotDciFormat::DCI_N1;
        msg4Dci.rnti = rnti;
        msg4Dci.mcs = std::min<uint8_t>(ceCfg.defaultDlMcs, 4);
        msg4Dci.resourceIndex = SelectMinDlSfIndex(msg4Dci.mcs, msg4Pkt->GetSize());
        msg4Dci.repetitions = ceCfg.npdschRepetitions;
        msg4Dci.schedulingDelayMs = 4;
        msg4Dci.harqFeedbackDisabled = true;
        msg4Dci.tbsBits = NbIotSpec::GetDlTbsBits(msg4Dci.mcs, msg4Dci.resourceIndex);
        msg4Dci.isMsg4 = true;

        ScheduleDlTransmission(ctx, msg4Dci, msg4Pkt, ceCfg.npdcchRepetitions);

        FlushPendingDlForImsi(imsi, ctx);
        if (!m_ueConnectedCb.IsNull())
        {
            m_ueConnectedCb(imsi, rnti);
        }
        TriggerScheduler();
        return;
    }

    if (hdr.GetPduType() == NbIotMacPduType::BSR)
    {
        if (hdr.GetBsrBytes() == 0)
        {
            // Padding Short BSR answering a scheduled UL grant with an empty UE buffer
            reconcileUlGrant();
            if (ctx.ulHarq && !ctx.ulHarq->IsProcessFeedbackDisabled(harqId))
            {
                ctx.ulHarq->HandleAck(harqId);
            }
            ctx.reportedBsrBytes = 0;
        }
        else
        {
            ctx.reportedBsrBytes = std::max(ctx.reportedBsrBytes, hdr.GetBsrBytes());
        }
        TriggerScheduler();
        return;
    }

    reconcileUlGrant();

    if (hdr.GetPduType() == NbIotMacPduType::DATA_SEGMENT)
    {
        if (ctx.ulHarq && !ctx.ulHarq->IsProcessFeedbackDisabled(harqId))
        {
            ctx.ulHarq->HandleAck(harqId);
        }
        ctx.reportedBsrBytes = hdr.GetBsrBytes();
        hdr.SetRnti(rnti);

        Ptr<Packet> fullSdu = m_ulReassembly.AddSegment(hdr, packet);
        if (fullSdu && !m_ulSduRxCb.IsNull())
        {
            m_ulSduRxCb(ctx.imsi, rnti, fullSdu);
        }
        TriggerScheduler();
    }
}

void
NbIotEnbMac::HandleNpuschF2Rx(uint16_t rnti, uint8_t harqId, bool ack, bool success)
{
    NS_LOG_FUNCTION(this << rnti << static_cast<int>(harqId) << ack << success);
    auto it = m_ueContexts.find(rnti);
    if (it == m_ueContexts.end() || !it->second.dlHarq)
    {
        return;
    }
    auto& ctx = it->second;
    RefreshUeActivity(ctx);

    if (success && ack)
    {
        ctx.dlHarq->HandleAck(harqId);
    }
    else
    {
        ctx.dlHarq->HandleNack(harqId);
    }
    TriggerScheduler();
}

double
NbIotEnbMac::GetUlHarqPriorSinr(uint16_t rnti, uint8_t harqId, bool ndi)
{
    auto it = m_ueContexts.find(rnti);
    if (it == m_ueContexts.end() || !it->second.ulHarq)
    {
        return 0.0;
    }
    return it->second.ulHarq->GetRxPriorSinrLinear(harqId, ndi);
}

void
NbIotEnbMac::UpdateUlHarqSinr(uint16_t rnti,
                              uint8_t harqId,
                              bool ndi,
                              double combinedSinrLinear,
                              bool success)
{
    auto it = m_ueContexts.find(rnti);
    if (it == m_ueContexts.end() || !it->second.ulHarq)
    {
        return;
    }
    it->second.ulHarq->UpdateRxCombiningState(harqId, ndi, combinedSinrLinear, success);
}

bool
NbIotEnbMac::EnqueueDlSdu(uint64_t imsi, Ptr<Packet> sdu)
{
    NS_LOG_FUNCTION(this << imsi << (sdu ? sdu->GetSize() : 0));
    if (!sdu)
    {
        return false;
    }

    auto rntiIt = m_imsiToRnti.find(imsi);
    if (rntiIt != m_imsiToRnti.end())
    {
        auto ctxIt = m_ueContexts.find(rntiIt->second);
        if (ctxIt != m_ueContexts.end() && ctxIt->second.connected)
        {
            auto& ctx = ctxIt->second;
            RefreshUeActivity(ctx);
            const auto& ceCfg = m_ceConfigs[static_cast<uint8_t>(ctx.ceLevel)];
            const uint32_t tbsBits =
                NbIotSpec::GetDlTbsBits(ceCfg.defaultDlMcs, ceCfg.defaultDlSfIndex);
            const uint32_t maxPayloadBytes = ComputeMaxDlPayloadBytes(tbsBits);

            auto segs = NbIotSarBuffer::SegmentSdu(sdu,
                                                   m_nextDlSduId++,
                                                   ctx.rnti,
                                                   imsi,
                                                   ctx.ceLevel,
                                                   maxPayloadBytes);
            for (auto& seg : segs)
            {
                ctx.dlSegmentQueue.push_back(seg);
            }
            TriggerScheduler();
            return true;
        }
    }

    // UE not yet RRC_CONNECTED: buffer SDU and page the UE
    m_pendingDl[imsi].push_back(sdu->Copy());
    SendPaging(imsi);
    return true;
}

void
NbIotEnbMac::FlushPendingDlForImsi(uint64_t imsi, UeContext& ueCtx)
{
    auto it = m_pendingDl.find(imsi);
    if (it == m_pendingDl.end())
    {
        return;
    }

    const auto& ceCfg = m_ceConfigs[static_cast<uint8_t>(ueCtx.ceLevel)];
    const uint32_t tbsBits = NbIotSpec::GetDlTbsBits(ceCfg.defaultDlMcs, ceCfg.defaultDlSfIndex);
    const uint32_t maxPayloadBytes = ComputeMaxDlPayloadBytes(tbsBits);

    while (!it->second.empty())
    {
        Ptr<Packet> sdu = it->second.front();
        it->second.pop_front();
        auto segs = NbIotSarBuffer::SegmentSdu(sdu,
                                               m_nextDlSduId++,
                                               ueCtx.rnti,
                                               imsi,
                                               ueCtx.ceLevel,
                                               maxPayloadBytes);
        for (auto& seg : segs)
        {
            ueCtx.dlSegmentQueue.push_back(seg);
        }
    }
    m_pendingDl.erase(it);
}

void
NbIotEnbMac::RefreshUeActivity(UeContext& ueCtx)
{
    ueCtx.lastActivity = Simulator::Now();
    ueCtx.inactivityEvent.Cancel();
    if (ueCtx.connected && m_ueInactivityTimer > Seconds(0))
    {
        ueCtx.inactivityEvent = Simulator::Schedule(m_ueInactivityTimer,
                                                    &NbIotEnbMac::OnUeInactivityTimeout,
                                                    this,
                                                    ueCtx.rnti);
    }
}

void
NbIotEnbMac::OnUeInactivityTimeout(uint16_t rnti)
{
    auto it = m_ueContexts.find(rnti);
    if (it == m_ueContexts.end())
    {
        return;
    }
    auto& ctx = it->second;
    ctx.connected = false;
    ctx.inFlightUlGrantedBytes = 0;
    ctx.reportedBsrBytes = 0;
    ctx.ulGrantBytesByHarq.clear();
    if (ctx.dlHarq)
    {
        ctx.dlHarq->Reset();
    }
    if (ctx.ulHarq)
    {
        ctx.ulHarq->Reset();
    }
}

void
NbIotEnbMac::SendPaging(uint64_t imsi, uint32_t attempt)
{
    if (!m_phy)
    {
        return;
    }
    auto pendIt = m_pendingDl.find(imsi);
    if (pendIt == m_pendingDl.end() || pendIt->second.empty())
    {
        return;
    }
    if (auto rIt = m_imsiToRnti.find(imsi); rIt != m_imsiToRnti.end())
    {
        auto cIt = m_ueContexts.find(rIt->second);
        if (cIt != m_ueContexts.end() && cIt->second.connected)
        {
            return;
        }
    }

    // Use CE1-grade robust repetitions for paging so idle UEs reliably wake up
    const auto& ceCfg = m_ceConfigs[1];
    NbIotMacHeader pageHdr;
    pageHdr.SetPduType(NbIotMacPduType::PAGING);
    pageHdr.SetRnti(0);
    pageHdr.SetImsi(imsi);

    Ptr<Packet> pagePkt = Create<Packet>(0);
    pagePkt->AddHeader(pageHdr);

    NbIotDci pageDci;
    pageDci.format = NbIotDciFormat::DCI_N2;
    pageDci.rnti = 0; // Broadcast paging
    pageDci.mcs = 2;
    pageDci.resourceIndex = SelectMinDlSfIndex(pageDci.mcs, pagePkt->GetSize());
    pageDci.repetitions = ceCfg.npdschRepetitions;
    pageDci.schedulingDelayMs = 4;
    pageDci.harqFeedbackDisabled = true;
    pageDci.tbsBits = NbIotSpec::GetDlTbsBits(pageDci.mcs, pageDci.resourceIndex);

    const double pdcchDurMs = static_cast<double>(ceCfg.npdcchRepetitions);
    const double pdschDurMs =
        NbIotSpec::GetNpdschDurationMs(pageDci.resourceIndex, pageDci.repetitions);
    const Time txStart = ReserveDlSlot(nullptr, pdcchDurMs + 4.0 + pdschDurMs);
    const Time delay = std::max(Seconds(0), txStart - Simulator::Now());

    Simulator::Schedule(delay, &NbIotEnbPhy::SendNpdcch, m_phy, pageDci, ceCfg.npdcchRepetitions);
    Simulator::Schedule(delay + MilliSeconds(pdcchDurMs + 4.0),
                        &NbIotEnbPhy::SendNpdsch,
                        m_phy,
                        pageDci,
                        pagePkt);

    if (attempt + 1 < 12 && m_pagingRetryInterval > Seconds(0))
    {
        Simulator::Schedule(m_pagingRetryInterval, &NbIotEnbMac::SendPaging, this, imsi, attempt + 1);
    }
}

void
NbIotEnbMac::TriggerScheduler()
{
    if (!m_schedulerEvent.IsPending())
    {
        m_schedulerEvent = Simulator::Schedule(MilliSeconds(1), &NbIotEnbMac::RunScheduler, this);
    }
}

void
NbIotEnbMac::ScheduleUlGrant(UeContext& ueCtx, uint8_t harqId, bool isRetx)
{
    if (!m_phy)
    {
        return;
    }

    const auto& ceCfg = m_ceConfigs[static_cast<uint8_t>(ueCtx.ceLevel)];
    const uint32_t kOffsetMs = GetActiveKOffsetMs();
    const uint32_t baseK2Ms = 8;
    const uint32_t schedDelayMs = baseK2Ms + kOffsetMs;
    const uint8_t ulRuIndex =
        std::max(ceCfg.defaultUlRuIndex,
                 SelectMinUlRuIndex(ceCfg.defaultUlMcs, NbIotMacHeader::GetDataHeaderSize(false) + 1));
    const uint32_t tbsBits = NbIotSpec::GetUlTbsBits(ceCfg.defaultUlMcs, ulRuIndex);
    const uint32_t grantPayloadBytes = ComputeMaxUlPayloadBytes(tbsBits);
    const double ulDurMs = NbIotSpec::GetNpuschF1DurationMs(ceCfg.ulScs,
                                                            ceCfg.defaultUlTones,
                                                            ulRuIndex,
                                                            ceCfg.npuschRepetitions);

    const uint16_t pdcchReps = std::max<uint16_t>(1, ceCfg.npdcchRepetitions);
    const double pdcchDurMs = static_cast<double>(pdcchReps) * NB_IOT_SUBFRAME_MS;
    const Time oneWay = EstimateOneWayDelay();
    const Time rtt = oneWay * 2;

    // Reserve DL slot for NPDCCH DCI N0
    Time dciStart = ReserveDlSlot(&ueCtx, pdcchDurMs);
    Time expectedUeRxEnd = dciStart + oneWay + MilliSeconds(pdcchDurMs);

    // Ensure UL bursts do not overlap global m_ulBusyUntil or this UE's own pending UL windows
    // (such as scheduled DL HARQ-ACK NPUSCH Format 2 transmissions)
    Time expectedUlStart = expectedUeRxEnd + MilliSeconds(schedDelayMs);
    if (expectedUlStart < m_ulBusyUntil)
    {
        expectedUlStart = m_ulBusyUntil;
    }
    for (const auto& win : ueCtx.ueUlTxWindows)
    {
        if (expectedUlStart < win.second + MilliSeconds(2) &&
            expectedUlStart + MilliSeconds(ulDurMs) > win.first - MilliSeconds(2))
        {
            expectedUlStart = std::max(expectedUlStart, win.second + MilliSeconds(3));
        }
    }

    const uint32_t totalSchedDelay = static_cast<uint32_t>(std::max<double>(
        static_cast<double>(schedDelayMs),
        std::ceil((expectedUlStart - expectedUeRxEnd).GetSeconds() * 1000.0)));
    expectedUlStart = expectedUeRxEnd + MilliSeconds(totalSchedDelay);
    m_ulBusyUntil = expectedUlStart + MilliSeconds(ulDurMs + 2.0);

    NbIotDci dci;
    dci.format = NbIotDciFormat::DCI_N0;
    dci.rnti = ueCtx.rnti;
    dci.mcs = ceCfg.defaultUlMcs;
    dci.resourceIndex = ulRuIndex;
    dci.numTones = ceCfg.defaultUlTones;
    dci.scs = ceCfg.ulScs;
    dci.repetitions = ceCfg.npuschRepetitions;
    dci.schedulingDelayMs = totalSchedDelay;
    dci.harqProcessId = harqId;
    dci.harqFeedbackDisabled = ueCtx.ulHarq->IsProcessFeedbackDisabled(harqId);
    dci.tbsBits = tbsBits;

    const Time now = Simulator::Now();
    const Time ulAckTimeout =
        (dciStart - now) + rtt +
        MilliSeconds(pdcchDurMs + static_cast<double>(totalSchedDelay) + ulDurMs + 120.0);

    if (isRetx)
    {
        dci.ndi = ueCtx.ulHarq->GetProcess(harqId).ndi;
        ueCtx.ulHarq->RecordRetx(harqId, dci, ulAckTimeout);
    }
    else
    {
        dci.ndi = ueCtx.ulHarq->RecordNewTx(harqId, Create<Packet>(1), dci, ulAckTimeout);
        ueCtx.inFlightUlGrantedBytes += grantPayloadBytes;
        if (!dci.harqFeedbackDisabled)
        {
            ueCtx.ulGrantBytesByHarq[harqId] = grantPayloadBytes;
        }
        else
        {
            Simulator::Schedule(ulAckTimeout,
                                &NbIotEnbMac::OnFeedbackDisabledUlGrantFinished,
                                this,
                                ueCtx.rnti,
                                grantPayloadBytes);
        }
    }

    AddUeUlWindow(ueCtx,
                  expectedUlStart,
                  expectedUlStart + MilliSeconds(ulDurMs + NB_IOT_HD_FDD_SWITCH_MS + 2.0));
    Simulator::Schedule(std::max(Seconds(0), dciStart - now),
                        &NbIotEnbPhy::SendNpdcch,
                        m_phy,
                        dci,
                        pdcchReps);
}

void
NbIotEnbMac::OnFeedbackDisabledUlGrantFinished(uint16_t rnti, uint32_t grantedBytes)
{
    auto it = m_ueContexts.find(rnti);
    if (it == m_ueContexts.end())
    {
        return;
    }
    auto& ctx = it->second;
    ctx.inFlightUlGrantedBytes =
        (ctx.inFlightUlGrantedBytes > grantedBytes) ? (ctx.inFlightUlGrantedBytes - grantedBytes) : 0;
}

void
NbIotEnbMac::RunScheduler()
{
    NS_LOG_FUNCTION(this);
    bool moreWorkPending = false;
    const Time rtt = EstimateOneWayDelay() * 2;

    for (auto& [rnti, ctx] : m_ueContexts)
    {
        if (!ctx.connected)
        {
            continue;
        }

        const auto& ceCfg = m_ceConfigs[static_cast<uint8_t>(ctx.ceLevel)];

        // 1. Schedule Downlink HARQ Retransmission or New DL Segment
        if (ctx.dlHarq)
        {
            auto retxId = ctx.dlHarq->GetPendingRetxProcess();
            if (retxId.has_value())
            {
                const uint8_t hId = retxId.value();
                NbIotDci dci = ctx.dlHarq->GetProcess(hId).lastDci;
                const double pdschDurMs =
                    NbIotSpec::GetNpdschDurationMs(dci.resourceIndex, dci.repetitions);
                const double ackDurMs =
                    NbIotSpec::GetNpuschF2DurationMs(ceCfg.ulScs) *
                    static_cast<double>(std::max<uint16_t>(1, ceCfg.npuschRepetitions));
                const Time ackTimeout =
                    std::max(Seconds(0), m_dlBusyUntil - Simulator::Now()) + rtt +
                    MilliSeconds(static_cast<double>(ceCfg.npdcchRepetitions) + 4.0 + pdschDurMs +
                                 static_cast<double>(dci.harqAckDelayMs) + ackDurMs + 120.0);

                Ptr<Packet> retxPkt = ctx.dlHarq->RecordRetx(hId, dci, ackTimeout);
                if (retxPkt)
                {
                    ScheduleDlTransmission(ctx, dci, retxPkt, ceCfg.npdcchRepetitions);
                    moreWorkPending = true;
                }
            }
            else if (!ctx.dlSegmentQueue.empty())
            {
                auto freeId = ctx.dlHarq->AllocateFreeProcess();
                if (freeId.has_value())
                {
                    const uint8_t hId = freeId.value();
                    Ptr<Packet> seg = ctx.dlSegmentQueue.front();
                    ctx.dlSegmentQueue.pop_front();

                    NbIotDci dci;
                    dci.format = NbIotDciFormat::DCI_N1;
                    dci.rnti = rnti;
                    dci.mcs = ceCfg.defaultDlMcs;
                    dci.resourceIndex = std::max(ceCfg.defaultDlSfIndex,
                                                 SelectMinDlSfIndex(dci.mcs, seg->GetSize()));
                    dci.repetitions = ceCfg.npdschRepetitions;
                    dci.schedulingDelayMs = 4;
                    dci.harqAckDelayMs = 12;
                    dci.harqProcessId = hId;
                    dci.harqFeedbackDisabled = ctx.dlHarq->IsProcessFeedbackDisabled(hId);
                    dci.tbsBits = NbIotSpec::GetDlTbsBits(dci.mcs, dci.resourceIndex);

                    const double pdschDurMs =
                        NbIotSpec::GetNpdschDurationMs(dci.resourceIndex, dci.repetitions);
                    const double ackDurMs =
                        NbIotSpec::GetNpuschF2DurationMs(ceCfg.ulScs) *
                        static_cast<double>(std::max<uint16_t>(1, ceCfg.npuschRepetitions));
                    const Time ackTimeout =
                        std::max(Seconds(0), m_dlBusyUntil - Simulator::Now()) + rtt +
                        MilliSeconds(static_cast<double>(ceCfg.npdcchRepetitions) + 4.0 +
                                     pdschDurMs + static_cast<double>(dci.harqAckDelayMs) +
                                     ackDurMs + 120.0);

                    dci.ndi = ctx.dlHarq->RecordNewTx(hId, seg, dci, ackTimeout);
                    ScheduleDlTransmission(ctx, dci, seg, ceCfg.npdcchRepetitions);
                    if (!ctx.dlSegmentQueue.empty())
                    {
                        moreWorkPending = true;
                    }
                }
                else
                {
                    moreWorkPending = true; // Waiting for HARQ ACK to free a process
                }
            }
        }

        // 2. Schedule Uplink HARQ Retransmission or New UL Grant based on BSR
        if (ctx.ulHarq)
        {
            auto ulRetxId = ctx.ulHarq->GetPendingRetxProcess();
            if (ulRetxId.has_value())
            {
                ScheduleUlGrant(ctx, ulRetxId.value(), true);
                moreWorkPending = true;
            }
            else if (ctx.reportedBsrBytes > ctx.inFlightUlGrantedBytes)
            {
                auto ulFreeId = ctx.ulHarq->AllocateFreeProcess();
                if (ulFreeId.has_value())
                {
                    ScheduleUlGrant(ctx, ulFreeId.value(), false);
                    if (ctx.reportedBsrBytes > ctx.inFlightUlGrantedBytes)
                    {
                        moreWorkPending = true;
                    }
                }
                else
                {
                    moreWorkPending = true;
                }
            }
        }
    }

    if (moreWorkPending && !m_schedulerEvent.IsPending())
    {
        m_schedulerEvent = Simulator::Schedule(m_schedulerPeriod, &NbIotEnbMac::RunScheduler, this);
    }
}

uint16_t
NbIotEnbMac::GetRntiForImsi(uint64_t imsi) const
{
    auto it = m_imsiToRnti.find(imsi);
    return (it != m_imsiToRnti.end()) ? it->second : 0;
}

uint64_t
NbIotEnbMac::GetCompletedRaCount() const
{
    return m_completedRaCount;
}

NbIotHarqStats
NbIotEnbMac::GetAggregateDlHarqStats() const
{
    NbIotHarqStats total;
    for (const auto& [rnti, ctx] : m_ueContexts)
    {
        if (ctx.dlHarq)
        {
            auto s = ctx.dlHarq->GetStats();
            total.newTxCount += s.newTxCount;
            total.retxCount += s.retxCount;
            total.ackCount += s.ackCount;
            total.nackCount += s.nackCount;
            total.droppedCount += s.droppedCount;
            total.feedbackDisabledTxCount += s.feedbackDisabledTxCount;
        }
    }
    return total;
}

NbIotHarqStats
NbIotEnbMac::GetAggregateUlHarqStats() const
{
    NbIotHarqStats total;
    for (const auto& [rnti, ctx] : m_ueContexts)
    {
        if (ctx.ulHarq)
        {
            auto s = ctx.ulHarq->GetStats();
            total.newTxCount += s.newTxCount;
            total.retxCount += s.retxCount;
            total.ackCount += s.ackCount;
            total.nackCount += s.nackCount;
            total.droppedCount += s.droppedCount;
            total.feedbackDisabledTxCount += s.feedbackDisabledTxCount;
        }
    }
    return total;
}

void
NbIotEnbMac::SetUlSduRxCallback(UlSduRxCallback cb)
{
    m_ulSduRxCb = cb;
}

void
NbIotEnbMac::SetUeConnectedCallback(UeConnectedCallback cb)
{
    m_ueConnectedCb = cb;
}

// ========================================================================= //
// NbIotUeMac
// ========================================================================= //

NS_OBJECT_ENSURE_REGISTERED(NbIotUeMac);

TypeId
NbIotUeMac::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NbIotUeMac")
            .SetParent<Object>()
            .SetGroupName("NbIot")
            .AddConstructor<NbIotUeMac>()
            .AddAttribute("BackoffIndicatorMax",
                          "Maximum random backoff duration before retrying NPRACH after failure.",
                          TimeValue(MilliSeconds(160)),
                          MakeTimeAccessor(&NbIotUeMac::m_backoffIndicatorMax),
                          MakeTimeChecker())
            .AddTraceSource("RaSuccess",
                            "Traced when the UE completes 4-step Random Access.",
                            MakeTraceSourceAccessor(&NbIotUeMac::m_raSuccessTrace),
                            "ns3::NbIotUeMac::RaSuccessTracedCallback");
    return tid;
}

NbIotUeMac::NbIotUeMac()
    : m_phy(nullptr),
      m_rrc(nullptr),
      m_dlHarq(CreateObject<NbIotHarqManager>()),
      m_ceConfigs(NbIotSpec::GetDefaultTerrestrialCeConfigs()),
      m_imsi(1),
      m_rnti(0),
      m_ceLevel(NbIotCoverageLevel::CE0),
      m_hasForcedCe(false),
      m_fixedPreambleId(-1),
      m_connected(false),
      m_raInProgress(false),
      m_pendingPreambleId(0),
      m_raAttemptsThisCe(0),
      m_raAttemptsTotal(0),
      m_cumulativeRaAttempts(0),
      m_raSuccessCount(0),
      m_nprachOccasionSeq(0),
      m_nextUlSduId(1),
      m_bsrPending(false),
      m_backoffIndicatorMax(MilliSeconds(160)),
      m_hasPendingDlDci(false),
      m_rng(CreateObject<UniformRandomVariable>())
{
    NS_LOG_FUNCTION(this);
}

NbIotUeMac::~NbIotUeMac()
{
    NS_LOG_FUNCTION(this);
}

void
NbIotUeMac::DoDispose()
{
    NS_LOG_FUNCTION(this);
    m_nprachTxEvent.Cancel();
    m_rarTimeoutEvent.Cancel();
    m_crTimeoutEvent.Cancel();
    m_bsrRetryEvent.Cancel();
    if (m_dlHarq)
    {
        m_dlHarq->Dispose();
        m_dlHarq = nullptr;
    }
    m_ulHarqBuffers.clear();
    m_ulSduQueue.clear();
    m_ulSegmentQueue.clear();
    m_dlReassembly.Clear();
    m_phy = nullptr;
    m_rrc = nullptr;
    m_dlSduRxCb = MakeNullCallback<void, Ptr<Packet>>();
    Object::DoDispose();
}

void
NbIotUeMac::SetPhy(Ptr<NbIotUePhy> phy)
{
    NS_LOG_FUNCTION(this << phy);
    m_phy = phy;
    if (m_phy)
    {
        m_phy->SetImsi(m_imsi);
        m_phy->SetBeaconRxCallback(MakeCallback(&NbIotUeMac::HandleBeaconRx, this));
        m_phy->SetDciRxCallback(MakeCallback(&NbIotUeMac::HandleDciRx, this));
        m_phy->SetNpdschRxCallback(MakeCallback(&NbIotUeMac::HandleNpdschRx, this));
        m_phy->SetGetDlHarqPriorSinrCallback(MakeCallback(&NbIotUeMac::GetDlHarqPriorSinr, this));
        m_phy->SetUpdateDlHarqSinrCallback(MakeCallback(&NbIotUeMac::UpdateDlHarqSinr, this));
    }
}

Ptr<NbIotUePhy>
NbIotUeMac::GetPhy() const
{
    return m_phy;
}

void
NbIotUeMac::SetRrc(Ptr<NbIotUeRrc> rrc)
{
    NS_LOG_FUNCTION(this << rrc);
    m_rrc = rrc;
    if (m_rrc)
    {
        m_rrc->SetRrcReleaseCallback(MakeCallback(&NbIotUeMac::OnRrcRelease, this));
        m_rrc->SetCellReselectionCallback(MakeCallback(&NbIotUeMac::OnCellReselection, this));
    }
}

Ptr<NbIotUeRrc>
NbIotUeMac::GetRrc() const
{
    return m_rrc;
}

void
NbIotUeMac::SetImsi(uint64_t imsi)
{
    m_imsi = imsi;
    if (m_phy)
    {
        m_phy->SetImsi(imsi);
    }
}

uint64_t
NbIotUeMac::GetImsi() const
{
    return m_imsi;
}

void
NbIotUeMac::SetCeConfigs(const std::array<NbIotCeConfig, 3>& configs)
{
    m_ceConfigs = configs;
}

const std::array<NbIotCeConfig, 3>&
NbIotUeMac::GetCeConfigs() const
{
    return m_ceConfigs;
}

NbIotCoverageLevel
NbIotUeMac::GetCurrentCeLevel() const
{
    return m_ceLevel;
}

void
NbIotUeMac::SetForcedCeLevel(NbIotCoverageLevel ceLevel)
{
    m_ceLevel = ceLevel;
    m_hasForcedCe = true;
}

void
NbIotUeMac::SetFixedPreambleId(int32_t preambleId)
{
    m_fixedPreambleId = preambleId;
}

NbIotCoverageLevel
NbIotUeMac::SelectCeLevelFromRsrp(double rsrpDbm) const
{
    if (m_hasForcedCe)
    {
        return m_ceLevel;
    }
    if (rsrpDbm >= m_ceConfigs[0].rsrpThresholdDbm)
    {
        return NbIotCoverageLevel::CE0;
    }
    if (rsrpDbm >= m_ceConfigs[1].rsrpThresholdDbm)
    {
        return NbIotCoverageLevel::CE1;
    }
    return NbIotCoverageLevel::CE2;
}

Time
NbIotUeMac::EstimateOneWayDelay() const
{
    if (!m_phy || !m_phy->GetNtnModel() || !m_phy->GetNtnModel()->IsNtnEnabled())
    {
        return Seconds(0);
    }
    const auto& sib = m_phy->GetCachedSib31();
    if (sib.valid && sib.kCellOffsetMs > 0)
    {
        return MilliSeconds(0.5 * static_cast<double>(sib.kCellOffsetMs));
    }
    const uint32_t kOff = m_phy->GetNtnModel()->ComputeRecommendedKOffsetMs(m_phy->GetMobility());
    return MilliSeconds(0.5 * static_cast<double>(kOff));
}

uint32_t
NbIotUeMac::GetActiveKOffsetMs() const
{
    if (!m_phy || !m_phy->GetNtnModel() || !m_phy->GetNtnModel()->IsNtnEnabled())
    {
        return 0;
    }
    const auto& sib = m_phy->GetCachedSib31();
    if (sib.valid && sib.kCellOffsetMs > 0)
    {
        return sib.kCellOffsetMs;
    }
    return m_phy->GetNtnModel()->ComputeRecommendedKOffsetMs(m_phy->GetMobility());
}

void
NbIotUeMac::HandleBeaconRx(uint16_t cellId, double rsrpDbm, NbIotSib31Ntn sib31, bool visible)
{
    if (m_rrc)
    {
        m_rrc->HandleBeaconUpdate(cellId, rsrpDbm, sib31, visible);
    }

    if (!visible)
    {
        return;
    }

    if (!m_raInProgress && !m_connected && !m_hasForcedCe)
    {
        m_ceLevel = SelectCeLevelFromRsrp(rsrpDbm);
    }

    // If satellite just came back into visibility and we have buffered UL data, resume RA
    if (!m_connected && !m_raInProgress && (!m_ulSduQueue.empty() || !m_ulSegmentQueue.empty()))
    {
        StartRandomAccess();
    }
}

void
NbIotUeMac::OnRrcRelease()
{
    NS_LOG_FUNCTION(this << m_imsi);
    m_connected = false;
    m_raInProgress = false;
    m_bsrPending = false;
    m_bsrRetryEvent.Cancel();
    m_rnti = 0;
    if (m_phy)
    {
        m_phy->SetRnti(0);
    }
    if (m_dlHarq)
    {
        m_dlHarq->Reset();
    }
    m_ulHarqBuffers.clear();
}

void
NbIotUeMac::OnCellReselection(uint16_t /* newCellId */)
{
    NS_LOG_FUNCTION(this << m_imsi);
    OnRrcRelease();
    if (!m_ulSduQueue.empty() || !m_ulSegmentQueue.empty())
    {
        StartRandomAccess();
    }
}

bool
NbIotUeMac::EnqueueUlSdu(Ptr<Packet> sdu)
{
    NS_LOG_FUNCTION(this << m_imsi << (sdu ? sdu->GetSize() : 0));
    if (!sdu)
    {
        return false;
    }

    if (m_rrc)
    {
        m_rrc->WakeForData();
    }

    m_ulSduQueue.push_back(sdu->Copy());

    if (m_connected)
    {
        SegmentQueuedUlSdus();
        if (m_rrc)
        {
            m_rrc->NotifyDataActivity();
        }
        if (!m_bsrPending)
        {
            SendBsrRequest();
        }
    }
    else if (!m_raInProgress)
    {
        StartRandomAccess();
    }

    return true;
}

void
NbIotUeMac::SegmentQueuedUlSdus()
{
    const auto& ceCfg = m_ceConfigs[static_cast<uint8_t>(m_ceLevel)];
    const uint32_t tbsBits = NbIotSpec::GetUlTbsBits(ceCfg.defaultUlMcs, ceCfg.defaultUlRuIndex);
    const uint32_t maxPayloadBytes = ComputeMaxUlPayloadBytes(tbsBits);

    while (!m_ulSduQueue.empty())
    {
        Ptr<Packet> sdu = m_ulSduQueue.front();
        m_ulSduQueue.pop_front();
        auto segs = NbIotSarBuffer::SegmentSdu(sdu,
                                               m_nextUlSduId++,
                                               m_rnti,
                                               m_imsi,
                                               m_ceLevel,
                                               maxPayloadBytes);
        for (auto& seg : segs)
        {
            m_ulSegmentQueue.push_back(seg);
        }
    }
}

uint32_t
NbIotUeMac::GetPendingUlPayloadBytes() const
{
    uint32_t total = 0;
    for (const auto& sdu : m_ulSduQueue)
    {
        total += sdu->GetSize();
    }
    NbIotMacHeader dummy;
    const uint32_t hdrSz = dummy.GetSerializedSize();
    for (const auto& seg : m_ulSegmentQueue)
    {
        total += (seg->GetSize() > hdrSz) ? (seg->GetSize() - hdrSz) : 0;
    }
    return total;
}

void
NbIotUeMac::StartRandomAccess()
{
    NS_LOG_FUNCTION(this << m_imsi);
    if (m_raInProgress || m_connected || !m_phy)
    {
        return;
    }

    if (!m_hasForcedCe)
    {
        m_ceLevel = SelectCeLevelFromRsrp(m_phy->GetLastRsrpDbm());
    }

    m_raInProgress = true;
    m_raAttemptsThisCe = 0;
    m_raAttemptsTotal = 0;
    if (m_rrc)
    {
        m_rrc->NotifyRaStarted();
    }

    // Align to next NPRACH occasion
    const auto& ceCfg = m_ceConfigs[static_cast<uint8_t>(m_ceLevel)];
    const uint64_t nowMs = static_cast<uint64_t>(Simulator::Now().GetMilliSeconds());
    const uint64_t periodMs = std::max<uint32_t>(40, ceCfg.nprachPeriodicityMs);
    const uint64_t rem = nowMs % periodMs;
    const uint64_t waitMs = (rem == 0) ? 1 : (periodMs - rem);

    m_nprachTxEvent.Cancel();
    m_nprachTxEvent =
        Simulator::Schedule(MilliSeconds(waitMs), &NbIotUeMac::TransmitNprachAttempt, this);
}

void
NbIotUeMac::TransmitNprachAttempt()
{
    NS_LOG_FUNCTION(this << m_imsi << m_ceLevel);
    if (!m_raInProgress || !m_phy)
    {
        return;
    }

    const auto& ceCfg = m_ceConfigs[static_cast<uint8_t>(m_ceLevel)];

    // Choose preamble subcarrier index within CE pool (or fixed override for collision tests)
    if (m_fixedPreambleId >= 0)
    {
        m_pendingPreambleId = static_cast<uint32_t>(m_fixedPreambleId);
    }
    else
    {
        const uint32_t numSub = std::max<uint8_t>(1, ceCfg.nprachNumSubcarriers);
        const uint32_t offset = static_cast<uint32_t>(m_rng->GetInteger(0, numSub - 1));
        m_pendingPreambleId = ceCfg.nprachSubcarrierOffset + offset;
    }

    m_raAttemptsThisCe++;
    m_raAttemptsTotal++;
    m_cumulativeRaAttempts++;
    m_nprachOccasionSeq++;

    const uint16_t raRnti = static_cast<uint16_t>(1 + (m_nprachOccasionSeq % 60));
    m_phy->SetRaRnti(raRnti);

    const bool started = m_phy->SendNprachPreamble(m_pendingPreambleId,
                                                   m_ceLevel,
                                                   ceCfg.nprachFormat,
                                                   ceCfg.nprachRepetitions,
                                                   m_nprachOccasionSeq);
    if (!started)
    {
        // Blocked by satellite invisibility or HD-FDD busy -> retry later
        ScheduleRaRetry();
        return;
    }

    // Rel-17 NTN extended RAR response window shifted by propagation RTT + K_offset
    const Time rtt = EstimateOneWayDelay() * 2;
    const uint32_t kOffsetMs = GetActiveKOffsetMs();
    const double nprachDurMs = NbIotSpec::GetNprachRepetitionDurationMs(ceCfg.nprachFormat) *
                               static_cast<double>(ceCfg.nprachRepetitions);
    const uint8_t rarMcs = std::min<uint8_t>(ceCfg.defaultDlMcs, 4);
    const uint8_t rarSfIdx = SelectMinDlSfIndex(rarMcs, 7u);
    const double rarDlDurMs = static_cast<double>(ceCfg.npdcchRepetitions) + 4.0 +
                              NbIotSpec::GetNpdschDurationMs(rarSfIdx, ceCfg.npdschRepetitions);
    const Time rarWindow =
        rtt + MilliSeconds(nprachDurMs + rarDlDurMs + static_cast<double>(kOffsetMs) + 350.0);

    m_rarTimeoutEvent.Cancel();
    m_rarTimeoutEvent = Simulator::Schedule(rarWindow, &NbIotUeMac::OnRarWindowTimeout, this);
}

void
NbIotUeMac::OnRarWindowTimeout()
{
    NS_LOG_INFO("UE IMSI " << m_imsi << " RAR window expired on " << m_ceLevel << " (attempt "
                           << m_raAttemptsThisCe << ")");
    if (!m_raInProgress)
    {
        return;
    }
    ScheduleRaRetry();
}

void
NbIotUeMac::OnContentionResolutionTimeout()
{
    NS_LOG_INFO("UE IMSI " << m_imsi << " Contention Resolution timer expired on " << m_ceLevel);
    if (!m_raInProgress)
    {
        return;
    }
    m_rnti = 0;
    if (m_phy)
    {
        m_phy->SetRnti(0);
    }
    ScheduleRaRetry();
}

void
NbIotUeMac::ScheduleRaRetry()
{
    const auto& ceCfg = m_ceConfigs[static_cast<uint8_t>(m_ceLevel)];
    if (m_raAttemptsThisCe >= ceCfg.maxPreambleAttempts)
    {
        if (!m_hasForcedCe && m_ceLevel != NbIotCoverageLevel::CE2)
        {
            // Escalate CE level per 3GPP TS 36.321
            m_ceLevel = static_cast<NbIotCoverageLevel>(static_cast<uint8_t>(m_ceLevel) + 1);
            m_raAttemptsThisCe = 0;
            NS_LOG_INFO("UE IMSI " << m_imsi << " escalating to " << m_ceLevel);
        }
        else if (m_raAttemptsTotal >= 18)
        {
            // Give up current RA session; will restart on next beacon/packet
            m_raInProgress = false;
            if (m_rrc)
            {
                m_rrc->NotifyRaFailed();
            }
            return;
        }
    }

    const double maxBackoffMs = m_backoffIndicatorMax.GetSeconds() * 1000.0;
    const double backoffMs = (maxBackoffMs > 0.0) ? m_rng->GetValue(10.0, maxBackoffMs) : 10.0;
    const auto& nextCfg = m_ceConfigs[static_cast<uint8_t>(m_ceLevel)];
    const uint64_t targetMs =
        static_cast<uint64_t>(Simulator::Now().GetMilliSeconds() + std::ceil(backoffMs));
    const uint64_t periodMs = std::max<uint32_t>(40, nextCfg.nprachPeriodicityMs);
    const uint64_t rem = targetMs % periodMs;
    const uint64_t alignedMs = (rem == 0) ? targetMs : (targetMs + (periodMs - rem));
    const Time delay = std::max(MilliSeconds(5), MilliSeconds(alignedMs) - Simulator::Now());

    m_nprachTxEvent.Cancel();
    m_nprachTxEvent = Simulator::Schedule(delay, &NbIotUeMac::TransmitNprachAttempt, this);
}

void
NbIotUeMac::SendMsg3(uint16_t assignedRnti, uint32_t /* taCommandUs */)
{
    NS_LOG_FUNCTION(this << m_imsi << assignedRnti);
    if (!m_phy)
    {
        return;
    }

    const auto& ceCfg = m_ceConfigs[static_cast<uint8_t>(m_ceLevel)];
    NbIotMacHeader msg3Hdr;
    msg3Hdr.SetPduType(NbIotMacPduType::MSG3_RRC_REQ);
    msg3Hdr.SetRnti(assignedRnti);
    msg3Hdr.SetImsi(m_imsi);
    msg3Hdr.SetCeLevel(m_ceLevel);
    msg3Hdr.SetBsrBytes(GetPendingUlPayloadBytes());

    Ptr<Packet> msg3Pkt = Create<Packet>(0);
    msg3Pkt->AddHeader(msg3Hdr);

    NbIotDci msg3Dci;
    msg3Dci.format = NbIotDciFormat::DCI_N0;
    msg3Dci.rnti = assignedRnti;
    msg3Dci.mcs = std::min<uint8_t>(ceCfg.defaultUlMcs, 4);
    msg3Dci.resourceIndex = SelectMinUlRuIndex(msg3Dci.mcs, msg3Pkt->GetSize());
    msg3Dci.numTones = ceCfg.defaultUlTones;
    msg3Dci.scs = ceCfg.ulScs;
    msg3Dci.repetitions = ceCfg.npuschRepetitions;
    msg3Dci.tbsBits = NbIotSpec::GetUlTbsBits(msg3Dci.mcs, msg3Dci.resourceIndex);
    msg3Dci.isMsg3 = true;

    const bool sent = m_phy->SendNpuschF1(msg3Dci, msg3Pkt);
    if (!sent)
    {
        OnContentionResolutionTimeout();
        return;
    }

    // Rel-17 NTN extended Contention Resolution timer shifted by RTT + K_offset
    const Time rtt = EstimateOneWayDelay() * 2;
    const uint32_t kOffsetMs = GetActiveKOffsetMs();
    const double msg3DurMs = NbIotSpec::GetNpuschF1DurationMs(msg3Dci.scs,
                                                              msg3Dci.numTones,
                                                              msg3Dci.resourceIndex,
                                                              msg3Dci.repetitions);
    const uint8_t msg4Mcs = std::min<uint8_t>(ceCfg.defaultDlMcs, 4);
    const uint8_t msg4SfIdx = SelectMinDlSfIndex(msg4Mcs, 11u);
    const double msg4DurMs = static_cast<double>(ceCfg.npdcchRepetitions) + 4.0 +
                             NbIotSpec::GetNpdschDurationMs(msg4SfIdx, ceCfg.npdschRepetitions);
    const Time crTimeout =
        rtt + MilliSeconds(msg3DurMs + msg4DurMs + static_cast<double>(kOffsetMs) + 450.0);

    m_crTimeoutEvent.Cancel();
    m_crTimeoutEvent =
        Simulator::Schedule(crTimeout, &NbIotUeMac::OnContentionResolutionTimeout, this);
}

void
NbIotUeMac::HandleDciRx(NbIotDci dci)
{
    NS_LOG_FUNCTION(this << m_imsi << static_cast<int>(dci.format) << dci.rnti);

    if (dci.format == NbIotDciFormat::DCI_N1 || dci.format == NbIotDciFormat::DCI_N2)
    {
        m_lastDlDci = dci;
        m_hasPendingDlDci = true;
        return;
    }

    if (dci.format == NbIotDciFormat::DCI_N0 && m_connected && dci.rnti == m_rnti)
    {
        m_bsrPending = false;
        m_bsrRetryEvent.Cancel();
        if (m_rrc)
        {
            m_rrc->NotifyDataActivity();
        }
        const Time targetTx = Simulator::Now() + MilliSeconds(dci.schedulingDelayMs);
        const Time actualTx = std::max(targetTx, m_phy->GetEarliestUlTxTime());
        Simulator::Schedule(std::max(Seconds(0), actualTx - Simulator::Now()),
                            &NbIotUeMac::ExecuteUlGrant,
                            this,
                            dci);
    }
}

void
NbIotUeMac::ExecuteUlGrant(NbIotDci dci)
{
    NS_LOG_FUNCTION(this << m_imsi << static_cast<int>(dci.harqProcessId) << dci.ndi);
    if (!m_connected || !m_phy)
    {
        return;
    }

    if (m_phy->IsTxBusy())
    {
        const Time wait =
            std::max(MilliSeconds(1), m_phy->GetEarliestUlTxTime() - Simulator::Now());
        Simulator::Schedule(wait, &NbIotUeMac::ExecuteUlGrant, this, dci);
        return;
    }

    SegmentQueuedUlSdus();

    const uint32_t grantTbsBits =
        (dci.tbsBits > 0) ? dci.tbsBits : NbIotSpec::GetUlTbsBits(dci.mcs, dci.resourceIndex);
    const uint32_t grantTbsBytes = grantTbsBits / 8;

    Ptr<Packet> txPkt = nullptr;
    auto bufIt = m_ulHarqBuffers.find(dci.harqProcessId);
    const bool isRetx = (bufIt != m_ulHarqBuffers.end() && bufIt->second.first == dci.ndi &&
                         bufIt->second.second != nullptr && !dci.harqFeedbackDisabled);

    bool needStandaloneBsr = false;
    if (isRetx)
    {
        txPkt = bufIt->second.second->Copy();
    }
    else if (!m_ulSegmentQueue.empty())
    {
        txPkt = m_ulSegmentQueue.front();
        m_ulSegmentQueue.pop_front();

        // Stamp up-to-date remaining BSR bytes if Short BSR CE fits inside the granted TBS
        NbIotMacHeader hdr;
        txPkt->RemoveHeader(hdr);
        const uint32_t payloadBytes = txPkt->GetSize();
        hdr.SetRnti(m_rnti);
        const uint32_t remainingBytes = GetPendingUlPayloadBytes();
        if (remainingBytes > 0 &&
            payloadBytes + NbIotMacHeader::GetDataHeaderSize(true) <= grantTbsBytes)
        {
            hdr.SetBsrBytes(remainingBytes);
        }
        else
        {
            hdr.SetBsrBytes(0);
            needStandaloneBsr = (remainingBytes > 0);
        }
        txPkt->AddHeader(hdr);

        if (!dci.harqFeedbackDisabled)
        {
            m_ulHarqBuffers[dci.harqProcessId] = std::make_pair(dci.ndi, txPkt->Copy());
        }
    }
    else if (grantTbsBytes >= NbIotMacHeader::GetMinSerializedSize())
    {
        // Per 3GPP TS 36.321 Sec. 5.4.3.1, send a 0-byte padding Short BSR when buffer is empty
        NbIotMacHeader padBsrHdr;
        padBsrHdr.SetPduType(NbIotMacPduType::BSR);
        padBsrHdr.SetRnti(m_rnti);
        padBsrHdr.SetBsrBytes(0);
        txPkt = Create<Packet>(0);
        txPkt->AddHeader(padBsrHdr);

        if (!dci.harqFeedbackDisabled)
        {
            m_ulHarqBuffers[dci.harqProcessId] = std::make_pair(dci.ndi, txPkt->Copy());
        }
    }
    else
    {
        return;
    }

    m_phy->SendNpuschF1(dci, txPkt);
    if (needStandaloneBsr && !m_bsrPending)
    {
        SendBsrRequest();
    }
    if (m_rrc)
    {
        m_rrc->NotifyDataActivity();
    }
}

void
NbIotUeMac::SendHarqAck(uint8_t harqId,
                        bool ack,
                        uint16_t repetitions,
                        NbIotSubcarrierSpacing scs,
                        uint8_t tone)
{
    if (!m_connected || !m_phy)
    {
        return;
    }
    if (m_phy->IsTxBusy())
    {
        const Time wait =
            std::max(MilliSeconds(1), m_phy->GetEarliestUlTxTime() - Simulator::Now());
        Simulator::Schedule(wait, &NbIotUeMac::SendHarqAck, this, harqId, ack, repetitions, scs, tone);
        return;
    }
    m_phy->SendNpuschF2(harqId, ack, repetitions, scs, tone);
}

void
NbIotUeMac::SendBsrRequest()
{
    if (!m_connected || !m_phy)
    {
        return;
    }

    const uint32_t pendingBytes = GetPendingUlPayloadBytes();
    if (pendingBytes == 0)
    {
        m_bsrPending = false;
        return;
    }

    const Time earliest = m_phy->GetEarliestUlTxTime();
    if (earliest > Simulator::Now())
    {
        m_bsrRetryEvent.Cancel();
        m_bsrRetryEvent = Simulator::Schedule(earliest - Simulator::Now() + MilliSeconds(1),
                                              &NbIotUeMac::SendBsrRequest,
                                              this);
        return;
    }

    const auto& ceCfg = m_ceConfigs[static_cast<uint8_t>(m_ceLevel)];
    NbIotMacHeader bsrHdr;
    bsrHdr.SetPduType(NbIotMacPduType::BSR);
    bsrHdr.SetRnti(m_rnti);
    bsrHdr.SetImsi(m_imsi);
    bsrHdr.SetCeLevel(m_ceLevel);
    bsrHdr.SetBsrBytes(pendingBytes);

    Ptr<Packet> bsrPkt = Create<Packet>(0);
    bsrPkt->AddHeader(bsrHdr);

    NbIotDci bsrDci;
    bsrDci.format = NbIotDciFormat::DCI_N0;
    bsrDci.rnti = m_rnti;
    bsrDci.mcs = std::min<uint8_t>(ceCfg.defaultUlMcs, 4);
    bsrDci.resourceIndex = SelectMinUlRuIndex(bsrDci.mcs, bsrPkt->GetSize());
    bsrDci.numTones = ceCfg.defaultUlTones;
    bsrDci.scs = ceCfg.ulScs;
    bsrDci.repetitions = ceCfg.npuschRepetitions;
    bsrDci.tbsBits = NbIotSpec::GetUlTbsBits(bsrDci.mcs, bsrDci.resourceIndex);

    m_bsrPending = true;
    m_phy->SendNpuschF1(bsrDci, bsrPkt);

    // Safety retry if BSR burst was lost in deep fade
    const Time retryDelay =
        EstimateOneWayDelay() * 2 + MilliSeconds(GetActiveKOffsetMs() + 300);
    m_bsrRetryEvent.Cancel();
    m_bsrRetryEvent = Simulator::Schedule(retryDelay, &NbIotUeMac::SendBsrRequest, this);
}

void
NbIotUeMac::HandleNpdschRx(uint8_t harqId,
                           bool /* ndi */,
                           Ptr<Packet> packet,
                           bool success,
                           double sinrDb)
{
    NS_LOG_FUNCTION(this << m_imsi << static_cast<int>(harqId) << success << sinrDb);

    // Determine whether DL HARQ-ACK (NPUSCH Format 2) is required
    const bool needHarqAck = m_connected && m_hasPendingDlDci && !m_lastDlDci.harqFeedbackDisabled &&
                             !m_lastDlDci.isRar && !m_lastDlDci.isMsg4 &&
                             m_lastDlDci.format == NbIotDciFormat::DCI_N1 &&
                             m_lastDlDci.rnti == m_rnti;

    if (needHarqAck && m_phy)
    {
        const auto& ceCfg = m_ceConfigs[static_cast<uint8_t>(m_ceLevel)];
        // Allocate top subcarrier of PRB for NPUSCH Format 2 to avoid colliding with lower data tones
        const uint8_t ackTone =
            (ceCfg.ulScs == NbIotSubcarrierSpacing::SCS_3_75_KHZ) ? 47 : 11;
        const Time targetAck =
            Simulator::Now() + MilliSeconds(std::max<uint32_t>(12, m_lastDlDci.harqAckDelayMs));
        const Time actualAck = std::max(targetAck, m_phy->GetEarliestUlTxTime());
        Simulator::Schedule(std::max(Seconds(0), actualAck - Simulator::Now()),
                            &NbIotUeMac::SendHarqAck,
                            this,
                            harqId,
                            success,
                            ceCfg.npuschRepetitions,
                            ceCfg.ulScs,
                            ackTone);
    }

    if (!success || !packet)
    {
        return;
    }

    if (packet->GetSize() < NbIotMacHeader::GetMinSerializedSize())
    {
        return;
    }
    NbIotMacHeader hdr;
    packet->RemoveHeader(hdr);

    if (hdr.GetPduType() == NbIotMacPduType::PAGING)
    {
        if (hdr.GetImsi() == m_imsi && !m_connected && !m_raInProgress)
        {
            StartRandomAccess();
        }
        return;
    }

    if (hdr.GetPduType() == NbIotMacPduType::RAR)
    {
        if (m_raInProgress && hdr.GetPreambleId() == m_pendingPreambleId)
        {
            m_rarTimeoutEvent.Cancel();
            m_rnti = hdr.GetAssignedRnti();
            if (m_phy)
            {
                m_phy->SetRnti(m_rnti);
            }
            // Schedule Msg3 after k2 (8 ms) respecting HD-FDD
            const Time msg3Time =
                std::max(Simulator::Now() + MilliSeconds(8), m_phy->GetEarliestUlTxTime());
            Simulator::Schedule(std::max(Seconds(0), msg3Time - Simulator::Now()),
                                &NbIotUeMac::SendMsg3,
                                this,
                                m_rnti,
                                hdr.GetTaCommandUs());
        }
        return;
    }

    if (hdr.GetPduType() == NbIotMacPduType::MSG4_CONTENTION_RES)
    {
        if (m_raInProgress && hdr.GetImsi() == m_imsi)
        {
            m_crTimeoutEvent.Cancel();
            m_raInProgress = false;
            m_connected = true;
            m_rnti = hdr.GetAssignedRnti();
            if (m_phy)
            {
                m_phy->SetRnti(m_rnti);
            }
            m_raSuccessCount++;
            if (m_rrc)
            {
                m_rrc->NotifyConnected(m_rnti);
            }
            m_raSuccessTrace(m_imsi, m_rnti, m_ceLevel, m_raAttemptsTotal);
            SegmentQueuedUlSdus();
        }
        return;
    }

    if (hdr.GetPduType() == NbIotMacPduType::DATA_SEGMENT && m_connected &&
        (hdr.GetRnti() == 0 || hdr.GetRnti() == m_rnti))
    {
        if (m_rrc)
        {
            m_rrc->NotifyDataActivity();
        }
        hdr.SetRnti(m_rnti);
        Ptr<Packet> fullSdu = m_dlReassembly.AddSegment(hdr, packet);
        if (fullSdu && !m_dlSduRxCb.IsNull())
        {
            m_dlSduRxCb(fullSdu);
        }
    }
}

double
NbIotUeMac::GetDlHarqPriorSinr(uint8_t harqId, bool ndi)
{
    return m_dlHarq ? m_dlHarq->GetRxPriorSinrLinear(harqId, ndi) : 0.0;
}

void
NbIotUeMac::UpdateDlHarqSinr(uint8_t harqId, bool ndi, double combinedSinrLinear, bool success)
{
    if (m_dlHarq)
    {
        m_dlHarq->UpdateRxCombiningState(harqId, ndi, combinedSinrLinear, success);
    }
}

bool
NbIotUeMac::IsConnected() const
{
    return m_connected;
}

uint16_t
NbIotUeMac::GetRnti() const
{
    return m_rnti;
}

uint32_t
NbIotUeMac::GetTotalRaAttempts() const
{
    return m_cumulativeRaAttempts;
}

uint32_t
NbIotUeMac::GetRaSuccessCount() const
{
    return m_raSuccessCount;
}

int64_t
NbIotUeMac::AssignStreams(int64_t stream)
{
    m_rng->SetStream(stream);
    return 1;
}

void
NbIotUeMac::SetDlSduRxCallback(DlSduRxCallback cb)
{
    m_dlSduRxCb = cb;
}

} // namespace ns3
