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
 * @return Maximum payload bytes per DL TB (0 if TBS cannot fit header + >=1 payload byte).
 */
uint32_t
ComputeMaxDlPayloadBytes(uint32_t tbsBits)
{
    const uint32_t tbsBytes = tbsBits / 8;
    const uint32_t hdrBytes = NbIotMacHeader::GetDataHeaderSize(false);
    return (tbsBytes > hdrBytes) ? (tbsBytes - hdrBytes) : 0u;
}

/**
 * @brief Compute max SDU payload bytes per UL TB reserving MAC/RLC + piggybacked Short BSR bytes.
 *
 * @param tbsBits Uplink transport block size in bits.
 * @return Maximum payload bytes per UL TB (0 if TBS cannot fit header + >=1 payload byte).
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
    return (tbsBytes > hdrNoBsr) ? (tbsBytes - hdrNoBsr) : 0u;
}

/**
 * @brief Compute retxBSR-Timer safety delay covering RTT, K_offset, and one CE UL TB.
 *
 * @param oneWayDelay Estimated one-way propagation delay.
 * @param kOffsetMs Active Rel-17 NTN K_offset in ms.
 * @param ceCfg Active CE level configuration.
 * @return Safety timer duration before triggering RA-SR recovery.
 */
Time
ComputeBsrSafetyDelay(Time oneWayDelay, uint32_t kOffsetMs, const NbIotCeConfig& ceCfg)
{
    const double ulTbDurMs = NbIotSpec::GetNpuschF1DurationMs(ceCfg.ulScs,
                                                              ceCfg.defaultUlTones,
                                                              ceCfg.defaultUlRuIndex,
                                                              ceCfg.npuschRepetitions);
    return oneWayDelay * 2 +
           MilliSeconds(kOffsetMs + static_cast<uint32_t>(ceCfg.npdcchRepetitions) +
                        static_cast<uint32_t>(std::ceil(ulTbDurMs)) + 300);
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
    const uint64_t requiredSegs = (static_cast<uint64_t>(totalBytes) + chunkMax - 1) / chunkMax;
    if (requiredSegs > NbIotMacHeader::GetMaxSegmentsPerSdu())
    {
        NS_LOG_ERROR("SegmentSdu: SDU of " << totalBytes << " B with maxPayloadBytes=" << chunkMax
                                           << " requires " << requiredSegs
                                           << " segments, exceeding 11-bit segmentIndex limit ("
                                           << NbIotMacHeader::GetMaxSegmentsPerSdu() << ")");
        return segments;
    }
    const uint16_t totalSegs = static_cast<uint16_t>(requiredSegs);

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
        hdr.SetPayloadBytes(static_cast<uint16_t>(std::min<uint32_t>(len, UINT16_MAX)));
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
    if (idx >= NbIotMacHeader::GetMaxSegmentsPerSdu() || (hdrTotal > 0 && idx >= hdrTotal))
    {
        return nullptr;
    }

    const Time now = Simulator::Now();
    const Time kReassemblyTimeout = Seconds(30.0);

    // Unconditionally prune expired incomplete SDUs so small UE counts cannot leak stale entries.
    for (auto it = m_pending.begin(); it != m_pending.end();)
    {
        if (now - it->second.lastUpdate > kReassemblyTimeout)
        {
            it = m_pending.erase(it);
        }
        else
        {
            ++it;
        }
    }

    const uint16_t rnti = hdr.GetRnti();
    const uint32_t sduId = hdr.GetSduId();
    const uint8_t sn4 = static_cast<uint8_t>(sduId & 0x0Fu);
    constexpr uint8_t kHalfWindow = 8u; // 3GPP TS 36.322 half-window for 4-bit SDU SN (mod 16)

    // Advance per-RNTI 4-bit SN receive window and discard out-of-window incomplete SDUs before
    // sduId wraparound (N -> N+16) can collide with stale entries.
    auto& win = m_rxWindows[rnti];
    if (!win.initialized || (now - win.lastUpdate > kReassemblyTimeout))
    {
        win.initialized = true;
        win.highestSn = sn4;
    }
    else
    {
        const uint8_t fwd = static_cast<uint8_t>((sn4 - win.highestSn) & 0x0Fu);
        if (fwd > 0 && fwd <= kHalfWindow)
        {
            win.highestSn = sn4;
            for (auto it = m_pending.begin(); it != m_pending.end();)
            {
                if (it->first.first == rnti)
                {
                    const uint8_t entrySn = static_cast<uint8_t>(it->first.second & 0x0Fu);
                    const uint8_t behind = static_cast<uint8_t>((win.highestSn - entrySn) & 0x0Fu);
                    if (behind >= kHalfWindow)
                    {
                        it = m_pending.erase(it);
                        continue;
                    }
                }
                ++it;
            }
        }
    }
    win.lastUpdate = now;

    const auto key = std::make_pair(rnti, sduId);
    const bool isLast = hdr.IsLastSegment() || (hdrTotal > 0 && idx + 1 == hdrTotal);
    if (isLast && idx == 0)
    {
        m_pending.erase(key);
        return payload->Copy();
    }

    const uint64_t rxSeq = ++m_rxSeqCounter;
    auto& entry = m_pending[key];

    auto recomputeReceivedCount = [](PendingSdu& pending) {
        uint16_t count = 0;
        for (const auto& seg : pending.segments)
        {
            if (seg)
            {
                count++;
            }
        }
        pending.receivedCount = count;
    };

    if (isLast)
    {
        const uint16_t expectedTotal = static_cast<uint16_t>(idx + 1);
        const bool totalMismatch = (entry.totalSegments > 0 && entry.totalSegments != expectedTotal);
        const bool hasStaleTail = (entry.segments.size() > expectedTotal);
        if (totalMismatch || hasStaleTail)
        {
            // Determine the newest arrival sequence among provably stale segments (previous
            // mismatched final segment or tail segments at indices >= expectedTotal) so stale
            // prefix slots from the old SDU are discarded while fresh segments from the new SDU
            // are preserved.
            uint64_t staleCutoffSeq = 0;
            if (entry.totalSegments > 0 && entry.totalSegments - 1 < entry.segRxSeq.size() &&
                entry.segments[entry.totalSegments - 1])
            {
                staleCutoffSeq =
                    std::max(staleCutoffSeq, entry.segRxSeq[entry.totalSegments - 1]);
            }
            for (size_t i = expectedTotal; i < entry.segRxSeq.size(); ++i)
            {
                if (entry.segments[i])
                {
                    staleCutoffSeq = std::max(staleCutoffSeq, entry.segRxSeq[i]);
                }
            }

            if (entry.segments.size() > expectedTotal)
            {
                entry.segments.resize(expectedTotal);
                entry.segRxSeq.resize(expectedTotal);
            }
            if (staleCutoffSeq == 0)
            {
                entry.segments.clear();
                entry.segRxSeq.clear();
            }
            else
            {
                for (size_t i = 0; i < entry.segments.size(); ++i)
                {
                    if (entry.segments[i] && entry.segRxSeq[i] <= staleCutoffSeq)
                    {
                        entry.segments[i] = nullptr;
                        entry.segRxSeq[i] = 0;
                    }
                }
            }
            recomputeReceivedCount(entry);
        }
        entry.totalSegments = expectedTotal;
    }
    else
    {
        if (entry.totalSegments > 0 &&
            (idx >= entry.totalSegments || (hdrTotal > 0 && entry.totalSegments != hdrTotal)))
        {
            // Segment index exceeds or disagrees with stored totalSegments from an earlier SDU.
            uint64_t staleCutoffSeq = 0;
            if (entry.totalSegments - 1 < entry.segRxSeq.size() &&
                entry.segments[entry.totalSegments - 1])
            {
                staleCutoffSeq = entry.segRxSeq[entry.totalSegments - 1];
            }
            if (staleCutoffSeq == 0)
            {
                entry.segments.clear();
                entry.segRxSeq.clear();
            }
            else
            {
                for (size_t i = 0; i < entry.segments.size(); ++i)
                {
                    if (entry.segments[i] && entry.segRxSeq[i] <= staleCutoffSeq)
                    {
                        entry.segments[i] = nullptr;
                        entry.segRxSeq[i] = 0;
                    }
                }
            }
            entry.totalSegments = 0;
            recomputeReceivedCount(entry);
        }
        if (hdrTotal > 0 && entry.totalSegments == 0)
        {
            entry.totalSegments = hdrTotal;
        }
    }

    const uint16_t minSize =
        std::max<uint16_t>(static_cast<uint16_t>(idx + 1), entry.totalSegments);
    if (entry.segments.size() < minSize)
    {
        entry.segments.resize(minSize, nullptr);
        entry.segRxSeq.resize(minSize, 0);
    }
    entry.lastUpdate = now;

    if (!entry.segments[idx])
    {
        entry.receivedCount++;
    }
    entry.segments[idx] = payload->Copy();
    entry.segRxSeq[idx] = rxSeq;

    if (entry.totalSegments > 0 && entry.receivedCount == entry.totalSegments)
    {
        Ptr<Packet> assembled = Create<Packet>();
        for (uint16_t i = 0; i < entry.totalSegments; ++i)
        {
            if (!entry.segments[i])
            {
                recomputeReceivedCount(entry);
                return nullptr;
            }
            assembled->AddAtEnd(entry.segments[i]);
        }
        m_pending.erase(key);
        return assembled;
    }

    return nullptr;
}

void
NbIotSarBuffer::ClearForRnti(uint16_t rnti)
{
    for (auto it = m_pending.begin(); it != m_pending.end();)
    {
        if (it->first.first == rnti)
        {
            it = m_pending.erase(it);
        }
        else
        {
            ++it;
        }
    }
    m_rxWindows.erase(rnti);
}

void
NbIotSarBuffer::Clear()
{
    m_pending.clear();
    m_rxWindows.clear();
    m_rxSeqCounter = 0;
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
NbIotEnbMac::ReserveDlSlot(UeContext* ueCtx,
                           double dlTotalDurationMs,
                           double ackDelayMs,
                           double ackWindowDurationMs)
{
    const Time now = Simulator::Now();
    Time txStart = std::max(now, m_dlBusyUntil);
    const Time dur = MilliSeconds(dlTotalDurationMs);
    const Time oneWay = EstimateOneWayDelay();
    const bool hasAckWindow = (ackWindowDurationMs > 0.0);
    const Time ackDelay = MilliSeconds(ackDelayMs);
    const Time ackWinDur = MilliSeconds(ackWindowDurationMs);

    if (m_phy)
    {
        txStart = m_phy->FindNextFreeDlTime(txStart, dur);
    }

    // Ensure the DL arrival window (and any feedback-enabled NPUSCH Format 2 HARQ-ACK window)
    // at the UE does not overlap any scheduled UE UL TX window (HD-FDD Type B avoidance) or
    // booked PHY broadcast slots (NPBCH / SIB31-NB).
    bool adjusted = (ueCtx && !ueCtx->ueUlTxWindows.empty());
    int guard = 0;
    while (adjusted && guard < 32)
    {
        adjusted = false;
        guard++;
        const Time ueRxStart = txStart + oneWay;
        const Time ueRxEnd = ueRxStart + dur;
        for (const auto& win : ueCtx->ueUlTxWindows)
        {
            if (ueRxStart < win.second + MilliSeconds(2) &&
                ueRxEnd > win.first - MilliSeconds(2))
            {
                const Time neededTxStart = win.second + MilliSeconds(3) - oneWay;
                if (neededTxStart > txStart)
                {
                    txStart = neededTxStart;
                    adjusted = true;
                }
            }
            else if (hasAckWindow)
            {
                const Time ueAckStart = ueRxEnd + ackDelay;
                const Time ueAckEnd = ueAckStart + ackWinDur;
                if (ueAckStart < win.second + MilliSeconds(2) &&
                    ueAckEnd > win.first - MilliSeconds(2))
                {
                    Time neededTxStart = win.second + MilliSeconds(3) - oneWay - dur - ackDelay;
                    if (neededTxStart + oneWay + dur > win.first - MilliSeconds(2))
                    {
                        neededTxStart = win.second + MilliSeconds(3) - oneWay;
                    }
                    if (neededTxStart > txStart)
                    {
                        txStart = neededTxStart;
                        adjusted = true;
                    }
                }
            }
        }
        if (adjusted && m_phy)
        {
            const Time freeStart = m_phy->FindNextFreeDlTime(txStart, dur);
            if (freeStart > txStart)
            {
                txStart = freeStart;
            }
        }
    }

    if (m_phy)
    {
        m_phy->ReserveMacDlWindow(txStart, txStart + dur);
    }
    m_dlBusyUntil = txStart + dur + MilliSeconds(1);
    return txStart;
}

void
NbIotEnbMac::ScheduleDlTransmission(UeContext& ueCtx,
                                    const NbIotDci& dci,
                                    Ptr<Packet> macPdu,
                                    uint16_t npdcchReps,
                                    std::optional<Time> reservedTxStart)
{
    if (!m_phy || !macPdu)
    {
        return;
    }

    const uint32_t specTbsBits = NbIotSpec::GetDlTbsBits(dci.mcs, dci.resourceIndex);
    const uint32_t effectiveTbsBits =
        (dci.tbsBits > 0) ? std::min(dci.tbsBits, specTbsBits) : specTbsBits;
    NS_ASSERT_MSG(macPdu->GetSize() * 8 <= effectiveTbsBits,
                  "DL MAC PDU (" << macPdu->GetSize() << " B) exceeds TB budget ("
                                 << effectiveTbsBits << " bits)");
    if (macPdu->GetSize() * 8 > effectiveTbsBits)
    {
        NS_LOG_ERROR("Dropping oversized DL MAC PDU (" << macPdu->GetSize() << " B > "
                                                       << effectiveTbsBits << " bits)");
        return;
    }

    const uint16_t pdcchRep = std::max<uint16_t>(1, npdcchReps);
    const double pdcchDurMs = static_cast<double>(pdcchRep) * NB_IOT_SUBFRAME_MS;
    const double pdschDurMs = NbIotSpec::GetNpdschDurationMs(dci.resourceIndex, dci.repetitions);
    const double k0Ms = static_cast<double>(std::max<uint32_t>(4, dci.schedulingDelayMs));
    const double totalDlMs = pdcchDurMs + k0Ms + pdschDurMs;

    const auto& ceCfg = m_ceConfigs[static_cast<uint8_t>(ueCtx.ceLevel)];
    const bool hasHarqAck = !dci.harqFeedbackDisabled && !dci.isRar && !dci.isMsg4;
    const double k1Ms = static_cast<double>(std::max<uint32_t>(12, dci.harqAckDelayMs));
    const double ackDurMs = NbIotSpec::GetNpuschF2DurationMs(ceCfg.ulScs) *
                            static_cast<double>(std::max<uint16_t>(1, ceCfg.npuschRepetitions));
    const double ackWindowMs = ackDurMs + NB_IOT_HD_FDD_SWITCH_MS + 2.0;

    const Time txStart = reservedTxStart.has_value()
                             ? reservedTxStart.value()
                             : ReserveDlSlot(&ueCtx,
                                             totalDlMs,
                                             hasHarqAck ? k1Ms : 0.0,
                                             hasHarqAck ? ackWindowMs : 0.0);
    const Time now = Simulator::Now();
    const Time delayToPdcch = std::max(Seconds(0), txStart - now);
    const Time delayToPdsch = delayToPdcch + MilliSeconds(pdcchDurMs + k0Ms);

    Simulator::Schedule(delayToPdcch, &NbIotEnbPhy::SendNpdcch, m_phy, dci, pdcchRep);
    Simulator::Schedule(delayToPdsch, &NbIotEnbPhy::SendNpdsch, m_phy, dci, macPdu->Copy());

    // If HARQ-ACK feedback is enabled (and not RAR/Msg4 control), predict UE's NPUSCH F2 TX window
    if (hasHarqAck)
    {
        const Time oneWay = EstimateOneWayDelay();
        const Time ueAckStart = txStart + oneWay + MilliSeconds(totalDlMs + k1Ms);
        const Time ueAckEnd = ueAckStart + MilliSeconds(ackWindowMs);
        AddUeUlWindow(ueCtx, ueAckStart, ueAckEnd);
    }
}

bool
NbIotEnbMac::ScheduleDlHarqTx(UeContext& ueCtx,
                              uint8_t harqId,
                              NbIotDci dci,
                              Ptr<Packet> macPdu,
                              bool isRetx)
{
    if (!m_phy || !ueCtx.dlHarq)
    {
        return false;
    }

    Ptr<Packet> pdu = macPdu;
    if (isRetx)
    {
        const auto& proc = ueCtx.dlHarq->GetProcess(harqId);
        if (!proc.busy || !proc.txPacket)
        {
            return false;
        }
        dci = proc.lastDci;
        dci.harqProcessId = harqId;
        dci.ndi = proc.ndi;
        dci.harqFeedbackDisabled = proc.feedbackDisabled;
        pdu = proc.txPacket;
    }

    if (!pdu)
    {
        return false;
    }

    const uint32_t specTbsBits = NbIotSpec::GetDlTbsBits(dci.mcs, dci.resourceIndex);
    const uint32_t effectiveTbsBits =
        (dci.tbsBits > 0) ? std::min(dci.tbsBits, specTbsBits) : specTbsBits;
    NS_ASSERT_MSG(pdu->GetSize() * 8 <= effectiveTbsBits,
                  "DL MAC PDU (" << pdu->GetSize() << " B) exceeds TB budget ("
                                 << effectiveTbsBits << " bits)");
    if (pdu->GetSize() * 8 > effectiveTbsBits)
    {
        NS_LOG_ERROR("Dropping oversized DL MAC PDU (" << pdu->GetSize() << " B > "
                                                       << effectiveTbsBits << " bits)");
        return false;
    }

    const auto& ceCfg = m_ceConfigs[static_cast<uint8_t>(ueCtx.ceLevel)];
    const uint16_t pdcchRep = std::max<uint16_t>(1, ceCfg.npdcchRepetitions);
    const double pdcchDurMs = static_cast<double>(pdcchRep) * NB_IOT_SUBFRAME_MS;
    const double pdschDurMs = NbIotSpec::GetNpdschDurationMs(dci.resourceIndex, dci.repetitions);
    const double k0Ms = static_cast<double>(std::max<uint32_t>(4, dci.schedulingDelayMs));
    const double totalDlMs = pdcchDurMs + k0Ms + pdschDurMs;

    const bool hasHarqAck = !dci.harqFeedbackDisabled && !dci.isRar && !dci.isMsg4;
    const double k1Ms = static_cast<double>(std::max<uint32_t>(12, dci.harqAckDelayMs));
    const double ackDurMs = NbIotSpec::GetNpuschF2DurationMs(ceCfg.ulScs) *
                            static_cast<double>(std::max<uint16_t>(1, ceCfg.npuschRepetitions));
    const double ackWindowMs = ackDurMs + NB_IOT_HD_FDD_SWITCH_MS + 2.0;

    // Reserve DL slot before recording HARQ TX so ackTimeout covers any HD-FDD UL window or
    // booked PHY broadcast deferral (3GPP TS 36.321 Sec. 5.3.1 / TS 36.213 Sec. 16.4.2).
    const Time txStart = ReserveDlSlot(&ueCtx,
                                       totalDlMs,
                                       hasHarqAck ? k1Ms : 0.0,
                                       hasHarqAck ? ackWindowMs : 0.0);
    const Time now = Simulator::Now();
    const Time rtt = EstimateOneWayDelay() * 2;
    const Time ackTimeout = std::max(Seconds(0), txStart - now) + rtt +
                            MilliSeconds(totalDlMs + k1Ms + ackDurMs + 120.0);

    Ptr<Packet> txPdu = nullptr;
    if (isRetx)
    {
        txPdu = ueCtx.dlHarq->RecordRetx(harqId, dci, ackTimeout);
        if (!txPdu)
        {
            return false;
        }
    }
    else
    {
        dci.ndi = ueCtx.dlHarq->RecordNewTx(harqId, pdu, dci, ackTimeout);
        txPdu = pdu;
    }

    ScheduleDlTransmission(ueCtx, dci, txPdu, pdcchRep, txStart);
    return true;
}

void
NbIotEnbMac::HandleNprachRx(uint64_t imsi,
                            uint32_t preambleId,
                            NbIotCoverageLevel ceLevel,
                            double sinrDb,
                            double residualTimingErrorUs)
{
    NS_LOG_FUNCTION(this << imsi << preambleId << ceLevel << sinrDb);

    // Reuse existing C-RNTI for connected/known UEs (e.g., connected-mode RA-SR) or allocate new
    uint16_t tempRnti = 0;
    if (auto itExisting = m_imsiToRnti.find(imsi); itExisting != m_imsiToRnti.end())
    {
        tempRnti = itExisting->second;
    }
    else
    {
        tempRnti = m_nextRnti++;
    }

    auto& ctx = m_ueContexts[tempRnti];
    ctx.rnti = tempRnti;
    ctx.ceLevel = ceLevel;
    RefreshUeActivity(ctx);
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

    // Account for the UE's HD-FDD Type B TX->RX switching guard after NPRACH TX
    // (3GPP TS 36.321 Sec. 5.1.4: RAR monitoring begins after NPRACH + switching gap).
    const Time now = Simulator::Now();
    const Time oneWay = EstimateOneWayDelay();
    const Time ueNprachEnd = (now > oneWay) ? (now - oneWay) : Seconds(0);
    AddUeUlWindow(ctx, ueNprachEnd, ueNprachEnd + MilliSeconds(NB_IOT_HD_FDD_SWITCH_MS));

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

    // Reserve predicted UE Msg3 UL TX window so eNB avoids scheduling overlapping DL grants
    // during connected-mode RA-SR (HD-FDD Type B avoidance).
    if (m_phy && m_dlBusyUntil >= MilliSeconds(1))
    {
        const Time oneWay = EstimateOneWayDelay();
        const Time rarEndAtUe = (m_dlBusyUntil - MilliSeconds(1)) + oneWay;
        const uint8_t msg3Mcs = std::min<uint8_t>(ceCfg.defaultUlMcs, 4);
        NbIotMacHeader msg3Probe;
        msg3Probe.SetPduType(NbIotMacPduType::MSG3_RRC_REQ);
        msg3Probe.SetHasBsr(true);
        const uint8_t msg3RuIdx = SelectMinUlRuIndex(msg3Mcs, msg3Probe.GetSerializedSize());
        const double msg3DurMs = NbIotSpec::GetNpuschF1DurationMs(ceCfg.ulScs,
                                                                  ceCfg.defaultUlTones,
                                                                  msg3RuIdx,
                                                                  ceCfg.npuschRepetitions);
        const Time msg3Start = rarEndAtUe + MilliSeconds(8);
        AddUeUlWindow(ctx,
                      msg3Start,
                      msg3Start + MilliSeconds(msg3DurMs + NB_IOT_HD_FDD_SWITCH_MS + 2.0));
    }
}

void
NbIotEnbMac::HandleNpuschF1Rx(uint16_t rnti,
                              uint8_t harqId,
                              bool ndi,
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

    // Account for the UE's HD-FDD Type B TX->RX switching guard after NPUSCH Format 1 TX
    // so immediate DL responses (e.g., Msg4 or UL retx grant) do not arrive during SWITCHING.
    {
        const Time now = Simulator::Now();
        const Time oneWay = EstimateOneWayDelay();
        const Time ueUlEnd = (now > oneWay) ? (now - oneWay) : Seconds(0);
        AddUeUlWindow(ctx, ueUlEnd, ueUlEnd + MilliSeconds(NB_IOT_HD_FDD_SWITCH_MS));
    }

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

    // Per 3GPP TS 36.321 Sec. 5.4.2.2 and TR 36.763 Sec. 6.2.2, feedback-disabled Rel-17 NTN UL
    // HARQ processes carry only new TBs (never retransmissions), so exclude them from active UL
    // HARQ state updates and untoggled-NDI duplicate suppression.
    const bool ulHarqFeedbackEnabled =
        ctx.ulHarq && !ctx.ulHarq->IsProcessFeedbackDisabled(harqId) &&
        harqId < ctx.ulHarq->GetNumProcesses();

    auto matchesActiveUlHarq = [&ctx, harqId, ndi, ulHarqFeedbackEnabled]() {
        if (!ulHarqFeedbackEnabled)
        {
            return false;
        }
        const auto& proc = ctx.ulHarq->GetProcess(harqId);
        return proc.busy && proc.ndi == ndi;
    };

    if (!success || !packet)
    {
        const bool alreadyDecoded = ulHarqFeedbackEnabled
                                        ? ctx.ulHarq->RecordRxMacOutcome(harqId, ndi, false)
                                        : false;
        if (alreadyDecoded)
        {
            if (matchesActiveUlHarq())
            {
                reconcileUlGrant();
                ctx.ulHarq->HandleAck(harqId);
                TriggerScheduler();
            }
            return;
        }
        if (matchesActiveUlHarq())
        {
            reconcileUlGrant();
            ctx.ulHarq->HandleNack(harqId);
            TriggerScheduler();
        }
        return;
    }

    if (packet->GetSize() < NbIotMacHeader::GetMinSerializedSize())
    {
        const bool alreadyDecoded = ulHarqFeedbackEnabled
                                        ? ctx.ulHarq->RecordRxMacOutcome(harqId, ndi, false)
                                        : false;
        if (matchesActiveUlHarq())
        {
            reconcileUlGrant();
            if (alreadyDecoded)
            {
                ctx.ulHarq->HandleAck(harqId);
                TriggerScheduler();
            }
        }
        return;
    }
    NbIotMacHeader hdr;
    packet->RemoveHeader(hdr);

    if (hdr.GetPduType() == NbIotMacPduType::MSG3_RRC_REQ)
    {
        const uint64_t imsi = hdr.GetImsi();
        const bool isConnectedRaSr = ctx.connected && (ctx.imsi == imsi);

        ctx.imsi = imsi;
        ctx.ceLevel = hdr.GetCeLevel();
        ctx.connected = true;
        RefreshUeActivity(ctx);

        if (isConnectedRaSr)
        {
            // Connected-mode RA-SR (3GPP TS 36.321 Sec. 5.4.4/5.4.5): preserve active UL data
            // HARQ processes, ulGrantBytesByHarq accounting, and partial SAR reassembly state.
            if (hdr.HasBsr())
            {
                ctx.reportedBsrBytes = std::max(ctx.reportedBsrBytes, hdr.GetBsrBytes());
            }
        }
        else
        {
            ctx.reportedBsrBytes = hdr.HasBsr() ? hdr.GetBsrBytes() : 0;
            ctx.inFlightUlGrantedBytes = 0;
            ctx.ulGrantBytesByHarq.clear();
            m_ulReassembly.ClearForRnti(rnti);
            if (ctx.dlHarq)
            {
                ctx.dlHarq->Reset();
            }
            if (ctx.ulHarq)
            {
                ctx.ulHarq->Reset();
            }
            if (ctx.activeDlSdu.sdu)
            {
                ctx.dlSduQueue.push_front(ctx.activeDlSdu.sdu);
                ctx.activeDlSdu = {};
            }
        }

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

        if (!isConnectedRaSr)
        {
            FlushPendingDlForImsi(imsi, ctx);
            if (!m_ueConnectedCb.IsNull())
            {
                m_ueConnectedCb(imsi, rnti);
            }
        }
        TriggerScheduler();
        return;
    }

    if (hdr.GetPduType() == NbIotMacPduType::BSR)
    {
        // Standalone Short BSR MAC CE answering a scheduled DCI_N0 UL grant
        const bool alreadyDecoded = ulHarqFeedbackEnabled
                                        ? ctx.ulHarq->RecordRxMacOutcome(harqId, ndi, true)
                                        : false;
        if (matchesActiveUlHarq())
        {
            reconcileUlGrant();
            ctx.ulHarq->HandleAck(harqId);
            if (alreadyDecoded)
            {
                TriggerScheduler();
            }
        }
        if (alreadyDecoded)
        {
            return;
        }
        ctx.reportedBsrBytes = hdr.GetBsrBytes();
        TriggerScheduler();
        return;
    }

    if (hdr.GetPduType() == NbIotMacPduType::DATA_SEGMENT)
    {
        const bool alreadyDecoded = ulHarqFeedbackEnabled
                                        ? ctx.ulHarq->RecordRxMacOutcome(harqId, ndi, true)
                                        : false;
        if (matchesActiveUlHarq())
        {
            reconcileUlGrant();
            ctx.ulHarq->HandleAck(harqId);
            if (alreadyDecoded)
            {
                TriggerScheduler();
            }
        }
        if (alreadyDecoded)
        {
            return;
        }
        if (hdr.HasBsr())
        {
            ctx.reportedBsrBytes = hdr.GetBsrBytes();
        }
        else
        {
            // No Short BSR MAC CE carried (e.g., 32-bit/40-bit TB): decrement estimate by
            // received SDU payload rather than clearing buffer status to 0 (TS 36.321 Sec. 5.4.5).
            const uint32_t rxPayloadBytes = packet->GetSize();
            ctx.reportedBsrBytes = (ctx.reportedBsrBytes > rxPayloadBytes)
                                       ? (ctx.reportedBsrBytes - rxPayloadBytes)
                                       : 0;
        }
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

    // Account for the UE's HD-FDD Type B TX->RX switching guard after NPUSCH Format 2 TX.
    {
        const Time now = Simulator::Now();
        const Time oneWay = EstimateOneWayDelay();
        const Time ueAckEnd = (now > oneWay) ? (now - oneWay) : Seconds(0);
        AddUeUlWindow(ctx, ueAckEnd, ueAckEnd + MilliSeconds(NB_IOT_HD_FDD_SWITCH_MS));
    }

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
    if (it == m_ueContexts.end() || !it->second.ulHarq ||
        it->second.ulHarq->IsProcessFeedbackDisabled(harqId))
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
    if (it == m_ueContexts.end() || !it->second.ulHarq ||
        it->second.ulHarq->IsProcessFeedbackDisabled(harqId))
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
    if (sdu->GetSize() == 0)
    {
        return true;
    }

    auto rntiIt = m_imsiToRnti.find(imsi);
    if (rntiIt != m_imsiToRnti.end())
    {
        auto ctxIt = m_ueContexts.find(rntiIt->second);
        if (ctxIt != m_ueContexts.end() && ctxIt->second.connected)
        {
            auto& ctx = ctxIt->second;
            RefreshUeActivity(ctx);
            ctx.dlSduQueue.push_back(sdu->Copy());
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

    while (!it->second.empty())
    {
        Ptr<Packet> sdu = it->second.front();
        it->second.pop_front();
        if (sdu && sdu->GetSize() > 0)
        {
            ueCtx.dlSduQueue.push_back(sdu);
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
    if (ctx.activeDlSdu.sdu)
    {
        ctx.dlSduQueue.push_front(ctx.activeDlSdu.sdu);
        ctx.activeDlSdu = {};
    }
    if (ctx.dlHarq)
    {
        ctx.dlHarq->Reset();
    }
    if (ctx.ulHarq)
    {
        ctx.ulHarq->Reset();
    }
    m_ulReassembly.ClearForRnti(rnti);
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

    NS_ASSERT_MSG(pagePkt->GetSize() * 8 <= pageDci.tbsBits,
                  "Paging MAC PDU (" << pagePkt->GetSize() << " B) exceeds TB budget ("
                                     << pageDci.tbsBits << " bits)");
    if (pagePkt->GetSize() * 8 > pageDci.tbsBits)
    {
        NS_LOG_ERROR("Dropping oversized paging MAC PDU: " << pagePkt->GetSize() << " B > "
                                                           << pageDci.tbsBits << " bits");
        return;
    }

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

    uint8_t ulMcs = ceCfg.defaultUlMcs;
    uint8_t ulRuIndex = std::max(
        ceCfg.defaultUlRuIndex,
        SelectMinUlRuIndex(ulMcs, NbIotMacHeader::GetDataHeaderSize(false) + 1));
    uint8_t ulTones = ceCfg.defaultUlTones;
    NbIotSubcarrierSpacing ulScs = ceCfg.ulScs;
    uint16_t ulReps = ceCfg.npuschRepetitions;
    uint32_t tbsBits = NbIotSpec::GetUlTbsBits(ulMcs, ulRuIndex);

    if (isRetx)
    {
        const NbIotDci& prevDci = ueCtx.ulHarq->GetProcess(harqId).lastDci;
        if (prevDci.tbsBits > 0)
        {
            ulMcs = prevDci.mcs;
            ulRuIndex = prevDci.resourceIndex;
            ulTones = prevDci.numTones;
            ulScs = prevDci.scs;
            ulReps = prevDci.repetitions;
            tbsBits = NbIotSpec::GetUlTbsBits(ulMcs, ulRuIndex);
        }
    }

    const uint32_t grantPayloadBytes = ComputeMaxUlPayloadBytes(tbsBits);
    const double ulDurMs =
        NbIotSpec::GetNpuschF1DurationMs(ulScs, ulTones, ulRuIndex, ulReps);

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
    dci.mcs = ulMcs;
    dci.resourceIndex = ulRuIndex;
    dci.numTones = ulTones;
    dci.scs = ulScs;
    dci.repetitions = ulReps;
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
    if (!m_phy)
    {
        return;
    }

    bool moreWorkPending = false;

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
                if (ScheduleDlHarqTx(ctx, retxId.value(), NbIotDci{}, nullptr, true))
                {
                    moreWorkPending = true;
                }
            }
            else if (ctx.activeDlSdu.sdu || !ctx.dlSduQueue.empty())
            {
                auto freeId = ctx.dlHarq->AllocateFreeProcess();
                if (freeId.has_value())
                {
                    const uint8_t hId = freeId.value();
                    const uint8_t dlMcs = ceCfg.defaultDlMcs;
                    const uint8_t dlSfIndex =
                        std::max(ceCfg.defaultDlSfIndex,
                                 SelectMinDlSfIndex(dlMcs,
                                                    NbIotMacHeader::GetDataHeaderSize(false) + 1));
                    const uint32_t dlTbsBits = NbIotSpec::GetDlTbsBits(dlMcs, dlSfIndex);
                    const uint32_t maxDlPayload = ComputeMaxDlPayloadBytes(dlTbsBits);

                    Ptr<Packet> seg = nullptr;
                    while (!seg && maxDlPayload > 0 &&
                           (ctx.activeDlSdu.sdu || !ctx.dlSduQueue.empty()))
                    {
                        if (!ctx.activeDlSdu.sdu)
                        {
                            Ptr<Packet> nextSdu = ctx.dlSduQueue.front();
                            ctx.dlSduQueue.pop_front();
                            if (!nextSdu || nextSdu->GetSize() == 0)
                            {
                                continue;
                            }
                            ctx.activeDlSdu.sdu = nextSdu;
                            ctx.activeDlSdu.sduId = m_nextDlSduId++;
                            ctx.activeDlSdu.offset = 0;
                            ctx.activeDlSdu.nextSegIdx = 0;
                        }

                        const uint32_t sduSize = ctx.activeDlSdu.sdu->GetSize();
                        const uint32_t sduRemaining = sduSize - ctx.activeDlSdu.offset;
                        const uint32_t payloadLen = std::min(sduRemaining, maxDlPayload);
                        const bool isLast = (ctx.activeDlSdu.offset + payloadLen >= sduSize);

                        if (!isLast && ctx.activeDlSdu.nextSegIdx + 1 >=
                                           NbIotMacHeader::GetMaxSegmentsPerSdu())
                        {
                            NS_LOG_ERROR("Dropping DL SDU ("
                                         << sduSize
                                         << " B): exceeds 11-bit SAR segmentIndex limit ("
                                         << NbIotMacHeader::GetMaxSegmentsPerSdu()
                                         << " segments)");
                            ctx.activeDlSdu = {};
                            continue;
                        }

                        seg = ctx.activeDlSdu.sdu->CreateFragment(ctx.activeDlSdu.offset,
                                                                  payloadLen);
                        NbIotMacHeader hdr;
                        hdr.SetPduType(NbIotMacPduType::DATA_SEGMENT);
                        hdr.SetRnti(rnti);
                        hdr.SetImsi(ctx.imsi);
                        hdr.SetCeLevel(ctx.ceLevel);
                        hdr.SetSduId(ctx.activeDlSdu.sduId);
                        hdr.SetSegmentIndex(ctx.activeDlSdu.nextSegIdx);
                        hdr.SetIsLastSegment(isLast);
                        hdr.SetPayloadBytes(
                            static_cast<uint16_t>(std::min<uint32_t>(payloadLen, UINT16_MAX)));
                        seg->AddHeader(hdr);

                        ctx.activeDlSdu.offset += payloadLen;
                        ctx.activeDlSdu.nextSegIdx++;
                        if (isLast)
                        {
                            ctx.activeDlSdu = {};
                        }
                    }

                    if (seg)
                    {
                        NbIotDci dci;
                        dci.format = NbIotDciFormat::DCI_N1;
                        dci.rnti = rnti;
                        dci.mcs = dlMcs;
                        dci.resourceIndex = dlSfIndex;
                        dci.repetitions = ceCfg.npdschRepetitions;
                        dci.schedulingDelayMs = 4;
                        dci.harqAckDelayMs = 12;
                        dci.harqProcessId = hId;
                        dci.harqFeedbackDisabled = ctx.dlHarq->IsProcessFeedbackDisabled(hId);
                        dci.tbsBits = dlTbsBits;

                        ScheduleDlHarqTx(ctx, hId, dci, seg, false);
                    }
                    if (ctx.activeDlSdu.sdu || !ctx.dlSduQueue.empty())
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
      m_enbEstimatedBsrBytes(0),
      m_bsrPending(false),
      m_backoffIndicatorMax(MilliSeconds(160)),
      m_rng(CreateObject<UniformRandomVariable>())
{
    NS_LOG_FUNCTION(this);
    m_dlHarq->SetNumProcesses(8);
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
    m_activeUlSdu = {};
    m_enbEstimatedBsrBytes = 0;
    ClearPendingDlDcis();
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
    if (!m_connected && !m_raInProgress && HasPendingUlData())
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
    m_enbEstimatedBsrBytes = 0;
    ClearPendingDlDcis();
    m_nprachTxEvent.Cancel();
    m_rarTimeoutEvent.Cancel();
    m_crTimeoutEvent.Cancel();
    m_bsrRetryEvent.Cancel();
    m_rnti = 0;
    if (m_phy)
    {
        m_phy->SetRnti(0);
        m_phy->SetRaRnti(0);
    }
    if (m_dlHarq)
    {
        m_dlHarq->Reset();
    }
    if (m_activeUlSdu.sdu)
    {
        m_ulSduQueue.push_front(m_activeUlSdu.sdu);
        m_activeUlSdu = {};
    }
    m_ulHarqBuffers.clear();
    m_dlReassembly.Clear();
}

void
NbIotUeMac::OnCellReselection(uint16_t /* newCellId */)
{
    NS_LOG_FUNCTION(this << m_imsi);
    OnRrcRelease();
    if (HasPendingUlData())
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
    if (sdu->GetSize() == 0)
    {
        return true;
    }

    if (m_rrc)
    {
        m_rrc->WakeForData();
    }

    const bool wasEmpty = !HasPendingUlData();
    m_ulSduQueue.push_back(sdu->Copy());

    if (m_connected)
    {
        if (m_rrc)
        {
            m_rrc->NotifyDataActivity();
        }
        if ((wasEmpty || m_enbEstimatedBsrBytes == 0) && !m_bsrPending && !m_raInProgress)
        {
            SendBsrRequest();
        }
        else if (!m_bsrPending && !m_raInProgress && !m_bsrRetryEvent.IsPending())
        {
            const Time retryDelay =
                ComputeBsrSafetyDelay(EstimateOneWayDelay(),
                                      GetActiveKOffsetMs(),
                                      m_ceConfigs[static_cast<uint8_t>(m_ceLevel)]);
            m_bsrRetryEvent = Simulator::Schedule(retryDelay, &NbIotUeMac::SendBsrRequest, this);
        }
    }
    else if (!m_raInProgress)
    {
        StartRandomAccess();
    }

    return true;
}

bool
NbIotUeMac::HasPendingUlData() const
{
    return (m_activeUlSdu.sdu != nullptr) || !m_ulSduQueue.empty();
}

uint32_t
NbIotUeMac::GetPendingUlPayloadBytes() const
{
    uint32_t total = 0;
    if (m_activeUlSdu.sdu && m_activeUlSdu.offset < m_activeUlSdu.sdu->GetSize())
    {
        total += m_activeUlSdu.sdu->GetSize() - m_activeUlSdu.offset;
    }
    for (const auto& sdu : m_ulSduQueue)
    {
        if (sdu)
        {
            total += sdu->GetSize();
        }
    }
    return total;
}

void
NbIotUeMac::StartRandomAccess()
{
    NS_LOG_FUNCTION(this << m_imsi);
    if (m_raInProgress || !m_phy)
    {
        return;
    }

    if (!m_hasForcedCe && !m_connected)
    {
        m_ceLevel = SelectCeLevelFromRsrp(m_phy->GetLastRsrpDbm());
    }

    m_raInProgress = true;
    m_raAttemptsThisCe = 0;
    m_raAttemptsTotal = 0;
    if (m_rrc)
    {
        if (m_connected)
        {
            m_rrc->NotifyDataActivity();
        }
        else
        {
            m_rrc->NotifyRaStarted();
        }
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

    if (m_connected && !HasPendingUlData())
    {
        m_raInProgress = false;
        m_bsrPending = false;
        m_pendingRarDcis.clear();
        m_pendingMsg4Dci.reset();
        m_phy->SetRaRnti(0);
        m_nprachTxEvent.Cancel();
        m_rarTimeoutEvent.Cancel();
        m_crTimeoutEvent.Cancel();
        m_bsrRetryEvent.Cancel();
        return;
    }

    const auto& ceCfg = m_ceConfigs[static_cast<uint8_t>(m_ceLevel)];

    if (m_phy->IsTxBusy())
    {
        const uint64_t periodMs = std::max<uint32_t>(40, ceCfg.nprachPeriodicityMs);
        const uint64_t earliestMs =
            static_cast<uint64_t>(std::ceil(m_phy->GetEarliestUlTxTime().GetSeconds() * 1000.0));
        const uint64_t rem = earliestMs % periodMs;
        const uint64_t nextOccasionMs = (rem == 0) ? earliestMs : (earliestMs + (periodMs - rem));
        const Time delay =
            std::max(MilliSeconds(1), MilliSeconds(nextOccasionMs) - Simulator::Now());
        m_nprachTxEvent.Cancel();
        m_nprachTxEvent = Simulator::Schedule(delay, &NbIotUeMac::TransmitNprachAttempt, this);
        return;
    }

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
        m_phy->SetRaRnti(0);
        ScheduleRaRetry();
        return;
    }

    // Rel-17 NTN extended RAR response window shifted by propagation RTT + K_offset
    const Time rtt = EstimateOneWayDelay() * 2;
    const uint32_t kOffsetMs = GetActiveKOffsetMs();
    const double nprachDurMs = NbIotSpec::GetNprachRepetitionDurationMs(ceCfg.nprachFormat) *
                               static_cast<double>(ceCfg.nprachRepetitions);
    const uint8_t rarMcs = std::min<uint8_t>(ceCfg.defaultDlMcs, 4);
    NbIotMacHeader rarSizeProbe;
    rarSizeProbe.SetPduType(NbIotMacPduType::RAR);
    const uint8_t rarSfIdx = SelectMinDlSfIndex(rarMcs, rarSizeProbe.GetSerializedSize());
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
    m_pendingRarDcis.clear();
    if (m_phy)
    {
        m_phy->SetRaRnti(0);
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
    m_pendingRarDcis.clear();
    m_pendingMsg4Dci.reset();
    if (m_phy)
    {
        m_phy->SetRaRnti(0);
    }
    if (!m_connected)
    {
        m_rnti = 0;
        if (m_phy)
        {
            m_phy->SetRnti(0);
        }
    }
    ScheduleRaRetry();
}

void
NbIotUeMac::ScheduleRaRetry()
{
    if (m_connected && !HasPendingUlData())
    {
        m_raInProgress = false;
        m_bsrPending = false;
        m_pendingRarDcis.clear();
        m_pendingMsg4Dci.reset();
        if (m_phy)
        {
            m_phy->SetRaRnti(0);
        }
        return;
    }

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
            m_bsrPending = false;
            m_pendingRarDcis.clear();
            m_pendingMsg4Dci.reset();
            if (m_phy)
            {
                m_phy->SetRaRnti(0);
            }
            if (!m_connected && m_rrc)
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
NbIotUeMac::SendMsg3(uint16_t assignedRnti, uint32_t taCommandUs)
{
    NS_LOG_FUNCTION(this << m_imsi << assignedRnti);
    if (!m_raInProgress || !m_phy)
    {
        return;
    }

    if (m_phy->IsTxBusy())
    {
        const Time wait =
            std::max(MilliSeconds(1), m_phy->GetEarliestUlTxTime() - Simulator::Now());
        Simulator::Schedule(wait, &NbIotUeMac::SendMsg3, this, assignedRnti, taCommandUs);
        return;
    }

    const auto& ceCfg = m_ceConfigs[static_cast<uint8_t>(m_ceLevel)];
    const uint32_t pendingBytes = GetPendingUlPayloadBytes();
    NbIotMacHeader msg3Hdr;
    msg3Hdr.SetPduType(NbIotMacPduType::MSG3_RRC_REQ);
    msg3Hdr.SetRnti(assignedRnti);
    msg3Hdr.SetImsi(m_imsi);
    msg3Hdr.SetCeLevel(m_ceLevel);
    msg3Hdr.SetBsrBytes(pendingBytes);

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

    NS_ASSERT_MSG(msg3Pkt->GetSize() * 8 <= msg3Dci.tbsBits,
                  "Msg3 MAC PDU (" << msg3Pkt->GetSize() << " B) exceeds TB budget ("
                                   << msg3Dci.tbsBits << " bits)");
    if (msg3Pkt->GetSize() * 8 > msg3Dci.tbsBits)
    {
        NS_LOG_ERROR("Dropping oversized Msg3 MAC PDU: " << msg3Pkt->GetSize() << " B > "
                                                         << msg3Dci.tbsBits << " bits");
        OnContentionResolutionTimeout();
        return;
    }

    const bool sent = m_phy->SendNpuschF1(msg3Dci, msg3Pkt);
    if (!sent)
    {
        OnContentionResolutionTimeout();
        return;
    }

    const uint32_t reportedBsr =
        (pendingBytes > 0)
            ? NbIotMacHeader::DecodeShortBsrIndex(NbIotMacHeader::EncodeShortBsrIndex(pendingBytes))
            : 0;
    m_enbEstimatedBsrBytes =
        m_connected ? std::max(m_enbEstimatedBsrBytes, reportedBsr) : reportedBsr;

    // Rel-17 NTN extended Contention Resolution timer shifted by RTT + K_offset
    const Time rtt = EstimateOneWayDelay() * 2;
    const uint32_t kOffsetMs = GetActiveKOffsetMs();
    const double msg3DurMs = NbIotSpec::GetNpuschF1DurationMs(msg3Dci.scs,
                                                              msg3Dci.numTones,
                                                              msg3Dci.resourceIndex,
                                                              msg3Dci.repetitions);
    const uint8_t msg4Mcs = std::min<uint8_t>(ceCfg.defaultDlMcs, 4);
    NbIotMacHeader msg4SizeProbe;
    msg4SizeProbe.SetPduType(NbIotMacPduType::MSG4_CONTENTION_RES);
    const uint8_t msg4SfIdx = SelectMinDlSfIndex(msg4Mcs, msg4SizeProbe.GetSerializedSize());
    const double msg4DurMs = static_cast<double>(ceCfg.npdcchRepetitions) + 4.0 +
                             NbIotSpec::GetNpdschDurationMs(msg4SfIdx, ceCfg.npdschRepetitions);
    const Time crTimeout =
        rtt + MilliSeconds(msg3DurMs + msg4DurMs + static_cast<double>(kOffsetMs) + 450.0);

    m_crTimeoutEvent.Cancel();
    m_crTimeoutEvent =
        Simulator::Schedule(crTimeout, &NbIotUeMac::OnContentionResolutionTimeout, this);
}

NbIotUeMac::PendingDlDci
NbIotUeMac::MakePendingDlDci(const NbIotDci& dci, Time dciEndTime)
{
    const uint32_t k0Ms = std::max<uint32_t>(4, dci.schedulingDelayMs);
    const double pdschDurMs = NbIotSpec::GetNpdschDurationMs(dci.resourceIndex, dci.repetitions);
    PendingDlDci entry;
    entry.dci = dci;
    entry.expiresAt = dciEndTime + MilliSeconds(static_cast<double>(k0Ms) + pdschDurMs + 20.0);
    return entry;
}

void
NbIotUeMac::PruneExpiredPendingDlDcis(Time now)
{
    for (auto it = m_pendingDlDataDcis.begin(); it != m_pendingDlDataDcis.end();)
    {
        if (it->second.expiresAt < now)
        {
            it = m_pendingDlDataDcis.erase(it);
        }
        else
        {
            ++it;
        }
    }
    if (m_pendingPagingDci.has_value() && m_pendingPagingDci->expiresAt < now)
    {
        m_pendingPagingDci.reset();
    }
    m_pendingRarDcis.erase(std::remove_if(m_pendingRarDcis.begin(),
                                          m_pendingRarDcis.end(),
                                          [now](const PendingDlDci& entry) {
                                              return entry.expiresAt < now;
                                          }),
                           m_pendingRarDcis.end());
    if (m_pendingMsg4Dci.has_value() && m_pendingMsg4Dci->expiresAt < now)
    {
        m_pendingMsg4Dci.reset();
    }
}

void
NbIotUeMac::ClearPendingDlDcis()
{
    m_pendingDlDataDcis.clear();
    m_pendingPagingDci.reset();
    m_pendingRarDcis.clear();
    m_pendingMsg4Dci.reset();
}

void
NbIotUeMac::HandleDciRx(NbIotDci dci)
{
    NS_LOG_FUNCTION(this << m_imsi << static_cast<int>(dci.format) << dci.rnti);

    const Time now = Simulator::Now();
    PruneExpiredPendingDlDcis(now);

    if (dci.format == NbIotDciFormat::DCI_N2)
    {
        // Paging DCI_N2 is stored separately from unicast DL-SCH/RA DCIs so broadcast paging
        // never clobbers an active unicast DL assignment.
        if (dci.rnti == 0 && !m_connected && !m_raInProgress)
        {
            m_pendingPagingDci = MakePendingDlDci(dci, now);
        }
        return;
    }

    if (dci.format == NbIotDciFormat::DCI_N1)
    {
        if (dci.isRar)
        {
            const uint16_t raRnti = m_phy ? m_phy->GetRaRnti() : 0;
            const bool rarWindowOpen =
                m_raInProgress && (m_rarTimeoutEvent.IsPending() || raRnti != 0);
            const bool rarMatchesUe =
                (m_rnti == 0) || (dci.rnti == m_rnti) || (raRnti != 0 && dci.rnti == raRnti);
            if (rarWindowOpen && rarMatchesUe)
            {
                m_pendingRarDcis.erase(
                    std::remove_if(m_pendingRarDcis.begin(),
                                   m_pendingRarDcis.end(),
                                   [&dci](const PendingDlDci& existing) {
                                       return existing.dci.rnti == dci.rnti &&
                                              existing.dci.preambleId == dci.preambleId;
                                   }),
                    m_pendingRarDcis.end());
                m_pendingRarDcis.push_back(MakePendingDlDci(dci, now));
            }
            return;
        }

        if (dci.isMsg4)
        {
            if (m_raInProgress && m_rnti != 0 && dci.rnti == m_rnti)
            {
                m_pendingMsg4Dci = MakePendingDlDci(dci, now);
            }
            return;
        }

        // Unicast DL-SCH data assignment keyed per HARQ process so parallel HARQ processes
        // and control DCIs never overwrite each other.
        if (m_connected && m_rnti != 0 && dci.rnti == m_rnti)
        {
            m_pendingDlDataDcis[dci.harqProcessId] = MakePendingDlDci(dci, now);
        }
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

    const uint32_t specTbsBits = NbIotSpec::GetUlTbsBits(dci.mcs, dci.resourceIndex);
    const uint32_t grantTbsBits =
        (dci.tbsBits > 0) ? std::min(dci.tbsBits, specTbsBits) : specTbsBits;
    const uint32_t grantTbsBytes = grantTbsBits / 8;

    const uint32_t hdrNoBsr = NbIotMacHeader::GetDataHeaderSize(false);
    const uint32_t hdrWithBsr = NbIotMacHeader::GetDataHeaderSize(true);

    Ptr<Packet> txPkt = nullptr;
    auto bufIt = m_ulHarqBuffers.find(dci.harqProcessId);
    const bool isRetx = (bufIt != m_ulHarqBuffers.end() && bufIt->second.first == dci.ndi &&
                         bufIt->second.second != nullptr && !dci.harqFeedbackDisabled);

    bool needImmediateBsr = false;
    bool armBsrSafetyTimer = false;

    if (isRetx)
    {
        if (bufIt->second.second->GetSize() > grantTbsBytes)
        {
            NS_LOG_WARN("UE IMSI " << m_imsi << " UL HARQ retx PDU ("
                                   << bufIt->second.second->GetSize()
                                   << " B) exceeds granted TBS (" << grantTbsBytes << " B)");
            return;
        }
        txPkt = bufIt->second.second->Copy();
    }
    else
    {
        auto loadNextSdu = [this]() {
            while (!m_activeUlSdu.sdu && !m_ulSduQueue.empty())
            {
                Ptr<Packet> nextSdu = m_ulSduQueue.front();
                m_ulSduQueue.pop_front();
                if (nextSdu && nextSdu->GetSize() > 0)
                {
                    m_activeUlSdu.sdu = nextSdu;
                    m_activeUlSdu.sduId = m_nextUlSduId++;
                    m_activeUlSdu.offset = 0;
                    m_activeUlSdu.nextSegIdx = 0;
                }
            }
        };

        loadNextSdu();

        if (m_activeUlSdu.sdu && grantTbsBytes >= hdrNoBsr + 1)
        {
            while (m_activeUlSdu.sdu)
            {
                const uint32_t sduSize = m_activeUlSdu.sdu->GetSize();
                const uint32_t sduRemaining = sduSize - m_activeUlSdu.offset;
                const uint32_t totalPendingBeforeTx = GetPendingUlPayloadBytes();

                uint32_t payloadLen = 0;
                bool withBsr = false;

                if (grantTbsBytes >= hdrWithBsr + 1)
                {
                    const uint32_t maxWithBsr = grantTbsBytes - hdrWithBsr;
                    const uint32_t maxNoBsr = grantTbsBytes - hdrNoBsr;
                    if (sduRemaining <= maxWithBsr)
                    {
                        // Entire remaining SDU plus Short BSR CE (including explicit BS=0 when
                        // buffer drains) fits inside grantTbsBytes.
                        payloadLen = sduRemaining;
                        withBsr = true;
                    }
                    else if (totalPendingBeforeTx <= maxNoBsr)
                    {
                        // Entire remaining buffer fits in this TB without Short BSR CE.
                        payloadLen = sduRemaining;
                        withBsr = false;
                    }
                    else
                    {
                        payloadLen = maxWithBsr;
                        withBsr = true;
                    }
                }
                else
                {
                    // 32-bit (4 B) or 40-bit (5 B) TB: 5 B header+BSR cannot fit alongside >=1 B
                    // payload; omit Short BSR CE per 3GPP TS 36.321 Sec. 5.4.3.1 / 5.4.5.
                    payloadLen = std::min(sduRemaining, grantTbsBytes - hdrNoBsr);
                    withBsr = false;
                }

                const bool isLast = (m_activeUlSdu.offset + payloadLen >= sduSize);
                if (!isLast &&
                    m_activeUlSdu.nextSegIdx + 1 >= NbIotMacHeader::GetMaxSegmentsPerSdu())
                {
                    NS_LOG_ERROR("Dropping UL SDU (" << sduSize
                                 << " B): exceeds 11-bit SAR segmentIndex limit ("
                                 << NbIotMacHeader::GetMaxSegmentsPerSdu() << " segments)");
                    m_activeUlSdu = {};
                    loadNextSdu();
                    continue;
                }

                Ptr<Packet> frag =
                    m_activeUlSdu.sdu->CreateFragment(m_activeUlSdu.offset, payloadLen);
                const uint32_t sduId = m_activeUlSdu.sduId;
                const uint16_t segIdx = m_activeUlSdu.nextSegIdx;

                m_activeUlSdu.offset += payloadLen;
                m_activeUlSdu.nextSegIdx++;
                if (isLast)
                {
                    m_activeUlSdu = {};
                }

                const uint32_t remainingAfterTx = GetPendingUlPayloadBytes();

                NbIotMacHeader hdr;
                hdr.SetPduType(NbIotMacPduType::DATA_SEGMENT);
                hdr.SetRnti(m_rnti);
                hdr.SetImsi(m_imsi);
                hdr.SetCeLevel(m_ceLevel);
                hdr.SetSduId(sduId);
                hdr.SetSegmentIndex(segIdx);
                hdr.SetIsLastSegment(isLast);
                hdr.SetPayloadBytes(
                    static_cast<uint16_t>(std::min<uint32_t>(payloadLen, UINT16_MAX)));
                if (withBsr)
                {
                    hdr.SetBsrBytes(remainingAfterTx);
                    hdr.SetHasBsr(true);
                    m_enbEstimatedBsrBytes = NbIotMacHeader::DecodeShortBsrIndex(
                        NbIotMacHeader::EncodeShortBsrIndex(remainingAfterTx));
                }
                else
                {
                    hdr.SetHasBsr(false);
                    m_enbEstimatedBsrBytes = (m_enbEstimatedBsrBytes > payloadLen)
                                                 ? (m_enbEstimatedBsrBytes - payloadLen)
                                                 : 0;
                    if (remainingAfterTx > 0)
                    {
                        if (remainingAfterTx > m_enbEstimatedBsrBytes)
                        {
                            needImmediateBsr = true;
                        }
                        else
                        {
                            armBsrSafetyTimer = true;
                        }
                    }
                }
                frag->AddHeader(hdr);
                txPkt = frag;
                break;
            }
        }

        if (!txPkt)
        {
            if (grantTbsBytes >= NbIotMacHeader::GetMinSerializedSize())
            {
                // Buffer empty (padding Short BSR = 0) or grant < 4 bytes (16-bit/24-bit TB cannot
                // carry DATA_SEGMENT header + payload; send standalone Short BSR MAC CE).
                const uint32_t pendingBytes = GetPendingUlPayloadBytes();
                NbIotMacHeader bsrHdr;
                bsrHdr.SetPduType(NbIotMacPduType::BSR);
                bsrHdr.SetRnti(m_rnti);
                bsrHdr.SetBsrBytes(pendingBytes);
                txPkt = Create<Packet>(0);
                txPkt->AddHeader(bsrHdr);
                m_enbEstimatedBsrBytes = NbIotMacHeader::DecodeShortBsrIndex(
                    NbIotMacHeader::EncodeShortBsrIndex(pendingBytes));
            }
            else
            {
                return;
            }
        }

        if (!dci.harqFeedbackDisabled)
        {
            m_ulHarqBuffers[dci.harqProcessId] = std::make_pair(dci.ndi, txPkt->Copy());
        }
    }

    NS_ASSERT_MSG(txPkt->GetSize() * 8 <= grantTbsBits,
                  "UL MAC PDU (" << txPkt->GetSize() << " B) exceeds granted TBS (" << grantTbsBits
                                 << " bits)");
    if (txPkt->GetSize() * 8 > grantTbsBits)
    {
        NS_LOG_ERROR("Dropping oversized UL MAC PDU: " << txPkt->GetSize() << " B > "
                                                       << grantTbsBits << " bits");
        return;
    }

    m_phy->SendNpuschF1(dci, txPkt);
    if (needImmediateBsr && !m_bsrPending)
    {
        SendBsrRequest();
    }
    else if (armBsrSafetyTimer && !m_bsrPending)
    {
        const Time retryDelay =
            ComputeBsrSafetyDelay(EstimateOneWayDelay(),
                                  GetActiveKOffsetMs(),
                                  m_ceConfigs[static_cast<uint8_t>(m_ceLevel)]);
        m_bsrRetryEvent.Cancel();
        m_bsrRetryEvent = Simulator::Schedule(retryDelay, &NbIotUeMac::SendBsrRequest, this);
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
    NS_LOG_FUNCTION(this << m_imsi);
    if (!m_connected || !m_phy)
    {
        return;
    }

    const uint32_t pendingBytes = GetPendingUlPayloadBytes();
    if (pendingBytes == 0)
    {
        m_bsrPending = false;
        m_bsrRetryEvent.Cancel();
        return;
    }

    // Per 3GPP TS 36.321 Sec. 5.4.4 and 5.4.5, NB-IoT has no PUCCH/dedicated SR resource.
    // Initiate Random Access Scheduling Request (RA-SR) over NPRACH so BSR is carried only
    // in RAR-granted Msg3 (never as an ungranted NPUSCH_F1 burst).
    m_bsrPending = true;
    m_bsrRetryEvent.Cancel();
    if (!m_raInProgress)
    {
        StartRandomAccess();
    }
}

void
NbIotUeMac::HandleNpdschRx(uint8_t harqId,
                           bool ndi,
                           Ptr<Packet> packet,
                           bool success,
                           double sinrDb)
{
    NS_LOG_FUNCTION(this << m_imsi << static_cast<int>(harqId) << success << sinrDb);

    const Time now = Simulator::Now();
    PruneExpiredPendingDlDcis(now);

    bool hasHdr = false;
    NbIotMacHeader hdr;
    if (success && packet && packet->GetSize() >= NbIotMacHeader::GetMinSerializedSize())
    {
        packet->RemoveHeader(hdr);
        hasHdr = true;
    }

    if (hasHdr && hdr.GetPduType() == NbIotMacPduType::PAGING)
    {
        const bool hadPagingDci = m_pendingPagingDci.has_value();
        m_pendingPagingDci.reset();
        if (hadPagingDci && hdr.GetImsi() == m_imsi && !m_connected && !m_raInProgress)
        {
            StartRandomAccess();
        }
        return;
    }

    if (hasHdr && hdr.GetPduType() == NbIotMacPduType::RAR)
    {
        const uint16_t raRnti = m_phy ? m_phy->GetRaRnti() : 0;
        auto rarIt = std::find_if(
            m_pendingRarDcis.begin(),
            m_pendingRarDcis.end(),
            [&hdr, raRnti](const PendingDlDci& entry) {
                return entry.dci.preambleId == hdr.GetPreambleId() &&
                       (entry.dci.rnti == hdr.GetAssignedRnti() ||
                        entry.dci.rnti == hdr.GetRnti() ||
                        (raRnti != 0 && entry.dci.rnti == raRnti));
            });
        if (rarIt == m_pendingRarDcis.end())
        {
            return;
        }
        m_pendingRarDcis.erase(rarIt);

        if (m_raInProgress && hdr.GetPreambleId() == m_pendingPreambleId &&
            (!m_connected || hdr.GetAssignedRnti() == m_rnti))
        {
            m_rarTimeoutEvent.Cancel();
            m_pendingRarDcis.clear();
            const uint16_t msg3Rnti = m_connected ? m_rnti : hdr.GetAssignedRnti();
            if (!m_connected)
            {
                m_rnti = msg3Rnti;
                if (m_phy)
                {
                    m_phy->SetRnti(m_rnti);
                }
            }
            if (m_phy)
            {
                m_phy->SetRaRnti(0);
            }
            // Schedule Msg3 after k2 (8 ms) respecting HD-FDD
            const Time msg3Time =
                std::max(Simulator::Now() + MilliSeconds(8), m_phy->GetEarliestUlTxTime());
            Simulator::Schedule(std::max(Seconds(0), msg3Time - Simulator::Now()),
                                &NbIotUeMac::SendMsg3,
                                this,
                                msg3Rnti,
                                hdr.GetTaCommandUs());
        }
        return;
    }

    if (hasHdr && hdr.GetPduType() == NbIotMacPduType::MSG4_CONTENTION_RES)
    {
        const bool hadMsg4Dci =
            m_pendingMsg4Dci.has_value() && m_rnti != 0 && m_pendingMsg4Dci->dci.rnti == m_rnti;
        m_pendingMsg4Dci.reset();
        if (!hadMsg4Dci)
        {
            return;
        }

        if (m_raInProgress && hdr.GetImsi() == m_imsi)
        {
            const bool wasConnected = m_connected;
            m_crTimeoutEvent.Cancel();
            m_raInProgress = false;
            m_connected = true;
            m_rnti = hdr.GetAssignedRnti();
            m_pendingRarDcis.clear();
            if (!wasConnected && m_dlHarq)
            {
                m_dlHarq->Reset();
            }
            if (m_phy)
            {
                m_phy->SetRnti(m_rnti);
                m_phy->SetRaRnti(0);
            }
            m_raSuccessCount++;
            if (m_rrc)
            {
                if (wasConnected)
                {
                    m_rrc->NotifyDataActivity();
                }
                else
                {
                    m_rrc->NotifyConnected(m_rnti);
                }
            }
            m_raSuccessTrace(m_imsi, m_rnti, m_ceLevel, m_raAttemptsTotal);

            const uint32_t pendingBytes = GetPendingUlPayloadBytes();
            if (pendingBytes > 0)
            {
                if (m_enbEstimatedBsrBytes == 0 && !m_bsrPending)
                {
                    SendBsrRequest();
                }
                else if (!m_bsrRetryEvent.IsPending())
                {
                    const Time retryDelay =
                        ComputeBsrSafetyDelay(EstimateOneWayDelay(),
                                              GetActiveKOffsetMs(),
                                              m_ceConfigs[static_cast<uint8_t>(m_ceLevel)]);
                    m_bsrRetryEvent =
                        Simulator::Schedule(retryDelay, &NbIotUeMac::SendBsrRequest, this);
                }
            }
            else
            {
                m_bsrPending = false;
                m_bsrRetryEvent.Cancel();
            }
        }
        return;
    }

    // Unicast DL-SCH data reception (or failed data TB): requires a matching pending DCI_N1
    // for this HARQ process and NDI; otherwise treat as DTX (no ACK/NACK, no delivery).
    auto dataIt = m_pendingDlDataDcis.find(harqId);
    if (!m_connected || m_rnti == 0 || dataIt == m_pendingDlDataDcis.end() ||
        dataIt->second.dci.rnti != m_rnti || dataIt->second.dci.ndi != ndi)
    {
        return;
    }

    const NbIotDci pendingDlDci = dataIt->second.dci;
    m_pendingDlDataDcis.erase(dataIt);

    const bool decodedData = success && hasHdr &&
                             (hdr.GetPduType() == NbIotMacPduType::DATA_SEGMENT) &&
                             (hdr.GetRnti() == 0 || hdr.GetRnti() == m_rnti);
    // Per 3GPP TS 36.321 Sec. 5.3.2.2 and TR 36.763 Sec. 6.2.2, Rel-17 NTN feedback-disabled DL
    // grants always carry new TBs without retransmissions, so exclude them from HARQ delivery-state
    // updates and untoggled-NDI duplicate suppression.
    const bool dlHarqFeedbackEnabled =
        !pendingDlDci.harqFeedbackDisabled &&
        (!m_dlHarq || !m_dlHarq->IsProcessFeedbackDisabled(harqId));
    const bool alreadyDecoded = (dlHarqFeedbackEnabled && m_dlHarq)
                                    ? m_dlHarq->RecordRxMacOutcome(harqId, ndi, decodedData)
                                    : false;
    // Per 3GPP TS 36.321 Sec. 5.3.2.2, an untoggled-NDI retransmission of an already-decoded TB
    // still generates ACK (never NACK-after-success) and suppresses duplicate MAC PDU delivery.
    const bool harqAck = decodedData || alreadyDecoded;

    if (dlHarqFeedbackEnabled && m_phy)
    {
        const auto& ceCfg = m_ceConfigs[static_cast<uint8_t>(m_ceLevel)];
        // Allocate top subcarrier of PRB for NPUSCH Format 2 to avoid colliding with data tones
        const uint8_t ackTone =
            (ceCfg.ulScs == NbIotSubcarrierSpacing::SCS_3_75_KHZ) ? 47 : 11;
        const Time targetAck =
            Simulator::Now() + MilliSeconds(std::max<uint32_t>(12, pendingDlDci.harqAckDelayMs));
        const Time actualAck = std::max(targetAck, m_phy->GetEarliestUlTxTime());
        Simulator::Schedule(std::max(Seconds(0), actualAck - Simulator::Now()),
                            &NbIotUeMac::SendHarqAck,
                            this,
                            harqId,
                            harqAck,
                            ceCfg.npuschRepetitions,
                            ceCfg.ulScs,
                            ackTone);
    }

    if (decodedData && !alreadyDecoded)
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
    if (!m_dlHarq || m_dlHarq->IsProcessFeedbackDisabled(harqId))
    {
        return 0.0;
    }
    if (auto it = m_pendingDlDataDcis.find(harqId);
        it != m_pendingDlDataDcis.end() && it->second.expiresAt >= Simulator::Now() &&
        it->second.dci.ndi == ndi && it->second.dci.harqFeedbackDisabled)
    {
        return 0.0;
    }
    return m_dlHarq->GetRxPriorSinrLinear(harqId, ndi);
}

void
NbIotUeMac::UpdateDlHarqSinr(uint8_t harqId, bool ndi, double combinedSinrLinear, bool success)
{
    if (!m_dlHarq || m_dlHarq->IsProcessFeedbackDisabled(harqId))
    {
        return;
    }
    if (auto it = m_pendingDlDataDcis.find(harqId);
        it != m_pendingDlDataDcis.end() && it->second.expiresAt >= Simulator::Now() &&
        it->second.dci.ndi == ndi && it->second.dci.harqFeedbackDisabled)
    {
        return;
    }
    m_dlHarq->UpdateRxCombiningState(harqId, ndi, combinedSinrLinear, success);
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
