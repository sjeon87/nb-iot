/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "nb-iot-harq.h"

#include "ns3/boolean.h"
#include "ns3/log.h"
#include "ns3/simulator.h"
#include "ns3/uinteger.h"

#include <algorithm>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NbIotHarqManager");
NS_OBJECT_ENSURE_REGISTERED(NbIotHarqManager);

TypeId
NbIotHarqManager::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NbIotHarqManager")
            .SetParent<Object>()
            .SetGroupName("NbIot")
            .AddConstructor<NbIotHarqManager>()
            .AddAttribute("NumProcesses",
                          "Number of parallel HARQ processes (1..8; Rel-14/17 NB-IoT default 2).",
                          UintegerValue(2),
                          MakeUintegerAccessor(&NbIotHarqManager::SetNumProcesses,
                                               &NbIotHarqManager::GetNumProcesses),
                          MakeUintegerChecker<uint8_t>(1, 8))
            .AddAttribute("MaxRetx",
                          "Maximum number of HARQ retransmissions per transport block.",
                          UintegerValue(3),
                          MakeUintegerAccessor(&NbIotHarqManager::m_maxRetx),
                          MakeUintegerChecker<uint8_t>(0, 16))
            .AddAttribute("FeedbackDisabled",
                          "Rel-17 NTN mode: disable HARQ-ACK feedback for all processes.",
                          BooleanValue(false),
                          MakeBooleanAccessor(&NbIotHarqManager::SetAllFeedbackDisabled,
                                              &NbIotHarqManager::IsDefaultFeedbackDisabled),
                          MakeBooleanChecker());
    return tid;
}

NbIotHarqManager::NbIotHarqManager()
    : m_numProcesses(2),
      m_maxRetx(3),
      m_defaultFeedbackDisabled(false),
      m_nextAllocCursor(0)
{
    NS_LOG_FUNCTION(this);
    SetNumProcesses(m_numProcesses);
}

NbIotHarqManager::~NbIotHarqManager()
{
    NS_LOG_FUNCTION(this);
}

void
NbIotHarqManager::DoDispose()
{
    NS_LOG_FUNCTION(this);
    for (auto& proc : m_procs)
    {
        proc.ackTimeoutEvent.Cancel();
        proc.txPacket = nullptr;
    }
    Object::DoDispose();
}

void
NbIotHarqManager::SetNumProcesses(uint8_t numProcesses)
{
    m_numProcesses = std::clamp<uint8_t>(numProcesses, 1, 8);
    for (auto& proc : m_procs)
    {
        proc.ackTimeoutEvent.Cancel();
    }
    m_procs.assign(m_numProcesses, NbIotHarqProcess{});
    m_rxBuffers.assign(m_numProcesses, RxSoftBuffer{});
    m_rxDeliveryStates.assign(m_numProcesses, RxDeliveryState{});
    for (uint8_t i = 0; i < m_numProcesses; ++i)
    {
        m_procs[i].processId = i;
        m_procs[i].feedbackDisabled = m_defaultFeedbackDisabled;
    }
    m_nextAllocCursor = 0;
}

uint8_t
NbIotHarqManager::GetNumProcesses() const
{
    return m_numProcesses;
}

void
NbIotHarqManager::SetMaxRetx(uint8_t maxRetx)
{
    m_maxRetx = maxRetx;
}

uint8_t
NbIotHarqManager::GetMaxRetx() const
{
    return m_maxRetx;
}

void
NbIotHarqManager::SetAllFeedbackDisabled(bool disabled)
{
    m_defaultFeedbackDisabled = disabled;
    for (auto& proc : m_procs)
    {
        proc.feedbackDisabled = disabled;
    }
}

bool
NbIotHarqManager::IsDefaultFeedbackDisabled() const
{
    return m_defaultFeedbackDisabled;
}

void
NbIotHarqManager::SetProcessFeedbackDisabled(uint8_t processId, bool disabled)
{
    if (processId < m_procs.size())
    {
        m_procs[processId].feedbackDisabled = disabled;
    }
}

bool
NbIotHarqManager::IsProcessFeedbackDisabled(uint8_t processId) const
{
    if (processId < m_procs.size())
    {
        return m_procs[processId].feedbackDisabled;
    }
    return m_defaultFeedbackDisabled;
}

std::optional<uint8_t>
NbIotHarqManager::GetPendingRetxProcess() const
{
    for (uint8_t i = 0; i < m_procs.size(); ++i)
    {
        if (m_procs[i].busy && m_procs[i].needsRetx)
        {
            return i;
        }
    }
    return std::nullopt;
}

std::optional<uint8_t>
NbIotHarqManager::AllocateFreeProcess() const
{
    for (uint8_t offset = 0; offset < m_procs.size(); ++offset)
    {
        uint8_t idx = static_cast<uint8_t>((m_nextAllocCursor + offset) % m_procs.size());
        if (!m_procs[idx].busy)
        {
            return idx;
        }
    }
    return std::nullopt;
}

bool
NbIotHarqManager::AreAllProcessesBusy() const
{
    return !AllocateFreeProcess().has_value();
}

bool
NbIotHarqManager::RecordNewTx(uint8_t processId,
                              Ptr<Packet> packet,
                              const NbIotDci& dci,
                              Time ackTimeout)
{
    NS_ASSERT(processId < m_procs.size());
    auto& proc = m_procs[processId];
    proc.ackTimeoutEvent.Cancel();

    proc.ndi = !proc.ndi;
    proc.txCount = 1;
    proc.lastDci = dci;
    proc.lastDci.harqProcessId = processId;
    proc.lastDci.ndi = proc.ndi;
    proc.lastDci.harqFeedbackDisabled = proc.feedbackDisabled;
    proc.txTime = Simulator::Now();
    proc.needsRetx = false;

    m_stats.newTxCount++;
    m_nextAllocCursor = static_cast<uint8_t>((processId + 1) % m_procs.size());

    if (proc.feedbackDisabled)
    {
        // Rel-17 NTN HARQ feedback disabled: free immediately without waiting for RTT ACK
        proc.busy = false;
        proc.txPacket = nullptr;
        m_stats.feedbackDisabledTxCount++;
    }
    else
    {
        proc.busy = true;
        proc.txPacket = packet ? packet->Copy() : nullptr;
        if (ackTimeout > Seconds(0))
        {
            proc.ackTimeoutEvent =
                Simulator::Schedule(ackTimeout, &NbIotHarqManager::OnAckTimeout, this, processId);
        }
    }

    return proc.ndi;
}

Ptr<Packet>
NbIotHarqManager::RecordRetx(uint8_t processId, const NbIotDci& dci, Time ackTimeout)
{
    NS_ASSERT(processId < m_procs.size());
    auto& proc = m_procs[processId];
    proc.ackTimeoutEvent.Cancel();

    if (!proc.busy || !proc.txPacket)
    {
        return nullptr;
    }

    proc.txCount++;
    proc.needsRetx = false;
    proc.lastDci = dci;
    proc.lastDci.harqProcessId = processId;
    proc.lastDci.ndi = proc.ndi;
    proc.txTime = Simulator::Now();

    m_stats.retxCount++;

    if (!proc.feedbackDisabled && ackTimeout > Seconds(0))
    {
        proc.ackTimeoutEvent =
            Simulator::Schedule(ackTimeout, &NbIotHarqManager::OnAckTimeout, this, processId);
    }

    return proc.txPacket->Copy();
}

void
NbIotHarqManager::HandleAck(uint8_t processId)
{
    if (processId >= m_procs.size())
    {
        return;
    }
    auto& proc = m_procs[processId];
    proc.ackTimeoutEvent.Cancel();
    if (!proc.busy)
    {
        return;
    }
    proc.busy = false;
    proc.needsRetx = false;
    proc.txPacket = nullptr;
    m_stats.ackCount++;
}

bool
NbIotHarqManager::HandleNack(uint8_t processId)
{
    if (processId >= m_procs.size())
    {
        return false;
    }
    auto& proc = m_procs[processId];
    proc.ackTimeoutEvent.Cancel();
    if (!proc.busy)
    {
        return false;
    }

    m_stats.nackCount++;
    if (proc.txCount <= m_maxRetx)
    {
        proc.needsRetx = true;
        return true;
    }

    // Exhausted max retransmissions -> drop TB and release process
    proc.busy = false;
    proc.needsRetx = false;
    proc.txPacket = nullptr;
    m_stats.droppedCount++;
    return false;
}

void
NbIotHarqManager::OnAckTimeout(uint8_t processId)
{
    NS_LOG_DEBUG("HARQ process " << static_cast<int>(processId) << " ACK timeout -> treating as NACK");
    HandleNack(processId);
}

const NbIotHarqProcess&
NbIotHarqManager::GetProcess(uint8_t processId) const
{
    NS_ASSERT(processId < m_procs.size());
    return m_procs[processId];
}

double
NbIotHarqManager::GetRxPriorSinrLinear(uint8_t processId, bool ndi)
{
    if (processId >= m_rxBuffers.size())
    {
        return 0.0;
    }
    auto& buf = m_rxBuffers[processId];
    if (!buf.hasNdi || buf.ndi != ndi)
    {
        buf.valid = false;
        buf.sinrLinear = 0.0;
        buf.hasNdi = true;
        buf.ndi = ndi;
        buf.decoded = false;
        return 0.0;
    }
    if (buf.decoded || !buf.valid)
    {
        return 0.0;
    }
    return buf.sinrLinear;
}

void
NbIotHarqManager::UpdateRxCombiningState(uint8_t processId,
                                         bool ndi,
                                         double combinedSinrLinear,
                                         bool success)
{
    if (processId >= m_rxBuffers.size())
    {
        return;
    }
    auto& buf = m_rxBuffers[processId];
    if (!buf.hasNdi || buf.ndi != ndi)
    {
        buf.hasNdi = true;
        buf.ndi = ndi;
        buf.decoded = false;
        buf.valid = false;
        buf.sinrLinear = 0.0;
    }

    if (success)
    {
        buf.decoded = true;
        buf.valid = false;
        buf.sinrLinear = 0.0;
    }
    else if (!buf.decoded)
    {
        buf.valid = true;
        buf.sinrLinear = combinedSinrLinear;
    }
}

bool
NbIotHarqManager::IsRxTbAlreadyDecoded(uint8_t processId, bool ndi) const
{
    if (processId >= m_rxDeliveryStates.size())
    {
        return false;
    }
    const auto& rx = m_rxDeliveryStates[processId];
    return rx.hasNdi && rx.ndi == ndi && rx.decoded;
}

bool
NbIotHarqManager::RecordRxMacOutcome(uint8_t processId, bool ndi, bool success)
{
    if (processId >= m_rxDeliveryStates.size())
    {
        return false;
    }
    auto& rx = m_rxDeliveryStates[processId];
    if (!rx.hasNdi || rx.ndi != ndi)
    {
        rx.hasNdi = true;
        rx.ndi = ndi;
        rx.decoded = success;
        return false;
    }
    if (rx.decoded)
    {
        return true;
    }
    if (success)
    {
        rx.decoded = true;
    }
    return false;
}

void
NbIotHarqManager::Reset()
{
    for (auto& proc : m_procs)
    {
        proc.ackTimeoutEvent.Cancel();
        proc.busy = false;
        proc.needsRetx = false;
        proc.txCount = 0;
        proc.txPacket = nullptr;
    }
    for (auto& buf : m_rxBuffers)
    {
        buf = RxSoftBuffer{};
    }
    for (auto& rx : m_rxDeliveryStates)
    {
        rx = RxDeliveryState{};
    }
}

NbIotHarqStats
NbIotHarqManager::GetStats() const
{
    return m_stats;
}

} // namespace ns3
