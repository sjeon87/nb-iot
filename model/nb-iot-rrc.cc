/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "nb-iot-rrc.h"

#include "nb-iot-phy.h"

#include "ns3/boolean.h"
#include "ns3/log.h"
#include "ns3/simulator.h"

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NbIotUeRrc");
NS_OBJECT_ENSURE_REGISTERED(NbIotUeRrc);

TypeId
NbIotUeRrc::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NbIotUeRrc")
            .SetParent<Object>()
            .SetGroupName("NbIot")
            .AddConstructor<NbIotUeRrc>()
            .AddAttribute("PsmEnabled",
                          "Enable 3GPP Power Saving Mode (T3324/T3412).",
                          BooleanValue(true),
                          MakeBooleanAccessor(&NbIotUeRrc::m_psmEnabled),
                          MakeBooleanChecker())
            .AddAttribute("EdrxEnabled",
                          "Enable 3GPP extended DRX (PTW + eDRX sleep cycle).",
                          BooleanValue(true),
                          MakeBooleanAccessor(&NbIotUeRrc::m_edrxEnabled),
                          MakeBooleanChecker())
            .AddAttribute("InactivityTimer",
                          "RRC Connected inactivity timer before releasing to RRC_IDLE.",
                          TimeValue(Seconds(10.0)),
                          MakeTimeAccessor(&NbIotUeRrc::m_inactivityTimer),
                          MakeTimeChecker())
            .AddAttribute("T3324",
                          "PSM Active Timer T3324 duration in RRC_IDLE before entering PSM.",
                          TimeValue(Seconds(4.0)),
                          MakeTimeAccessor(&NbIotUeRrc::m_t3324),
                          MakeTimeChecker())
            .AddAttribute("T3412",
                          "PSM Periodic Tracking Area Update timer T3412 duration.",
                          TimeValue(Seconds(60.0)),
                          MakeTimeAccessor(&NbIotUeRrc::m_t3412),
                          MakeTimeChecker())
            .AddAttribute("EdrxCycle",
                          "eDRX cycle duration (including PTW).",
                          TimeValue(Seconds(2.56)),
                          MakeTimeAccessor(&NbIotUeRrc::m_edrxCycle),
                          MakeTimeChecker())
            .AddAttribute("EdrxPtw",
                          "eDRX Paging Time Window duration.",
                          TimeValue(Seconds(0.64)),
                          MakeTimeAccessor(&NbIotUeRrc::m_edrxPtw),
                          MakeTimeChecker())
            .AddTraceSource("RrcState",
                            "Traced on every RRC state transition.",
                            MakeTraceSourceAccessor(&NbIotUeRrc::m_stateTrace),
                            "ns3::NbIotUeRrc::RrcStateTracedCallback")
            .AddTraceSource("SatelliteVisibility",
                            "Traced when serving NTN satellite visibility changes.",
                            MakeTraceSourceAccessor(&NbIotUeRrc::m_visibilityTrace),
                            "ns3::NbIotUeRrc::VisibilityTracedCallback");
    return tid;
}

NbIotUeRrc::NbIotUeRrc()
    : m_phy(nullptr),
      m_state(NbIotRrcState::RRC_IDLE),
      m_servingCellId(0),
      m_servingRsrpDbm(-200.0),
      m_hasServingRsrp(false),
      m_satelliteVisible(true),
      m_psmEnabled(true),
      m_edrxEnabled(true),
      m_inactivityTimer(Seconds(10.0)),
      m_t3324(Seconds(4.0)),
      m_t3412(Seconds(60.0)),
      m_edrxCycle(Seconds(2.56)),
      m_edrxPtw(Seconds(0.64))
{
    NS_LOG_FUNCTION(this);
}

NbIotUeRrc::~NbIotUeRrc()
{
    NS_LOG_FUNCTION(this);
}

void
NbIotUeRrc::DoDispose()
{
    NS_LOG_FUNCTION(this);
    CancelPowerTimers();
    m_phy = nullptr;
    m_releaseCb = MakeNullCallback<void>();
    m_reselectionCb = MakeNullCallback<void, uint16_t>();
    Object::DoDispose();
}

void
NbIotUeRrc::SetPhy(Ptr<NbIotUePhy> phy)
{
    NS_LOG_FUNCTION(this << phy);
    m_phy = phy;
    if (m_phy)
    {
        m_servingCellId = m_phy->GetCellId();
        m_servingRsrpDbm = -200.0;
        m_hasServingRsrp = false;
        m_satelliteVisible = true;
    }
}

void
NbIotUeRrc::SetServingCellId(uint16_t cellId)
{
    NS_LOG_FUNCTION(this << cellId);
    SyncServingCellFromPhy();
    if (m_servingCellId != cellId)
    {
        m_servingCellId = cellId;
        m_servingRsrpDbm = -200.0;
        m_hasServingRsrp = false;
        m_satelliteVisible = true;
    }
    if (m_phy && m_phy->GetCellId() != cellId)
    {
        m_phy->SetCellId(cellId);
    }
}

uint16_t
NbIotUeRrc::GetServingCellId() const
{
    if (m_phy)
    {
        return m_phy->GetCellId();
    }
    return m_servingCellId;
}

void
NbIotUeRrc::SyncServingCellFromPhy()
{
    if (!m_phy)
    {
        return;
    }
    const uint16_t phyCellId = m_phy->GetCellId();
    if (phyCellId != m_servingCellId)
    {
        m_servingCellId = phyCellId;
        m_servingRsrpDbm = -200.0;
        m_hasServingRsrp = false;
        m_satelliteVisible = true;
    }
}

NbIotRrcState
NbIotUeRrc::GetState() const
{
    return m_state;
}

void
NbIotUeRrc::SetState(NbIotRrcState newState)
{
    if (m_state != newState)
    {
        NbIotRrcState oldState = m_state;
        m_state = newState;
        NS_LOG_INFO("UE RRC state " << oldState << " -> " << newState);
        m_stateTrace(oldState, newState);
    }
}

void
NbIotUeRrc::CancelPowerTimers()
{
    m_inactivityEvent.Cancel();
    m_t3324Event.Cancel();
    m_t3412Event.Cancel();
    m_edrxEvent.Cancel();
}

void
NbIotUeRrc::WakeForData()
{
    NS_LOG_FUNCTION(this);
    CancelPowerTimers();
    if (m_phy)
    {
        m_phy->WakeUp();
    }
    if (m_state == NbIotRrcState::RRC_SUSPENDED)
    {
        SetState(NbIotRrcState::RRC_IDLE);
    }
}

void
NbIotUeRrc::NotifyRaStarted()
{
    NS_LOG_FUNCTION(this);
    WakeForData();
    SetState(NbIotRrcState::RRC_RA_IN_PROGRESS);
}

void
NbIotUeRrc::NotifyConnected(uint16_t /* rnti */)
{
    NS_LOG_FUNCTION(this);
    CancelPowerTimers();
    if (m_phy)
    {
        m_phy->WakeUp();
    }
    SetState(NbIotRrcState::RRC_CONNECTED);
    NotifyDataActivity();
}

void
NbIotUeRrc::NotifyRaFailed()
{
    NS_LOG_FUNCTION(this);
    ReleaseToIdle();
}

void
NbIotUeRrc::NotifyDataActivity()
{
    if (m_state != NbIotRrcState::RRC_CONNECTED)
    {
        return;
    }
    m_inactivityEvent.Cancel();
    if (m_inactivityTimer > Seconds(0))
    {
        m_inactivityEvent =
            Simulator::Schedule(m_inactivityTimer, &NbIotUeRrc::OnInactivityTimeout, this);
    }
}

void
NbIotUeRrc::OnInactivityTimeout()
{
    NS_LOG_FUNCTION(this);
    ReleaseToIdle();
}

void
NbIotUeRrc::ReleaseToIdle()
{
    NS_LOG_FUNCTION(this);
    CancelPowerTimers();
    const bool wasConnected = (m_state == NbIotRrcState::RRC_CONNECTED);
    SetState(NbIotRrcState::RRC_IDLE);

    if (wasConnected && !m_releaseCb.IsNull())
    {
        m_releaseCb();
    }

    if (m_phy)
    {
        m_phy->WakeUp();
    }

    if (m_edrxEnabled && m_edrxCycle > m_edrxPtw && m_edrxPtw > Seconds(0))
    {
        EnterEdrxPtw();
    }

    if (m_psmEnabled && m_t3324 > Seconds(0))
    {
        m_t3324Event = Simulator::Schedule(m_t3324, &NbIotUeRrc::OnT3324Expired, this);
    }
}

void
NbIotUeRrc::EnterEdrxPtw()
{
    if (m_state != NbIotRrcState::RRC_IDLE)
    {
        return;
    }
    if (m_phy)
    {
        m_phy->SetPowerSavingState(NbIotPhyState::IDLE);
    }
    m_edrxEvent = Simulator::Schedule(m_edrxPtw, &NbIotUeRrc::EnterEdrxSleep, this);
}

void
NbIotUeRrc::EnterEdrxSleep()
{
    if (m_state != NbIotRrcState::RRC_IDLE)
    {
        return;
    }
    if (m_phy)
    {
        m_phy->SetPowerSavingState(NbIotPhyState::EDRX_SLEEP);
    }
    const Time sleepDur = m_edrxCycle - m_edrxPtw;
    if (sleepDur > Seconds(0))
    {
        m_edrxEvent = Simulator::Schedule(sleepDur, &NbIotUeRrc::EnterEdrxPtw, this);
    }
}

void
NbIotUeRrc::OnT3324Expired()
{
    NS_LOG_FUNCTION(this);
    if (m_state != NbIotRrcState::RRC_IDLE)
    {
        return;
    }
    m_edrxEvent.Cancel();
    SetState(NbIotRrcState::RRC_SUSPENDED);
    if (m_phy)
    {
        m_phy->SetPowerSavingState(NbIotPhyState::PSM_SLEEP);
    }
    if (m_t3412 > Seconds(0))
    {
        m_t3412Event = Simulator::Schedule(m_t3412, &NbIotUeRrc::OnT3412Expired, this);
    }
}

void
NbIotUeRrc::OnT3412Expired()
{
    NS_LOG_FUNCTION(this);
    // Periodic TAU wakeup from PSM
    if (m_state == NbIotRrcState::RRC_SUSPENDED)
    {
        ReleaseToIdle();
    }
}

void
NbIotUeRrc::HandleBeaconUpdate(uint16_t cellId,
                               double rsrpDbm,
                               const NbIotSib31Ntn& /* sib31 */,
                               bool visible)
{
    SyncServingCellFromPhy();

    if (m_servingCellId == 0)
    {
        m_servingCellId = cellId;
        if (m_phy && cellId != 0 && m_phy->GetCellId() == 0)
        {
            m_phy->SetCellId(cellId);
        }
    }

    if (cellId == m_servingCellId)
    {
        if (visible)
        {
            m_servingRsrpDbm = rsrpDbm;
            m_hasServingRsrp = true;
        }
        else
        {
            m_servingRsrpDbm = -200.0;
            m_hasServingRsrp = false;
        }
        if (m_satelliteVisible != visible)
        {
            m_satelliteVisible = visible;
            m_visibilityTrace(cellId, visible);
        }
    }
    else if (visible &&
             (!m_satelliteVisible || (m_hasServingRsrp && rsrpDbm > m_servingRsrpDbm + 6.0)))
    {
        // Multi-satellite NTN or multi-cell reselection when serving satellite loses visibility
        // or a neighbor cell is significantly stronger (+6 dB hysteresis)
        NS_LOG_INFO("UE cell reselection from cell " << m_servingCellId << " to cell " << cellId
                                                     << " (RSRP " << rsrpDbm << " dBm)");
        m_servingCellId = cellId;
        m_servingRsrpDbm = rsrpDbm;
        m_hasServingRsrp = true;
        m_satelliteVisible = true;
        if (m_phy)
        {
            m_phy->SetCellId(cellId);
        }
        m_visibilityTrace(cellId, true);
        if (!m_reselectionCb.IsNull())
        {
            m_reselectionCb(cellId);
        }
    }
}

void
NbIotUeRrc::SetPsmEnabled(bool enable)
{
    m_psmEnabled = enable;
}

bool
NbIotUeRrc::IsPsmEnabled() const
{
    return m_psmEnabled;
}

void
NbIotUeRrc::SetEdrxEnabled(bool enable)
{
    m_edrxEnabled = enable;
}

bool
NbIotUeRrc::IsEdrxEnabled() const
{
    return m_edrxEnabled;
}

void
NbIotUeRrc::SetInactivityTimer(Time t)
{
    m_inactivityTimer = t;
}

void
NbIotUeRrc::SetT3324(Time t)
{
    m_t3324 = t;
}

void
NbIotUeRrc::SetT3412(Time t)
{
    m_t3412 = t;
}

void
NbIotUeRrc::SetEdrxCycle(Time t)
{
    m_edrxCycle = t;
}

void
NbIotUeRrc::SetEdrxPtw(Time t)
{
    m_edrxPtw = t;
}

bool
NbIotUeRrc::IsSatelliteVisible() const
{
    if (m_phy && m_phy->GetCellId() != m_servingCellId)
    {
        return true;
    }
    return m_satelliteVisible;
}

void
NbIotUeRrc::SetRrcReleaseCallback(RrcReleaseCallback cb)
{
    m_releaseCb = cb;
}

void
NbIotUeRrc::SetCellReselectionCallback(CellReselectionCallback cb)
{
    m_reselectionCb = cb;
}

} // namespace ns3
