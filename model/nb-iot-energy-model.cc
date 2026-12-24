/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "nb-iot-energy-model.h"

#include "nb-iot-phy.h"

#include "ns3/double.h"
#include "ns3/log.h"
#include "ns3/simulator.h"
#include "ns3/trace-source-accessor.h"

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NbIotUeEnergyModel");
NS_OBJECT_ENSURE_REGISTERED(NbIotUeEnergyModel);

TypeId
NbIotUeEnergyModel::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NbIotUeEnergyModel")
            .SetParent<energy::DeviceEnergyModel>()
            .SetGroupName("NbIot")
            .AddConstructor<NbIotUeEnergyModel>()
            .AddAttribute("TxCurrentA",
                          "UE modem current draw during UL TX at 23 dBm (Amperes).",
                          DoubleValue(0.220),
                          MakeDoubleAccessor(&NbIotUeEnergyModel::m_txCurrentA),
                          MakeDoubleChecker<double>(0.0, 5.0))
            .AddAttribute("RxCurrentA",
                          "UE modem current draw during DL RX (Amperes).",
                          DoubleValue(0.046),
                          MakeDoubleAccessor(&NbIotUeEnergyModel::m_rxCurrentA),
                          MakeDoubleChecker<double>(0.0, 5.0))
            .AddAttribute("IdleCurrentA",
                          "UE modem current draw during Active-Idle / PTW (Amperes).",
                          DoubleValue(0.006),
                          MakeDoubleAccessor(&NbIotUeEnergyModel::m_idleCurrentA),
                          MakeDoubleChecker<double>(0.0, 5.0))
            .AddAttribute("SwitchingCurrentA",
                          "UE modem current draw during HD-FDD TX/RX switching (Amperes).",
                          DoubleValue(0.020),
                          MakeDoubleAccessor(&NbIotUeEnergyModel::m_switchingCurrentA),
                          MakeDoubleChecker<double>(0.0, 5.0))
            .AddAttribute("EdrxSleepCurrentA",
                          "UE modem current draw during eDRX sleep (Amperes).",
                          DoubleValue(0.000040),
                          MakeDoubleAccessor(&NbIotUeEnergyModel::m_edrxSleepCurrentA),
                          MakeDoubleChecker<double>(0.0, 1.0))
            .AddAttribute("PsmSleepCurrentA",
                          "UE modem current draw during PSM deep sleep (Amperes).",
                          DoubleValue(0.000003),
                          MakeDoubleAccessor(&NbIotUeEnergyModel::m_psmSleepCurrentA),
                          MakeDoubleChecker<double>(0.0, 1.0))
            .AddTraceSource("TotalEnergyConsumption",
                            "Total energy consumed by the NB-IoT UE device (Joules).",
                            MakeTraceSourceAccessor(&NbIotUeEnergyModel::m_totalEnergyJ),
                            "ns3::TracedValueCallback::Double");
    return tid;
}

NbIotUeEnergyModel::NbIotUeEnergyModel()
    : m_source(nullptr),
      m_currentState(NbIotPhyState::IDLE),
      m_lastUpdateTime(Seconds(0)),
      m_depleted(false),
      m_txCurrentA(0.220),
      m_rxCurrentA(0.046),
      m_idleCurrentA(0.006),
      m_switchingCurrentA(0.020),
      m_edrxSleepCurrentA(0.000040),
      m_psmSleepCurrentA(0.000003),
      m_totalEnergyJ(0.0),
      m_txEnergyJ(0.0),
      m_rxEnergyJ(0.0),
      m_idleEnergyJ(0.0),
      m_switchingEnergyJ(0.0),
      m_edrxEnergyJ(0.0),
      m_psmEnergyJ(0.0)
{
    NS_LOG_FUNCTION(this);
}

NbIotUeEnergyModel::~NbIotUeEnergyModel()
{
    NS_LOG_FUNCTION(this);
}

void
NbIotUeEnergyModel::DoDispose()
{
    NS_LOG_FUNCTION(this);
    m_source = nullptr;
    energy::DeviceEnergyModel::DoDispose();
}

void
NbIotUeEnergyModel::SetEnergySource(Ptr<energy::EnergySource> source)
{
    NS_LOG_FUNCTION(this << source);
    m_source = source;
    m_lastUpdateTime = Simulator::Now();
}

void
NbIotUeEnergyModel::AttachToPhy(Ptr<NbIotUePhy> phy)
{
    NS_LOG_FUNCTION(this << phy);
    if (!phy)
    {
        return;
    }
    m_currentState = phy->GetState();
    m_lastUpdateTime = Simulator::Now();
    phy->TraceConnectWithoutContext("PhyState",
                                    MakeCallback(&NbIotUeEnergyModel::OnPhyStateChange, this));
}

void
NbIotUeEnergyModel::OnPhyStateChange(NbIotPhyState /* oldState */, NbIotPhyState newState)
{
    ChangeState(static_cast<int>(newState));
}

double
NbIotUeEnergyModel::GetCurrentForState(NbIotPhyState state) const
{
    switch (state)
    {
    case NbIotPhyState::TX:
        return m_txCurrentA;
    case NbIotPhyState::RX:
        return m_rxCurrentA;
    case NbIotPhyState::IDLE:
        return m_idleCurrentA;
    case NbIotPhyState::SWITCHING:
        return m_switchingCurrentA;
    case NbIotPhyState::EDRX_SLEEP:
        return m_edrxSleepCurrentA;
    case NbIotPhyState::PSM_SLEEP:
        return m_psmSleepCurrentA;
    }
    return m_idleCurrentA;
}

double
NbIotUeEnergyModel::DoGetCurrentA() const
{
    return m_depleted ? 0.0 : GetCurrentForState(m_currentState);
}

void
NbIotUeEnergyModel::UpdateEnergy()
{
    const Time now = Simulator::Now();
    const double dtS = (now - m_lastUpdateTime).GetSeconds();
    if (dtS <= 0.0 || m_depleted)
    {
        m_lastUpdateTime = now;
        return;
    }

    const double voltageV = m_source ? m_source->GetSupplyVoltage() : 3.6;
    const double currentA = GetCurrentForState(m_currentState);
    const double deltaJ = dtS * currentA * voltageV;

    switch (m_currentState)
    {
    case NbIotPhyState::TX:
        m_txEnergyJ += deltaJ;
        break;
    case NbIotPhyState::RX:
        m_rxEnergyJ += deltaJ;
        break;
    case NbIotPhyState::IDLE:
        m_idleEnergyJ += deltaJ;
        break;
    case NbIotPhyState::SWITCHING:
        m_switchingEnergyJ += deltaJ;
        break;
    case NbIotPhyState::EDRX_SLEEP:
        m_edrxEnergyJ += deltaJ;
        break;
    case NbIotPhyState::PSM_SLEEP:
        m_psmEnergyJ += deltaJ;
        break;
    }

    m_totalEnergyJ = m_totalEnergyJ.Get() + deltaJ;
    m_lastUpdateTime = now;
}

void
NbIotUeEnergyModel::ChangeState(int newState)
{
    NS_LOG_FUNCTION(this << newState);
    const auto targetState = static_cast<NbIotPhyState>(newState);
    UpdateEnergy();
    if (m_source)
    {
        m_source->UpdateEnergySource();
    }
    m_currentState = targetState;
}

double
NbIotUeEnergyModel::GetTotalEnergyConsumption() const
{
    const Time now = Simulator::Now();
    const double dtS = (now - m_lastUpdateTime).GetSeconds();
    if (dtS <= 0.0 || m_depleted)
    {
        return m_totalEnergyJ.Get();
    }
    const double voltageV = m_source ? m_source->GetSupplyVoltage() : 3.6;
    return m_totalEnergyJ.Get() + dtS * GetCurrentForState(m_currentState) * voltageV;
}

void
NbIotUeEnergyModel::HandleEnergyDepletion()
{
    NS_LOG_WARN("NB-IoT UE energy source depleted at " << Simulator::Now().GetSeconds() << " s");
    UpdateEnergy();
    m_depleted = true;
}

void
NbIotUeEnergyModel::HandleEnergyRecharged()
{
    NS_LOG_INFO("NB-IoT UE energy source recharged at " << Simulator::Now().GetSeconds() << " s");
    m_depleted = false;
    m_lastUpdateTime = Simulator::Now();
}

void
NbIotUeEnergyModel::HandleEnergyChanged()
{
}

NbIotPhyState
NbIotUeEnergyModel::GetCurrentState() const
{
    return m_currentState;
}

bool
NbIotUeEnergyModel::IsEnergyDepleted() const
{
    return m_depleted;
}

double
NbIotUeEnergyModel::GetTxEnergyJ() const
{
    double extra = 0.0;
    if (!m_depleted && m_currentState == NbIotPhyState::TX)
    {
        const double dtS = (Simulator::Now() - m_lastUpdateTime).GetSeconds();
        const double voltageV = m_source ? m_source->GetSupplyVoltage() : 3.6;
        extra = std::max(0.0, dtS) * m_txCurrentA * voltageV;
    }
    return m_txEnergyJ + extra;
}

double
NbIotUeEnergyModel::GetRxEnergyJ() const
{
    double extra = 0.0;
    if (!m_depleted && m_currentState == NbIotPhyState::RX)
    {
        const double dtS = (Simulator::Now() - m_lastUpdateTime).GetSeconds();
        const double voltageV = m_source ? m_source->GetSupplyVoltage() : 3.6;
        extra = std::max(0.0, dtS) * m_rxCurrentA * voltageV;
    }
    return m_rxEnergyJ + extra;
}

double
NbIotUeEnergyModel::GetIdleEnergyJ() const
{
    double extra = 0.0;
    if (!m_depleted && m_currentState == NbIotPhyState::IDLE)
    {
        const double dtS = (Simulator::Now() - m_lastUpdateTime).GetSeconds();
        const double voltageV = m_source ? m_source->GetSupplyVoltage() : 3.6;
        extra = std::max(0.0, dtS) * m_idleCurrentA * voltageV;
    }
    return m_idleEnergyJ + extra;
}

double
NbIotUeEnergyModel::GetSwitchingEnergyJ() const
{
    double extra = 0.0;
    if (!m_depleted && m_currentState == NbIotPhyState::SWITCHING)
    {
        const double dtS = (Simulator::Now() - m_lastUpdateTime).GetSeconds();
        const double voltageV = m_source ? m_source->GetSupplyVoltage() : 3.6;
        extra = std::max(0.0, dtS) * m_switchingCurrentA * voltageV;
    }
    return m_switchingEnergyJ + extra;
}

double
NbIotUeEnergyModel::GetEdrxEnergyJ() const
{
    double extra = 0.0;
    if (!m_depleted && m_currentState == NbIotPhyState::EDRX_SLEEP)
    {
        const double dtS = (Simulator::Now() - m_lastUpdateTime).GetSeconds();
        const double voltageV = m_source ? m_source->GetSupplyVoltage() : 3.6;
        extra = std::max(0.0, dtS) * m_edrxSleepCurrentA * voltageV;
    }
    return m_edrxEnergyJ + extra;
}

double
NbIotUeEnergyModel::GetPsmEnergyJ() const
{
    double extra = 0.0;
    if (!m_depleted && m_currentState == NbIotPhyState::PSM_SLEEP)
    {
        const double dtS = (Simulator::Now() - m_lastUpdateTime).GetSeconds();
        const double voltageV = m_source ? m_source->GetSupplyVoltage() : 3.6;
        extra = std::max(0.0, dtS) * m_psmSleepCurrentA * voltageV;
    }
    return m_psmEnergyJ + extra;
}

void
NbIotUeEnergyModel::SetTxCurrentA(double currentA)
{
    m_txCurrentA = currentA;
}

void
NbIotUeEnergyModel::SetRxCurrentA(double currentA)
{
    m_rxCurrentA = currentA;
}

void
NbIotUeEnergyModel::SetIdleCurrentA(double currentA)
{
    m_idleCurrentA = currentA;
}

void
NbIotUeEnergyModel::SetEdrxSleepCurrentA(double currentA)
{
    m_edrxSleepCurrentA = currentA;
}

void
NbIotUeEnergyModel::SetPsmSleepCurrentA(double currentA)
{
    m_psmSleepCurrentA = currentA;
}

} // namespace ns3
