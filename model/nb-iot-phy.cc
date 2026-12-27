/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "nb-iot-phy.h"

#include "nb-iot-spectrum-value-helper.h"

#include "ns3/boolean.h"
#include "ns3/double.h"
#include "ns3/enum.h"
#include "ns3/isotropic-antenna-model.h"
#include "ns3/log.h"
#include "ns3/simulator.h"
#include "ns3/uinteger.h"

#include <algorithm>
#include <cmath>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NbIotPhy");

namespace
{

/**
 * @brief Return true if the given NB-IoT physical channel is a downlink channel.
 *
 * @param channelType Physical channel type.
 * @return True for NPSS/NSSS, NPBCH, NPDCCH, or NPDSCH; false for UL channels.
 */
bool
IsDlChannel(NbIotChannelType channelType)
{
    return channelType == NbIotChannelType::NPSS_NSSS ||
           channelType == NbIotChannelType::NPBCH ||
           channelType == NbIotChannelType::NPDCCH ||
           channelType == NbIotChannelType::NPDSCH;
}

/**
 * @brief Remove intervals whose end time is at or before cutoff.
 *
 * @param slots Interval vector to prune in place.
 * @param cutoff Time threshold; slots with end <= cutoff are removed.
 */
void
PruneExpiredSlots(std::vector<std::pair<Time, Time>>& slots, Time cutoff)
{
    slots.erase(std::remove_if(slots.begin(),
                               slots.end(),
                               [cutoff](const std::pair<Time, Time>& s) {
                                   return s.second <= cutoff;
                               }),
                slots.end());
}

/**
 * @brief Insert a [start, end) interval into a vector sorted by start time.
 *
 * @param slots Sorted interval vector.
 * @param start Interval start time.
 * @param end Interval end time.
 */
void
InsertSortedSlot(std::vector<std::pair<Time, Time>>& slots, Time start, Time end)
{
    auto pos = std::lower_bound(slots.begin(),
                                slots.end(),
                                start,
                                [](const std::pair<Time, Time>& s, Time t) {
                                    return s.first < t;
                                });
    slots.insert(pos, {start, end});
}

} // namespace

// ========================================================================= //
// NbIotPhy
// ========================================================================= //

NS_OBJECT_ENSURE_REGISTERED(NbIotPhy);

TypeId
NbIotPhy::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NbIotPhy")
            .SetParent<SpectrumPhy>()
            .SetGroupName("NbIot")
            .AddAttribute("DlCenterFrequencyHz",
                          "Downlink carrier center frequency in Hz (default 925 MHz Band 8).",
                          DoubleValue(925.0e6),
                          MakeDoubleAccessor(&NbIotPhy::SetDlCenterFrequencyHz,
                                             &NbIotPhy::GetDlCenterFrequencyHz),
                          MakeDoubleChecker<double>(1e6, 100e9))
            .AddAttribute("UlCenterFrequencyHz",
                          "Uplink carrier center frequency in Hz (default 880 MHz Band 8).",
                          DoubleValue(880.0e6),
                          MakeDoubleAccessor(&NbIotPhy::SetUlCenterFrequencyHz,
                                             &NbIotPhy::GetUlCenterFrequencyHz),
                          MakeDoubleChecker<double>(1e6, 100e9))
            .AddAttribute("TxPowerDbm",
                          "Total transmit power in dBm.",
                          DoubleValue(23.0),
                          MakeDoubleAccessor(&NbIotPhy::SetTxPowerDbm, &NbIotPhy::GetTxPowerDbm),
                          MakeDoubleChecker<double>(-30.0, 80.0))
            .AddAttribute("NoiseFigureDb",
                          "Receiver noise figure in dB.",
                          DoubleValue(7.0),
                          MakeDoubleAccessor(&NbIotPhy::SetNoiseFigureDb,
                                             &NbIotPhy::GetNoiseFigureDb),
                          MakeDoubleChecker<double>(0.0, 30.0))
            .AddAttribute("DeploymentMode",
                          "NB-IoT deployment mode (STANDALONE, GUARD_BAND, IN_BAND).",
                          EnumValue(NbIotDeploymentMode::STANDALONE),
                          MakeEnumAccessor<NbIotDeploymentMode>(&NbIotPhy::SetDeploymentMode,
                                                                &NbIotPhy::GetDeploymentMode),
                          MakeEnumChecker(NbIotDeploymentMode::STANDALONE,
                                          "STANDALONE",
                                          NbIotDeploymentMode::GUARD_BAND,
                                          "GUARD_BAND",
                                          NbIotDeploymentMode::IN_BAND,
                                          "IN_BAND"))
            .AddTraceSource("PhyState",
                            "Traced on every PHY state transition (oldState, newState).",
                            MakeTraceSourceAccessor(&NbIotPhy::m_stateTrace),
                            "ns3::NbIotPhy::PhyStateTracedCallback")
            .AddTraceSource("RxTrace",
                            "Traced on each PHY reception outcome.",
                            MakeTraceSourceAccessor(&NbIotPhy::m_rxTrace),
                            "ns3::NbIotPhy::PhyRxTracedCallback");
    return tid;
}

NbIotPhy::NbIotPhy()
    : m_device(nullptr),
      m_mobility(nullptr),
      m_rxChannel(nullptr),
      m_txChannel(nullptr),
      m_antenna(CreateObject<IsotropicAntennaModel>()),
      m_rxSpectrumModel(nullptr),
      m_noisePsd(nullptr),
      m_rxCenterFreqHz(925.0e6),
      m_rxScs(NbIotSubcarrierSpacing::SCS_15_KHZ),
      m_errorModel(CreateObject<NbIotErrorModel>()),
      m_ntnModel(nullptr),
      m_cellId(1),
      m_dlCenterFreqHz(925.0e6),
      m_ulCenterFreqHz(880.0e6),
      m_txPowerDbm(23.0),
      m_noiseFigureDb(7.0),
      m_deploymentMode(NbIotDeploymentMode::STANDALONE),
      m_state(NbIotPhyState::IDLE),
      m_nextRxId(1)
{
    NS_LOG_FUNCTION(this);
}

NbIotPhy::~NbIotPhy()
{
    NS_LOG_FUNCTION(this);
}

void
NbIotPhy::DoDispose()
{
    NS_LOG_FUNCTION(this);
    for (auto& rx : m_activeRx)
    {
        rx.endEvent.Cancel();
    }
    m_activeRx.clear();
    m_device = nullptr;
    m_mobility = nullptr;
    m_rxChannel = nullptr;
    m_txChannel = nullptr;
    m_antenna = nullptr;
    m_rxSpectrumModel = nullptr;
    m_noisePsd = nullptr;
    m_errorModel = nullptr;
    m_ntnModel = nullptr;
    SpectrumPhy::DoDispose();
}

void
NbIotPhy::SetDevice(Ptr<NetDevice> d)
{
    m_device = d;
}

Ptr<NetDevice>
NbIotPhy::GetDevice() const
{
    return m_device;
}

void
NbIotPhy::SetMobility(Ptr<MobilityModel> m)
{
    m_mobility = m;
}

Ptr<MobilityModel>
NbIotPhy::GetMobility() const
{
    return m_mobility;
}

void
NbIotPhy::SetChannel(Ptr<SpectrumChannel> c)
{
    m_rxChannel = c;
}

Ptr<const SpectrumModel>
NbIotPhy::GetRxSpectrumModel() const
{
    return m_rxSpectrumModel;
}

Ptr<Object>
NbIotPhy::GetAntenna() const
{
    return m_antenna;
}

void
NbIotPhy::SetAntenna(Ptr<AntennaModel> antenna)
{
    m_antenna = antenna;
}

void
NbIotPhy::SetTxChannel(Ptr<SpectrumChannel> txChannel)
{
    m_txChannel = txChannel;
}

Ptr<SpectrumChannel>
NbIotPhy::GetTxChannel() const
{
    return m_txChannel;
}

Ptr<SpectrumChannel>
NbIotPhy::GetRxChannel() const
{
    return m_rxChannel;
}

void
NbIotPhy::SetErrorModel(Ptr<NbIotErrorModel> errorModel)
{
    m_errorModel = errorModel;
}

Ptr<NbIotErrorModel>
NbIotPhy::GetErrorModel() const
{
    return m_errorModel;
}

void
NbIotPhy::SetNtnModel(Ptr<NbIotNtnModel> ntnModel)
{
    m_ntnModel = ntnModel;
}

Ptr<NbIotNtnModel>
NbIotPhy::GetNtnModel() const
{
    return m_ntnModel;
}

void
NbIotPhy::SetCellId(uint16_t cellId)
{
    m_cellId = cellId;
}

uint16_t
NbIotPhy::GetCellId() const
{
    return m_cellId;
}

void
NbIotPhy::SetDlCenterFrequencyHz(double freqHz)
{
    m_dlCenterFreqHz = freqHz;
}

double
NbIotPhy::GetDlCenterFrequencyHz() const
{
    return m_dlCenterFreqHz;
}

void
NbIotPhy::SetUlCenterFrequencyHz(double freqHz)
{
    m_ulCenterFreqHz = freqHz;
}

double
NbIotPhy::GetUlCenterFrequencyHz() const
{
    return m_ulCenterFreqHz;
}

void
NbIotPhy::SetTxPowerDbm(double txPowerDbm)
{
    m_txPowerDbm = txPowerDbm;
}

double
NbIotPhy::GetTxPowerDbm() const
{
    return m_txPowerDbm;
}

void
NbIotPhy::SetNoiseFigureDb(double noiseFigureDb)
{
    m_noiseFigureDb = noiseFigureDb;
    if (m_rxSpectrumModel)
    {
        m_noisePsd = NbIotSpectrumValueHelper::CreateNoisePowerSpectralDensity(m_rxCenterFreqHz,
                                                                               m_rxScs,
                                                                               m_noiseFigureDb);
    }
}

double
NbIotPhy::GetNoiseFigureDb() const
{
    return m_noiseFigureDb;
}

void
NbIotPhy::SetDeploymentMode(NbIotDeploymentMode mode)
{
    m_deploymentMode = mode;
}

NbIotDeploymentMode
NbIotPhy::GetDeploymentMode() const
{
    return m_deploymentMode;
}

NbIotPhyState
NbIotPhy::GetState() const
{
    return m_state;
}

void
NbIotPhy::SetState(NbIotPhyState newState)
{
    if (m_state != newState)
    {
        NbIotPhyState oldState = m_state;
        m_state = newState;
        m_stateTrace(oldState, newState);
    }
}

void
NbIotPhy::UpdateRxSpectrumModel(double rxCenterFreqHz, NbIotSubcarrierSpacing rxScs)
{
    m_rxCenterFreqHz = rxCenterFreqHz;
    m_rxScs = rxScs;
    m_rxSpectrumModel = NbIotSpectrumValueHelper::GetSpectrumModel(rxCenterFreqHz, rxScs);
    m_noisePsd = NbIotSpectrumValueHelper::CreateNoisePowerSpectralDensity(rxCenterFreqHz,
                                                                           rxScs,
                                                                           m_noiseFigureDb);
}

void
NbIotPhy::MapSignalBandsToRxGrid(NbIotSubcarrierSpacing sigScs,
                                 uint8_t sigStartTone,
                                 uint8_t sigNumTones,
                                 NbIotSubcarrierSpacing rxScs,
                                 uint8_t& outStartBand,
                                 uint8_t& outNumBands)
{
    const int sigBands = NbIotSpec::GetNumSubcarriers(sigScs);
    const int rxBands = NbIotSpec::GetNumSubcarriers(rxScs);
    const int clampedStart = std::min<int>(sigStartTone, sigBands - 1);
    const int clampedNum = std::clamp<int>(sigNumTones, 1, sigBands - clampedStart);

    if (sigBands == rxBands)
    {
        outStartBand = static_cast<uint8_t>(clampedStart);
        outNumBands = static_cast<uint8_t>(clampedNum);
        return;
    }

    if (rxBands > sigBands)
    {
        const int ratio = rxBands / sigBands;
        const int rxStart = std::min<int>(clampedStart * ratio, rxBands - 1);
        const int rxNum = std::min<int>(clampedNum * ratio, rxBands - rxStart);
        outStartBand = static_cast<uint8_t>(rxStart);
        outNumBands = static_cast<uint8_t>(std::max<int>(1, rxNum));
        return;
    }

    const int ratio = sigBands / rxBands;
    const int rxStart = std::min<int>(clampedStart / ratio, rxBands - 1);
    const int rxEnd = std::min<int>((clampedStart + clampedNum + ratio - 1) / ratio, rxBands);
    outStartBand = static_cast<uint8_t>(rxStart);
    outNumBands = static_cast<uint8_t>(std::max<int>(1, rxEnd - rxStart));
}

double
NbIotPhy::ComputeRxBeamRolloffDb(const NbIotSpectrumSignalParameters& params) const
{
    if (IsDlChannel(params.channelType))
    {
        // Downlink (satellite spot beam -> UE): the directional beam antenna resides at the
        // transmitting eNB/satellite, so evaluate the transmitting cell's spot-beam roll-off
        // toward this receiving UE's mobility (3GPP TR 38.811 Sec. 6.4.1 / TR 36.763).
        if (!m_mobility)
        {
            return params.extraBeamGainDb;
        }
        if (auto txNbPhy = DynamicCast<NbIotPhy>(params.txPhy))
        {
            Ptr<NbIotNtnModel> txNtn = txNbPhy->GetNtnModel();
            if (txNtn && txNtn->IsNtnEnabled())
            {
                return txNtn->ComputeBeamRolloffDb(m_mobility);
            }
        }
        const bool isServingCell =
            (m_cellId == 0 || params.cellId == 0 || params.cellId == m_cellId);
        if (isServingCell && m_ntnModel && m_ntnModel->IsNtnEnabled())
        {
            return m_ntnModel->ComputeBeamRolloffDb(m_mobility);
        }
        return params.extraBeamGainDb;
    }

    // Uplink (UE -> satellite spot beam): the directional beam antenna resides at this
    // receiving eNB/satellite (m_ntnModel), so evaluate this eNB's spot-beam roll-off toward
    // the transmitting UE regardless of which cell/beam serves that UE
    // (3GPP TR 38.811 Sec. 6.4.1 / TR 36.763).
    Ptr<const MobilityModel> txUeMob = params.txMobility;
    if (!txUeMob && params.txPhy)
    {
        txUeMob = params.txPhy->GetMobility();
    }
    if (m_ntnModel && m_ntnModel->IsNtnEnabled() && txUeMob)
    {
        return m_ntnModel->ComputeBeamRolloffDb(txUeMob);
    }
    const bool isServingCell = (m_cellId == 0 || params.cellId == 0 || params.cellId == m_cellId);
    return isServingCell ? params.extraBeamGainDb : 0.0;
}

double
NbIotPhy::ComputeInterferenceWatts(const ActiveReception& target) const
{
    if (!target.params)
    {
        return 0.0;
    }

    double interferenceW = 0.0;
    const uint8_t tStart = target.rxStartBand;
    const uint8_t tEnd = static_cast<uint8_t>(target.rxStartBand + target.rxNumBands);
    const bool targetIsDl = IsDlChannel(target.params->channelType);
    const bool targetHasPositiveDuration = (target.endTime > target.startTime);

    for (const auto& other : m_activeRx)
    {
        if (other.rxId == target.rxId || !other.params || !other.params->psd)
        {
            continue;
        }
        // Adjacent back-to-back bursts sharing an exact boundary contribute zero overlap.
        if (targetHasPositiveDuration &&
            (other.endTime <= target.startTime || other.startTime >= target.endTime))
        {
            continue;
        }
        // Within a single NB-IoT cell's 180 kHz DL carrier, physical channels
        // (NPSS/NSSS, NPBCH, NPDCCH, NPDSCH) are orthogonally time/RE-multiplexed by
        // the serving eNB and do not produce intra-cell DL self-interference
        // (3GPP TS 36.211 Sec. 10.2). Inter-cell DL and both intra- and inter-cell UL
        // remain co-channel interferers.
        if (targetIsDl && IsDlChannel(other.params->channelType))
        {
            const bool sameCell =
                (target.params->cellId != 0 && other.params->cellId == target.params->cellId) ||
                (target.params->txPhy && other.params->txPhy == target.params->txPhy);
            if (sameCell)
            {
                continue;
            }
        }
        const uint8_t oStart = other.rxStartBand;
        const uint8_t oEnd = static_cast<uint8_t>(other.rxStartBand + other.rxNumBands);
        const uint8_t ovStart = std::max(tStart, oStart);
        const uint8_t ovEnd = std::min(tEnd, oEnd);
        if (ovStart < ovEnd)
        {
            double otherPowerW = NbIotSpectrumValueHelper::IntegratePowerWatts(other.params->psd,
                                                                               ovStart,
                                                                               ovEnd - ovStart);
            const double otherBeamRolloffDb = ComputeRxBeamRolloffDb(*other.params);
            otherPowerW *= NbIotSpec::DbToLinear(otherBeamRolloffDb);
            interferenceW += otherPowerW;
        }
    }
    return interferenceW;
}

void
NbIotPhy::IntegrateActiveInterference(Time now)
{
    for (auto& rx : m_activeRx)
    {
        if (now <= rx.lastInterfUpdateTime)
        {
            continue;
        }
        if (rx.demodulable)
        {
            const Time intervalEnd = std::min(now, rx.endTime);
            if (intervalEnd > rx.lastInterfUpdateTime)
            {
                const double dtSec = (intervalEnd - rx.lastInterfUpdateTime).GetSeconds();
                rx.interferenceEnergyJ += ComputeInterferenceWatts(rx) * dtSec;
            }
        }
        rx.lastInterfUpdateTime = now;
    }
}

void
NbIotPhy::RemoveActiveReception(uint64_t rxId)
{
    for (auto it = m_activeRx.begin(); it != m_activeRx.end(); ++it)
    {
        if (it->rxId == rxId)
        {
            IntegrateActiveInterference(Simulator::Now());
            m_activeRx.erase(it);
            return;
        }
    }
}

// ========================================================================= //
// NbIotEnbPhy
// ========================================================================= //

NS_OBJECT_ENSURE_REGISTERED(NbIotEnbPhy);

TypeId
NbIotEnbPhy::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NbIotEnbPhy")
            .SetParent<NbIotPhy>()
            .SetGroupName("NbIot")
            .AddConstructor<NbIotEnbPhy>()
            .AddAttribute("BeaconPeriod",
                          "Interval between periodic NPBCH (MIB-NB) broadcasts "
                          "(3GPP TS 36.211 Sec. 10.2.4 default 640 ms TTI; 0 disables periodic "
                          "broadcasts).",
                          TimeValue(MilliSeconds(640)),
                          MakeTimeAccessor(&NbIotEnbPhy::m_beaconPeriod),
                          MakeTimeChecker())
            .AddAttribute("NpbchRepetitions",
                          "Effective NPBCH repetition combining factor across the 640 ms TTI "
                          "(3GPP TS 36.211 Sec. 10.2.4 / TS 36.212 Sec. 6.4.1: 8 blocks x 8 "
                          "repetitions = 64 subframes).",
                          UintegerValue(64),
                          MakeUintegerAccessor(&NbIotEnbPhy::m_npbchRepetitions),
                          MakeUintegerChecker<uint16_t>(1, 2048))
            .AddAttribute("Sib31Repetitions",
                          "Repetition factor for broadcast Rel-17 NTN SIB31-NB System Information "
                          "messages carried on NPDSCH (3GPP TS 36.331 / TS 36.213 Table "
                          "16.4.1.5.2-1).",
                          UintegerValue(2),
                          MakeUintegerAccessor(&NbIotEnbPhy::m_sib31Repetitions),
                          MakeUintegerChecker<uint16_t>(1, 2048))
            .AddAttribute("NprachCaptureEnabled",
                          "If true, allow capture effect on same-preamble NPRACH collisions.",
                          BooleanValue(false),
                          MakeBooleanAccessor(&NbIotEnbPhy::m_nprachCaptureEnabled),
                          MakeBooleanChecker())
            .AddTraceSource("NprachCollision",
                            "Traced when two or more UEs collide on the same NPRACH preamble.",
                            MakeTraceSourceAccessor(&NbIotEnbPhy::m_nprachCollisionTrace),
                            "ns3::NbIotEnbPhy::NprachCollisionTracedCallback");
    return tid;
}

NbIotEnbPhy::NbIotEnbPhy()
    : m_beaconPeriod(MilliSeconds(640)),
      m_npbchRepetitions(64),
      m_sib31Repetitions(2),
      m_nprachCaptureEnabled(false),
      m_operationStarted(false),
      m_nprachCollisions(0)
{
    NS_LOG_FUNCTION(this);
    m_txPowerDbm = 43.0;
    m_noiseFigureDb = 5.0;
    // 1.25 kHz (144 tones) is the finest UL grid and divides 3.75 kHz (3x) and 15 kHz (12x)
    UpdateRxSpectrumModel(m_ulCenterFreqHz, NbIotSubcarrierSpacing::SCS_1_25_KHZ);
}

NbIotEnbPhy::~NbIotEnbPhy()
{
    NS_LOG_FUNCTION(this);
}

void
NbIotEnbPhy::DoInitialize()
{
    NS_LOG_FUNCTION(this);
    StartOperation();
    NbIotPhy::DoInitialize();
}

void
NbIotEnbPhy::DoDispose()
{
    NS_LOG_FUNCTION(this);
    m_beaconEvent.Cancel();
    for (auto& ev : m_pendingDlTxEvents)
    {
        ev.Cancel();
    }
    m_pendingDlTxEvents.clear();
    m_dlAirSlots.clear();
    m_macReservedSlots.clear();
    m_nprachRxCb = MakeNullCallback<void, uint64_t, uint32_t, NbIotCoverageLevel, double, double>();
    m_npuschF1RxCb = MakeNullCallback<void, uint16_t, uint8_t, bool, Ptr<Packet>, bool, double>();
    m_npuschF2RxCb = MakeNullCallback<void, uint16_t, uint8_t, bool, bool>();
    m_getUlHarqSinrCb = MakeNullCallback<double, uint16_t, uint8_t, bool>();
    m_updateUlHarqSinrCb = MakeNullCallback<void, uint16_t, uint8_t, bool, double, bool>();
    NbIotPhy::DoDispose();
}

Ptr<MobilityModel>
NbIotEnbPhy::GetMobility() const
{
    // In NTN mode (both Transparent and Regenerative), the RF radiating point on the service
    // link is the satellite so ThreeGppNTNPropagationLossModel computes satellite-UE geometry.
    if (m_ntnModel && m_ntnModel->IsNtnEnabled() && m_ntnModel->GetSatelliteMobility())
    {
        return m_ntnModel->GetSatelliteMobility();
    }
    return m_mobility;
}

void
NbIotEnbPhy::SetUlCenterFrequencyHz(double freqHz)
{
    NbIotPhy::SetUlCenterFrequencyHz(freqHz);
    UpdateRxSpectrumModel(m_ulCenterFreqHz, NbIotSubcarrierSpacing::SCS_1_25_KHZ);
}

void
NbIotEnbPhy::StartOperation()
{
    if (m_operationStarted)
    {
        return;
    }
    m_operationStarted = true;
    UpdateRxSpectrumModel(m_ulCenterFreqHz, NbIotSubcarrierSpacing::SCS_1_25_KHZ);
    if (m_rxChannel)
    {
        m_rxChannel->AddRx(this);
    }

    // Send initial NPBCH (and NTN SIB31-NB on NPDSCH) shortly after start so UEs measure
    // NRSRP and acquire NTN assistance info before Random Access.
    m_beaconEvent = Simulator::Schedule(MilliSeconds(1), &NbIotEnbPhy::OnBeaconTimer, this);
}

void
NbIotEnbPhy::OnBeaconTimer()
{
    NS_LOG_FUNCTION(this);
    SendBroadcastBeacon();
    ScheduleNextBeacon();
}

void
NbIotEnbPhy::ScheduleNextBeacon()
{
    m_beaconEvent.Cancel();
    if (m_beaconPeriod > Seconds(0))
    {
        m_beaconEvent = Simulator::Schedule(m_beaconPeriod, &NbIotEnbPhy::OnBeaconTimer, this);
    }
}

void
NbIotEnbPhy::SendBroadcastBeacon()
{
    NS_LOG_FUNCTION(this);
    if (!m_txChannel)
    {
        return;
    }

    // Per 3GPP TS 36.211 Sec. 10.2.4, NPBCH carries MIB-NB only (subframe #0, 1 ms burst,
    // 64-subframe combining across the 640 ms TTI). Rel-17 SIB31-NB is transmitted separately
    // as a System Information message on NPDSCH (3GPP TS 36.331).
    auto params = Create<NbIotSpectrumSignalParameters>();
    params->cellId = m_cellId;
    params->rnti = 0; // Broadcast
    params->channelType = NbIotChannelType::NPBCH;
    params->scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
    params->startTone = 0;
    params->numTones = NB_IOT_NUM_SUBCARRIERS_15KHZ;
    params->repetitions = std::max<uint16_t>(1, m_npbchRepetitions);
    params->duration = MilliSeconds(1);
    params->txPhy = this;
    params->txAntenna = m_antenna;
    params->psd = NbIotSpectrumValueHelper::CreateTxPowerSpectralDensity(
        m_dlCenterFreqHz,
        NbIotSubcarrierSpacing::SCS_15_KHZ,
        m_txPowerDbm,
        0,
        NB_IOT_NUM_SUBCARRIERS_15KHZ);

    EnqueueDlTx(params, true);

    if (m_ntnModel && m_ntnModel->IsNtnEnabled())
    {
        SendSib31();
    }
}

void
NbIotEnbPhy::SendSib31()
{
    NS_LOG_FUNCTION(this);
    if (!m_txChannel || !m_ntnModel || !m_ntnModel->IsNtnEnabled())
    {
        return;
    }

    // 3GPP TS 36.331 / TS 36.213 Table 16.4.1.5.2-1: Broadcast SIB31-NB on NPDSCH with
    // SI-RNTI (0xFFFF), robust MCS 0, I_SF = 6 (N_SF = 8 subframes, si-TB = 208 bits).
    constexpr uint8_t kSib31Mcs = 0;
    constexpr uint8_t kSib31SfIndex = 6;
    const uint16_t rep = std::max<uint16_t>(1, m_sib31Repetitions);
    const uint32_t tbsBits = NbIotSpec::GetDlTbsBits(kSib31Mcs, kSib31SfIndex);
    const double durMs = NbIotSpec::GetNpdschDurationMs(kSib31SfIndex, rep);

    NbIotDci siDci;
    siDci.format = NbIotDciFormat::DCI_N1;
    siDci.rnti = NB_IOT_SI_RNTI;
    siDci.mcs = kSib31Mcs;
    siDci.resourceIndex = kSib31SfIndex;
    siDci.numTones = NB_IOT_NUM_SUBCARRIERS_15KHZ;
    siDci.scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
    siDci.repetitions = rep;
    siDci.harqFeedbackDisabled = true;
    siDci.tbsBits = tbsBits;

    auto params = Create<NbIotSpectrumSignalParameters>();
    params->cellId = m_cellId;
    params->rnti = NB_IOT_SI_RNTI;
    params->channelType = NbIotChannelType::NPDSCH;
    params->scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
    params->startTone = 0;
    params->numTones = NB_IOT_NUM_SUBCARRIERS_15KHZ;
    params->mcs = kSib31Mcs;
    params->resourceIndex = kSib31SfIndex;
    params->repetitions = rep;
    params->tbsBits = tbsBits;
    params->dci = siDci;
    params->sib31 = m_ntnModel->GenerateSib31();
    params->duration = MilliSeconds(durMs);
    params->txPhy = this;
    params->txAntenna = m_antenna;
    params->psd = NbIotSpectrumValueHelper::CreateTxPowerSpectralDensity(
        m_dlCenterFreqHz,
        NbIotSubcarrierSpacing::SCS_15_KHZ,
        m_txPowerDbm,
        0,
        NB_IOT_NUM_SUBCARRIERS_15KHZ);

    EnqueueDlTx(params, true);
}

Ptr<NbIotSpectrumSignalParameters>
NbIotEnbPhy::CreateNpdcchSignalParams(const NbIotDci& dci, uint16_t repetitions)
{
    const uint16_t rep = std::max<uint16_t>(1, repetitions);
    auto params = Create<NbIotSpectrumSignalParameters>();
    params->cellId = m_cellId;
    params->rnti = dci.rnti;
    params->channelType = NbIotChannelType::NPDCCH;
    params->scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
    params->startTone = 0;
    params->numTones = NB_IOT_NUM_SUBCARRIERS_15KHZ;
    params->repetitions = rep;
    params->dci = dci;
    params->duration = MilliSeconds(static_cast<double>(rep) * NB_IOT_SUBFRAME_MS);
    params->txPhy = this;
    params->txAntenna = m_antenna;
    params->psd = NbIotSpectrumValueHelper::CreateTxPowerSpectralDensity(
        m_dlCenterFreqHz,
        NbIotSubcarrierSpacing::SCS_15_KHZ,
        m_txPowerDbm,
        0,
        NB_IOT_NUM_SUBCARRIERS_15KHZ);
    return params;
}

Ptr<NbIotSpectrumSignalParameters>
NbIotEnbPhy::CreateNpdschSignalParams(const NbIotDci& dci, Ptr<Packet> packet)
{
    const double durMs = NbIotSpec::GetNpdschDurationMs(dci.resourceIndex, dci.repetitions);
    auto params = Create<NbIotSpectrumSignalParameters>();
    params->cellId = m_cellId;
    params->rnti = dci.rnti;
    params->channelType = NbIotChannelType::NPDSCH;
    params->scs = NbIotSubcarrierSpacing::SCS_15_KHZ;
    params->startTone = 0;
    params->numTones = NB_IOT_NUM_SUBCARRIERS_15KHZ;
    params->mcs = dci.mcs;
    params->resourceIndex = dci.resourceIndex;
    params->repetitions = std::max<uint16_t>(1, dci.repetitions);
    params->harqProcessId = dci.harqProcessId;
    params->ndi = dci.ndi;
    params->tbsBits = dci.tbsBits;
    params->dci = dci;
    params->packet = packet ? packet->Copy() : nullptr;
    params->duration = MilliSeconds(durMs);
    params->txPhy = this;
    params->txAntenna = m_antenna;
    params->psd = NbIotSpectrumValueHelper::CreateTxPowerSpectralDensity(
        m_dlCenterFreqHz,
        NbIotSubcarrierSpacing::SCS_15_KHZ,
        m_txPowerDbm,
        0,
        NB_IOT_NUM_SUBCARRIERS_15KHZ);
    return params;
}

Time
NbIotEnbPhy::GetCurrentFeederOneWayDelay() const
{
    return (m_ntnModel && m_ntnModel->GetPayloadMode() == NbIotNtnPayloadMode::NTN_TRANSPARENT)
               ? m_ntnModel->ComputeFeederOneWayDelay()
               : Seconds(0);
}

void
NbIotEnbPhy::PruneExpiredMacReservations(Time cutoff)
{
    m_macReservedSlots.erase(
        std::remove_if(m_macReservedSlots.begin(),
                       m_macReservedSlots.end(),
                       [cutoff](const MacDlReservation& res) { return res.airEnd <= cutoff; }),
        m_macReservedSlots.end());
}

void
NbIotEnbPhy::InsertMacReservation(const MacDlReservation& reservation)
{
    auto pos = std::lower_bound(m_macReservedSlots.begin(),
                                m_macReservedSlots.end(),
                                reservation.airStart,
                                [](const MacDlReservation& r, Time t) { return r.airStart < t; });
    m_macReservedSlots.insert(pos, reservation);
}

std::optional<Time>
NbIotEnbPhy::FindLockedFeederDelay(Time macStart, Time duration) const
{
    for (const auto& res : m_macReservedSlots)
    {
        if (macStart >= res.macStart && macStart + duration <= res.macEnd)
        {
            return res.feederDelay;
        }
    }
    return std::nullopt;
}

void
NbIotEnbPhy::ScheduleDlDispatch(Ptr<NbIotSpectrumSignalParameters> params,
                                Time airStart,
                                Time now,
                                bool deferZeroDelay)
{
    m_pendingDlTxEvents.erase(std::remove_if(m_pendingDlTxEvents.begin(),
                                             m_pendingDlTxEvents.end(),
                                             [](const EventId& ev) { return !ev.IsPending(); }),
                              m_pendingDlTxEvents.end());

    const Time delay = std::max(Seconds(0), airStart - now);
    if (delay > Seconds(0) || deferZeroDelay)
    {
        m_pendingDlTxEvents.push_back(
            Simulator::Schedule(delay, &NbIotEnbPhy::DispatchDlTx, this, params));
    }
    else
    {
        DispatchDlTx(params);
    }
}

void
NbIotEnbPhy::SendNpdcch(const NbIotDci& dci, uint16_t repetitions)
{
    NS_LOG_FUNCTION(this << dci.rnti << repetitions);
    if (!m_txChannel)
    {
        return;
    }

    EnqueueDlTx(CreateNpdcchSignalParams(dci, repetitions), false);
}

void
NbIotEnbPhy::SendNpdsch(const NbIotDci& dci, Ptr<Packet> packet)
{
    NS_LOG_FUNCTION(this << dci.rnti << dci.mcs << dci.repetitions);
    if (!m_txChannel)
    {
        return;
    }

    EnqueueDlTx(CreateNpdschSignalParams(dci, packet), false);
}

void
NbIotEnbPhy::ScheduleNpdcch(Time txStart, const NbIotDci& dci, uint16_t repetitions)
{
    NS_LOG_FUNCTION(this << txStart << dci.rnti << repetitions);
    if (!m_txChannel)
    {
        return;
    }

    const Time now = Simulator::Now();
    PruneExpiredSlots(m_dlAirSlots, now);
    PruneExpiredMacReservations(now);

    auto pdcchParams = CreateNpdcchSignalParams(dci, repetitions);
    const Time clampedStart = std::max(txStart, now);
    const Time feederDelay = GetCurrentFeederOneWayDelay();
    const Time earliestAir = clampedStart + feederDelay;

    const Time airStart = FindFreeAirSlot(earliestAir, pdcchParams->duration, true);
    InsertSortedSlot(m_dlAirSlots, airStart, airStart + pdcchParams->duration);

    ScheduleDlDispatch(pdcchParams, airStart, now, true);
}

void
NbIotEnbPhy::ScheduleDlPair(Time txStart,
                            const NbIotDci& dci,
                            uint16_t pdcchRepetitions,
                            Ptr<Packet> pdschPacket)
{
    NS_LOG_FUNCTION(this << txStart << dci.rnti << pdcchRepetitions << dci.mcs << dci.repetitions);
    if (!m_txChannel)
    {
        return;
    }

    const Time now = Simulator::Now();
    PruneExpiredSlots(m_dlAirSlots, now);
    PruneExpiredMacReservations(now);

    auto pdcchParams = CreateNpdcchSignalParams(dci, pdcchRepetitions);
    auto pdschParams = CreateNpdschSignalParams(dci, pdschPacket);

    const Time k0 = MilliSeconds(std::max<uint32_t>(4, dci.schedulingDelayMs));
    const Time totalDur = pdcchParams->duration + k0 + pdschParams->duration;
    const Time clampedStart = std::max(txStart, now);
    const Time feederDelay = GetCurrentFeederOneWayDelay();
    const Time earliestAir = clampedStart + feederDelay;

    // Atomically book NPDCCH and NPDSCH air slots under a single feeder-delay epoch so
    // Transparent NTN feeder-link drift and intervening broadcasts never split the pair past
    // the k0 timing window (3GPP TS 36.213 Sec. 16.4.1 / TR 36.763 Sec. 6.2.1).
    const Time pairAirStart = FindFreeAirSlot(earliestAir, totalDur, true);
    const Time pdcchAirEnd = pairAirStart + pdcchParams->duration;
    const Time pdschAirStart = pdcchAirEnd + k0;
    const Time pdschAirEnd = pdschAirStart + pdschParams->duration;

    InsertSortedSlot(m_dlAirSlots, pairAirStart, pdcchAirEnd);
    InsertSortedSlot(m_dlAirSlots, pdschAirStart, pdschAirEnd);

    const Time macStart =
        (pairAirStart >= feederDelay) ? (pairAirStart - feederDelay) : clampedStart;
    InsertMacReservation({macStart, macStart + totalDur, pairAirStart, pdschAirEnd, feederDelay});

    ScheduleDlDispatch(pdcchParams, pairAirStart, now, true);
    ScheduleDlDispatch(pdschParams, pdschAirStart, now, true);
}

Time
NbIotEnbPhy::FindFreeAirSlot(Time earliestStart,
                             Time duration,
                             bool respectMacReservations) const
{
    Time candidate = earliestStart;
    bool moved = true;
    while (moved)
    {
        moved = false;
        for (const auto& slot : m_dlAirSlots)
        {
            if (slot.second <= candidate)
            {
                continue;
            }
            if (slot.first < candidate + duration)
            {
                candidate = slot.second;
                moved = true;
            }
            else
            {
                break;
            }
        }
        if (respectMacReservations)
        {
            for (const auto& res : m_macReservedSlots)
            {
                if (res.airEnd <= candidate)
                {
                    continue;
                }
                if (res.airStart < candidate + duration)
                {
                    candidate = res.airEnd;
                    moved = true;
                }
                else
                {
                    break;
                }
            }
        }
    }
    return candidate;
}

Time
NbIotEnbPhy::FindNextFreeDlTime(Time earliestStart, Time duration) const
{
    const Time now = Simulator::Now();
    const Time clampedStart = std::max(earliestStart, now);
    const Time feederDelay = GetCurrentFeederOneWayDelay();

    const Time airCandidate = clampedStart + feederDelay;
    const Time freeAir = FindFreeAirSlot(airCandidate, duration, true);
    if (freeAir <= feederDelay)
    {
        return clampedStart;
    }
    return std::max(clampedStart, freeAir - feederDelay);
}

void
NbIotEnbPhy::ReserveMacDlWindow(Time startTime, Time endTime)
{
    if (endTime <= startTime)
    {
        return;
    }
    const Time now = Simulator::Now();
    const Time feederDelay = GetCurrentFeederOneWayDelay();
    PruneExpiredMacReservations(now);
    InsertMacReservation(
        {startTime, endTime, startTime + feederDelay, endTime + feederDelay, feederDelay});
}

void
NbIotEnbPhy::EnqueueDlTx(Ptr<NbIotSpectrumSignalParameters> params, bool respectMacReservations)
{
    NS_LOG_FUNCTION(this << params->channelType << params->rnti);
    if (!m_txChannel || !params)
    {
        return;
    }

    const Time now = Simulator::Now();
    PruneExpiredSlots(m_dlAirSlots, now);
    PruneExpiredMacReservations(now);

    Time feederDelay = GetCurrentFeederOneWayDelay();
    if (!respectMacReservations && m_ntnModel &&
        m_ntnModel->GetPayloadMode() == NbIotNtnPayloadMode::NTN_TRANSPARENT)
    {
        if (const auto lockedFeeder = FindLockedFeederDelay(now, params->duration);
            lockedFeeder.has_value())
        {
            feederDelay = lockedFeeder.value();
        }
    }

    const Time earliestAir = now + feederDelay;
    const Time txStart = FindFreeAirSlot(earliestAir, params->duration, respectMacReservations);
    InsertSortedSlot(m_dlAirSlots, txStart, txStart + params->duration);

    ScheduleDlDispatch(params, txStart, now, false);
}

void
NbIotEnbPhy::DispatchDlTx(Ptr<NbIotSpectrumSignalParameters> params)
{
    NS_LOG_FUNCTION(this << params->channelType << params->rnti);
    if (!m_txChannel)
    {
        return;
    }
    SetState(NbIotPhyState::TX);
    m_txChannel->StartTx(params);
}

void
NbIotEnbPhy::StartRx(Ptr<SpectrumSignalParameters> params)
{
    NS_LOG_FUNCTION(this);
    auto nbParams = DynamicCast<NbIotSpectrumSignalParameters>(params);
    if (!nbParams)
    {
        return;
    }

    // Only process UL channels at eNB
    if (nbParams->channelType != NbIotChannelType::NPRACH &&
        nbParams->channelType != NbIotChannelType::NPUSCH_F1 &&
        nbParams->channelType != NbIotChannelType::NPUSCH_F2)
    {
        return;
    }

    const Time now = Simulator::Now();
    IntegrateActiveInterference(now);

    const bool isServingCell =
        (m_cellId == 0 || nbParams->cellId == 0 || nbParams->cellId == m_cellId);

    ActiveReception rx;
    rx.rxId = m_nextRxId++;
    rx.params = nbParams;
    rx.startTime = now;
    rx.endTime = now + nbParams->duration;
    rx.lastInterfUpdateTime = now;
    MapSignalBandsToRxGrid(nbParams->scs,
                           nbParams->startTone,
                           nbParams->numTones,
                           m_rxScs,
                           rx.rxStartBand,
                           rx.rxNumBands);

    // Detect intra-cell NPRACH preamble collision only between overlapping serving-cell
    // NPRACH bursts on the same SCS and subcarrier; neighbor-cell UL bursts remain
    // co-channel RF interferers without triggering serving-cell collision drops
    // (3GPP TS 36.211 Sec. 10.1.6 / TR 36.763).
    if (isServingCell && nbParams->channelType == NbIotChannelType::NPRACH)
    {
        for (auto& existing : m_activeRx)
        {
            if (!existing.params)
            {
                continue;
            }
            const bool existingServing = (m_cellId == 0 || existing.params->cellId == 0 ||
                                          existing.params->cellId == m_cellId);
            if (existingServing && existing.params->channelType == NbIotChannelType::NPRACH &&
                existing.endTime > rx.startTime && existing.params->scs == nbParams->scs &&
                existing.params->startTone == nbParams->startTone)
            {
                existing.collided = true;
                rx.collided = true;
                NS_LOG_INFO("NPRACH preamble collision on cell "
                            << m_cellId << " preamble " << nbParams->preambleId);
            }
        }
    }

    rx.endEvent = Simulator::Schedule(nbParams->duration, &NbIotEnbPhy::EndRx, this, rx.rxId);
    m_activeRx.push_back(rx);
}

void
NbIotEnbPhy::EndRx(uint64_t rxId)
{
    NS_LOG_FUNCTION(this << rxId);
    auto it = std::find_if(m_activeRx.begin(), m_activeRx.end(), [rxId](const ActiveReception& r) {
        return r.rxId == rxId;
    });
    if (it == m_activeRx.end())
    {
        return;
    }

    IntegrateActiveInterference(Simulator::Now());

    ActiveReception rx = *it;
    const double durationSec = (rx.endTime - rx.startTime).GetSeconds();
    const double interfW = (durationSec > 0.0) ? (rx.interferenceEnergyJ / durationSec)
                                               : ComputeInterferenceWatts(rx);
    m_activeRx.erase(it);

    auto p = rx.params;
    if (!p || !p->psd)
    {
        return;
    }

    // Neighbor-cell UL bursts are tracked in m_activeRx strictly for co-channel interference;
    // do not decode, trace, update UL HARQ, or deliver them to this serving cell's MAC.
    if (m_cellId != 0 && p->cellId != 0 && p->cellId != m_cellId)
    {
        return;
    }

    // Check NTN visibility (both service link and Transparent feeder link)
    if (m_ntnModel && m_ntnModel->IsNtnEnabled() && p->txMobility)
    {
        auto metrics = m_ntnModel->ComputeLinkMetrics(p->txMobility, nullptr, true, m_ulCenterFreqHz);
        if (!metrics.visible)
        {
            NS_LOG_INFO("eNB dropping UL burst: satellite out of visibility (serviceEl="
                        << metrics.serviceElevationDeg << " deg, feederEl="
                        << metrics.feederElevationDeg << " deg)");
            m_rxTrace(m_cellId, p->rnti, p->channelType, -100.0, 1.0, false);
            return;
        }
    }
    const double beamRolloffDb = ComputeRxBeamRolloffDb(*p);

    // Handle NPRACH collision
    if (p->channelType == NbIotChannelType::NPRACH && rx.collided && !m_nprachCaptureEnabled)
    {
        m_nprachCollisions++;
        m_nprachCollisionTrace(m_cellId, p->preambleId);
        m_rxTrace(m_cellId, p->rnti, p->channelType, -100.0, 1.0, false);
        return;
    }

    double signalW =
        NbIotSpectrumValueHelper::IntegratePowerWatts(p->psd, rx.rxStartBand, rx.rxNumBands);
    signalW *= NbIotSpec::DbToLinear(beamRolloffDb);
    const double noiseW =
        NbIotSpectrumValueHelper::IntegratePowerWatts(m_noisePsd, rx.rxStartBand, rx.rxNumBands);
    const double singleRepSinrLin = signalW / std::max(noiseW + interfW, 1e-30);

    // Only scheduled feedback-enabled UL-SCH data/granted-BSR bursts participate in UL data HARQ
    // Chase combining; Msg3 is scheduled by RAR outside data UL HARQ processes (3GPP TS 36.321
    // Sec. 5.1.4/5.4.2), and Rel-17 NTN feedback-disabled UL grants always carry new TBs without
    // retransmissions (3GPP TS 36.321 Sec. 5.4.2.2 / TR 36.763 Sec. 6.2.2).
    const bool isUlDataHarq = (p->channelType == NbIotChannelType::NPUSCH_F1) && !p->dci.isMsg3 &&
                              !p->dci.harqFeedbackDisabled && (p->rnti != 0);

    double priorSinrLin = 0.0;
    if (isUlDataHarq && !m_getUlHarqSinrCb.IsNull())
    {
        priorSinrLin = m_getUlHarqSinrCb(p->rnti, p->harqProcessId, p->ndi);
    }

    double combinedSinrLin = 0.0;
    const double bler = m_errorModel->ComputeErrorProbability(p->channelType,
                                                              singleRepSinrLin,
                                                              p->mcs,
                                                              p->repetitions,
                                                              p->scs,
                                                              p->residualCfoHz,
                                                              p->residualTimingErrorUs,
                                                              p->nprachFormat,
                                                              priorSinrLin,
                                                              &combinedSinrLin);
    const bool success = m_errorModel->IsDecodingSuccessful(bler);
    const double combinedSinrDb = NbIotSpec::LinearToDb(combinedSinrLin);

    if (isUlDataHarq && !m_updateUlHarqSinrCb.IsNull())
    {
        m_updateUlHarqSinrCb(p->rnti, p->harqProcessId, p->ndi, combinedSinrLin, success);
    }

    m_rxTrace(m_cellId, p->rnti, p->channelType, combinedSinrDb, bler, success);

    // Apply feeder link delay in Transparent mode before delivering to ground eNB MAC
    const Time feederDelay = GetCurrentFeederOneWayDelay();

    if (p->channelType == NbIotChannelType::NPRACH)
    {
        if (success && !m_nprachRxCb.IsNull())
        {
            if (feederDelay > Seconds(0))
            {
                Simulator::Schedule(feederDelay,
                                    &NbIotEnbPhy::DeliverNprachToMac,
                                    this,
                                    p->senderImsi,
                                    p->preambleId,
                                    p->ceLevel,
                                    combinedSinrDb,
                                    p->residualTimingErrorUs);
            }
            else
            {
                DeliverNprachToMac(p->senderImsi,
                                   p->preambleId,
                                   p->ceLevel,
                                   combinedSinrDb,
                                   p->residualTimingErrorUs);
            }
        }
    }
    else if (p->channelType == NbIotChannelType::NPUSCH_F1)
    {
        // A failed Msg3 is not part of a data UL HARQ process and must not be delivered as a
        // data HARQ NACK; the UE recovers via its Contention Resolution timer.
        if (!m_npuschF1RxCb.IsNull() && (!p->dci.isMsg3 || success))
        {
            Ptr<Packet> pkt = (success && p->packet) ? p->packet->Copy() : nullptr;
            if (feederDelay > Seconds(0))
            {
                Simulator::Schedule(feederDelay,
                                    &NbIotEnbPhy::DeliverNpuschF1ToMac,
                                    this,
                                    p->rnti,
                                    p->harqProcessId,
                                    p->ndi,
                                    pkt,
                                    success,
                                    combinedSinrDb);
            }
            else
            {
                DeliverNpuschF1ToMac(p->rnti, p->harqProcessId, p->ndi, pkt, success, combinedSinrDb);
            }
        }
    }
    else if (p->channelType == NbIotChannelType::NPUSCH_F2)
    {
        if (!m_npuschF2RxCb.IsNull())
        {
            if (feederDelay > Seconds(0))
            {
                Simulator::Schedule(feederDelay,
                                    &NbIotEnbPhy::DeliverNpuschF2ToMac,
                                    this,
                                    p->rnti,
                                    p->harqProcessId,
                                    p->harqAck,
                                    success);
            }
            else
            {
                DeliverNpuschF2ToMac(p->rnti, p->harqProcessId, p->harqAck, success);
            }
        }
    }
}

void
NbIotEnbPhy::DeliverNprachToMac(uint64_t imsi,
                                uint32_t preambleId,
                                NbIotCoverageLevel ceLevel,
                                double sinrDb,
                                double timingErrUs)
{
    if (!m_nprachRxCb.IsNull())
    {
        m_nprachRxCb(imsi, preambleId, ceLevel, sinrDb, timingErrUs);
    }
}

void
NbIotEnbPhy::DeliverNpuschF1ToMac(uint16_t rnti,
                                  uint8_t harqId,
                                  bool ndi,
                                  Ptr<Packet> packet,
                                  bool success,
                                  double sinrDb)
{
    if (!m_npuschF1RxCb.IsNull())
    {
        m_npuschF1RxCb(rnti, harqId, ndi, packet, success, sinrDb);
    }
}

void
NbIotEnbPhy::DeliverNpuschF2ToMac(uint16_t rnti, uint8_t harqId, bool ack, bool success)
{
    if (!m_npuschF2RxCb.IsNull())
    {
        m_npuschF2RxCb(rnti, harqId, ack, success);
    }
}

void
NbIotEnbPhy::SetNprachRxCallback(NprachRxCallback cb)
{
    m_nprachRxCb = cb;
}

void
NbIotEnbPhy::SetNpuschF1RxCallback(NpuschF1RxCallback cb)
{
    m_npuschF1RxCb = cb;
}

void
NbIotEnbPhy::SetNpuschF2RxCallback(NpuschF2RxCallback cb)
{
    m_npuschF2RxCb = cb;
}

void
NbIotEnbPhy::SetGetUlHarqPriorSinrCallback(GetUlHarqPriorSinrCallback cb)
{
    m_getUlHarqSinrCb = cb;
}

void
NbIotEnbPhy::SetUpdateUlHarqSinrCallback(UpdateUlHarqSinrCallback cb)
{
    m_updateUlHarqSinrCb = cb;
}

uint64_t
NbIotEnbPhy::GetNprachCollisionCount() const
{
    return m_nprachCollisions;
}

// ========================================================================= //
// NbIotUePhy
// ========================================================================= //

NS_OBJECT_ENSURE_REGISTERED(NbIotUePhy);

TypeId
NbIotUePhy::GetTypeId()
{
    static TypeId tid = TypeId("ns3::NbIotUePhy")
                            .SetParent<NbIotPhy>()
                            .SetGroupName("NbIot")
                            .AddConstructor<NbIotUePhy>();
    return tid;
}

NbIotUePhy::NbIotUePhy()
    : m_imsi(0),
      m_rnti(0),
      m_raRnti(0),
      m_lastRsrpDbm(-100.0),
      m_lastSinrDb(0.0),
      m_ntnVisible(true),
      m_operationStarted(false),
      m_txEndTime(Seconds(0))
{
    NS_LOG_FUNCTION(this);
    m_txPowerDbm = 23.0; // NB-IoT Power Class 3 (23 dBm)
    m_noiseFigureDb = 7.0;
    UpdateRxSpectrumModel(m_dlCenterFreqHz, NbIotSubcarrierSpacing::SCS_15_KHZ);
}

NbIotUePhy::~NbIotUePhy()
{
    NS_LOG_FUNCTION(this);
}

void
NbIotUePhy::SetCellId(uint16_t cellId)
{
    if (cellId != m_cellId)
    {
        if (m_cellId != 0)
        {
            m_pendingDlDcis.clear();
        }
        else if (cellId != 0)
        {
            m_pendingDlDcis.erase(std::remove_if(m_pendingDlDcis.begin(),
                                                 m_pendingDlDcis.end(),
                                                 [cellId](const PendingDlDci& entry) {
                                                     return entry.cellId != 0 &&
                                                            entry.cellId != cellId;
                                                 }),
                                  m_pendingDlDcis.end());
        }
    }
    NbIotPhy::SetCellId(cellId);
}

void
NbIotUePhy::SetDlCenterFrequencyHz(double freqHz)
{
    NbIotPhy::SetDlCenterFrequencyHz(freqHz);
    UpdateRxSpectrumModel(m_dlCenterFreqHz, NbIotSubcarrierSpacing::SCS_15_KHZ);
}

void
NbIotUePhy::StartOperation()
{
    if (m_operationStarted)
    {
        return;
    }
    m_operationStarted = true;
    UpdateRxSpectrumModel(m_dlCenterFreqHz, NbIotSubcarrierSpacing::SCS_15_KHZ);
    if (m_rxChannel)
    {
        m_rxChannel->AddRx(this);
    }
}

void
NbIotUePhy::DoInitialize()
{
    NS_LOG_FUNCTION(this);
    StartOperation();
    NbIotPhy::DoInitialize();
}

void
NbIotUePhy::DoDispose()
{
    NS_LOG_FUNCTION(this);
    m_endTxEvent.Cancel();
    m_endSwitchEvent.Cancel();
    m_pendingDlDcis.clear();
    m_beaconRxCb = MakeNullCallback<void, uint16_t, double, NbIotSib31Ntn, bool>();
    m_dciRxCb = MakeNullCallback<void, NbIotDci>();
    m_npdschRxCb = MakeNullCallback<void, uint8_t, bool, Ptr<Packet>, bool, double>();
    m_getDlHarqSinrCb = MakeNullCallback<double, uint8_t, bool>();
    m_updateDlHarqSinrCb = MakeNullCallback<void, uint8_t, bool, double, bool>();
    NbIotPhy::DoDispose();
}

void
NbIotUePhy::SetImsi(uint64_t imsi)
{
    m_imsi = imsi;
}

uint64_t
NbIotUePhy::GetImsi() const
{
    return m_imsi;
}

void
NbIotUePhy::SetRnti(uint16_t rnti)
{
    if (m_rnti != 0 && rnti != m_rnti)
    {
        const uint16_t oldRnti = m_rnti;
        m_pendingDlDcis.erase(std::remove_if(m_pendingDlDcis.begin(),
                                             m_pendingDlDcis.end(),
                                             [oldRnti](const PendingDlDci& entry) {
                                                 return entry.dci.rnti == oldRnti;
                                             }),
                              m_pendingDlDcis.end());
    }
    m_rnti = rnti;
}

uint16_t
NbIotUePhy::GetRnti() const
{
    return m_rnti;
}

void
NbIotUePhy::SetRaRnti(uint16_t raRnti)
{
    if (raRnti == 0 && m_raRnti != 0)
    {
        m_pendingDlDcis.erase(std::remove_if(m_pendingDlDcis.begin(),
                                             m_pendingDlDcis.end(),
                                             [](const PendingDlDci& entry) {
                                                 return entry.dci.isRar;
                                             }),
                              m_pendingDlDcis.end());
    }
    m_raRnti = raRnti;
}

uint16_t
NbIotUePhy::GetRaRnti() const
{
    return m_raRnti;
}

void
NbIotUePhy::PruneExpiredPendingDlDcis(Time now)
{
    m_pendingDlDcis.erase(std::remove_if(m_pendingDlDcis.begin(),
                                         m_pendingDlDcis.end(),
                                         [now](const PendingDlDci& entry) {
                                             return entry.expiresAt < now;
                                         }),
                          m_pendingDlDcis.end());
}

void
NbIotUePhy::RecordPendingDlDci(uint16_t cellId, const NbIotDci& dci, Time dciEndTime)
{
    if (dci.format != NbIotDciFormat::DCI_N1 && dci.format != NbIotDciFormat::DCI_N2)
    {
        return;
    }

    PruneExpiredPendingDlDcis(dciEndTime);

    // Replace any unconsumed entry with the same scheduling identity while preserving
    // distinct concurrent DCIs (e.g., unicast DCI_N1 alongside broadcast Paging DCI_N2).
    m_pendingDlDcis.erase(
        std::remove_if(m_pendingDlDcis.begin(),
                       m_pendingDlDcis.end(),
                       [cellId, &dci](const PendingDlDci& existing) {
                           if (existing.cellId != cellId || existing.dci.format != dci.format ||
                               existing.dci.isRar != dci.isRar ||
                               existing.dci.isMsg4 != dci.isMsg4 ||
                               existing.dci.rnti != dci.rnti)
                           {
                               return false;
                           }
                           if (dci.format == NbIotDciFormat::DCI_N1 && !dci.isRar && !dci.isMsg4)
                           {
                               return existing.dci.harqProcessId == dci.harqProcessId;
                           }
                           if (dci.isRar)
                           {
                               return existing.dci.preambleId == dci.preambleId;
                           }
                           return true;
                       }),
        m_pendingDlDcis.end());

    // 3GPP TS 36.213 Sec. 16.4.1: NPDSCH starts at least k0 >= 4 subframes after NPDCCH end.
    // Allow 500 us lower tolerance for sub-ms LEO NTN slant-range shrinkage across k0.
    const uint32_t k0Ms = std::max<uint32_t>(4, dci.schedulingDelayMs);
    PendingDlDci entry;
    entry.cellId = cellId;
    entry.dci = dci;
    entry.earliestStart = dciEndTime + MilliSeconds(k0Ms) - MicroSeconds(500);
    entry.expiresAt = dciEndTime + MilliSeconds(k0Ms) + MilliSeconds(20);
    m_pendingDlDcis.push_back(entry);
}

bool
NbIotUePhy::MatchesPendingDlDci(const PendingDlDci& entry,
                                const NbIotSpectrumSignalParameters& params,
                                Time rxStartTime)
{
    if (rxStartTime < entry.earliestStart || rxStartTime > entry.expiresAt)
    {
        return false;
    }
    if (entry.cellId != 0 && params.cellId != 0 && entry.cellId != params.cellId)
    {
        return false;
    }

    const NbIotDci& dci = entry.dci;
    if (dci.format != params.dci.format || dci.isRar != params.dci.isRar ||
        dci.isMsg4 != params.dci.isMsg4)
    {
        return false;
    }
    if (dci.rnti != params.rnti)
    {
        return false;
    }
    if (dci.mcs != params.mcs || dci.resourceIndex != params.resourceIndex ||
        std::max<uint16_t>(1, dci.repetitions) != std::max<uint16_t>(1, params.repetitions))
    {
        return false;
    }
    if (dci.format == NbIotDciFormat::DCI_N1 && !dci.isRar && !dci.isMsg4)
    {
        if (dci.harqProcessId != params.harqProcessId || dci.ndi != params.ndi)
        {
            return false;
        }
    }
    if (dci.isRar && dci.preambleId != params.dci.preambleId)
    {
        return false;
    }
    return true;
}

bool
NbIotUePhy::ConsumeMatchingPendingDlDci(const NbIotSpectrumSignalParameters& params,
                                        Time rxStartTime)
{
    PruneExpiredPendingDlDcis(rxStartTime);
    for (auto it = m_pendingDlDcis.begin(); it != m_pendingDlDcis.end(); ++it)
    {
        if (MatchesPendingDlDci(*it, params, rxStartTime))
        {
            m_pendingDlDcis.erase(it);
            return true;
        }
    }
    return false;
}

void
NbIotUePhy::AbortActiveDlReceptions()
{
    for (auto& rx : m_activeRx)
    {
        rx.demodulable = false;
        rx.dlDciAuthorized = false;
    }
}

bool
NbIotUePhy::HasActiveUeReception() const
{
    for (const auto& rx : m_activeRx)
    {
        if (rx.demodulable)
        {
            return true;
        }
    }
    return false;
}

void
NbIotUePhy::SetPowerSavingState(NbIotPhyState sleepState)
{
    if (m_state == NbIotPhyState::TX || m_state == NbIotPhyState::SWITCHING)
    {
        return;
    }
    // Entering eDRX or PSM sleep aborts active UE DL demodulation and clears pending DL
    // assignments (3GPP TR 36.824 Sec. 6), while preserving RF air-time occupancy in m_activeRx
    // so ongoing co-channel interferers remain accounted for after wakeup.
    if (sleepState == NbIotPhyState::EDRX_SLEEP || sleepState == NbIotPhyState::PSM_SLEEP)
    {
        AbortActiveDlReceptions();
        m_pendingDlDcis.clear();
        SetState(sleepState);
        return;
    }
    if (sleepState == NbIotPhyState::IDLE)
    {
        WakeUp();
        return;
    }
    SetState(sleepState);
}

void
NbIotUePhy::WakeUp()
{
    if (m_state == NbIotPhyState::EDRX_SLEEP || m_state == NbIotPhyState::PSM_SLEEP)
    {
        SetState(NbIotPhyState::IDLE);
    }
}

bool
NbIotUePhy::IsTxBusy() const
{
    return (m_state == NbIotPhyState::TX || m_state == NbIotPhyState::SWITCHING);
}

Time
NbIotUePhy::GetEarliestUlTxTime() const
{
    Time now = Simulator::Now();
    return std::max(now, m_txEndTime);
}

bool
NbIotUePhy::TransmitUlBurst(Ptr<NbIotSpectrumSignalParameters> params, Time duration)
{
    if (!m_txChannel)
    {
        return false;
    }

    WakeUp();

    if (m_state == NbIotPhyState::TX)
    {
        NS_LOG_WARN("UE IMSI " << m_imsi << " blocked UL TX because PHY is already in TX");
        return false;
    }

    // Evaluate Rel-17 NTN open-loop TA, Doppler pre-compensation, and satellite visibility
    if (m_ntnModel && m_ntnModel->IsNtnEnabled() && m_mobility)
    {
        m_lastNtnMetrics = m_ntnModel->ComputeLinkMetrics(m_mobility,
                                                          m_cachedSib31.valid ? &m_cachedSib31
                                                                              : nullptr,
                                                          true,
                                                          m_ulCenterFreqHz);
        m_ntnVisible = m_lastNtnMetrics.visible;
        if (!m_ntnVisible)
        {
            NS_LOG_INFO("UE IMSI " << m_imsi
                                   << " aborted UL TX: satellite below min elevation ("
                                   << m_lastNtnMetrics.serviceElevationDeg << " deg)");
            return false;
        }
        params->txDopplerPreCompHz = m_lastNtnMetrics.preCompensatedDopplerHz;
        params->txAppliedTaMs = m_lastNtnMetrics.estimatedTaMs;
        params->residualCfoHz = m_lastNtnMetrics.residualCfoHz;
        params->residualTimingErrorUs = m_lastNtnMetrics.residualTimingErrorUs;
        params->extraBeamGainDb = m_ntnModel->ComputeBeamRolloffDb(m_mobility);
    }

    // HD-FDD Type B: starting TX aborts active UE DL demodulation while preserving RF
    // air-time occupancy in m_activeRx for co-channel interference tracking.
    AbortActiveDlReceptions();

    params->cellId = m_cellId;
    params->senderImsi = m_imsi;
    params->duration = duration;
    params->txPhy = this;
    params->txAntenna = m_antenna;
    params->psd = NbIotSpectrumValueHelper::CreateTxPowerSpectralDensity(m_ulCenterFreqHz,
                                                                         params->scs,
                                                                         m_txPowerDbm,
                                                                         params->startTone,
                                                                         params->numTones);

    SetState(NbIotPhyState::TX);
    m_txEndTime = Simulator::Now() + duration + MilliSeconds(NB_IOT_HD_FDD_SWITCH_MS);
    m_endTxEvent.Cancel();
    m_endSwitchEvent.Cancel();
    m_endTxEvent = Simulator::Schedule(duration, &NbIotUePhy::EndTx, this);

    m_txChannel->StartTx(params);
    return true;
}

void
NbIotUePhy::EndTx()
{
    NS_LOG_FUNCTION(this);
    SetState(NbIotPhyState::SWITCHING);
    m_endSwitchEvent =
        Simulator::Schedule(MilliSeconds(NB_IOT_HD_FDD_SWITCH_MS), &NbIotUePhy::EndSwitching, this);
}

void
NbIotUePhy::EndSwitching()
{
    NS_LOG_FUNCTION(this);
    if (m_state == NbIotPhyState::SWITCHING)
    {
        SetState(NbIotPhyState::IDLE);
    }
}

bool
NbIotUePhy::SendNprachPreamble(uint32_t preambleId,
                               NbIotCoverageLevel ceLevel,
                               NbIotNprachFormat format,
                               uint16_t repetitions,
                               uint32_t occasionId)
{
    NS_LOG_FUNCTION(this << preambleId << ceLevel << format << repetitions);
    const uint16_t rep = std::max<uint16_t>(1, repetitions);
    const double durMs = NbIotSpec::GetNprachRepetitionDurationMs(format) * static_cast<double>(rep);
    const NbIotSubcarrierSpacing nprachScs = NbIotSpec::GetNprachScs(format);
    const uint8_t numNprachSubcarriers = NbIotSpec::GetNumSubcarriers(nprachScs);

    auto params = Create<NbIotSpectrumSignalParameters>();
    params->rnti = m_raRnti;
    params->channelType = NbIotChannelType::NPRACH;
    params->scs = nprachScs;
    params->nprachFormat = format;
    params->startTone = static_cast<uint8_t>(preambleId % numNprachSubcarriers);
    params->numTones = 1;
    params->repetitions = rep;
    params->preambleId = preambleId;
    params->nprachOccasionId = occasionId;
    params->ceLevel = ceLevel;

    return TransmitUlBurst(params,
                           MicroSeconds(static_cast<uint64_t>(std::llround(durMs * 1000.0))));
}

bool
NbIotUePhy::SendNpuschF1(const NbIotDci& dci, Ptr<Packet> packet)
{
    NS_LOG_FUNCTION(this << dci.rnti << dci.mcs << dci.repetitions);
    const double durMs =
        NbIotSpec::GetNpuschF1DurationMs(dci.scs, dci.numTones, dci.resourceIndex, dci.repetitions);

    auto params = Create<NbIotSpectrumSignalParameters>();
    params->rnti = (dci.rnti != 0) ? dci.rnti : m_rnti;
    params->channelType = NbIotChannelType::NPUSCH_F1;
    params->scs = dci.scs;
    params->startTone = dci.startSubcarrier;
    params->numTones = dci.numTones;
    params->mcs = dci.mcs;
    params->resourceIndex = dci.resourceIndex;
    params->repetitions = std::max<uint16_t>(1, dci.repetitions);
    params->harqProcessId = dci.harqProcessId;
    params->ndi = dci.ndi;
    params->tbsBits = dci.tbsBits;
    params->dci = dci;
    params->packet = packet ? packet->Copy() : nullptr;

    return TransmitUlBurst(params,
                           MicroSeconds(static_cast<uint64_t>(std::llround(durMs * 1000.0))));
}

bool
NbIotUePhy::SendNpuschF2(uint8_t harqProcessId,
                         bool ack,
                         uint16_t repetitions,
                         NbIotSubcarrierSpacing scs,
                         uint8_t startTone)
{
    NS_LOG_FUNCTION(this << static_cast<int>(harqProcessId) << ack << repetitions);
    const uint16_t rep = std::max<uint16_t>(1, repetitions);
    const double durMs = NbIotSpec::GetNpuschF2DurationMs(scs) * static_cast<double>(rep);

    auto params = Create<NbIotSpectrumSignalParameters>();
    params->rnti = m_rnti;
    params->channelType = NbIotChannelType::NPUSCH_F2;
    params->scs = scs;
    params->startTone = startTone;
    params->numTones = 1;
    params->repetitions = rep;
    params->harqProcessId = harqProcessId;
    params->harqAck = ack;

    return TransmitUlBurst(params,
                           MicroSeconds(static_cast<uint64_t>(std::llround(durMs * 1000.0))));
}

void
NbIotUePhy::StartRx(Ptr<SpectrumSignalParameters> params)
{
    NS_LOG_FUNCTION(this);
    auto nbParams = DynamicCast<NbIotSpectrumSignalParameters>(params);
    if (!nbParams)
    {
        return;
    }

    // Only track and receive DL channels
    if (!IsDlChannel(nbParams->channelType))
    {
        return;
    }

    const Time now = Simulator::Now();
    IntegrateActiveInterference(now);

    ActiveReception rx;
    rx.rxId = m_nextRxId++;
    rx.params = nbParams;
    rx.startTime = now;
    rx.endTime = now + nbParams->duration;
    rx.lastInterfUpdateTime = now;
    rx.demodulable = false;
    MapSignalBandsToRxGrid(nbParams->scs,
                           nbParams->startTone,
                           nbParams->numTones,
                           m_rxScs,
                           rx.rxStartBand,
                           rx.rxNumBands);

    // HD-FDD Type B and power-saving state enforcement (3GPP TS 36.211 Sec. 10.2,
    // TS 36.213 Sec. 16.4, TR 36.824 Sec. 6): during TX, SWITCHING, eDRX sleep, or PSM deep
    // sleep the UE cannot demodulate DL bursts, consume pending DL DCIs, or enter RX state,
    // while incoming bursts remain tracked in m_activeRx until EndRx for co-channel RF
    // interference evaluation.
    const bool rxBlocked =
        (m_state == NbIotPhyState::TX || m_state == NbIotPhyState::SWITCHING ||
         m_state == NbIotPhyState::EDRX_SLEEP || m_state == NbIotPhyState::PSM_SLEEP);
    if (!rxBlocked)
    {
        // Only enter RX state and demodulate if burst is broadcast, serving-cell SI, or
        // addressed to this UE (non-SI NPDSCH consumes a matching decoded DL DCI one-shot at
        // StartRx per TS 36.213 Sec. 16.4 so in-flight bursts are immune to later pruning or
        // duplicate-burst stealing).
        const bool isServingCell = (m_cellId == 0 || nbParams->cellId == m_cellId);
        const bool isSyncOrBch = (nbParams->channelType == NbIotChannelType::NPBCH ||
                                  nbParams->channelType == NbIotChannelType::NPSS_NSSS);
        const bool isBroadcastSib31 =
            isServingCell && (nbParams->channelType == NbIotChannelType::NPDSCH) &&
            nbParams->sib31.valid && (nbParams->rnti == 0 || nbParams->rnti == NB_IOT_SI_RNTI);
        const bool isPaging = isServingCell && (nbParams->rnti == 0) &&
                              (nbParams->dci.format == NbIotDciFormat::DCI_N2);
        const bool matchesRnti = isServingCell && (m_rnti != 0 && nbParams->rnti == m_rnti);
        const bool matchesRaRnti =
            isServingCell && (m_raRnti != 0 && nbParams->rnti == m_raRnti && nbParams->dci.isRar);
        const bool isInitialRaRar =
            isServingCell && (m_rnti == 0 && m_raRnti != 0 && nbParams->dci.isRar);

        bool isForMe = isSyncOrBch || isBroadcastSib31;
        if (!isForMe && (isPaging || matchesRnti || matchesRaRnti || isInitialRaRar))
        {
            if (nbParams->channelType == NbIotChannelType::NPDSCH)
            {
                rx.dlDciAuthorized = ConsumeMatchingPendingDlDci(*nbParams, rx.startTime);
                isForMe = rx.dlDciAuthorized;
            }
            else
            {
                isForMe = true;
            }
        }

        rx.demodulable = isForMe;
        if (rx.demodulable && m_state == NbIotPhyState::IDLE)
        {
            SetState(NbIotPhyState::RX);
        }
    }

    rx.endEvent = Simulator::Schedule(nbParams->duration, &NbIotUePhy::EndRx, this, rx.rxId);
    m_activeRx.push_back(rx);
}

void
NbIotUePhy::EndRx(uint64_t rxId)
{
    NS_LOG_FUNCTION(this << rxId);
    auto it = std::find_if(m_activeRx.begin(), m_activeRx.end(), [rxId](const ActiveReception& r) {
        return r.rxId == rxId;
    });
    if (it == m_activeRx.end())
    {
        return;
    }

    IntegrateActiveInterference(Simulator::Now());

    ActiveReception rx = *it;
    m_activeRx.erase(it);

    if (m_state == NbIotPhyState::RX && !HasActiveUeReception())
    {
        SetState(NbIotPhyState::IDLE);
    }

    if (!rx.demodulable)
    {
        return;
    }

    auto p = rx.params;
    if (!p || !p->psd)
    {
        return;
    }

    const double durationSec = (rx.endTime - rx.startTime).GetSeconds();
    const double interfW = (durationSec > 0.0) ? (rx.interferenceEnergyJ / durationSec)
                                               : ComputeInterferenceWatts(rx);

    const bool isServingCell = (m_cellId == 0 || p->cellId == m_cellId);

    // Filter non-serving cell non-beacon traffic early so neighbor-cell interferers do not
    // perturb serving-cell NTN metrics or RNG state.
    if (p->channelType != NbIotChannelType::NPBCH && !isServingCell)
    {
        return;
    }

    // Compute NTN DL visibility, closed-loop AFC residual CFO, and beam roll-off.
    // Per 3GPP TR 36.763 Sec. 6.2.1, DL reception relies on NPSS/NSSS/NRS closed-loop AFC
    // rather than UL GNSS open-loop pre-compensation or cached SIB31-NB ephemeris.
    double residualCfoHz = 0.0;
    double residualTimingErrorUs = 0.0;
    bool ntnVisible = true;
    Ptr<NbIotNtnModel> linkNtnModel = m_ntnModel;
    if (!isServingCell)
    {
        auto txNbPhy = DynamicCast<NbIotPhy>(p->txPhy);
        linkNtnModel = txNbPhy ? txNbPhy->GetNtnModel() : nullptr;
    }
    if (linkNtnModel && linkNtnModel->IsNtnEnabled() && m_mobility)
    {
        NbIotNtnLinkMetrics metrics =
            linkNtnModel->ComputeLinkMetrics(m_mobility, nullptr, false, m_dlCenterFreqHz);
        ntnVisible = metrics.visible;
        if (isServingCell)
        {
            m_lastNtnMetrics = metrics;
            m_ntnVisible = metrics.visible;
        }
        if (!ntnVisible)
        {
            if (p->channelType == NbIotChannelType::NPBCH && !m_beaconRxCb.IsNull())
            {
                m_beaconRxCb(p->cellId, -200.0, NbIotSib31Ntn{}, false);
            }
            return;
        }
        residualCfoHz = metrics.residualCfoHz;
        residualTimingErrorUs = metrics.residualTimingErrorUs;
    }
    const double beamRolloffDb = ComputeRxBeamRolloffDb(*p);

    double signalW =
        NbIotSpectrumValueHelper::IntegratePowerWatts(p->psd, rx.rxStartBand, rx.rxNumBands);
    signalW *= NbIotSpec::DbToLinear(beamRolloffDb);
    const double noiseW =
        NbIotSpectrumValueHelper::IntegratePowerWatts(m_noisePsd, rx.rxStartBand, rx.rxNumBands);
    const double singleRepSinrLin = signalW / std::max(noiseW + interfW, 1e-30);

    // Handle NPBCH (MIB-NB / NRSRP only; per 3GPP TS 36.211 Sec. 10.2.4 and TS 36.331,
    // SIB31-NB is carried on broadcast NPDSCH rather than NPBCH).
    if (p->channelType == NbIotChannelType::NPBCH)
    {
        double combinedSinrLin = 0.0;
        const double bler =
            m_errorModel->ComputeErrorProbability(p->channelType,
                                                  singleRepSinrLin,
                                                  p->mcs,
                                                  p->repetitions,
                                                  p->scs,
                                                  residualCfoHz,
                                                  residualTimingErrorUs,
                                                  NbIotNprachFormat::NPRACH_FORMAT_0,
                                                  0.0,
                                                  &combinedSinrLin);
        if (!m_errorModel->IsDecodingSuccessful(bler))
        {
            return;
        }

        // 3GPP TS 36.214 Sec. 5.1.28: NRSRP is the linear average power per NRS resource element
        // (15 kHz subcarrier), i.e., total 180 kHz received power divided by 12 subcarriers
        // (-10*log10(12) = -10.79 dB).
        const double numRe = static_cast<double>(std::max<uint8_t>(1, rx.rxNumBands));
        const double nrsrpDbm = NbIotSpec::WattsToDbm(signalW / numRe);
        const double combinedSinrDb = NbIotSpec::LinearToDb(combinedSinrLin);

        if (isServingCell)
        {
            m_lastRsrpDbm = nrsrpDbm;
            m_lastSinrDb = combinedSinrDb;
        }
        if (!m_beaconRxCb.IsNull())
        {
            m_beaconRxCb(p->cellId, nrsrpDbm, NbIotSib31Ntn{}, ntnVisible);
        }
        return;
    }

    const bool isBroadcastSib31 = (p->channelType == NbIotChannelType::NPDSCH) && p->sib31.valid &&
                                  (p->rnti == 0 || p->rnti == NB_IOT_SI_RNTI);

    // Filter bursts not targeted at this UE per 3GPP TS 36.213 Sec. 16.4 / TS 36.321 Sec. 5.1:
    // - Broadcast SIB31-NB (SI-RNTI) and Paging (DCI_N2, rnti == 0) are cell-wide.
    // - Unicast data, UL grants, and Msg4 require C-RNTI/TC-RNTI match (m_rnti != 0).
    // - Msg2 RAR is accepted by C-RNTI/RA-RNTI match or during the initial-RA RAR window
    //   (m_rnti == 0 && m_raRnti != 0) prior to Temporary C-RNTI assignment.
    const bool isPaging = (p->rnti == 0) && (p->dci.format == NbIotDciFormat::DCI_N2);
    const bool matchesRnti = (m_rnti != 0 && p->rnti == m_rnti);
    const bool matchesRaRnti = (m_raRnti != 0 && p->rnti == m_raRnti && p->dci.isRar);
    const bool isInitialRaRar = (m_rnti == 0 && m_raRnti != 0 && p->dci.isRar);
    const bool targeted =
        isBroadcastSib31 || isPaging || matchesRnti || matchesRaRnti || isInitialRaRar;
    if (!targeted)
    {
        return;
    }

    // 3GPP TS 36.213 Sec. 16.4: Non-SI NPDSCH demodulation requires authorization from a
    // matching previously decoded DL DCI (consumed one-shot at StartRx); missed/failed NPDCCH
    // results in DTX with no demodulation and no DL HARQ soft-buffer mutation.
    if (p->channelType == NbIotChannelType::NPDSCH && !isBroadcastSib31)
    {
        if (!rx.dlDciAuthorized)
        {
            return;
        }
    }

    // Only feedback-enabled unicast DL-SCH data TBs addressed to this UE's C-RNTI participate in
    // DL HARQ Chase combining; RAR, Msg4, Paging (DCI_N2), broadcast SI bursts (3GPP TS 36.321
    // Sec. 5.3.1), and Rel-17 NTN feedback-disabled DL grants (3GPP TS 36.321 Sec. 5.3.2.2 /
    // TR 36.763 Sec. 6.2.2) carry only new TBs without retransmissions and must not read or mutate
    // data HARQ soft buffers.
    const bool isUnicastDlData = (p->channelType == NbIotChannelType::NPDSCH) &&
                                 !isBroadcastSib31 && (p->dci.format == NbIotDciFormat::DCI_N1) &&
                                 !p->dci.isRar && !p->dci.isMsg4 && (p->rnti != 0) &&
                                 (p->rnti != NB_IOT_SI_RNTI) && (m_rnti != 0) &&
                                 (p->rnti == m_rnti);
    const bool isDlDataHarq = isUnicastDlData && !p->dci.harqFeedbackDisabled;

    double priorSinrLin = 0.0;
    if (isDlDataHarq && !m_getDlHarqSinrCb.IsNull())
    {
        priorSinrLin = m_getDlHarqSinrCb(p->harqProcessId, p->ndi);
    }

    double combinedSinrLin = 0.0;
    const double bler = m_errorModel->ComputeErrorProbability(p->channelType,
                                                              singleRepSinrLin,
                                                              p->mcs,
                                                              p->repetitions,
                                                              p->scs,
                                                              residualCfoHz,
                                                              residualTimingErrorUs,
                                                              NbIotNprachFormat::NPRACH_FORMAT_0,
                                                              priorSinrLin,
                                                              &combinedSinrLin);
    const bool success = m_errorModel->IsDecodingSuccessful(bler);
    const double combinedSinrDb = NbIotSpec::LinearToDb(combinedSinrLin);
    m_lastSinrDb = combinedSinrDb;

    if (isDlDataHarq && !m_updateDlHarqSinrCb.IsNull())
    {
        m_updateDlHarqSinrCb(p->harqProcessId, p->ndi, combinedSinrLin, success);
    }

    m_rxTrace(m_cellId, p->rnti, p->channelType, combinedSinrDb, bler, success);

    if (isBroadcastSib31)
    {
        if (success)
        {
            m_cachedSib31 = p->sib31;
        }
        return;
    }

    if (p->channelType == NbIotChannelType::NPDCCH)
    {
        if (success)
        {
            if (p->dci.format == NbIotDciFormat::DCI_N1 ||
                p->dci.format == NbIotDciFormat::DCI_N2)
            {
                RecordPendingDlDci(p->cellId, p->dci, Simulator::Now());
            }
            if (!m_dciRxCb.IsNull())
            {
                m_dciRxCb(p->dci);
            }
        }
    }
    else if (p->channelType == NbIotChannelType::NPDSCH)
    {
        if (!m_npdschRxCb.IsNull() && (isUnicastDlData || success))
        {
            Ptr<Packet> pkt = (success && p->packet) ? p->packet->Copy() : nullptr;
            m_npdschRxCb(p->harqProcessId, p->ndi, pkt, success, combinedSinrDb);
        }
    }
}

double
NbIotUePhy::GetLastRsrpDbm() const
{
    return m_lastRsrpDbm;
}

double
NbIotUePhy::GetLastSinrDb() const
{
    return m_lastSinrDb;
}

const NbIotSib31Ntn&
NbIotUePhy::GetCachedSib31() const
{
    return m_cachedSib31;
}

bool
NbIotUePhy::IsSib31Valid() const
{
    if (!m_ntnModel || !m_ntnModel->IsNtnEnabled())
    {
        return true;
    }
    if (!m_cachedSib31.valid)
    {
        return false;
    }
    return (Simulator::Now() - m_cachedSib31.epochTime) <= m_cachedSib31.ulSyncValidityDuration;
}

bool
NbIotUePhy::IsSatelliteVisible() const
{
    return m_ntnVisible;
}

NbIotNtnLinkMetrics
NbIotUePhy::GetLastNtnMetrics() const
{
    return m_lastNtnMetrics;
}

void
NbIotUePhy::SetBeaconRxCallback(BeaconRxCallback cb)
{
    m_beaconRxCb = cb;
}

void
NbIotUePhy::SetDciRxCallback(DciRxCallback cb)
{
    m_dciRxCb = cb;
}

void
NbIotUePhy::SetNpdschRxCallback(NpdschRxCallback cb)
{
    m_npdschRxCb = cb;
}

void
NbIotUePhy::SetGetDlHarqPriorSinrCallback(GetDlHarqPriorSinrCallback cb)
{
    m_getDlHarqSinrCb = cb;
}

void
NbIotUePhy::SetUpdateDlHarqSinrCallback(UpdateDlHarqSinrCallback cb)
{
    m_updateDlHarqSinrCb = cb;
}

} // namespace ns3
