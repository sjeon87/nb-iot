/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "nb-iot-ntn-model.h"

#include "ns3/boolean.h"
#include "ns3/double.h"
#include "ns3/enum.h"
#include "ns3/geocentric-constant-position-mobility-model.h"
#include "ns3/geographic-positions.h"
#include "ns3/log.h"
#include "ns3/simulator.h"
#include "ns3/uinteger.h"

#include <algorithm>
#include <cmath>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NbIotNtnModel");
NS_OBJECT_ENSURE_REGISTERED(NbIotNtnModel);

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;

} // namespace

TypeId
NbIotNtnModel::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NbIotNtnModel")
            .SetParent<Object>()
            .SetGroupName("NbIot")
            .AddConstructor<NbIotNtnModel>()
            .AddAttribute("PayloadMode",
                          "NTN payload architecture (TERRESTRIAL, NTN_TRANSPARENT, "
                          "NTN_REGENERATIVE).",
                          EnumValue(NbIotNtnPayloadMode::TERRESTRIAL),
                          MakeEnumAccessor<NbIotNtnPayloadMode>(&NbIotNtnModel::SetPayloadMode,
                                                                &NbIotNtnModel::GetPayloadMode),
                          MakeEnumChecker(NbIotNtnPayloadMode::TERRESTRIAL,
                                          "TERRESTRIAL",
                                          NbIotNtnPayloadMode::NTN_TRANSPARENT,
                                          "NTN_TRANSPARENT",
                                          NbIotNtnPayloadMode::NTN_REGENERATIVE,
                                          "NTN_REGENERATIVE"))
            .AddAttribute("OrbitType",
                          "Satellite orbit class (NONE, LEO, MEO, GEO).",
                          EnumValue(NbIotNtnOrbitType::NONE),
                          MakeEnumAccessor<NbIotNtnOrbitType>(&NbIotNtnModel::SetOrbitType,
                                                              &NbIotNtnModel::GetOrbitType),
                          MakeEnumChecker(NbIotNtnOrbitType::NONE,
                                          "NONE",
                                          NbIotNtnOrbitType::LEO,
                                          "LEO",
                                          NbIotNtnOrbitType::MEO,
                                          "MEO",
                                          NbIotNtnOrbitType::GEO,
                                          "GEO"))
            .AddAttribute("CarrierFrequencyHz",
                          "Carrier frequency in Hz for Doppler shift modeling.",
                          DoubleValue(2.0e9),
                          MakeDoubleAccessor(&NbIotNtnModel::m_carrierFrequencyHz),
                          MakeDoubleChecker<double>(1e6, 100e9))
            .AddAttribute("MinElevationDeg",
                          "Minimum elevation angle (degrees) for satellite service/feeder link "
                          "visibility.",
                          DoubleValue(10.0),
                          MakeDoubleAccessor(&NbIotNtnModel::m_minElevationDeg),
                          MakeDoubleChecker<double>(0.0, 89.0))
            .AddAttribute("GnssPreCompensationEnabled",
                          "Enable Rel-17 UE GNSS open-loop UL TA and Doppler pre-compensation.",
                          BooleanValue(true),
                          MakeBooleanAccessor(&NbIotNtnModel::m_gnssPreCompEnabled),
                          MakeBooleanChecker())
            .AddAttribute("GnssPositionErrorStdM",
                          "Standard deviation of UE GNSS position error (meters).",
                          DoubleValue(10.0),
                          MakeDoubleAccessor(&NbIotNtnModel::m_gnssPositionErrorStdM),
                          MakeDoubleChecker<double>(0.0, 50000.0))
            .AddAttribute("OscillatorDriftPpm",
                          "Residual local oscillator frequency drift in ppm (e.g., 0.05 ppm = "
                          "100 Hz at 2 GHz).",
                          DoubleValue(0.05),
                          MakeDoubleAccessor(&NbIotNtnModel::m_oscillatorDriftPpm),
                          MakeDoubleChecker<double>(0.0, 100.0))
            .AddAttribute("DlAfcTrackingPeriod",
                          "Effective closed-loop DL AFC tracking interval for NPSS/NSSS/NRS "
                          "Doppler-rate lag (3GPP TR 36.763 Sec. 6.2.1).",
                          TimeValue(MilliSeconds(20)),
                          MakeTimeAccessor(&NbIotNtnModel::m_dlAfcTrackingPeriod),
                          MakeTimeChecker(Seconds(0.0)))
            .AddAttribute("FeederDopplerPreCompEnabled",
                          "If true, NTN gateway pre-compensates feeder link Doppler shift.",
                          BooleanValue(true),
                          MakeBooleanAccessor(&NbIotNtnModel::m_feederDopplerPreCompEnabled),
                          MakeBooleanChecker())
            .AddAttribute("UlSyncValidityDuration",
                          "Rel-17 ul-SyncValidityDuration for SIB31 satellite ephemeris.",
                          TimeValue(Seconds(10.0)),
                          MakeTimeAccessor(&NbIotNtnModel::m_ulSyncValidityDuration),
                          MakeTimeChecker())
            .AddAttribute("KOffsetMarginMs",
                          "Safety margin added to automatic K_offset (ms).",
                          UintegerValue(4),
                          MakeUintegerAccessor(&NbIotNtnModel::m_kOffsetMarginMs),
                          MakeUintegerChecker<uint32_t>())
            .AddAttribute("FixedKOffsetMs",
                          "Explicit K_offset override in ms (0 means compute dynamically from RTT).",
                          UintegerValue(0),
                          MakeUintegerAccessor(&NbIotNtnModel::m_fixedKOffsetMs),
                          MakeUintegerChecker<uint32_t>())
            .AddAttribute("HarqFeedbackDisabledDefault",
                          "Default Rel-17 harq-FeedbackDisabled setting for NTN bearers.",
                          BooleanValue(false),
                          MakeBooleanAccessor(&NbIotNtnModel::m_harqFeedbackDisabledDefault),
                          MakeBooleanChecker())
            .AddAttribute("Beam3dBWidthDeg",
                          "Optional satellite spot-beam 3 dB beamwidth in degrees (0 disables "
                          "off-boresight rolloff).",
                          DoubleValue(0.0),
                          MakeDoubleAccessor(&NbIotNtnModel::m_beam3dBWidthDeg),
                          MakeDoubleChecker<double>(0.0, 90.0));
    return tid;
}

NbIotNtnModel::NbIotNtnModel()
    : m_payloadMode(NbIotNtnPayloadMode::TERRESTRIAL),
      m_orbitType(NbIotNtnOrbitType::NONE),
      m_satelliteMobility(nullptr),
      m_gatewayMobility(nullptr),
      m_carrierFrequencyHz(2.0e9),
      m_minElevationDeg(10.0),
      m_gnssPreCompEnabled(true),
      m_gnssPositionErrorStdM(10.0),
      m_oscillatorDriftPpm(0.05),
      m_dlAfcTrackingPeriod(MilliSeconds(20)),
      m_feederDopplerPreCompEnabled(true),
      m_ulSyncValidityDuration(Seconds(10.0)),
      m_kOffsetMarginMs(4),
      m_fixedKOffsetMs(0),
      m_harqFeedbackDisabledDefault(false),
      m_beam3dBWidthDeg(0.0),
      m_hasBeamCenter(false),
      m_beamCenterEcef(0.0, 0.0, 0.0),
      m_normalRng(CreateObject<NormalRandomVariable>())
{
    NS_LOG_FUNCTION(this);
    m_normalRng->SetAttribute("Mean", DoubleValue(0.0));
    m_normalRng->SetAttribute("Variance", DoubleValue(1.0));
}

NbIotNtnModel::~NbIotNtnModel()
{
    NS_LOG_FUNCTION(this);
}

void
NbIotNtnModel::DoDispose()
{
    NS_LOG_FUNCTION(this);
    m_satelliteMobility = nullptr;
    m_gatewayMobility = nullptr;
    Object::DoDispose();
}

void
NbIotNtnModel::SetPayloadMode(NbIotNtnPayloadMode mode)
{
    m_payloadMode = mode;
}

NbIotNtnPayloadMode
NbIotNtnModel::GetPayloadMode() const
{
    return m_payloadMode;
}

void
NbIotNtnModel::SetOrbitType(NbIotNtnOrbitType orbit)
{
    m_orbitType = orbit;
}

NbIotNtnOrbitType
NbIotNtnModel::GetOrbitType() const
{
    return m_orbitType;
}

bool
NbIotNtnModel::IsNtnEnabled() const
{
    return m_payloadMode != NbIotNtnPayloadMode::TERRESTRIAL;
}

void
NbIotNtnModel::SetSatelliteMobility(Ptr<MobilityModel> mob)
{
    m_satelliteMobility = mob;
}

Ptr<MobilityModel>
NbIotNtnModel::GetSatelliteMobility() const
{
    return m_satelliteMobility;
}

void
NbIotNtnModel::SetGatewayMobility(Ptr<MobilityModel> mob)
{
    m_gatewayMobility = mob;
}

Ptr<MobilityModel>
NbIotNtnModel::GetGatewayMobility() const
{
    return m_gatewayMobility;
}

void
NbIotNtnModel::SetCarrierFrequencyHz(double freqHz)
{
    m_carrierFrequencyHz = freqHz;
}

double
NbIotNtnModel::GetCarrierFrequencyHz() const
{
    return m_carrierFrequencyHz;
}

void
NbIotNtnModel::SetMinElevationDeg(double deg)
{
    m_minElevationDeg = deg;
}

double
NbIotNtnModel::GetMinElevationDeg() const
{
    return m_minElevationDeg;
}

void
NbIotNtnModel::SetGnssPreCompensationEnabled(bool enable)
{
    m_gnssPreCompEnabled = enable;
}

bool
NbIotNtnModel::IsGnssPreCompensationEnabled() const
{
    return m_gnssPreCompEnabled;
}

void
NbIotNtnModel::SetHarqFeedbackDisabledDefault(bool disabled)
{
    m_harqFeedbackDisabledDefault = disabled;
}

bool
NbIotNtnModel::IsHarqFeedbackDisabledDefault() const
{
    return m_harqFeedbackDisabledDefault;
}

void
NbIotNtnModel::SetBeamCenterEcef(const Vector& beamCenterEcef)
{
    m_beamCenterEcef = beamCenterEcef;
    m_hasBeamCenter = true;
}

Vector
NbIotNtnModel::GetEcefPosition(Ptr<const MobilityModel> mob)
{
    if (!mob)
    {
        return Vector(0.0, 0.0, 0.0);
    }
    auto geo = DynamicCast<const GeocentricConstantPositionMobilityModel>(mob);
    if (geo)
    {
        return geo->GetGeocentricPosition();
    }
    return mob->GetPosition();
}

Vector
NbIotNtnModel::ComputeOrbitalAccel(const Vector& posEcef)
{
    const double r = posEcef.GetLength();
    if (r < 1.0e5)
    {
        return Vector(0.0, 0.0, 0.0);
    }
    // Centripetal gravity acceleration a = -(GM / r^3) * r_vec
    const double factor = -GeographicPositions::LEO_EARTH_GGC / (r * r * r);
    return Vector(posEcef.x * factor, posEcef.y * factor, posEcef.z * factor);
}

double
NbIotNtnModel::ComputeElevationAngleDeg(Ptr<const MobilityModel> a, Ptr<const MobilityModel> b)
{
    if (!a || !b)
    {
        return 90.0;
    }

    auto geoA = DynamicCast<GeocentricConstantPositionMobilityModel>(ConstCast<MobilityModel>(a));
    auto geoB = DynamicCast<GeocentricConstantPositionMobilityModel>(ConstCast<MobilityModel>(b));
    if (geoA && geoB)
    {
        return geoA->GetElevationAngle(geoB);
    }

    Vector pA = a->GetPosition();
    Vector pB = b->GetPosition();
    Vector lower = (pA.GetLength() < pB.GetLength()) ? pA : pB;
    Vector upper = (pA.GetLength() < pB.GetLength()) ? pB : pA;
    Vector diff = upper - lower;
    double denom = lower.GetLength() * diff.GetLength();
    if (denom <= 0.0)
    {
        return 90.0;
    }
    double sinEl = std::clamp((lower * diff) / denom, -1.0, 1.0);
    return std::asin(sinEl) * kRadToDeg;
}

double
NbIotNtnModel::ComputeDopplerHz(const Vector& txPos,
                                const Vector& txVel,
                                const Vector& rxPos,
                                const Vector& rxVel,
                                double carrierFreqHz)
{
    Vector los = rxPos - txPos;
    const double dist = los.GetLength();
    if (dist < 1e-6)
    {
        return 0.0;
    }
    // Rate of change of distance: d(dist)/dt = ((rxPos - txPos) . (rxVel - txVel)) / dist
    // Positive Doppler occurs when distance decreases (tx and rx approaching).
    Vector relVel = rxVel - txVel;
    const double rangeRate = (los * relVel) / dist;
    return -(rangeRate / NB_IOT_SPEED_OF_LIGHT) * carrierFreqHz;
}

double
NbIotNtnModel::ComputeDopplerRateHzPerS(const Vector& txPos,
                                        const Vector& txVel,
                                        const Vector& txAccel,
                                        const Vector& rxPos,
                                        const Vector& rxVel,
                                        const Vector& rxAccel,
                                        double carrierFreqHz)
{
    const Vector los = rxPos - txPos;
    const double dist = los.GetLength();
    if (dist < 1e-6)
    {
        return 0.0;
    }
    const Vector relVel = rxVel - txVel;
    const Vector relAccel = rxAccel - txAccel;
    const double rangeRate = (los * relVel) / dist;
    const double rangeAccel = ((relVel * relVel) + (los * relAccel) - rangeRate * rangeRate) / dist;
    return -(rangeAccel / NB_IOT_SPEED_OF_LIGHT) * carrierFreqHz;
}

Time
NbIotNtnModel::ComputeFeederOneWayDelay() const
{
    if (m_payloadMode != NbIotNtnPayloadMode::NTN_TRANSPARENT || !m_satelliteMobility ||
        !m_gatewayMobility)
    {
        return Seconds(0.0);
    }

    const Vector satPos = GetEcefPosition(m_satelliteMobility);
    const Vector gwPos = GetEcefPosition(m_gatewayMobility);
    const double distM = (satPos - gwPos).GetLength();
    return Seconds(distM / NB_IOT_SPEED_OF_LIGHT);
}

uint32_t
NbIotNtnModel::ComputeRecommendedKOffsetMs(Ptr<const MobilityModel> referenceUeMob) const
{
    if (!IsNtnEnabled())
    {
        return 0;
    }
    if (m_fixedKOffsetMs > 0)
    {
        return m_fixedKOffsetMs;
    }

    double rttMs = 0.0;
    if (referenceUeMob && m_satelliteMobility)
    {
        const Vector satPos = GetEcefPosition(m_satelliteMobility);
        const Vector uePos = GetEcefPosition(referenceUeMob);
        const double serviceOneWayMs =
            ((satPos - uePos).GetLength() / NB_IOT_SPEED_OF_LIGHT) * 1000.0;
        const double feederOneWayMs = ComputeFeederOneWayDelay().GetSeconds() * 1000.0;
        rttMs = 2.0 * (serviceOneWayMs + feederOneWayMs);
    }
    else
    {
        // Worst-case orbit RTT estimates at 10 deg elevation
        double oneWayServiceMs = 13.0;
        if (m_orbitType == NbIotNtnOrbitType::MEO)
        {
            oneWayServiceMs = 45.0;
        }
        else if (m_orbitType == NbIotNtnOrbitType::GEO)
        {
            oneWayServiceMs = 136.0;
        }
        const double mult = (m_payloadMode == NbIotNtnPayloadMode::NTN_TRANSPARENT) ? 4.0 : 2.0;
        rttMs = mult * oneWayServiceMs;
    }

    return static_cast<uint32_t>(std::ceil(rttMs)) + m_kOffsetMarginMs;
}

NbIotSib31Ntn
NbIotNtnModel::GenerateSib31(Ptr<const MobilityModel> referenceUeMob) const
{
    NbIotSib31Ntn sib;
    if (!IsNtnEnabled() || !m_satelliteMobility)
    {
        sib.valid = false;
        return sib;
    }

    sib.valid = true;
    sib.payloadMode = m_payloadMode;
    sib.orbitType = m_orbitType;
    sib.epochTime = Simulator::Now();
    sib.satPositionEcef = GetEcefPosition(m_satelliteMobility);
    sib.satVelocityEcef = m_satelliteMobility->GetVelocity();
    sib.satAccelEcef = (m_orbitType == NbIotNtnOrbitType::GEO)
                           ? Vector(0.0, 0.0, 0.0)
                           : ComputeOrbitalAccel(sib.satPositionEcef);
    sib.ulSyncValidityDuration = m_ulSyncValidityDuration;
    sib.minElevationDeg = m_minElevationDeg;
    sib.harqFeedbackDisabledDefault = m_harqFeedbackDisabledDefault;

    if (m_payloadMode == NbIotNtnPayloadMode::NTN_TRANSPARENT && m_gatewayMobility)
    {
        const Vector gwPos = GetEcefPosition(m_gatewayMobility);
        const Vector gwVel = m_gatewayMobility->GetVelocity();
        const Vector diff = sib.satPositionEcef - gwPos;
        const double dist = diff.GetLength();
        const double feederOneWayMs = (dist / NB_IOT_SPEED_OF_LIGHT) * 1000.0;
        sib.commonTaMs = 2.0 * feederOneWayMs;
        if (dist > 1.0)
        {
            const double rangeRate = (diff * (sib.satVelocityEcef - gwVel)) / dist;
            sib.commonTaDriftMsPerS = (2.0 * rangeRate / NB_IOT_SPEED_OF_LIGHT) * 1000.0;
        }
        sib.kMacMs = static_cast<uint32_t>(std::ceil(sib.commonTaMs));
    }
    else
    {
        sib.commonTaMs = 0.0;
        sib.commonTaDriftMsPerS = 0.0;
        sib.commonTaDriftRateMsPerS2 = 0.0;
        sib.kMacMs = 0;
    }

    sib.kCellOffsetMs = ComputeRecommendedKOffsetMs(referenceUeMob);
    return sib;
}

NbIotNtnLinkMetrics
NbIotNtnModel::ComputeLinkMetrics(Ptr<const MobilityModel> ueMob,
                                  const NbIotSib31Ntn* ueCachedSib31,
                                  bool isUplink,
                                  double carrierFreqHz) const
{
    NbIotNtnLinkMetrics m;
    if (!IsNtnEnabled() || !m_satelliteMobility || !ueMob)
    {
        return m;
    }

    const double freqHz = (carrierFreqHz > 0.0) ? carrierFreqHz : m_carrierFrequencyHz;

    const Vector satPos = GetEcefPosition(m_satelliteMobility);
    const Vector satVel = m_satelliteMobility->GetVelocity();
    const Vector uePos = GetEcefPosition(ueMob);
    const Vector ueVel = ueMob->GetVelocity();

    m.serviceSlantRangeM = (satPos - uePos).GetLength();
    m.serviceOneWayDelay = Seconds(m.serviceSlantRangeM / NB_IOT_SPEED_OF_LIGHT);
    m.serviceElevationDeg = ComputeElevationAngleDeg(ueMob, m_satelliteMobility);

    if (m_payloadMode == NbIotNtnPayloadMode::NTN_TRANSPARENT && m_gatewayMobility)
    {
        const Vector gwPos = GetEcefPosition(m_gatewayMobility);
        const Vector gwVel = m_gatewayMobility->GetVelocity();
        m.feederSlantRangeM = (satPos - gwPos).GetLength();
        m.feederOneWayDelay = Seconds(m.feederSlantRangeM / NB_IOT_SPEED_OF_LIGHT);
        m.feederElevationDeg = ComputeElevationAngleDeg(m_gatewayMobility, m_satelliteMobility);
        m.feederDopplerHz = isUplink
                                ? ComputeDopplerHz(satPos, satVel, gwPos, gwVel, freqHz)
                                : ComputeDopplerHz(gwPos, gwVel, satPos, satVel, freqHz);
    }
    else
    {
        m.feederSlantRangeM = 0.0;
        m.feederOneWayDelay = Seconds(0.0);
        m.feederElevationDeg = 90.0;
        m.feederDopplerHz = 0.0;
    }

    m.totalOneWayDelay = m.serviceOneWayDelay + m.feederOneWayDelay;
    m.totalRtt = m.totalOneWayDelay * 2;
    m.visible = (m.serviceElevationDeg >= m_minElevationDeg) &&
                (m_payloadMode != NbIotNtnPayloadMode::NTN_TRANSPARENT ||
                 m.feederElevationDeg >= m_minElevationDeg);

    m.serviceDopplerHz = isUplink ? ComputeDopplerHz(uePos, ueVel, satPos, satVel, freqHz)
                                  : ComputeDopplerHz(satPos, satVel, uePos, ueVel, freqHz);
    m.trueTaMs = m.totalRtt.GetSeconds() * 1000.0;

    const double oscResidualHz =
        (m_oscillatorDriftPpm > 0.0)
            ? (m_normalRng->GetValue() * (m_oscillatorDriftPpm * 1e-6 * freqHz))
            : 0.0;

    const double feederResidualHz = m_feederDopplerPreCompEnabled ? 0.0 : m.feederDopplerHz;

    if (!isUplink)
    {
        // 3GPP TR 36.763 Sec. 6.2.1: DL synchronization uses closed-loop AFC and timing tracking
        // on NPSS/NSSS/NRS. UL GNSS open-loop pre-compensation and SIB31-NB ephemeris do not
        // govern DL reception.
        const Vector satAccel = (m_orbitType == NbIotNtnOrbitType::GEO || satVel.GetLength() < 1e-3)
                                    ? Vector(0.0, 0.0, 0.0)
                                    : ComputeOrbitalAccel(satPos);
        const double dopplerRateHzPerS = ComputeDopplerRateHzPerS(satPos,
                                                                  satVel,
                                                                  satAccel,
                                                                  uePos,
                                                                  ueVel,
                                                                  Vector(0.0, 0.0, 0.0),
                                                                  freqHz);
        const double afcLagHz = dopplerRateHzPerS * m_dlAfcTrackingPeriod.GetSeconds();
        m.preCompensatedDopplerHz = m.serviceDopplerHz - afcLagHz;
        m.residualCfoHz = afcLagHz + feederResidualHz + oscResidualHz;
        m.estimatedTaMs = 0.0;
        m.residualTimingErrorUs = 0.0;
        return m;
    }

    if (!m_gnssPreCompEnabled)
    {
        // UL without GNSS open-loop pre-compensation: full service Doppler and full TA error remain
        m.preCompensatedDopplerHz = 0.0;
        m.residualCfoHz = m.serviceDopplerHz + feederResidualHz + oscResidualHz;
        m.estimatedTaMs = 0.0;
        m.residualTimingErrorUs = m.trueTaMs * 1000.0;
        return m;
    }

    // Sample UE GNSS 3D position estimation error for UL open-loop pre-compensation
    Vector gnssPosErr(0.0, 0.0, 0.0);
    if (m_gnssPositionErrorStdM > 0.0)
    {
        const double axisStd = m_gnssPositionErrorStdM / std::sqrt(3.0);
        gnssPosErr.x = m_normalRng->GetValue() * axisStd;
        gnssPosErr.y = m_normalRng->GetValue() * axisStd;
        gnssPosErr.z = m_normalRng->GetValue() * axisStd;
    }

    // Use UE's cached SIB31 ephemeris if provided; otherwise generate current SIB31
    NbIotSib31Ntn sib = (ueCachedSib31 && ueCachedSib31->valid) ? *ueCachedSib31 : GenerateSib31();
    const double dtS = (Simulator::Now() - sib.epochTime).GetSeconds();

    // Propagate satellite state from SIB31 epoch (2nd-order kinematics; drifts if stale!)
    Vector estSatPos = sib.satPositionEcef + sib.satVelocityEcef * dtS +
                       sib.satAccelEcef * (0.5 * dtS * dtS);
    Vector estSatVel = sib.satVelocityEcef + sib.satAccelEcef * dtS;
    Vector estUePos = uePos + gnssPosErr;

    // Rel-17 open-loop UL TA = N_TA_common(t) + N_TA_UE(t)
    const double estCommonTaMs =
        sib.commonTaMs + sib.commonTaDriftMsPerS * dtS + 0.5 * sib.commonTaDriftRateMsPerS2 * dtS * dtS;
    const double estServiceRangeM = (estSatPos - estUePos).GetLength();
    const double estUeTaMs = (2.0 * estServiceRangeM / NB_IOT_SPEED_OF_LIGHT) * 1000.0;
    m.estimatedTaMs = std::max(0.0, estCommonTaMs + estUeTaMs);
    m.residualTimingErrorUs = std::abs(m.trueTaMs - m.estimatedTaMs) * 1000.0;

    // Rel-17 open-loop UL Doppler pre-compensation
    m.preCompensatedDopplerHz = ComputeDopplerHz(estUePos, ueVel, estSatPos, estSatVel, freqHz);
    m.residualCfoHz = (m.serviceDopplerHz - m.preCompensatedDopplerHz) + feederResidualHz +
                      oscResidualHz;

    return m;
}

double
NbIotNtnModel::ComputeBeamRolloffDb(Ptr<const MobilityModel> ueMob) const
{
    if (m_beam3dBWidthDeg <= 0.0 || !m_satelliteMobility || !ueMob)
    {
        return 0.0;
    }

    const Vector satPos = GetEcefPosition(m_satelliteMobility);
    const Vector uePos = GetEcefPosition(ueMob);
    Vector boresightDir;
    if (m_hasBeamCenter)
    {
        boresightDir = m_beamCenterEcef - satPos;
    }
    else
    {
        // Nadir-pointing beam (from satellite toward Earth center)
        boresightDir = Vector(-satPos.x, -satPos.y, -satPos.z);
    }

    const Vector ueDir = uePos - satPos;
    const double denom = boresightDir.GetLength() * ueDir.GetLength();
    if (denom <= 0.0)
    {
        return 0.0;
    }

    const double cosTheta = std::clamp((boresightDir * ueDir) / denom, -1.0, 1.0);
    const double thetaDeg = std::acos(cosTheta) * kRadToDeg;
    const double halfBw = 0.5 * m_beam3dBWidthDeg;
    // Standard parabolic beam rolloff capped at -25 dB sidelobe floor
    const double rolloffDb = -3.0 * (thetaDeg / halfBw) * (thetaDeg / halfBw);
    return std::max(rolloffDb, -25.0);
}

int64_t
NbIotNtnModel::AssignStreams(int64_t stream)
{
    m_normalRng->SetStream(stream);
    return 1;
}

} // namespace ns3
