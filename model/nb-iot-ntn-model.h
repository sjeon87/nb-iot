/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef NB_IOT_NTN_MODEL_H
#define NB_IOT_NTN_MODEL_H

#include "nb-iot-common.h"

#include "ns3/mobility-model.h"
#include "ns3/object.h"
#include "ns3/random-variable-stream.h"

namespace ns3
{

/**
 * @ingroup nb-iot
 * @brief 3GPP Rel-17 IoT-NTN geometry, timing advance, Doppler, ephemeris, and payload model.
 *
 * Supports both Transparent (bent-pipe: Ground Gateway <-> Satellite <-> UE) and
 * Regenerative (on-board eNB satellite <-> UE) payload architectures over LEO, MEO, and GEO
 * orbits using ns-3 GeocentricEcefMobilityModel and LeoCircularOrbitMobilityModel.
 *
 * Key Rel-17 IoT-NTN features implemented:
 * - Service link and Feeder link slant range, propagation delay, RTT, and elevation angle
 * - Minimum elevation angle visibility enforcement (service and feeder links)
 * - SIB31-NB satellite ephemeris generation (ECEF pos/vel/accel) and common TA + drift parameters
 * - UE GNSS-based open-loop UL Timing Advance (N_TA_common + N_TA_UE) and residual timing error
 * - UL open-loop Doppler pre-compensation (GNSS error, stale ephemeris, oscillator) and
 *   DL closed-loop NPSS/NSSS/NRS AFC tracking residual per 3GPP TR 36.763 Sec. 6.2.1
 * - Cell-specific K_offset and K_mac calculation for scheduling and extended RA/HARQ windows
 * - Optional off-boresight satellite beam rolloff gain model
 */
class NbIotNtnModel : public Object
{
  public:
    /**
     * @brief Get the TypeId.
     * @return The object TypeId.
     */
    static TypeId GetTypeId();

    /**
     * @brief Default constructor.
     */
    NbIotNtnModel();

    /**
     * @brief Destructor.
     */
    ~NbIotNtnModel() override;

    void DoDispose() override;

    /**
     * @brief Set NTN payload mode (TERRESTRIAL, NTN_TRANSPARENT, NTN_REGENERATIVE).
     * @param mode Payload mode.
     */
    void SetPayloadMode(NbIotNtnPayloadMode mode);

    /**
     * @brief Get current NTN payload mode.
     * @return Payload mode.
     */
    NbIotNtnPayloadMode GetPayloadMode() const;

    /**
     * @brief Set orbit class (NONE, LEO, MEO, GEO).
     * @param orbit Orbit type.
     */
    void SetOrbitType(NbIotNtnOrbitType orbit);

    /**
     * @brief Get orbit class.
     * @return Orbit type.
     */
    NbIotNtnOrbitType GetOrbitType() const;

    /**
     * @brief Check whether NTN mode is active (Transparent or Regenerative).
     * @return True if NTN mode is enabled.
     */
    bool IsNtnEnabled() const;

    /**
     * @brief Set satellite mobility model (LeoCircularOrbitMobilityModel or
     * GeocentricEcefMobilityModel).
     * @param mob Satellite mobility model.
     */
    void SetSatelliteMobility(Ptr<MobilityModel> mob);

    /**
     * @brief Get satellite mobility model.
     * @return Satellite mobility model.
     */
    Ptr<MobilityModel> GetSatelliteMobility() const;

    /**
     * @brief Set ground gateway mobility model (used in Transparent payload mode).
     * @param mob Gateway mobility model.
     */
    void SetGatewayMobility(Ptr<MobilityModel> mob);

    /**
     * @brief Get ground gateway mobility model.
     * @return Gateway mobility model.
     */
    Ptr<MobilityModel> GetGatewayMobility() const;

    /**
     * @brief Set carrier frequency in Hz for Doppler shift calculations.
     * @param freqHz Carrier frequency in Hz.
     */
    void SetCarrierFrequencyHz(double freqHz);

    /**
     * @brief Get carrier frequency in Hz.
     * @return Carrier frequency in Hz.
     */
    double GetCarrierFrequencyHz() const;

    /**
     * @brief Set minimum elevation angle for satellite visibility (degrees).
     * @param deg Minimum elevation angle in degrees.
     */
    void SetMinElevationDeg(double deg);

    /**
     * @brief Get minimum elevation angle (degrees).
     * @return Minimum elevation angle in degrees.
     */
    double GetMinElevationDeg() const;

    /**
     * @brief Enable or disable UE GNSS open-loop TA and Doppler pre-compensation.
     * @param enable True to enable GNSS pre-compensation.
     */
    void SetGnssPreCompensationEnabled(bool enable);

    /**
     * @brief Check if GNSS open-loop pre-compensation is enabled.
     * @return True if enabled.
     */
    bool IsGnssPreCompensationEnabled() const;

    /**
     * @brief Set default HARQ feedback disabling mode for NTN (Rel-17 harq-FeedbackDisabled).
     * @param disabled True to disable HARQ-ACK feedback by default.
     */
    void SetHarqFeedbackDisabledDefault(bool disabled);

    /**
     * @brief Get default HARQ feedback disabled flag.
     * @return True if HARQ feedback is disabled by default.
     */
    bool IsHarqFeedbackDisabledDefault() const;

    /**
     * @brief Compute current one-way feeder link propagation delay (Transparent mode only).
     * @return Feeder link one-way delay (0 in Regenerative or Terrestrial mode).
     */
    Time ComputeFeederOneWayDelay() const;

    /**
     * @brief Compute elevation angle in degrees between two mobility models.
     *
     * Uses GeocentricConstantPositionMobilityModel::GetElevationAngle when available,
     * falling back to ECEF radial geometry otherwise.
     *
     * @param a First mobility model.
     * @param b Second mobility model.
     * @return Elevation angle in degrees (negative means below horizon).
     */
    static double ComputeElevationAngleDeg(Ptr<const MobilityModel> a, Ptr<const MobilityModel> b);

    /**
     * @brief Compute radial Doppler shift (Hz) between transmitter and receiver.
     *
     * Positive Doppler means the distance is decreasing (approaching).
     *
     * @param txPos Tx ECEF position (m).
     * @param txVel Tx ECEF velocity (m/s).
     * @param rxPos Rx ECEF position (m).
     * @param rxVel Rx ECEF velocity (m/s).
     * @param carrierFreqHz Carrier frequency (Hz).
     * @return Doppler shift in Hz.
     */
    static double ComputeDopplerHz(const Vector& txPos,
                                   const Vector& txVel,
                                   const Vector& rxPos,
                                   const Vector& rxVel,
                                   double carrierFreqHz);

    /**
     * @brief Generate a Rel-17 SIB31-NB satellite assistance broadcast structure at current time.
     *
     * @param referenceUeMob Optional reference UE mobility for K_offset sizing.
     * @return Populated NbIotSib31Ntn structure.
     */
    NbIotSib31Ntn GenerateSib31(Ptr<const MobilityModel> referenceUeMob = nullptr) const;

    /**
     * @brief Compute instantaneous NTN link metrics for a given UE.
     *
     * Evaluates service/feeder elevation angles, slant ranges, delays, RTT, and true Doppler.
     * Per 3GPP TR 36.763 Sec. 6.2.1, UL evaluates UE GNSS + SIB31-NB open-loop TA and Doppler
     * pre-compensation (gated by GnssPreCompensationEnabled), whereas DL models closed-loop
     * NPSS/NSSS/NRS AFC and timing tracking independent of UL GNSS pre-compensation or cached
     * SIB31-NB ephemeris.
     *
     * @param ueMob UE mobility model.
     * @param ueCachedSib31 Optional SIB31 cached at the UE (used on UL to model ephemeris aging).
     * @param isUplink True for UL direction (UE -> Sat), false for DL (Sat -> UE).
     * @param carrierFreqHz Override carrier frequency in Hz (0 uses model default).
     * @return Complete NbIotNtnLinkMetrics snapshot.
     */
    NbIotNtnLinkMetrics ComputeLinkMetrics(Ptr<const MobilityModel> ueMob,
                                           const NbIotSib31Ntn* ueCachedSib31 = nullptr,
                                           bool isUplink = true,
                                           double carrierFreqHz = 0.0) const;

    /**
     * @brief Compute recommended cell-specific K_offset (in ms) for scheduling timelines.
     *
     * @param referenceUeMob Optional UE mobility to size K_offset to actual RTT.
     * @return Recommended K_offset in milliseconds.
     */
    uint32_t ComputeRecommendedKOffsetMs(Ptr<const MobilityModel> referenceUeMob = nullptr) const;

    /**
     * @brief Compute off-boresight satellite spot-beam gain rolloff (dB, <= 0) for a UE.
     *
     * Returns 0 dB when Beam3dBWidthDeg <= 0 or BeamCenterLatLon is disabled.
     *
     * @param ueMob UE mobility model.
     * @return Gain rolloff in dB (0 at boresight, negative off-boresight).
     */
    double ComputeBeamRolloffDb(Ptr<const MobilityModel> ueMob) const;

    /**
     * @brief Set fixed beam-center ECEF position for Earth-fixed NTN spot beams.
     * @param beamCenterEcef ECEF position of beam center on Earth surface (m).
     */
    void SetBeamCenterEcef(const Vector& beamCenterEcef);

    /**
     * @brief Assign random stream numbers for GNSS/oscillator error sampling.
     * @param stream Starting stream number.
     * @return Number of streams assigned.
     */
    int64_t AssignStreams(int64_t stream);

  private:
    /**
     * @brief Retrieve ECEF position from a MobilityModel.
     * @param mob MobilityModel pointer.
     * @return ECEF Cartesian position vector in meters.
     */
    static Vector GetEcefPosition(Ptr<const MobilityModel> mob);

    /**
     * @brief Compute Earth gravitational centripetal acceleration at ECEF position r.
     * @param posEcef Satellite ECEF position in meters.
     * @return Centripetal acceleration vector in m/s^2.
     */
    static Vector ComputeOrbitalAccel(const Vector& posEcef);

    /**
     * @brief Compute instantaneous radial Doppler drift rate (Hz/s) between transmitter and
     * receiver.
     *
     * @param txPos Tx ECEF position (m).
     * @param txVel Tx ECEF velocity (m/s).
     * @param txAccel Tx ECEF acceleration (m/s^2).
     * @param rxPos Rx ECEF position (m).
     * @param rxVel Rx ECEF velocity (m/s).
     * @param rxAccel Rx ECEF acceleration (m/s^2).
     * @param carrierFreqHz Carrier frequency (Hz).
     * @return Doppler shift rate d(f_d)/dt in Hz/s.
     */
    static double ComputeDopplerRateHzPerS(const Vector& txPos,
                                           const Vector& txVel,
                                           const Vector& txAccel,
                                           const Vector& rxPos,
                                           const Vector& rxVel,
                                           const Vector& rxAccel,
                                           double carrierFreqHz);

    NbIotNtnPayloadMode m_payloadMode;       ///< Terrestrial / Transparent / Regenerative
    NbIotNtnOrbitType m_orbitType;           ///< None / LEO / MEO / GEO
    Ptr<MobilityModel> m_satelliteMobility;  ///< Satellite mobility model
    Ptr<MobilityModel> m_gatewayMobility;    ///< Ground gateway mobility (Transparent mode)
    double m_carrierFrequencyHz;             ///< Nominal carrier frequency (Hz)
    double m_minElevationDeg;                ///< Minimum elevation angle for visibility (deg)
    bool m_gnssPreCompEnabled;               ///< Enable UE GNSS open-loop UL TA & Doppler pre-comp
    double m_gnssPositionErrorStdM;          ///< UE GNSS positioning error std-dev (m)
    double m_oscillatorDriftPpm;             ///< UE local oscillator residual drift (ppm)
    Time m_dlAfcTrackingPeriod;              ///< DL closed-loop AFC update interval (NPSS/NSSS/NRS)
    bool m_feederDopplerPreCompEnabled;      ///< Gateway pre-compensates feeder Doppler
    Time m_ulSyncValidityDuration;           ///< Rel-17 ul-SyncValidityDuration
    uint32_t m_kOffsetMarginMs;              ///< Extra safety margin on K_offset (ms)
    uint32_t m_fixedKOffsetMs;               ///< Explicit K_offset override (0 = auto)
    bool m_harqFeedbackDisabledDefault;      ///< Default Rel-17 harq-FeedbackDisabled
    double m_beam3dBWidthDeg;                ///< Optional spot-beam 3dB beamwidth (0 = disabled)
    bool m_hasBeamCenter;                    ///< True if Earth-fixed beam center is configured
    Vector m_beamCenterEcef;                 ///< Earth-fixed beam center in ECEF (m)
    Ptr<NormalRandomVariable> m_normalRng;   ///< Normal RNG for GNSS/oscillator residuals
};

} // namespace ns3

#endif /* NB_IOT_NTN_MODEL_H */
