/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef NB_IOT_RRC_H
#define NB_IOT_RRC_H

#include "nb-iot-common.h"

#include "ns3/callback.h"
#include "ns3/event-id.h"
#include "ns3/object.h"
#include "ns3/traced-callback.h"

namespace ns3
{

class NbIotUePhy;

/**
 * @ingroup nb-iot
 * @brief Lightweight NB-IoT UE RRC controller managing connection lifecycle, PSM/eDRX power
 * saving, and Rel-17 NTN ephemeris/visibility tracking.
 */
class NbIotUeRrc : public Object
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
    NbIotUeRrc();

    /**
     * @brief Destructor.
     */
    ~NbIotUeRrc() override;

    void DoDispose() override;

    /**
     * @brief Bind UE PHY for sleep/wake control.
     * @param phy UE PHY instance.
     */
    void SetPhy(Ptr<NbIotUePhy> phy);

    /**
     * @brief Set the serving cell ID and reset cached serving-cell measurements when changed.
     *
     * Synchronizes the bound UE PHY cell ID when present so RRC and PHY remain aligned per
     * 3GPP TS 36.304 Sec. 5.2.3 and TS 36.331 Sec. 5.2.2.
     *
     * @param cellId Serving cell identifier.
     */
    void SetServingCellId(uint16_t cellId);

    /**
     * @brief Get the current serving cell ID (synchronized with bound UE PHY when present).
     *
     * @return Current serving cell identifier.
     */
    uint16_t GetServingCellId() const;

    /**
     * @brief Get current RRC state.
     * @return NbIotRrcState.
     */
    NbIotRrcState GetState() const;

    /**
     * @brief Notify RRC that UE is starting Random Access.
     */
    void NotifyRaStarted();

    /**
     * @brief Notify RRC that Random Access succeeded and RRC connection is established.
     * @param rnti Assigned C-RNTI.
     */
    void NotifyConnected(uint16_t rnti);

    /**
     * @brief Notify RRC that Random Access failed (returns to RRC_IDLE).
     */
    void NotifyRaFailed();

    /**
     * @brief Notify RRC of UL/DL data activity to reset the RRC inactivity timer.
     */
    void NotifyDataActivity();

    /**
     * @brief Wake UE from PSM/eDRX for Mobile-Originated (MO) UL traffic or paging.
     */
    void WakeForData();

    /**
     * @brief Release RRC connection to RRC_IDLE and start T3324 / eDRX timers.
     */
    void ReleaseToIdle();

    /**
     * @brief Process a received NPBCH/SIB31-NB beacon update (visibility & cell reselection).
     *
     * @param cellId Transmitting cell ID.
     * @param rsrpDbm Measured RSRP in dBm.
     * @param sib31 Rel-17 SIB31 ephemeris (valid in NTN mode).
     * @param visible True if satellite is above minimum elevation.
     */
    void HandleBeaconUpdate(uint16_t cellId,
                            double rsrpDbm,
                            const NbIotSib31Ntn& sib31,
                            bool visible);

    /// Enable or disable PSM (T3324 + T3412). @param enable True to enable PSM.
    void SetPsmEnabled(bool enable);
    /// Check if PSM is enabled. @return True if enabled.
    bool IsPsmEnabled() const;

    /// Enable or disable eDRX (PTW + eDRX cycle). @param enable True to enable eDRX.
    void SetEdrxEnabled(bool enable);
    /// Check if eDRX is enabled. @return True if enabled.
    bool IsEdrxEnabled() const;

    /// Set RRC inactivity timer before releasing to IDLE. @param t Duration.
    void SetInactivityTimer(Time t);
    /// Set PSM Active Timer T3324. @param t Duration.
    void SetT3324(Time t);
    /// Set PSM Periodic TAU Timer T3412. @param t Duration.
    void SetT3412(Time t);
    /// Set eDRX cycle duration. @param t Duration.
    void SetEdrxCycle(Time t);
    /// Set eDRX Paging Time Window (PTW) duration. @param t Duration.
    void SetEdrxPtw(Time t);

    /// Check if NTN satellite is currently visible. @return True if visible.
    bool IsSatelliteVisible() const;

    /// Callback invoked when RRC releases connection (notifies MAC to clear RNTI/HARQ).
    typedef Callback<void> RrcReleaseCallback;
    /// Callback invoked when cell reselection selects a new serving cell ID.
    typedef Callback<void, uint16_t> CellReselectionCallback;

    /// Set RRC release callback. @param cb Callback.
    void SetRrcReleaseCallback(RrcReleaseCallback cb);
    /// Set cell reselection callback. @param cb Callback.
    void SetCellReselectionCallback(CellReselectionCallback cb);

    /**
     * @brief TracedCallback signature for RRC state transitions.
     * @param oldState Previous RRC state.
     * @param newState New RRC state.
     */
    typedef void (*RrcStateTracedCallback)(NbIotRrcState oldState, NbIotRrcState newState);

    /**
     * @brief TracedCallback signature for NTN satellite visibility changes.
     * @param cellId Serving cell ID.
     * @param visible New visibility state.
     */
    typedef void (*VisibilityTracedCallback)(uint16_t cellId, bool visible);

  private:
    void SetState(NbIotRrcState newState);
    void CancelPowerTimers();
    void OnInactivityTimeout();
    void OnT3324Expired();
    void OnT3412Expired();
    void EnterEdrxPtw();
    void EnterEdrxSleep();

    /**
     * @brief Reconcile serving cell ID and cached measurements if bound UE PHY changed cells.
     */
    void SyncServingCellFromPhy();

    Ptr<NbIotUePhy> m_phy;           ///< Bound UE PHY
    NbIotRrcState m_state;           ///< Current RRC state
    uint16_t m_servingCellId;        ///< Current serving cell ID
    double m_servingRsrpDbm;         ///< Last RSRP of serving cell
    bool m_hasServingRsrp;           ///< True once serving cell RSRP has been measured
    bool m_satelliteVisible;         ///< Current satellite visibility

    bool m_psmEnabled;               ///< Enable Power Saving Mode
    bool m_edrxEnabled;              ///< Enable extended DRX
    Time m_inactivityTimer;          ///< Connected-mode inactivity timer
    Time m_t3324;                    ///< PSM Active Timer T3324
    Time m_t3412;                    ///< PSM Periodic TAU Timer T3412
    Time m_edrxCycle;                ///< eDRX cycle length
    Time m_edrxPtw;                  ///< eDRX Paging Time Window length

    EventId m_inactivityEvent;       ///< Scheduled inactivity timeout
    EventId m_t3324Event;            ///< Scheduled T3324 expiry
    EventId m_t3412Event;            ///< Scheduled T3412 expiry
    EventId m_edrxEvent;             ///< Scheduled eDRX PTW/sleep toggle

    RrcReleaseCallback m_releaseCb;            ///< MAC release callback
    CellReselectionCallback m_reselectionCb;   ///< Cell reselection callback

    TracedCallback<NbIotRrcState, NbIotRrcState> m_stateTrace; ///< RRC state trace
    TracedCallback<uint16_t, bool> m_visibilityTrace;          ///< NTN visibility trace
};

} // namespace ns3

#endif /* NB_IOT_RRC_H */
