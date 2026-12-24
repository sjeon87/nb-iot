/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef NB_IOT_ENERGY_MODEL_H
#define NB_IOT_ENERGY_MODEL_H

#include "nb-iot-common.h"

#include "ns3/device-energy-model.h"
#include "ns3/energy-source.h"
#include "ns3/nstime.h"
#include "ns3/traced-value.h"

namespace ns3
{

class NbIotUePhy;

/**
 * @ingroup nb-iot
 * @brief State-based NB-IoT UE energy consumption model integrated with ns-3 energy framework.
 *
 * Tracks TX, RX, Active-Idle, HD-FDD Switching, eDRX sleep, and PSM deep-sleep energy
 * consumption in Joules and deducts energy from the attached ns3::energy::EnergySource.
 */
class NbIotUeEnergyModel : public energy::DeviceEnergyModel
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
    NbIotUeEnergyModel();

    /**
     * @brief Destructor.
     */
    ~NbIotUeEnergyModel() override;

    void DoDispose() override;

    // DeviceEnergyModel overrides
    void SetEnergySource(Ptr<energy::EnergySource> source) override;
    double GetTotalEnergyConsumption() const override;
    void ChangeState(int newState) override;
    void HandleEnergyDepletion() override;
    void HandleEnergyRecharged() override;
    void HandleEnergyChanged() override;

    /**
     * @brief Connect this energy model to an NbIotUePhy's PhyState trace source.
     * @param phy Target UE PHY.
     */
    void AttachToPhy(Ptr<NbIotUePhy> phy);

    /**
     * @brief Callback compatible with NbIotPhy::PhyState trace source.
     * @param oldState Previous PHY state.
     * @param newState New PHY state.
     */
    void OnPhyStateChange(NbIotPhyState oldState, NbIotPhyState newState);

    /**
     * @brief Get current PHY state tracked by this energy model.
     * @return Current NbIotPhyState.
     */
    NbIotPhyState GetCurrentState() const;

    /**
     * @brief Check whether battery has been depleted.
     * @return True if depleted.
     */
    bool IsEnergyDepleted() const;

    /// Get cumulative TX energy consumed (J). @return Energy in Joules.
    double GetTxEnergyJ() const;
    /// Get cumulative RX energy consumed (J). @return Energy in Joules.
    double GetRxEnergyJ() const;
    /// Get cumulative Active-Idle energy consumed (J). @return Energy in Joules.
    double GetIdleEnergyJ() const;
    /// Get cumulative HD-FDD Switching energy consumed (J). @return Energy in Joules.
    double GetSwitchingEnergyJ() const;
    /// Get cumulative eDRX sleep energy consumed (J). @return Energy in Joules.
    double GetEdrxEnergyJ() const;
    /// Get cumulative PSM deep-sleep energy consumed (J). @return Energy in Joules.
    double GetPsmEnergyJ() const;

    /// Set TX current draw in Amperes. @param currentA Current in A.
    void SetTxCurrentA(double currentA);
    /// Set RX current draw in Amperes. @param currentA Current in A.
    void SetRxCurrentA(double currentA);
    /// Set Active-Idle current draw in Amperes. @param currentA Current in A.
    void SetIdleCurrentA(double currentA);
    /// Set eDRX sleep current draw in Amperes. @param currentA Current in A.
    void SetEdrxSleepCurrentA(double currentA);
    /// Set PSM deep-sleep current draw in Amperes. @param currentA Current in A.
    void SetPsmSleepCurrentA(double currentA);

  private:
    double DoGetCurrentA() const override;

    /**
     * @brief Get current draw (A) for a specific NbIotPhyState.
     * @param state PHY state.
     * @return Current draw in Amperes.
     */
    double GetCurrentForState(NbIotPhyState state) const;

    /**
     * @brief Account for energy consumed since m_lastUpdateTime.
     */
    void UpdateEnergy();

    Ptr<energy::EnergySource> m_source;       ///< Attached energy source
    NbIotPhyState m_currentState;             ///< Current PHY state
    Time m_lastUpdateTime;                    ///< Timestamp of last energy integration
    bool m_depleted;                          ///< True if energy source depleted

    double m_txCurrentA;                      ///< TX current (A), default 220 mA
    double m_rxCurrentA;                      ///< RX current (A), default 46 mA
    double m_idleCurrentA;                    ///< Active-Idle current (A), default 6 mA
    double m_switchingCurrentA;               ///< HD-FDD switch current (A), default 20 mA
    double m_edrxSleepCurrentA;               ///< eDRX sleep current (A), default 40 uA
    double m_psmSleepCurrentA;                ///< PSM deep sleep current (A), default 3 uA

    TracedValue<double> m_totalEnergyJ;       ///< Cumulative total energy (J)
    double m_txEnergyJ;                       ///< Cumulative TX energy (J)
    double m_rxEnergyJ;                       ///< Cumulative RX energy (J)
    double m_idleEnergyJ;                     ///< Cumulative Active-Idle energy (J)
    double m_switchingEnergyJ;                ///< Cumulative Switching energy (J)
    double m_edrxEnergyJ;                     ///< Cumulative eDRX sleep energy (J)
    double m_psmEnergyJ;                      ///< Cumulative PSM deep-sleep energy (J)
};

} // namespace ns3

#endif /* NB_IOT_ENERGY_MODEL_H */
