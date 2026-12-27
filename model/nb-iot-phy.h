/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef NB_IOT_PHY_H
#define NB_IOT_PHY_H

#include "nb-iot-common.h"
#include "nb-iot-error-model.h"
#include "nb-iot-ntn-model.h"
#include "nb-iot-spectrum-signal-parameters.h"

#include "ns3/antenna-model.h"
#include "ns3/callback.h"
#include "ns3/event-id.h"
#include "ns3/mobility-model.h"
#include "ns3/net-device.h"
#include "ns3/spectrum-channel.h"
#include "ns3/spectrum-phy.h"
#include "ns3/traced-callback.h"

#include <cstdint>
#include <list>
#include <optional>
#include <utility>
#include <vector>

namespace ns3
{

/**
 * @ingroup nb-iot
 * @brief Base SpectrumPhy implementation shared by NbIotEnbPhy and NbIotUePhy.
 */
class NbIotPhy : public SpectrumPhy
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
    NbIotPhy();

    /**
     * @brief Destructor.
     */
    ~NbIotPhy() override;

    void DoDispose() override;

    // SpectrumPhy overrides
    void SetDevice(Ptr<NetDevice> d) override;
    Ptr<NetDevice> GetDevice() const override;
    void SetMobility(Ptr<MobilityModel> m) override;
    Ptr<MobilityModel> GetMobility() const override;
    void SetChannel(Ptr<SpectrumChannel> c) override;
    Ptr<const SpectrumModel> GetRxSpectrumModel() const override;
    Ptr<Object> GetAntenna() const override;

    /**
     * @brief Set the antenna model for this PHY.
     * @param antenna Antenna model.
     */
    void SetAntenna(Ptr<AntennaModel> antenna);

    /**
     * @brief Set separate TX SpectrumChannel (FDD architecture).
     * @param txChannel TX SpectrumChannel.
     */
    void SetTxChannel(Ptr<SpectrumChannel> txChannel);

    /**
     * @brief Get TX SpectrumChannel.
     * @return TX SpectrumChannel pointer.
     */
    Ptr<SpectrumChannel> GetTxChannel() const;

    /**
     * @brief Get RX SpectrumChannel.
     * @return RX SpectrumChannel pointer.
     */
    Ptr<SpectrumChannel> GetRxChannel() const;

    /**
     * @brief Set PHY L2S error model.
     * @param errorModel NbIotErrorModel instance.
     */
    void SetErrorModel(Ptr<NbIotErrorModel> errorModel);

    /**
     * @brief Get PHY L2S error model.
     * @return NbIotErrorModel instance.
     */
    Ptr<NbIotErrorModel> GetErrorModel() const;

    /**
     * @brief Set NTN geometry/Doppler/TA model (optional; nullptr or TERRESTRIAL for terrestrial).
     * @param ntnModel NbIotNtnModel instance.
     */
    void SetNtnModel(Ptr<NbIotNtnModel> ntnModel);

    /**
     * @brief Get NTN model.
     * @return NbIotNtnModel instance.
     */
    Ptr<NbIotNtnModel> GetNtnModel() const;

    /**
     * @brief Set serving cell ID.
     * @param cellId Cell identifier.
     */
    virtual void SetCellId(uint16_t cellId);

    /**
     * @brief Get serving cell ID.
     * @return Cell identifier.
     */
    uint16_t GetCellId() const;

    /**
     * @brief Set downlink carrier center frequency in Hz.
     * @param freqHz DL center frequency in Hz.
     */
    virtual void SetDlCenterFrequencyHz(double freqHz);

    /**
     * @brief Get downlink carrier center frequency in Hz.
     * @return DL center frequency in Hz.
     */
    double GetDlCenterFrequencyHz() const;

    /**
     * @brief Set uplink carrier center frequency in Hz.
     * @param freqHz UL center frequency in Hz.
     */
    virtual void SetUlCenterFrequencyHz(double freqHz);

    /**
     * @brief Get uplink carrier center frequency in Hz.
     * @return UL center frequency in Hz.
     */
    double GetUlCenterFrequencyHz() const;

    /**
     * @brief Set transmit power in dBm.
     * @param txPowerDbm TX power in dBm.
     */
    void SetTxPowerDbm(double txPowerDbm);

    /**
     * @brief Get transmit power in dBm.
     * @return TX power in dBm.
     */
    double GetTxPowerDbm() const;

    /**
     * @brief Set receiver noise figure in dB.
     * @param noiseFigureDb Noise figure in dB.
     */
    void SetNoiseFigureDb(double noiseFigureDb);

    /**
     * @brief Get receiver noise figure in dB.
     * @return Noise figure in dB.
     */
    double GetNoiseFigureDb() const;

    /**
     * @brief Set NB-IoT deployment mode (Standalone, Guard-band, In-band).
     * @param mode Deployment mode.
     */
    void SetDeploymentMode(NbIotDeploymentMode mode);

    /**
     * @brief Get NB-IoT deployment mode.
     * @return Deployment mode.
     */
    NbIotDeploymentMode GetDeploymentMode() const;

    /**
     * @brief Get current PHY state.
     * @return Current NbIotPhyState.
     */
    NbIotPhyState GetState() const;

    /**
     * @brief TracedCallback signature for PHY state transitions.
     * @param oldState Previous state.
     * @param newState New state.
     */
    typedef void (*PhyStateTracedCallback)(NbIotPhyState oldState, NbIotPhyState newState);

    /**
     * @brief TracedCallback signature for reception evaluations.
     * @param cellId Cell ID.
     * @param rnti Target or source RNTI.
     * @param channel Channel type.
     * @param sinrDb Effective combined SINR in dB.
     * @param bler Computed error probability.
     * @param success True if decoded successfully.
     */
    typedef void (*PhyRxTracedCallback)(uint16_t cellId,
                                        uint16_t rnti,
                                        NbIotChannelType channel,
                                        double sinrDb,
                                        double bler,
                                        bool success);

  protected:
    /**
     * @brief Active incoming burst tracked for interference and collision evaluation.
     */
    struct ActiveReception
    {
        uint64_t rxId{0};                             ///< Unique reception ID
        Ptr<NbIotSpectrumSignalParameters> params{};  ///< Incoming signal params
        uint8_t rxStartBand{0};                       ///< Start band index in RX SpectrumModel
        uint8_t rxNumBands{1};                        ///< Number of bands in RX SpectrumModel
        Time startTime{Seconds(0)};                   ///< Arrival start time
        Time endTime{Seconds(0)};                     ///< Arrival end time
        bool collided{false};                         ///< True if NPRACH preamble collided
        bool dlDciAuthorized{false};                  ///< True if non-SI NPDSCH matched DL DCI
        bool demodulable{true};                       ///< True if burst is actively demodulated
        Time lastInterfUpdateTime{Seconds(0)};        ///< Last timestamp of interference integration
        double interferenceEnergyJ{0.0};              ///< Time-integrated interference energy (J)
        EventId endEvent{};                           ///< Scheduled EndRx event
    };

    /**
     * @brief Transition PHY state and invoke state trace callback.
     * @param newState Target PHY state.
     */
    void SetState(NbIotPhyState newState);

    /**
     * @brief Rebuild RX SpectrumModel and thermal noise PSD after frequency/NF changes.
     * @param rxCenterFreqHz Receiver carrier center frequency in Hz.
     * @param rxScs Receiver SpectrumModel subcarrier spacing.
     */
    void UpdateRxSpectrumModel(double rxCenterFreqHz, NbIotSubcarrierSpacing rxScs);

    /**
     * @brief Map signal tone range [startTone, numTones) to receiver SpectrumModel band range.
     *
     * @param sigScs Signal subcarrier spacing.
     * @param sigStartTone Signal start tone.
     * @param sigNumTones Signal tone count.
     * @param rxScs Receiver grid subcarrier spacing.
     * @param outStartBand Output start band index.
     * @param outNumBands Output band count.
     */
    static void MapSignalBandsToRxGrid(NbIotSubcarrierSpacing sigScs,
                                       uint8_t sigStartTone,
                                       uint8_t sigNumTones,
                                       NbIotSubcarrierSpacing rxScs,
                                       uint8_t& outStartBand,
                                       uint8_t& outNumBands);

    /**
     * @brief Compute NTN spot-beam gain roll-off (dB) for an incoming burst at this receiver
     * (3GPP TR 38.811 Sec. 6.4.1 / TR 36.763).
     *
     * On downlink, the directional spot beam resides at the transmitting satellite cell, so the
     * transmitting PHY's NTN model is evaluated toward this UE's mobility. On uplink, the
     * directional spot beam resides at this receiving satellite cell, so this eNB's NTN model is
     * evaluated toward the transmitting UE's mobility regardless of the UE's serving cell.
     *
     * @param params Incoming signal parameters.
     * @return Beam gain roll-off in dB (<= 0 dB in NTN spot-beam mode, 0 dB otherwise).
     */
    double ComputeRxBeamRolloffDb(const NbIotSpectrumSignalParameters& params) const;

    /**
     * @brief Compute instantaneous overlapping co-channel interference power (W) from other
     * active bursts, applying each interferer's NTN spot-beam roll-off.
     *
     * Same-cell downlink channels (NPSS/NSSS, NPBCH, NPDCCH, NPDSCH) are orthogonally
     * multiplexed on the serving cell's 180 kHz carrier (3GPP TS 36.211 Sec. 10.2) and are
     * excluded from intra-cell self-interference, while inter-cell DL and both intra- and
     * inter-cell UL bursts are summed as co-channel interferers.
     *
     * @param target Reception being evaluated.
     * @return Total instantaneous interfering power in Watts over target's active bands.
     */
    double ComputeInterferenceWatts(const ActiveReception& target) const;

    /**
     * @brief Integrate piecewise-constant overlapping interference energy up to @p now for all
     * active receptions before the active reception set changes.
     *
     * @param now Current simulation timestamp.
     */
    void IntegrateActiveInterference(Time now);

    /**
     * @brief Remove an active reception by rxId.
     * @param rxId Reception ID.
     */
    void RemoveActiveReception(uint64_t rxId);

    Ptr<NetDevice> m_device;                 ///< Owning NetDevice
    Ptr<MobilityModel> m_mobility;           ///< Local node MobilityModel
    Ptr<SpectrumChannel> m_rxChannel;        ///< RX SpectrumChannel
    Ptr<SpectrumChannel> m_txChannel;        ///< TX SpectrumChannel
    Ptr<AntennaModel> m_antenna;             ///< AntennaModel
    Ptr<SpectrumModel> m_rxSpectrumModel;    ///< RX SpectrumModel
    Ptr<SpectrumValue> m_noisePsd;           ///< Thermal noise PSD (W/Hz)
    double m_rxCenterFreqHz;                 ///< Active RX carrier center frequency (Hz)
    NbIotSubcarrierSpacing m_rxScs;          ///< Active RX SpectrumModel subcarrier spacing
    Ptr<NbIotErrorModel> m_errorModel;       ///< L2S error model
    Ptr<NbIotNtnModel> m_ntnModel;           ///< Optional NTN model
    uint16_t m_cellId;                       ///< Cell ID
    double m_dlCenterFreqHz;                 ///< DL carrier center frequency (Hz)
    double m_ulCenterFreqHz;                 ///< UL carrier center frequency (Hz)
    double m_txPowerDbm;                     ///< TX power (dBm)
    double m_noiseFigureDb;                  ///< Receiver noise figure (dB)
    NbIotDeploymentMode m_deploymentMode;    ///< Standalone / Guard-band / In-band
    NbIotPhyState m_state;                   ///< Current PHY state
    uint64_t m_nextRxId;                     ///< Monotonic reception ID counter
    std::list<ActiveReception> m_activeRx;   ///< Currently overlapping RX bursts

    TracedCallback<NbIotPhyState, NbIotPhyState> m_stateTrace; ///< PHY state trace
    TracedCallback<uint16_t, uint16_t, NbIotChannelType, double, double, bool>
        m_rxTrace; ///< PHY reception outcome trace
};

/**
 * @ingroup nb-iot
 * @brief NB-IoT eNB (Terrestrial or NTN Satellite/Gateway) physical layer.
 *
 * Transmits DL channels (NPBCH for MIB-NB, NPDSCH for SIB31-NB SI and DL-SCH data, and NPDCCH)
 * on the DL channel using non-overlapping TDM serialization, and receives UL channels (NPRACH,
 * NPUSCH Format 1, NPUSCH Format 2) on the UL channel.
 *
 * In NTN Transparent mode, GetMobility() returns the satellite mobility for service-link
 * propagation/pathloss, while feeder-link one-way delay is explicitly applied on both DL TX
 * and UL RX delivery to MAC.
 */
class NbIotEnbPhy : public NbIotPhy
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
    NbIotEnbPhy();

    /**
     * @brief Destructor.
     */
    ~NbIotEnbPhy() override;

    void DoInitialize() override;
    void DoDispose() override;

    /**
     * @brief Returns satellite mobility in NTN mode (radiating point) or eNB mobility in
     * terrestrial mode.
     * @return MobilityModel used by SpectrumChannel for service link propagation.
     */
    Ptr<MobilityModel> GetMobility() const override;

    void StartRx(Ptr<SpectrumSignalParameters> params) override;

    void SetUlCenterFrequencyHz(double freqHz) override;

    /**
     * @brief Initialize spectrum models and start periodic NPBCH (MIB-NB) and NTN SIB31-NB
     * (broadcast NPDSCH) transmissions.
     */
    void StartOperation();

    /**
     * @brief Transmit a downlink NPDCCH DCI burst.
     *
     * @param dci DCI structure to transmit.
     * @param repetitions NPDCCH repetition factor R.
     */
    void SendNpdcch(const NbIotDci& dci, uint16_t repetitions);

    /**
     * @brief Transmit a downlink NPDSCH transport block burst.
     *
     * @param dci Associated DL DCI assignment.
     * @param packet MAC PDU packet.
     */
    void SendNpdsch(const NbIotDci& dci, Ptr<Packet> packet);

    /**
     * @brief Atomically reserve and schedule a downlink NPDCCH DCI burst at or after txStart
     * under a single feeder-delay epoch.
     *
     * @param txStart Earliest candidate submission time at eNB MAC.
     * @param dci DCI structure to transmit.
     * @param repetitions NPDCCH repetition factor R.
     */
    void ScheduleNpdcch(Time txStart, const NbIotDci& dci, uint16_t repetitions);

    /**
     * @brief Atomically reserve and schedule a paired [NPDCCH, k0, NPDSCH] downlink transmission
     * at or after txStart under a single feeder-delay epoch (3GPP TS 36.213 Sec. 16.4.1 / TR
     * 36.763 Sec. 6.2.1).
     *
     * Books both the NPDCCH and NPDSCH air slots together and protects the combined
     * [NPDCCH, k0, NPDSCH] window against intervening broadcasts so Transparent NTN feeder-delay
     * drift never splits NPDSCH from its NPDCCH k0 timing contract.
     *
     * @param txStart Earliest candidate submission time at eNB MAC.
     * @param dci Associated DL scheduling DCI assignment.
     * @param pdcchRepetitions NPDCCH repetition factor R.
     * @param pdschPacket MAC PDU packet carried on NPDSCH.
     */
    void ScheduleDlPair(Time txStart,
                        const NbIotDci& dci,
                        uint16_t pdcchRepetitions,
                        Ptr<Packet> pdschPacket);

    /**
     * @brief Broadcast NPBCH (MIB-NB / NRSRP reference) and, in NTN mode, a separate
     * non-overlapping SIB31-NB System Information burst on broadcast NPDSCH.
     */
    void SendBroadcastBeacon();

    /**
     * @brief Broadcast Rel-17 NTN SIB31-NB System Information on NPDSCH (SI-RNTI) per 3GPP
     * TS 36.331 when NTN mode is enabled.
     */
    void SendSib31();

    /**
     * @brief Find the earliest eNB submission time at or after earliestStart for which a DL
     * transmission of the given duration does not overlap any already-booked PHY DL air slots
     * or MAC-reserved DL windows.
     *
     * @param earliestStart Earliest candidate submission time at eNB MAC.
     * @param duration Required DL window duration.
     * @return Earliest collision-free submission time at eNB MAC.
     */
    Time FindNextFreeDlTime(Time earliestStart, Time duration) const;

    /**
     * @brief Record a MAC-scheduled DL window with a locked Transparent NTN feeder-delay epoch
     * so periodic broadcasts defer around active [NPDCCH, k0, NPDSCH] reservations and subsequent
     * SendNpdcch()/SendNpdsch() calls inside the window remain aligned with the reserved air slot.
     *
     * @param startTime Reserved DL window start time at eNB MAC.
     * @param endTime Reserved DL window end time at eNB MAC.
     */
    void ReserveMacDlWindow(Time startTime, Time endTime);

    /// Callback invoked when an NPRACH preamble is successfully detected.
    /// Args: (imsi, preambleId, ceLevel, sinrDb, residualTimingErrorUs)
    typedef Callback<void, uint64_t, uint32_t, NbIotCoverageLevel, double, double>
        NprachRxCallback;

    /// Callback invoked when an NPUSCH Format 1 UL transport block is received.
    /// Args: (rnti, harqProcessId, ndi, packet, success, sinrDb)
    typedef Callback<void, uint16_t, uint8_t, bool, Ptr<Packet>, bool, double> NpuschF1RxCallback;

    /// Callback invoked when an NPUSCH Format 2 DL HARQ-ACK/NACK is received.
    /// Args: (rnti, harqProcessId, ack, success)
    typedef Callback<void, uint16_t, uint8_t, bool, bool> NpuschF2RxCallback;

    /// Callback to retrieve prior UL HARQ Chase-combining SINR for (rnti, harqId, ndi).
    typedef Callback<double, uint16_t, uint8_t, bool> GetUlHarqPriorSinrCallback;

    /// Callback to update UL HARQ Chase-combining state for (rnti, harqId, ndi, combSinr, ok).
    typedef Callback<void, uint16_t, uint8_t, bool, double, bool> UpdateUlHarqSinrCallback;

    /// Set NPRACH reception callback. @param cb Callback.
    void SetNprachRxCallback(NprachRxCallback cb);
    /// Set NPUSCH Format 1 reception callback. @param cb Callback.
    void SetNpuschF1RxCallback(NpuschF1RxCallback cb);
    /// Set NPUSCH Format 2 reception callback. @param cb Callback.
    void SetNpuschF2RxCallback(NpuschF2RxCallback cb);
    /// Set UL HARQ prior SINR callback. @param cb Callback.
    void SetGetUlHarqPriorSinrCallback(GetUlHarqPriorSinrCallback cb);
    /// Set UL HARQ update SINR callback. @param cb Callback.
    void SetUpdateUlHarqSinrCallback(UpdateUlHarqSinrCallback cb);

    /**
     * @brief Get count of detected NPRACH preamble collisions.
     * @return Collision count.
     */
    uint64_t GetNprachCollisionCount() const;

    /**
     * @brief TracedCallback signature for NPRACH collisions.
     * @param cellId Cell ID.
     * @param preambleId Colliding preamble index.
     */
    typedef void (*NprachCollisionTracedCallback)(uint16_t cellId, uint32_t preambleId);

  private:
    /**
     * @brief MAC-reserved DL window pairing eNB MAC timestamps with their booked air-time epoch.
     */
    struct MacDlReservation
    {
        Time macStart{Seconds(0)};    ///< Reserved window start in eNB MAC time
        Time macEnd{Seconds(0)};      ///< Reserved window end in eNB MAC time
        Time airStart{Seconds(0)};    ///< Reserved window start on the DL air interface
        Time airEnd{Seconds(0)};      ///< Reserved window end on the DL air interface
        Time feederDelay{Seconds(0)}; ///< Feeder one-way delay epoch locked at reservation time
    };

    /**
     * @brief Build signal parameters for a downlink NPDCCH DCI burst.
     *
     * @param dci DCI structure to transmit.
     * @param repetitions NPDCCH repetition factor R.
     * @return Prepared NPDCCH signal parameters.
     */
    Ptr<NbIotSpectrumSignalParameters> CreateNpdcchSignalParams(const NbIotDci& dci,
                                                                uint16_t repetitions);

    /**
     * @brief Build signal parameters for a downlink NPDSCH transport block burst.
     *
     * @param dci Associated DL DCI assignment.
     * @param packet MAC PDU packet.
     * @return Prepared NPDSCH signal parameters.
     */
    Ptr<NbIotSpectrumSignalParameters> CreateNpdschSignalParams(const NbIotDci& dci,
                                                                Ptr<Packet> packet);

    /**
     * @brief Compute current Transparent NTN one-way feeder-link delay (0 in terrestrial or
     * Regenerative NTN mode).
     *
     * @return Current feeder-link one-way delay.
     */
    Time GetCurrentFeederOneWayDelay() const;

    /**
     * @brief Prune expired MAC DL reservations whose air-time end is at or before cutoff.
     *
     * @param cutoff Time threshold; reservations with airEnd <= cutoff are removed.
     */
    void PruneExpiredMacReservations(Time cutoff);

    /**
     * @brief Insert a MAC DL reservation into m_macReservedSlots sorted by airStart.
     *
     * @param reservation MAC DL reservation to insert.
     */
    void InsertMacReservation(const MacDlReservation& reservation);

    /**
     * @brief Look up a locked feeder-delay epoch for a MAC-scheduled DL burst whose eNB MAC
     * interval [macStart, macStart + duration] lies within an active MacDlReservation.
     *
     * @param macStart Candidate burst start time at eNB MAC.
     * @param duration Burst duration.
     * @return Locked feeder-link one-way delay if covered by a reservation, else std::nullopt.
     */
    std::optional<Time> FindLockedFeederDelay(Time macStart, Time duration) const;

    /**
     * @brief Schedule or immediately invoke DispatchDlTx for a booked air-time slot.
     *
     * @param params Prepared DL signal parameters.
     * @param airStart Booked air-time start timestamp.
     * @param now Current simulation timestamp.
     * @param deferZeroDelay If true, schedule zero-delay dispatch asynchronously on Simulator.
     */
    void ScheduleDlDispatch(Ptr<NbIotSpectrumSignalParameters> params,
                            Time airStart,
                            Time now,
                            bool deferZeroDelay);

    /**
     * @brief Serialize a prepared DL burst onto the next non-overlapping air-time slot on
     * m_txChannel (accounting for Transparent mode feeder delay when applicable).
     *
     * @param params Prepared DL signal parameters.
     * @param respectMacReservations If true, also avoid overlapping MAC-reserved DL windows.
     */
    void EnqueueDlTx(Ptr<NbIotSpectrumSignalParameters> params, bool respectMacReservations);

    /**
     * @brief Find the earliest air-time start >= earliestStart where [start, start + duration)
     * does not overlap booked DL air slots (and optionally MAC-reserved DL windows).
     *
     * @param earliestStart Earliest candidate air-time start.
     * @param duration Burst or window duration.
     * @param respectMacReservations Whether to avoid MAC-reserved DL windows as well.
     * @return Earliest collision-free air-time start.
     */
    Time FindFreeAirSlot(Time earliestStart, Time duration, bool respectMacReservations) const;

    /**
     * @brief Dispatch a prepared DL burst onto m_txChannel at its serialized air-time slot.
     * @param params Prepared DL signal parameters.
     */
    void DispatchDlTx(Ptr<NbIotSpectrumSignalParameters> params);

    /**
     * @brief Complete reception of an UL burst and evaluate SINR/BLER/collision.
     * @param rxId Reception ID.
     */
    void EndRx(uint64_t rxId);

    /**
     * @brief Periodic timer handler that triggers broadcast transmission and reschedules.
     */
    void OnBeaconTimer();

    /**
     * @brief Schedule the next periodic NPBCH (and NTN SIB31-NB) broadcast.
     */
    void ScheduleNextBeacon();

    /**
     * @brief Deliver detected NPRACH preamble to MAC (possibly delayed by feeder link).
     * @param imsi UE IMSI.
     * @param preambleId NPRACH preamble ID.
     * @param ceLevel Coverage enhancement level.
     * @param sinrDb Combined SINR in dB.
     * @param timingErrUs Residual timing error in us.
     */
    void DeliverNprachToMac(uint64_t imsi,
                            uint32_t preambleId,
                            NbIotCoverageLevel ceLevel,
                            double sinrDb,
                            double timingErrUs);

    /**
     * @brief Deliver decoded NPUSCH Format 1 burst to MAC (possibly delayed by feeder link).
     * @param rnti UE C-RNTI.
     * @param harqId HARQ process ID.
     * @param ndi NDI bit.
     * @param packet Decoded MAC PDU or nullptr.
     * @param success True if decoded without error.
     * @param sinrDb Combined SINR in dB.
     */
    void DeliverNpuschF1ToMac(uint16_t rnti,
                              uint8_t harqId,
                              bool ndi,
                              Ptr<Packet> packet,
                              bool success,
                              double sinrDb);

    /**
     * @brief Deliver decoded NPUSCH Format 2 HARQ-ACK/NACK to MAC.
     * @param rnti UE C-RNTI.
     * @param harqId HARQ process ID.
     * @param ack True for ACK, false for NACK.
     * @param success True if feedback decoded reliably.
     */
    void DeliverNpuschF2ToMac(uint16_t rnti, uint8_t harqId, bool ack, bool success);

    Time m_beaconPeriod;                            ///< Periodic NPBCH (MIB-NB) TTI interval
    uint16_t m_npbchRepetitions;                    ///< NPBCH repetitions per 640 ms TTI
    uint16_t m_sib31Repetitions;                    ///< Broadcast SIB31-NB NPDSCH repetitions
    bool m_nprachCaptureEnabled;                    ///< Allow capture effect on NPRACH collisions
    bool m_operationStarted;                        ///< Guard against double StartOperation
    EventId m_beaconEvent;                          ///< Periodic broadcast timer
    std::vector<std::pair<Time, Time>> m_dlAirSlots; ///< Booked DL air-time intervals [start, end)
    std::vector<MacDlReservation>
        m_macReservedSlots; ///< MAC-reserved DL windows with locked feeder-delay epochs
    std::vector<EventId> m_pendingDlTxEvents;       ///< Pending serialized DL DispatchDlTx events
    uint64_t m_nprachCollisions;                    ///< Cumulative NPRACH collisions

    NprachRxCallback m_nprachRxCb;                  ///< MAC NPRACH RX callback
    NpuschF1RxCallback m_npuschF1RxCb;              ///< MAC NPUSCH F1 RX callback
    NpuschF2RxCallback m_npuschF2RxCb;              ///< MAC NPUSCH F2 RX callback
    GetUlHarqPriorSinrCallback m_getUlHarqSinrCb;   ///< UL Chase-combining query
    UpdateUlHarqSinrCallback m_updateUlHarqSinrCb;  ///< UL Chase-combining update

    TracedCallback<uint16_t, uint32_t> m_nprachCollisionTrace; ///< NPRACH collision trace
};

/**
 * @ingroup nb-iot
 * @brief NB-IoT UE physical layer with HD-FDD Type B, RSRP tracking, NTN pre-compensation,
 * and PSM/eDRX sleep states.
 */
class NbIotUePhy : public NbIotPhy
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
    NbIotUePhy();

    /**
     * @brief Destructor.
     */
    ~NbIotUePhy() override;

    void DoInitialize() override;
    void DoDispose() override;

    void StartRx(Ptr<SpectrumSignalParameters> params) override;

    void SetCellId(uint16_t cellId) override;

    void SetDlCenterFrequencyHz(double freqHz) override;

    /**
     * @brief Initialize UE RX spectrum model and register with DL SpectrumChannel.
     */
    void StartOperation();

    /**
     * @brief Set UE IMSI.
     * @param imsi UE IMSI.
     */
    void SetImsi(uint64_t imsi);

    /**
     * @brief Get UE IMSI.
     * @return UE IMSI.
     */
    uint64_t GetImsi() const;

    /**
     * @brief Set active UE C-RNTI (0 when idle).
     * @param rnti C-RNTI.
     */
    void SetRnti(uint16_t rnti);

    /**
     * @brief Get active UE C-RNTI.
     * @return C-RNTI.
     */
    uint16_t GetRnti() const;

    /**
     * @brief Set temporary RA-RNTI during Random Access.
     * @param raRnti RA-RNTI.
     */
    void SetRaRnti(uint16_t raRnti);

    /**
     * @brief Get current RA-RNTI.
     * @return RA-RNTI.
     */
    uint16_t GetRaRnti() const;

    /**
     * @brief Set UE power-saving PHY state (IDLE, EDRX_SLEEP, or PSM_SLEEP).
     * @param sleepState Desired sleep/awake state.
     */
    void SetPowerSavingState(NbIotPhyState sleepState);

    /**
     * @brief Wake PHY to IDLE state from eDRX/PSM sleep.
     */
    void WakeUp();

    /**
     * @brief Transmit an NPRACH preamble burst (Msg1).
     *
     * @param preambleId Selected NPRACH subcarrier/preamble index (0..47 for Format 0/1,
     * 0..143 for Format 2).
     * @param ceLevel Selected coverage enhancement level.
     * @param format NPRACH preamble format.
     * @param repetitions Number of preamble repetitions.
     * @param occasionId NPRACH occasion identifier.
     * @return True if transmission started, false if blocked (HD-FDD busy or NTN invisible).
     */
    bool SendNprachPreamble(uint32_t preambleId,
                            NbIotCoverageLevel ceLevel,
                            NbIotNprachFormat format,
                            uint16_t repetitions,
                            uint32_t occasionId);

    /**
     * @brief Transmit an NPUSCH Format 1 UL data/Msg3 burst.
     *
     * @param dci UL grant DCI.
     * @param packet MAC PDU packet.
     * @return True if transmission started, false if blocked.
     */
    bool SendNpuschF1(const NbIotDci& dci, Ptr<Packet> packet);

    /**
     * @brief Transmit an NPUSCH Format 2 DL HARQ-ACK/NACK feedback burst.
     *
     * @param harqProcessId DL HARQ process ID being acknowledged.
     * @param ack True for ACK, false for NACK.
     * @param repetitions Number of Format 2 repetitions.
     * @param scs UL subcarrier spacing.
     * @param startTone Subcarrier index.
     * @return True if transmission started, false if blocked.
     */
    bool SendNpuschF2(uint8_t harqProcessId,
                      bool ack,
                      uint16_t repetitions,
                      NbIotSubcarrierSpacing scs,
                      uint8_t startTone = 0);

    /**
     * @brief Get most recently measured DL RSRP in dBm.
     * @return RSRP in dBm.
     */
    double GetLastRsrpDbm() const;

    /**
     * @brief Get most recently measured DL SINR in dB.
     * @return SINR in dB.
     */
    double GetLastSinrDb() const;

    /**
     * @brief Get cached Rel-17 SIB31-NB ephemeris received from serving cell.
     * @return Const reference to cached SIB31.
     */
    const NbIotSib31Ntn& GetCachedSib31() const;

    /**
     * @brief Check whether cached SIB31-NB ephemeris is still within ul-SyncValidityDuration.
     * @return True if valid (or in terrestrial mode).
     */
    bool IsSib31Valid() const;

    /**
     * @brief Check whether serving NTN satellite is currently visible (above min elevation).
     * @return True if visible (always true in terrestrial mode).
     */
    bool IsSatelliteVisible() const;

    /**
     * @brief Get the last computed NTN link metrics snapshot.
     * @return Last NbIotNtnLinkMetrics.
     */
    NbIotNtnLinkMetrics GetLastNtnMetrics() const;

    /// Callback invoked when an NPBCH (MIB-NB / NRSRP) beacon is received.
    /// Args: (cellId, rsrpDbm, sib31 [always invalid on NPBCH], visible)
    typedef Callback<void, uint16_t, double, NbIotSib31Ntn, bool> BeaconRxCallback;

    /// Callback invoked when an NPDCCH DCI is decoded.
    /// Args: (dci)
    typedef Callback<void, NbIotDci> DciRxCallback;

    /// Callback invoked when an NPDSCH TB is evaluated.
    /// Args: (harqProcessId, ndi, packet, success, sinrDb)
    typedef Callback<void, uint8_t, bool, Ptr<Packet>, bool, double> NpdschRxCallback;

    /// Callback to query DL HARQ Chase-combining prior SINR for (harqProcessId, ndi).
    typedef Callback<double, uint8_t, bool> GetDlHarqPriorSinrCallback;

    /// Callback to update DL HARQ Chase-combining state for (harqProcessId, ndi, combSinr, ok).
    typedef Callback<void, uint8_t, bool, double, bool> UpdateDlHarqSinrCallback;

    /// Set beacon RX callback. @param cb Callback.
    void SetBeaconRxCallback(BeaconRxCallback cb);
    /// Set DCI RX callback. @param cb Callback.
    void SetDciRxCallback(DciRxCallback cb);
    /// Set NPDSCH RX callback. @param cb Callback.
    void SetNpdschRxCallback(NpdschRxCallback cb);
    /// Set DL HARQ prior SINR callback. @param cb Callback.
    void SetGetDlHarqPriorSinrCallback(GetDlHarqPriorSinrCallback cb);
    /// Set DL HARQ update SINR callback. @param cb Callback.
    void SetUpdateDlHarqSinrCallback(UpdateDlHarqSinrCallback cb);

    /**
     * @brief Check if PHY is currently transmitting or in HD-FDD switching guard.
     * @return True if TX or SWITCHING.
     */
    bool IsTxBusy() const;

    /**
     * @brief Get earliest time when UL TX can begin (respecting active TX and HD-FDD switch).
     * @return Earliest UL TX time.
     */
    Time GetEarliestUlTxTime() const;

  private:
    /**
     * @brief Decoded downlink scheduling DCI awaiting its paired NPDSCH burst per 3GPP TS 36.213
     * Sec. 16.4.
     */
    struct PendingDlDci
    {
        uint16_t cellId{0};             ///< Cell ID on which this DL DCI was decoded
        NbIotDci dci{};                 ///< Decoded DCI_N1 or DCI_N2 assignment
        Time earliestStart{Seconds(0)}; ///< Earliest valid NPDSCH start time (dciEnd + k0)
        Time expiresAt{Seconds(0)};     ///< Latest valid NPDSCH start time for this DCI
    };

    /**
     * @brief Record a successfully decoded DL scheduling DCI (DCI_N1 or DCI_N2) for one-shot
     * NPDSCH gating.
     *
     * @param cellId Cell ID of the decoded NPDCCH burst.
     * @param dci Decoded downlink DCI.
     * @param dciEndTime Reception end timestamp of the NPDCCH burst.
     */
    void RecordPendingDlDci(uint16_t cellId, const NbIotDci& dci, Time dciEndTime);

    /**
     * @brief Check whether a pending decoded DL DCI matches an incoming NPDSCH burst.
     *
     * @param entry Stored pending DL DCI entry.
     * @param params Incoming NPDSCH signal parameters.
     * @param rxStartTime Arrival start timestamp of the NPDSCH burst.
     * @return True if entry authorizes demodulation of params.
     */
    static bool MatchesPendingDlDci(const PendingDlDci& entry,
                                    const NbIotSpectrumSignalParameters& params,
                                    Time rxStartTime);

    /**
     * @brief Match and consume one-shot the pending DL DCI authorizing an incoming NPDSCH burst.
     *
     * @param params Incoming NPDSCH signal parameters.
     * @param rxStartTime Arrival start timestamp of the NPDSCH burst.
     * @return True if a matching pending DL DCI was found and consumed.
     */
    bool ConsumeMatchingPendingDlDci(const NbIotSpectrumSignalParameters& params, Time rxStartTime);

    /**
     * @brief Prune expired pending DL DCI entries.
     *
     * @param now Current simulation timestamp.
     */
    void PruneExpiredPendingDlDcis(Time now);

    /**
     * @brief Abort UE demodulation of in-flight DL bursts while retaining their RF air-time
     * occupancy in m_activeRx for co-channel interference tracking.
     */
    void AbortActiveDlReceptions();

    /**
     * @brief Check whether any entry in m_activeRx is actively being demodulated by this UE.
     *
     * @return True if at least one active reception is demodulable.
     */
    bool HasActiveUeReception() const;

    /**
     * @brief Common helper to transmit an UL burst with HD-FDD enforcement and NTN pre-comp.
     * @param params Signal parameters.
     * @param duration Burst duration.
     * @return True if transmitted.
     */
    bool TransmitUlBurst(Ptr<NbIotSpectrumSignalParameters> params, Time duration);

    /**
     * @brief Transition from TX -> SWITCHING -> IDLE after UL burst ends.
     */
    void EndTx();

    /**
     * @brief Transition from SWITCHING -> IDLE after HD-FDD guard gap expires.
     */
    void EndSwitching();

    /**
     * @brief Evaluate received DL burst at end of reception.
     * @param rxId Reception ID.
     */
    void EndRx(uint64_t rxId);

    uint64_t m_imsi;                           ///< UE IMSI
    uint16_t m_rnti;                           ///< Active C-RNTI
    uint16_t m_raRnti;                         ///< Temporary RA-RNTI during RA
    double m_lastRsrpDbm;                      ///< Last measured DL RSRP (dBm)
    double m_lastSinrDb;                       ///< Last measured DL SINR (dB)
    NbIotSib31Ntn m_cachedSib31;               ///< Cached Rel-17 SIB31-NB ephemeris
    NbIotNtnLinkMetrics m_lastNtnMetrics;      ///< Last computed NTN link snapshot
    bool m_ntnVisible;                         ///< Last satellite visibility status
    bool m_operationStarted;                   ///< Guard against duplicate StartOperation
    Time m_txEndTime;                          ///< End of current TX + switching guard
    EventId m_endTxEvent;                      ///< Scheduled EndTx event
    EventId m_endSwitchEvent;                  ///< Scheduled EndSwitching event
    std::vector<PendingDlDci> m_pendingDlDcis; ///< Decoded DL DCIs awaiting paired NPDSCH

    BeaconRxCallback m_beaconRxCb;                 ///< MAC/RRC beacon callback
    DciRxCallback m_dciRxCb;                       ///< MAC DCI callback
    NpdschRxCallback m_npdschRxCb;                 ///< MAC NPDSCH callback
    GetDlHarqPriorSinrCallback m_getDlHarqSinrCb;  ///< DL Chase-combining query
    UpdateDlHarqSinrCallback m_updateDlHarqSinrCb; ///< DL Chase-combining update
};

} // namespace ns3

#endif /* NB_IOT_PHY_H */
