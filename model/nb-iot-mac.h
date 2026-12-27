/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef NB_IOT_MAC_H
#define NB_IOT_MAC_H

#include "nb-iot-common.h"
#include "nb-iot-harq.h"
#include "nb-iot-mac-header.h"
#include "nb-iot-phy.h"
#include "nb-iot-rrc.h"

#include "ns3/callback.h"
#include "ns3/event-id.h"
#include "ns3/object.h"
#include "ns3/packet.h"
#include "ns3/random-variable-stream.h"
#include "ns3/traced-callback.h"

#include <array>
#include <cstdint>
#include <deque>
#include <map>
#include <optional>
#include <utility>
#include <vector>

namespace ns3
{

/**
 * @ingroup nb-iot
 * @brief Helper for RLC-like segmentation and reassembly (SAR) of IP SDUs over NB-IoT TBs.
 */
class NbIotSarBuffer
{
  public:
    /**
     * @brief Split an SDU packet into MAC PDU segments with NbIotMacHeader attached.
     *
     * Because the compact 2-byte RLC-SAR header encodes the zero-based segment index in 11 bits
     * (0..2047), an SDU requiring more than NbIotMacHeader::GetMaxSegmentsPerSdu() (2048) segments
     * at the given payload budget cannot be represented without index wraparound and returns an
     * empty vector.
     *
     * @param sdu Upper-layer IP packet.
     * @param sduId Unique SDU sequence ID.
     * @param rnti Source/target C-RNTI.
     * @param imsi UE IMSI.
     * @param ceLevel Coverage enhancement level.
     * @param maxPayloadBytes Maximum payload bytes per TB segment.
     * @return Vector of MAC PDU packets ready for transmission, or empty if unsegmentable.
     */
    static std::vector<Ptr<Packet>> SegmentSdu(Ptr<Packet> sdu,
                                               uint32_t sduId,
                                               uint16_t rnti,
                                               uint64_t imsi,
                                               NbIotCoverageLevel ceLevel,
                                               uint32_t maxPayloadBytes);

    /**
     * @brief Insert a received MAC DATA_SEGMENT and return the complete SDU once all segments
     * arrive.
     *
     * @param hdr Parsed NbIotMacHeader of the received segment.
     * @param payload Remaining packet after removing NbIotMacHeader.
     * @return Reassembled complete SDU packet, or nullptr if more segments are pending.
     */
    Ptr<Packet> AddSegment(const NbIotMacHeader& hdr, Ptr<Packet> payload);

    /**
     * @brief Clear incomplete reassembly entries and SN window state for a specific C-RNTI.
     *
     * @param rnti UE C-RNTI whose pending reassembly state should be purged.
     */
    void ClearForRnti(uint16_t rnti);

    /**
     * @brief Clear all incomplete reassembly entries.
     */
    void Clear();

  private:
    struct PendingSdu
    {
        uint16_t totalSegments{0};          ///< Expected number of segments (0 until last arrives)
        uint16_t receivedCount{0};          ///< Count of unique segments received so far
        std::vector<Ptr<Packet>> segments;  ///< Segment storage indexed by segmentIndex
        std::vector<uint64_t> segRxSeq;     ///< Monotonic arrival sequence per segment slot
        Time lastUpdate{Seconds(0)};        ///< Timestamp for stale cleanup
    };

    struct RntiRxWindow
    {
        bool initialized{false};     ///< True once first segment for this RNTI is observed
        uint8_t highestSn{0};        ///< Highest in-window 4-bit SDU SN (0..15)
        Time lastUpdate{Seconds(0)}; ///< Timestamp of most recent segment for this RNTI
    };

    /// Keyed by (rnti, sduId).
    std::map<std::pair<uint16_t, uint32_t>, PendingSdu> m_pending;
    /// Per-RNTI 4-bit SDU sequence reordering window state (3GPP TS 36.322 half-window = 8).
    std::map<uint16_t, RntiRxWindow> m_rxWindows;
    /// Monotonic counter incremented on every AddSegment() invocation.
    uint64_t m_rxSeqCounter{0};
};

/**
 * @ingroup nb-iot
 * @brief NB-IoT eNB MAC and resource scheduler (Terrestrial + Rel-17 NTN).
 *
 * Features:
 * - CE0 / CE1 / CE2 scheduling policies (MCS, tones, SCS, repetitions, I_SF/I_RU)
 * - 4-step Random Access handling (NPRACH -> RAR -> Msg3 -> Msg4)
 * - HD-FDD UE TX-window tracking to prevent scheduling DL over UE UL transmissions
 * - Rel-17 NTN K_offset scheduling timeline adjustment and extended HARQ RTT timers
 * - Per-UE DL and UL HARQ managers with optional Rel-17 harq-FeedbackDisabled mode
 * - Segmentation and reassembly for arbitrary IPv4/UDP packet sizes
 */
class NbIotEnbMac : public Object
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
    NbIotEnbMac();

    /**
     * @brief Destructor.
     */
    ~NbIotEnbMac() override;

    void DoDispose() override;

    /**
     * @brief Bind eNB PHY and wire PHY->MAC callbacks.
     * @param phy NbIotEnbPhy pointer.
     */
    void SetPhy(Ptr<NbIotEnbPhy> phy);

    /**
     * @brief Get bound eNB PHY.
     * @return NbIotEnbPhy pointer.
     */
    Ptr<NbIotEnbPhy> GetPhy() const;

    /**
     * @brief Set CE0/CE1/CE2 configurations.
     * @param configs Array of 3 CE configs.
     */
    void SetCeConfigs(const std::array<NbIotCeConfig, 3>& configs);

    /**
     * @brief Get CE0/CE1/CE2 configurations.
     * @return Const reference to CE config array.
     */
    const std::array<NbIotCeConfig, 3>& GetCeConfigs() const;

    /**
     * @brief Set number of parallel HARQ processes allocated per UE.
     * @param numProcesses Number of HARQ processes (1..8).
     */
    void SetNumHarqProcesses(uint8_t numProcesses);

    /**
     * @brief Set maximum HARQ retransmissions per TB.
     * @param maxRetx Maximum retransmissions.
     */
    void SetMaxHarqRetx(uint8_t maxRetx);

    /**
     * @brief Enable or disable Rel-17 NTN HARQ feedback disabling globally.
     * @param disabled True to disable HARQ-ACK feedback.
     */
    void SetHarqFeedbackDisabled(bool disabled);

    /**
     * @brief Check if HARQ feedback is disabled.
     * @return True if disabled.
     */
    bool IsHarqFeedbackDisabled() const;

    /**
     * @brief Enqueue a downlink IP SDU targeted at a UE identified by IMSI.
     *
     * If the UE is RRC_CONNECTED, segments are queued immediately for DL scheduling.
     * Otherwise, the SDU is buffered and a paging message is sent to wake the UE.
     *
     * @param imsi Target UE IMSI.
     * @param sdu Downlink IP packet.
     * @return True if enqueued.
     */
    bool EnqueueDlSdu(uint64_t imsi, Ptr<Packet> sdu);

    /**
     * @brief Look up current C-RNTI for a connected UE IMSI (0 if not connected).
     * @param imsi UE IMSI.
     * @return C-RNTI or 0.
     */
    uint16_t GetRntiForImsi(uint64_t imsi) const;

    /**
     * @brief Get cumulative count of completed Random Access handshakes at eNB.
     * @return Completed RA count.
     */
    uint64_t GetCompletedRaCount() const;

    /**
     * @brief Get aggregated DL HARQ statistics across all UEs.
     * @return Aggregated NbIotHarqStats.
     */
    NbIotHarqStats GetAggregateDlHarqStats() const;

    /**
     * @brief Get aggregated UL HARQ statistics across all UEs.
     * @return Aggregated NbIotHarqStats.
     */
    NbIotHarqStats GetAggregateUlHarqStats() const;

    /// Callback delivering a reassembled UL IP packet to NbIotEnbNetDevice.
    /// Args: (imsi, rnti, ipPacket)
    typedef Callback<void, uint64_t, uint16_t, Ptr<Packet>> UlSduRxCallback;

    /// Callback notifying NbIotEnbNetDevice when a UE completes RRC connection.
    /// Args: (imsi, rnti)
    typedef Callback<void, uint64_t, uint16_t> UeConnectedCallback;

    /// Set UL SDU reception callback. @param cb Callback.
    void SetUlSduRxCallback(UlSduRxCallback cb);
    /// Set UE connected notification callback. @param cb Callback.
    void SetUeConnectedCallback(UeConnectedCallback cb);

    /**
     * @brief Handle NPRACH preamble detection from NbIotEnbPhy.
     * @param imsi Transmitting UE IMSI.
     * @param preambleId NPRACH preamble ID.
     * @param ceLevel CE level.
     * @param sinrDb Combined SINR (dB).
     * @param residualTimingErrorUs Residual timing error (us).
     */
    void HandleNprachRx(uint64_t imsi,
                        uint32_t preambleId,
                        NbIotCoverageLevel ceLevel,
                        double sinrDb,
                        double residualTimingErrorUs);

    /**
     * @brief Handle NPUSCH Format 1 UL transport block from NbIotEnbPhy.
     * @param rnti UE C-RNTI.
     * @param harqId HARQ process ID.
     * @param ndi NDI bit.
     * @param packet Decoded MAC PDU or nullptr.
     * @param success Decoding success flag.
     * @param sinrDb Combined SINR (dB).
     */
    void HandleNpuschF1Rx(uint16_t rnti,
                          uint8_t harqId,
                          bool ndi,
                          Ptr<Packet> packet,
                          bool success,
                          double sinrDb);

    /**
     * @brief Handle NPUSCH Format 2 DL HARQ-ACK/NACK from NbIotEnbPhy.
     * @param rnti UE C-RNTI.
     * @param harqId HARQ process ID.
     * @param ack True for ACK, false for NACK.
     * @param success Feedback decoding reliability flag.
     */
    void HandleNpuschF2Rx(uint16_t rnti, uint8_t harqId, bool ack, bool success);

  private:
    struct ActiveSduTx
    {
        Ptr<Packet> sdu{nullptr}; ///< Active DL SDU currently being segmented on demand
        uint32_t sduId{0};        ///< Assigned DL SDU sequence ID
        uint32_t offset{0};       ///< Next unsent byte offset within sdu
        uint16_t nextSegIdx{0};   ///< Next zero-based segment index (0..2047)
    };

    struct UeContext
    {
        uint16_t rnti{0};
        uint64_t imsi{0};
        NbIotCoverageLevel ceLevel{NbIotCoverageLevel::CE0};
        bool connected{false};
        Ptr<NbIotHarqManager> dlHarq{nullptr};
        Ptr<NbIotHarqManager> ulHarq{nullptr};
        std::deque<Ptr<Packet>> dlSduQueue; ///< Raw DL SDUs awaiting on-demand segmentation
        ActiveSduTx activeDlSdu;            ///< Active DL SDU segmentation cursor
        uint32_t reportedBsrBytes{0};
        uint32_t inFlightUlGrantedBytes{0};
        std::map<uint8_t, uint32_t> ulGrantBytesByHarq; ///< Granted bytes per active UL HARQ
        std::vector<std::pair<Time, Time>> ueUlTxWindows; ///< UE UL TX windows (for HD-FDD)
        Time lastActivity{Seconds(0)};
        EventId inactivityEvent{};
    };

    double GetUlHarqPriorSinr(uint16_t rnti, uint8_t harqId, bool ndi);
    void UpdateUlHarqSinr(uint16_t rnti,
                          uint8_t harqId,
                          bool ndi,
                          double combinedSinrLinear,
                          bool success);

    void TriggerScheduler();
    void RunScheduler();

    /**
     * @brief Estimate one-way propagation delay (service + feeder) for scheduling windows.
     * @return Estimated one-way delay.
     */
    Time EstimateOneWayDelay() const;

    /**
     * @brief Get active Rel-17 K_offset in milliseconds (0 in terrestrial mode).
     * @return K_offset in ms.
     */
    uint32_t GetActiveKOffsetMs() const;

    /**
     * @brief Find earliest DL TX time at eNB that respects m_dlBusyUntil, booked PHY broadcast
     * slots, and UE HD-FDD UL TX windows.
     *
     * When a feedback-enabled DL transmission is reserved (ackWindowDurationMs > 0), also ensures
     * the predicted UE NPUSCH Format 2 HARQ-ACK window does not overlap an already booked UE UL
     * TX window.
     *
     * @param ueCtx Target UE context (may be nullptr for broadcast/RAR).
     * @param dlTotalDurationMs Total NPDCCH + k0 + NPDSCH duration in ms.
     * @param ackDelayMs Delay k1 from NPDSCH end to UE NPUSCH Format 2 HARQ-ACK start in ms.
     * @param ackWindowDurationMs Predicted UE NPUSCH Format 2 + switch window in ms (0 if no
     * HARQ-ACK feedback is expected).
     * @return Earliest DL TX start time at eNB.
     */
    Time ReserveDlSlot(UeContext* ueCtx,
                       double dlTotalDurationMs,
                       double ackDelayMs = 0.0,
                       double ackWindowDurationMs = 0.0);

    /**
     * @brief Record a predicted UE UL TX window so eNB avoids scheduling overlapping DL.
     * @param ueCtx Target UE context.
     * @param ueTxStart Estimated UE TX start time.
     * @param ueTxEnd Estimated UE TX end time (including HD-FDD switch).
     */
    static void AddUeUlWindow(UeContext& ueCtx, Time ueTxStart, Time ueTxEnd);

    /**
     * @brief Schedule a DL NPDCCH + NPDSCH transmission pair for a UE.
     *
     * @param ueCtx Target UE context.
     * @param dci Downlink scheduling DCI.
     * @param macPdu MAC PDU to transmit on NPDSCH.
     * @param npdcchReps NPDCCH repetition count.
     * @param reservedTxStart Optional pre-reserved eNB TX start time from ReserveDlSlot();
     * when omitted, ReserveDlSlot() is invoked internally.
     */
    void ScheduleDlTransmission(UeContext& ueCtx,
                                const NbIotDci& dci,
                                Ptr<Packet> macPdu,
                                uint16_t npdcchReps,
                                std::optional<Time> reservedTxStart = std::nullopt);

    /**
     * @brief Reserve a DL slot, arm post-reservation HARQ-ACK timeout, record the HARQ
     * transaction, and schedule NPDCCH + NPDSCH for a DL new transmission or retransmission.
     *
     * Per 3GPP TS 36.321 Sec. 5.3.1 and TS 36.213 Sec. 16.4.2, the HARQ-ACK wait timeout is
     * anchored to the post-reservation eNB txStart returned by ReserveDlSlot() so deferral past
     * UE HD-FDD UL TX windows or booked PHY broadcast slots never triggers premature timeout.
     *
     * @param ueCtx Target UE context.
     * @param harqId DL HARQ process ID.
     * @param dci Downlink scheduling DCI for new transmissions (ignored when isRetx is true).
     * @param macPdu MAC PDU for new transmissions (nullptr when isRetx is true).
     * @param isRetx True to retransmit the buffered TB on harqId; false for a new TB.
     * @return True if the transmission was scheduled; false otherwise.
     */
    bool ScheduleDlHarqTx(UeContext& ueCtx,
                          uint8_t harqId,
                          NbIotDci dci,
                          Ptr<Packet> macPdu,
                          bool isRetx);

    /**
     * @brief Schedule a UL grant DCI N0 on NPDCCH for a UE.
     */
    void ScheduleUlGrant(UeContext& ueCtx, uint8_t harqId, bool isRetx);

    /**
     * @brief Send a paging burst to wake an idle UE with pending DL traffic (with eDRX retries).
     * @param imsi Target UE IMSI.
     * @param attempt Paging attempt index (0..maxPagingAttempts-1).
     */
    void SendPaging(uint64_t imsi, uint32_t attempt = 0);

    /**
     * @brief Expire an inactive UE context at eNB in sync with UE RRC inactivity timer.
     * @param rnti UE C-RNTI.
     */
    void OnUeInactivityTimeout(uint16_t rnti);

    /**
     * @brief Reset eNB-side inactivity timer for a connected UE.
     * @param ueCtx UE context.
     */
    void RefreshUeActivity(UeContext& ueCtx);

    /**
     * @brief Flush pending DL SDUs for an IMSI once the UE completes RRC connection.
     */
    void FlushPendingDlForImsi(uint64_t imsi, UeContext& ueCtx);

    /**
     * @brief Clean up in-flight UL grant accounting when a feedback-disabled UL grant completes.
     */
    void OnFeedbackDisabledUlGrantFinished(uint16_t rnti, uint32_t grantedBytes);

    Ptr<NbIotEnbPhy> m_phy;                      ///< Bound eNB PHY
    std::array<NbIotCeConfig, 3> m_ceConfigs;    ///< CE0/CE1/CE2 configurations
    uint8_t m_numHarqProcesses;                  ///< HARQ processes per UE
    uint8_t m_maxHarqRetx;                       ///< Max HARQ retransmissions
    bool m_harqFeedbackDisabled;                 ///< Rel-17 NTN harq-FeedbackDisabled
    uint16_t m_nextRnti;                         ///< Next temporary C-RNTI
    uint32_t m_nextDlSduId;                      ///< Monotonic DL SDU ID
    Time m_schedulerPeriod;                      ///< Periodic scheduler tick
    Time m_ueInactivityTimer;                    ///< eNB-side UE RRC inactivity timeout
    Time m_pagingRetryInterval;                  ///< Interval between eDRX paging retries
    Time m_dlBusyUntil;                          ///< End of last scheduled DL channel burst
    Time m_ulBusyUntil;                          ///< End of last scheduled UL NPUSCH reservation
    EventId m_schedulerEvent;                    ///< Scheduled tick event
    uint64_t m_completedRaCount;                 ///< Completed 4-step RA handshakes

    std::map<uint16_t, UeContext> m_ueContexts;              ///< RNTI -> UE context
    std::map<uint64_t, uint16_t> m_imsiToRnti;               ///< IMSI -> C-RNTI
    std::map<uint64_t, std::deque<Ptr<Packet>>> m_pendingDl; ///< Pending DL SDUs for idle UEs
    NbIotSarBuffer m_ulReassembly;                           ///< UL SDU reassembly buffer

    UlSduRxCallback m_ulSduRxCb;                 ///< NetDevice UL SDU callback
    UeConnectedCallback m_ueConnectedCb;         ///< NetDevice UE connected callback
};

/**
 * @ingroup nb-iot
 * @brief NB-IoT UE MAC implementing CE selection, 4-step NPRACH Random Access, HD-FDD UL/DL
 * execution, Rel-17 NTN K_offset & extended RA windows, and UL/DL HARQ.
 */
class NbIotUeMac : public Object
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
    NbIotUeMac();

    /**
     * @brief Destructor.
     */
    ~NbIotUeMac() override;

    void DoDispose() override;

    /**
     * @brief Bind UE PHY and wire PHY->MAC callbacks.
     * @param phy NbIotUePhy pointer.
     */
    void SetPhy(Ptr<NbIotUePhy> phy);

    /**
     * @brief Get bound UE PHY.
     * @return NbIotUePhy pointer.
     */
    Ptr<NbIotUePhy> GetPhy() const;

    /**
     * @brief Bind UE RRC controller.
     * @param rrc NbIotUeRrc pointer.
     */
    void SetRrc(Ptr<NbIotUeRrc> rrc);

    /**
     * @brief Get bound UE RRC controller.
     * @return NbIotUeRrc pointer.
     */
    Ptr<NbIotUeRrc> GetRrc() const;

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
     * @brief Set CE0/CE1/CE2 configurations matching the serving cell.
     * @param configs CE configuration array.
     */
    void SetCeConfigs(const std::array<NbIotCeConfig, 3>& configs);

    /**
     * @brief Get CE configuration array.
     * @return Const reference to CE configs.
     */
    const std::array<NbIotCeConfig, 3>& GetCeConfigs() const;

    /**
     * @brief Get current UE Coverage Enhancement level.
     * @return Current NbIotCoverageLevel.
     */
    NbIotCoverageLevel GetCurrentCeLevel() const;

    /**
     * @brief Force a specific CE level (disables RSRP auto-selection if enabled).
     * @param ceLevel Forced CE level.
     */
    void SetForcedCeLevel(NbIotCoverageLevel ceLevel);

    /**
     * @brief Set fixed NPRACH preamble ID (for deterministic collision testing; -1 = random).
     * @param preambleId Fixed preamble index or -1 for random selection.
     */
    void SetFixedPreambleId(int32_t preambleId);

    /**
     * @brief Enqueue an upper-layer UL IP SDU for transmission.
     *
     * Wakes the UE from PSM/eDRX if sleeping, initiates 4-step Random Access if not connected,
     * and requests UL grants via BSR if already connected.
     *
     * @param sdu Uplink IP packet.
     * @return True if accepted.
     */
    bool EnqueueUlSdu(Ptr<Packet> sdu);

    /**
     * @brief Check if UE is currently RRC_CONNECTED with a valid C-RNTI.
     * @return True if connected.
     */
    bool IsConnected() const;

    /**
     * @brief Get current C-RNTI (0 if idle).
     * @return C-RNTI.
     */
    uint16_t GetRnti() const;

    /**
     * @brief Get total number of NPRACH preamble transmissions performed by this UE.
     * @return Preamble attempt count.
     */
    uint32_t GetTotalRaAttempts() const;

    /**
     * @brief Get total successful Random Access completions.
     * @return RA success count.
     */
    uint32_t GetRaSuccessCount() const;

    /**
     * @brief Assign random variable stream numbers for NPRACH preamble and backoff selection.
     * @param stream Starting stream number.
     * @return Number of streams assigned.
     */
    int64_t AssignStreams(int64_t stream);

    /// Callback delivering a reassembled DL IP packet to NbIotUeNetDevice.
    typedef Callback<void, Ptr<Packet>> DlSduRxCallback;

    /// Set DL SDU reception callback. @param cb Callback.
    void SetDlSduRxCallback(DlSduRxCallback cb);

    /**
     * @brief TracedCallback signature for Random Access completion.
     * @param imsi UE IMSI.
     * @param rnti Assigned C-RNTI.
     * @param ceLevel Final CE level.
     * @param attempts Preamble attempts used.
     */
    typedef void (*RaSuccessTracedCallback)(uint64_t imsi,
                                            uint16_t rnti,
                                            NbIotCoverageLevel ceLevel,
                                            uint32_t attempts);

  private:
    void HandleBeaconRx(uint16_t cellId, double rsrpDbm, NbIotSib31Ntn sib31, bool visible);
    void HandleDciRx(NbIotDci dci);
    void HandleNpdschRx(uint8_t harqId, bool ndi, Ptr<Packet> packet, bool success, double sinrDb);

    double GetDlHarqPriorSinr(uint8_t harqId, bool ndi);
    void UpdateDlHarqSinr(uint8_t harqId, bool ndi, double combinedSinrLinear, bool success);

    void OnRrcRelease();
    void OnCellReselection(uint16_t newCellId);

    NbIotCoverageLevel SelectCeLevelFromRsrp(double rsrpDbm) const;
    void StartRandomAccess();
    void TransmitNprachAttempt();
    void OnRarWindowTimeout();
    void OnContentionResolutionTimeout();
    void ScheduleRaRetry();

    void SendMsg3(uint16_t assignedRnti, uint32_t taCommandUs);
    void ExecuteUlGrant(NbIotDci dci);
    void SendHarqAck(uint8_t harqId,
                     bool ack,
                     uint16_t repetitions,
                     NbIotSubcarrierSpacing scs,
                     uint8_t tone);
    /**
     * @brief Decoded downlink scheduling DCI awaiting its paired NPDSCH completion at UE MAC.
     */
    struct PendingDlDci
    {
        NbIotDci dci{};             ///< Decoded downlink scheduling DCI
        Time expiresAt{Seconds(0)}; ///< Latest valid NPDSCH completion time
    };

    /**
     * @brief Build a PendingDlDci entry with an expiration covering k0 and NPDSCH duration.
     *
     * @param dci Decoded downlink DCI.
     * @param dciEndTime Timestamp when NPDCCH reception finished.
     * @return Populated PendingDlDci entry.
     */
    static PendingDlDci MakePendingDlDci(const NbIotDci& dci, Time dciEndTime);

    /**
     * @brief Prune expired pending DL DCI entries across data, paging, RAR, and Msg4 slots.
     *
     * @param now Current simulation timestamp.
     */
    void PruneExpiredPendingDlDcis(Time now);

    /**
     * @brief Clear all pending DL DCI state (e.g., on RRC release or disposal).
     */
    void ClearPendingDlDcis();

    struct ActiveSduTx
    {
        Ptr<Packet> sdu{nullptr}; ///< Active UL SDU currently being segmented on demand
        uint32_t sduId{0};        ///< Assigned UL SDU sequence ID
        uint32_t offset{0};       ///< Next unsent byte offset within sdu
        uint16_t nextSegIdx{0};   ///< Next zero-based segment index (0..2047)
    };

    void SendBsrRequest();
    bool HasPendingUlData() const;
    uint32_t GetPendingUlPayloadBytes() const;
    Time EstimateOneWayDelay() const;
    uint32_t GetActiveKOffsetMs() const;

    Ptr<NbIotUePhy> m_phy;                        ///< Bound UE PHY
    Ptr<NbIotUeRrc> m_rrc;                        ///< Bound UE RRC
    Ptr<NbIotHarqManager> m_dlHarq;               ///< DL Chase-combining state manager
    std::array<NbIotCeConfig, 3> m_ceConfigs;     ///< CE0/CE1/CE2 configurations
    uint64_t m_imsi;                              ///< UE IMSI
    uint16_t m_rnti;                              ///< Active C-RNTI
    NbIotCoverageLevel m_ceLevel;                 ///< Current CE level
    bool m_hasForcedCe;                           ///< True if CE level is forced
    int32_t m_fixedPreambleId;                    ///< Fixed preamble override (-1 = random)
    bool m_connected;                             ///< True when RRC_CONNECTED
    bool m_raInProgress;                          ///< True during 4-step RA
    uint32_t m_pendingPreambleId;                 ///< Active Msg1 preamble ID
    uint32_t m_raAttemptsThisCe;                  ///< Attempts in current CE level
    uint32_t m_raAttemptsTotal;                   ///< Total attempts in current RA session
    uint32_t m_cumulativeRaAttempts;              ///< Lifetime preamble transmissions
    uint32_t m_raSuccessCount;                    ///< Lifetime RA completions
    uint32_t m_nprachOccasionSeq;                 ///< NPRACH occasion sequence number
    uint32_t m_nextUlSduId;                       ///< Monotonic UL SDU sequence ID
    uint32_t m_enbEstimatedBsrBytes;              ///< Shadow estimate of eNB-known UL buffer bytes
    bool m_bsrPending;                            ///< True while waiting for UL grant after BSR
    Time m_backoffIndicatorMax;                   ///< Max random RA retry backoff

    std::map<uint8_t, PendingDlDci> m_pendingDlDataDcis; ///< Per-HARQ pending unicast DL DCI_N1
    std::optional<PendingDlDci> m_pendingPagingDci;      ///< Pending Paging DCI_N2 (isolated)
    std::vector<PendingDlDci> m_pendingRarDcis;          ///< Pending Msg2 RAR DCIs (isolated)
    std::optional<PendingDlDci> m_pendingMsg4Dci;        ///< Pending Msg4 DCI_N1 (isolated)
    std::map<uint8_t, std::pair<bool, Ptr<Packet>>> m_ulHarqBuffers; ///< harqId -> (ndi, pkt)
    std::deque<Ptr<Packet>> m_ulSduQueue;         ///< Raw IP SDUs waiting for on-demand TX
    ActiveSduTx m_activeUlSdu;                    ///< Active UL SDU segmentation cursor
    NbIotSarBuffer m_dlReassembly;                ///< DL SDU reassembly buffer

    EventId m_nprachTxEvent;                      ///< Scheduled NPRACH TX event
    EventId m_rarTimeoutEvent;                    ///< RAR window timer
    EventId m_crTimeoutEvent;                     ///< Contention resolution timer
    EventId m_bsrRetryEvent;                      ///< BSR retry timer if BSR burst lost

    Ptr<UniformRandomVariable> m_rng;             ///< Uniform RNG for preamble & backoff
    DlSduRxCallback m_dlSduRxCb;                  ///< NetDevice DL SDU callback
    TracedCallback<uint64_t, uint16_t, NbIotCoverageLevel, uint32_t>
        m_raSuccessTrace;                         ///< RA success trace
};

} // namespace ns3

#endif /* NB_IOT_MAC_H */
