/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef NB_IOT_HARQ_H
#define NB_IOT_HARQ_H

#include "nb-iot-common.h"

#include "ns3/event-id.h"
#include "ns3/object.h"
#include "ns3/packet.h"

#include <cstdint>
#include <optional>
#include <vector>

namespace ns3
{

/**
 * @ingroup nb-iot
 * @brief State of a single NB-IoT / NTN HARQ process.
 */
struct NbIotHarqProcess
{
    uint8_t processId{0};            ///< HARQ process identifier
    bool busy{false};                ///< True while awaiting ACK/NACK or retx
    bool needsRetx{false};           ///< True when NACK received and retries remain
    bool ndi{false};                 ///< Current New Data Indicator bit
    bool feedbackDisabled{false};    ///< Rel-17 NTN harq-FeedbackDisabled for this process
    uint8_t txCount{0};              ///< Number of transmissions attempted (1..maxRetx+1)
    Ptr<Packet> txPacket{nullptr};   ///< Buffered MAC PDU copy for retransmission
    NbIotDci lastDci{};              ///< DCI of the most recent transmission
    Time txTime{Seconds(0)};         ///< Time of the most recent transmission
    EventId ackTimeoutEvent{};       ///< Timeout event if HARQ-ACK is lost
};

/**
 * @ingroup nb-iot
 * @brief HARQ statistics counters.
 */
struct NbIotHarqStats
{
    uint64_t newTxCount{0};              ///< New transport blocks transmitted
    uint64_t retxCount{0};               ///< HARQ retransmissions performed
    uint64_t ackCount{0};                ///< ACKs received
    uint64_t nackCount{0};               ///< NACKs or ACK timeouts observed
    uint64_t droppedCount{0};            ///< TBs dropped after exceeding maxRetx
    uint64_t feedbackDisabledTxCount{0}; ///< TBs sent with HARQ feedback disabled (Rel-17 NTN)
};

/**
 * @ingroup nb-iot
 * @brief NB-IoT and Rel-17 NTN multi-process HARQ manager.
 *
 * Supports:
 * - Configurable number of HARQ processes (1..8, default 2 per Rel-14/17 NB-IoT)
 * - Per-process or global Rel-17 NTN HARQ feedback disabling (harq-FeedbackDisabled)
 * - Extended NTN HARQ RTT / ACK-wait timers scaled by propagation RTT
 * - Receiver-side Chase-combining soft SINR accumulation per (processId, ndi)
 */
class NbIotHarqManager : public Object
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
    NbIotHarqManager();

    /**
     * @brief Destructor.
     */
    ~NbIotHarqManager() override;

    void DoDispose() override;

    /**
     * @brief Configure number of HARQ processes (1..8).
     * @param numProcesses Number of HARQ processes.
     */
    void SetNumProcesses(uint8_t numProcesses);

    /**
     * @brief Get number of HARQ processes.
     * @return Number of HARQ processes.
     */
    uint8_t GetNumProcesses() const;

    /**
     * @brief Set maximum HARQ retransmissions per TB (0 means no retx).
     * @param maxRetx Max retransmission count.
     */
    void SetMaxRetx(uint8_t maxRetx);

    /**
     * @brief Get maximum HARQ retransmissions.
     * @return Max retransmission count.
     */
    uint8_t GetMaxRetx() const;

    /**
     * @brief Enable or disable HARQ feedback for all processes (Rel-17 NTN feature).
     * @param disabled True to disable HARQ-ACK feedback.
     */
    void SetAllFeedbackDisabled(bool disabled);

    /**
     * @brief Get default HARQ feedback disabled flag.
     * @return True if HARQ feedback is disabled by default.
     */
    bool IsDefaultFeedbackDisabled() const;

    /**
     * @brief Enable or disable HARQ feedback for a specific HARQ process.
     * @param processId HARQ process ID.
     * @param disabled True to disable feedback for this process.
     */
    void SetProcessFeedbackDisabled(uint8_t processId, bool disabled);

    /**
     * @brief Check whether HARQ feedback is disabled for a process.
     * @param processId HARQ process ID.
     * @return True if disabled.
     */
    bool IsProcessFeedbackDisabled(uint8_t processId) const;

    /**
     * @brief Check whether any HARQ process has a pending retransmission.
     * @return Process ID if one needs retransmission, std::nullopt otherwise.
     */
    std::optional<uint8_t> GetPendingRetxProcess() const;

    /**
     * @brief Find an available (non-busy) HARQ process for a new TB.
     * @return Process ID if available, std::nullopt if all processes are busy.
     */
    std::optional<uint8_t> AllocateFreeProcess() const;

    /**
     * @brief Check if all HARQ processes are currently busy.
     * @return True if no free process and no pending retx slot can accept new data.
     */
    bool AreAllProcessesBusy() const;

    /**
     * @brief Record a new TB transmission on a HARQ process.
     *
     * If feedback is disabled for this process, the process is marked free immediately after
     * recording stats (preventing NTN RTT stalling). Otherwise, an ACK timeout is scheduled.
     *
     * @param processId HARQ process ID.
     * @param packet MAC PDU packet being transmitted.
     * @param dci Associated DCI.
     * @param ackTimeout Duration after which missing ACK triggers NACK/retx.
     * @return Updated NDI value for this transmission.
     */
    bool RecordNewTx(uint8_t processId, Ptr<Packet> packet, const NbIotDci& dci, Time ackTimeout);

    /**
     * @brief Record a retransmission on a HARQ process.
     *
     * @param processId HARQ process ID.
     * @param dci Updated DCI for the retransmission.
     * @param ackTimeout Duration after which missing ACK triggers another NACK.
     * @return Packet copy to retransmit (or nullptr if invalid).
     */
    Ptr<Packet> RecordRetx(uint8_t processId, const NbIotDci& dci, Time ackTimeout);

    /**
     * @brief Process a received HARQ-ACK for the given process.
     * @param processId HARQ process ID.
     */
    void HandleAck(uint8_t processId);

    /**
     * @brief Process a received HARQ-NACK (or timeout) for the given process.
     *
     * Marks the process for retransmission if txCount <= maxRetx, or drops the TB and frees
     * the process if max retransmissions have been exhausted.
     *
     * @param processId HARQ process ID.
     * @return True if the TB will be retransmitted, false if dropped.
     */
    bool HandleNack(uint8_t processId);

    /**
     * @brief Get read-only reference to a HARQ process state.
     * @param processId HARQ process ID.
     * @return Const reference to the process state.
     */
    const NbIotHarqProcess& GetProcess(uint8_t processId) const;

    /**
     * @brief Retrieve accumulated receiver-side soft SINR (linear) for Chase combining.
     *
     * If NDI changed relative to the last observed attempt on this process, prior SINR and
     * decoded state are cleared. If the current (processId, ndi) TB was already decoded,
     * returns 0.0 without clearing decoded state.
     *
     * @param processId HARQ process ID.
     * @param ndi NDI of the incoming transmission.
     * @return Accumulated linear SINR from prior failed attempts of this TB.
     */
    double GetRxPriorSinrLinear(uint8_t processId, bool ndi);

    /**
     * @brief Update receiver-side soft combining state after decoding attempt.
     *
     * Per 3GPP TS 36.321 Sec. 5.3.2.2 and Sec. 5.4.2.2, once a (processId, ndi) TB has been
     * decoded successfully, subsequent untoggled-NDI failures do not repopulate the soft buffer
     * or clear the decoded state until NDI toggles or Reset() is called.
     *
     * @param processId HARQ process ID.
     * @param ndi NDI of the transmission.
     * @param combinedSinrLinear Resulting combined linear SINR.
     * @param success True if decoding succeeded (clears soft buffer and marks decoded), false to
     * retain for Chase combining when not yet decoded.
     */
    void UpdateRxCombiningState(uint8_t processId,
                                bool ndi,
                                double combinedSinrLinear,
                                bool success);

    /**
     * @brief Check whether a transport block with the given (processId, ndi) has already been
     * decoded and delivered at the MAC layer (3GPP TS 36.321 Sec. 5.3.2.2 / 5.4.2.2).
     *
     * @param processId HARQ process ID.
     * @param ndi NDI of the incoming transmission.
     * @return True if an untoggled-NDI transmission matches an already-decoded TB at MAC.
     */
    bool IsRxTbAlreadyDecoded(uint8_t processId, bool ndi) const;

    /**
     * @brief Record a MAC-layer reception outcome for a HARQ process and report whether it is
     * an untoggled-NDI retransmission of an already-decoded TB.
     *
     * Maintained separately from PHY soft-combining state so asynchronous PHY-to-MAC delivery
     * delays (such as Rel-17 NTN Transparent feeder-link latency) do not suppress initial MAC
     * PDU delivery while still suppressing subsequent untoggled-NDI duplicates and
     * NACK-after-success.
     *
     * @param processId HARQ process ID.
     * @param ndi NDI of the received transmission.
     * @param success True if the MAC PDU decoded validly on this attempt.
     * @return True if this (processId, ndi) TB was already decoded prior to this attempt, false
     * otherwise.
     */
    bool RecordRxMacOutcome(uint8_t processId, bool ndi, bool success);

    /**
     * @brief Reset all HARQ processes, soft-combining buffers, and RX delivery state (e.g., on
     * RRC release/handover).
     */
    void Reset();

    /**
     * @brief Get cumulative HARQ statistics.
     * @return NbIotHarqStats structure.
     */
    NbIotHarqStats GetStats() const;

  private:
    /**
     * @brief Receiver-side soft-combining buffer entry.
     */
    struct RxSoftBuffer
    {
        bool valid{false};      ///< True if holding failed attempt SINR
        bool hasNdi{false};     ///< True once any RX attempt has been observed on this process
        bool ndi{false};        ///< NDI of the current/last observed TB at PHY
        bool decoded{false};    ///< True if the current (processId, ndi) TB decoded at PHY
        double sinrLinear{0.0}; ///< Accumulated linear SINR for an undecoded TB
    };

    /**
     * @brief Receiver-side MAC-layer TB delivery state per HARQ process.
     */
    struct RxDeliveryState
    {
        bool hasNdi{false};  ///< True once any MAC-layer RX attempt has been observed
        bool ndi{false};     ///< NDI of the current/last observed TB at MAC
        bool decoded{false}; ///< True if the current (processId, ndi) TB was delivered at MAC
    };

    /**
     * @brief Handle ACK timeout expiration for a HARQ process.
     * @param processId HARQ process ID.
     */
    void OnAckTimeout(uint8_t processId);

    uint8_t m_numProcesses;                          ///< Number of HARQ processes
    uint8_t m_maxRetx;                               ///< Maximum retransmissions per TB
    bool m_defaultFeedbackDisabled;                  ///< Default feedback disabled flag
    uint8_t m_nextAllocCursor;                       ///< Round-robin cursor for allocating processes
    std::vector<NbIotHarqProcess> m_procs;           ///< Transmitter HARQ process table
    std::vector<RxSoftBuffer> m_rxBuffers;           ///< Receiver Chase-combining SINR table
    std::vector<RxDeliveryState> m_rxDeliveryStates; ///< Receiver MAC-layer decoded NDI table
    NbIotHarqStats m_stats;                          ///< Cumulative HARQ statistics
};

} // namespace ns3

#endif /* NB_IOT_HARQ_H */
