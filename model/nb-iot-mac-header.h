/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef NB_IOT_MAC_HEADER_H
#define NB_IOT_MAC_HEADER_H

#include "nb-iot-common.h"

#include "ns3/header.h"

#include <cstdint>

namespace ns3
{

/**
 * @ingroup nb-iot
 * @brief NB-IoT MAC/RLC PDU type carried inside an air-interface transport block.
 */
enum class NbIotMacPduType : uint8_t
{
    DATA_SEGMENT = 0,       ///< Segmented or complete upper-layer IPv4/IPv6 SDU
    RAR = 1,                ///< Msg2 Random Access Response (DL)
    MSG3_RRC_REQ = 2,       ///< Msg3 RRC Connection Request + BSR (UL)
    MSG4_CONTENTION_RES = 3,///< Msg4 Contention Resolution / RRC Setup (DL)
    BSR = 4,                ///< Buffer Status Report MAC CE (UL)
    PAGING = 5              ///< Paging / DL notification (DL)
};

/**
 * @ingroup nb-iot
 * @brief Compact 3GPP TS 36.321 / TS 36.322 NB-IoT MAC PDU header for data and control TBs.
 *
 * Uses standard 1-byte R/R/E/LCID MAC subheaders, 1-byte Short BSR MAC CE (TS 36.321
 * Table 6.1.3.1-1), 1-byte E/T/RAPID + 6-byte RAR payload (TS 36.321 Sec. 6.1.5/6.2.2),
 * and a compact 2-byte RLC-SAR header for user-plane segmentation and reassembly.
 */
class NbIotMacHeader : public Header
{
  public:
    /**
     * @brief Get the TypeId.
     * @return The object TypeId.
     */
    static TypeId GetTypeId();

    /**
     * @brief Return the serialized header size in bytes for a DATA_SEGMENT PDU.
     *
     * @param withBsr True if a piggybacked Short BSR MAC CE is included.
     * @return Serialized header size in bytes (3 without BSR, 5 with Short BSR).
     */
    static uint32_t GetDataHeaderSize(bool withBsr);

    /**
     * @brief Return the minimum serialized header size in bytes across all PDU types.
     *
     * @return Minimum header size in bytes (2 bytes for standalone Short BSR).
     */
    static uint32_t GetMinSerializedSize();

    /**
     * @brief Return the maximum number of SAR segments per SDU representable in the 11-bit
     * segment index field (indices 0..2047).
     *
     * @return Maximum segments per SDU (2048).
     */
    static uint16_t GetMaxSegmentsPerSdu();

    /**
     * @brief Quantize a buffer size in bytes to a 6-bit Short BSR index per 3GPP TS 36.321
     * Table 6.1.3.1-1.
     *
     * @param bytes Pending uplink buffer size in bytes.
     * @return 6-bit BSR index in [0, 63].
     */
    static uint8_t EncodeShortBsrIndex(uint32_t bytes);

    /**
     * @brief Decode a 6-bit Short BSR index to its upper-bound byte value per 3GPP TS 36.321
     * Table 6.1.3.1-1.
     *
     * @param index 6-bit BSR index in [0, 63].
     * @return Decoded buffer size in bytes.
     */
    static uint32_t DecodeShortBsrIndex(uint8_t index);

    /**
     * @brief Default constructor.
     */
    NbIotMacHeader();

    /**
     * @brief Destructor.
     */
    ~NbIotMacHeader() override;

    TypeId GetInstanceTypeId() const override;
    uint32_t GetSerializedSize() const override;
    void Serialize(Buffer::Iterator start) const override;
    uint32_t Deserialize(Buffer::Iterator start) override;
    void Print(std::ostream& os) const override;

    /// Set PDU type. @param type PDU type.
    void SetPduType(NbIotMacPduType type);
    /// Get PDU type. @return PDU type.
    NbIotMacPduType GetPduType() const;

    /// Set C-RNTI or RA-RNTI. @param rnti RNTI value.
    void SetRnti(uint16_t rnti);
    /// Get C-RNTI or RA-RNTI. @return RNTI value.
    uint16_t GetRnti() const;

    /// Set UE IMSI (for Msg3/Msg4 contention resolution and paging). @param imsi UE IMSI.
    void SetImsi(uint64_t imsi);
    /// Get UE IMSI. @return UE IMSI.
    uint64_t GetImsi() const;

    /// Set SDU sequence identifier for SAR. @param sduId SDU ID.
    void SetSduId(uint32_t sduId);
    /// Get SDU sequence identifier. @return SDU ID.
    uint32_t GetSduId() const;

    /// Set zero-based segment index within SDU. @param segIdx Segment index.
    void SetSegmentIndex(uint16_t segIdx);
    /// Get zero-based segment index. @return Segment index.
    uint16_t GetSegmentIndex() const;

    /// Set total number of segments in SDU. @param totalSegs Total segments.
    void SetTotalSegments(uint16_t totalSegs);
    /// Get total number of segments in SDU. @return Total segments.
    uint16_t GetTotalSegments() const;

    /**
     * @brief Set whether this segment is the final segment of the SDU.
     *
     * Setting false clears any incompatible m_totalSegments (e.g., default 1) so serialization
     * writes isLast=0; setting true updates m_totalSegments to m_segmentIndex + 1.
     *
     * @param isLast True if final segment.
     */
    void SetIsLastSegment(bool isLast);
    /// Check whether this segment is the final segment of the SDU. @return True if final.
    bool IsLastSegment() const;

    /**
     * @brief Set Buffer Status Report byte count.
     *
     * Sets HasBsr() to true when bytes > 0 and false when bytes == 0. To carry an explicit
     * BS=0 Short BSR MAC CE inside a DATA_SEGMENT or MSG3_RRC_REQ PDU, call SetHasBsr(true)
     * after SetBsrBytes(0).
     *
     * @param bytes Pending UL bytes.
     */
    void SetBsrBytes(uint32_t bytes);
    /// Get Buffer Status Report byte count. @return Pending UL bytes.
    uint32_t GetBsrBytes() const;

    /**
     * @brief Set whether a Short BSR MAC CE (LCID 29) is carried in this MAC PDU.
     *
     * Distinguishes an absent Short BSR MAC CE (e.g., omitted on small 32-bit/40-bit UL TBs
     * where a 5-byte BSR+data header cannot fit alongside payload) from an explicit BS=0 Short
     * BSR CE per 3GPP TS 36.321 Sec. 5.4.5 / 6.1.3.1.
     *
     * @param hasBsr True if a Short BSR MAC CE is present; false clears BSR bytes to 0.
     */
    void SetHasBsr(bool hasBsr);

    /**
     * @brief Check whether a Short BSR MAC CE (LCID 29) is carried in this MAC PDU.
     *
     * Always returns true for standalone BSR PDUs, and returns true for DATA_SEGMENT or
     * MSG3_RRC_REQ PDUs only when the Short BSR subheader/CE was included or deserialized.
     *
     * @return True if a Short BSR MAC CE is present.
     */
    bool HasBsr() const;

    /// Set assigned C-RNTI (in RAR / Msg4). @param rnti Assigned RNTI.
    void SetAssignedRnti(uint16_t rnti);
    /// Get assigned C-RNTI. @return Assigned RNTI.
    uint16_t GetAssignedRnti() const;

    /// Set NPRACH preamble ID echoed in RAR. @param preambleId Preamble ID.
    void SetPreambleId(uint16_t preambleId);
    /// Get NPRACH preamble ID. @return Preamble ID.
    uint16_t GetPreambleId() const;

    /// Set Timing Advance command in microseconds (in RAR). @param taUs TA in us.
    void SetTaCommandUs(uint32_t taUs);
    /// Get Timing Advance command in microseconds. @return TA in us.
    uint32_t GetTaCommandUs() const;

    /// Set UE CE level. @param ce Coverage enhancement level.
    void SetCeLevel(NbIotCoverageLevel ce);
    /// Get UE CE level. @return Coverage enhancement level.
    NbIotCoverageLevel GetCeLevel() const;

    /**
     * @brief Set in-memory segment payload byte size metadata (not wire-serialized).
     *
     * Retained for API compatibility; per 3GPP TS 36.321 Sec. 6.1.2, the final MAC SDU payload
     * length is implicit from the remaining TB bytes, so this field is not serialized on the wire
     * and deserializes as 0.
     *
     * @param bytes Payload bytes.
     */
    void SetPayloadBytes(uint16_t bytes);

    /**
     * @brief Get in-memory segment payload byte size metadata (0 after Deserialize()).
     *
     * @return Payload bytes metadata set in memory, or 0 after deserialization.
     */
    uint16_t GetPayloadBytes() const;

  private:
    uint8_t m_pduType;       ///< NbIotMacPduType encoded as uint8_t
    uint8_t m_ceLevel;       ///< NbIotCoverageLevel encoded as uint8_t
    uint16_t m_rnti;         ///< Source/target RNTI
    uint16_t m_assignedRnti; ///< Assigned temporary/permanent C-RNTI (RAR/Msg4)
    uint16_t m_preambleId;   ///< Preamble index echoed in RAR
    uint16_t m_segmentIndex; ///< Segment index (0..2047, 11-bit wire field)
    uint16_t m_totalSegments;///< Total segments in SDU (0 if unknown before last segment)
    uint16_t m_payloadBytes; ///< In-memory payload metadata (not wire-serialized; 0 on RX)
    uint32_t m_sduId;        ///< Upper-layer SDU sequence number (4-bit wire field, 0..15)
    uint32_t m_bsrBytes;     ///< Piggybacked or standalone UL BSR (bytes)
    uint32_t m_taCommandUs;  ///< Timing Advance command (us)
    uint64_t m_imsi;         ///< UE IMSI
    bool m_isLastSegment;    ///< True if this segment terminates the SDU
    bool m_hasBsr;           ///< True if a Short BSR MAC CE (LCID 29) is carried in this PDU
};

} // namespace ns3

#endif /* NB_IOT_MAC_HEADER_H */
