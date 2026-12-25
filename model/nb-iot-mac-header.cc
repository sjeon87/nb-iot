/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "nb-iot-mac-header.h"

#include "ns3/log.h"

#include <algorithm>
#include <array>

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NbIotMacHeader");
NS_OBJECT_ENSURE_REGISTERED(NbIotMacHeader);

namespace
{

/// 3GPP TS 36.321 Tables 6.2.1-1 / 6.2.1-2 LCIDs and subheader flags.
constexpr uint8_t kLcidCcch = 0;            ///< UL CCCH (Msg3 RRCConnectionRequest-NB)
constexpr uint8_t kLcidDtch = 3;            ///< DTCH user-plane data
constexpr uint8_t kLcidUeContentionRes = 28;///< UE Contention Resolution Identity MAC CE (Msg4)
constexpr uint8_t kLcidShortBsr = 29;       ///< Short BSR MAC CE
constexpr uint8_t kSubheaderExtBit = 0x20;  ///< E bit in R/R/E/LCID subheader
constexpr uint8_t kRarTypeBit = 0x40;       ///< T=1 bit in E/T/RAPID RAR subheader

/// Simulator-internal paging indicator LCID. In 3GPP TS 36.321 Table 6.2.1-1, LCID 30 is DRX
/// Command and paging is carried on PCH rather than DL-SCH; this simulator multiplexes paging
/// notifications on NPDSCH using codepoint 30 as an internal indicator.
constexpr uint8_t kLcidPaging = 30;

/// Maximum segments per SDU representable in the 11-bit SAR segmentIndex field (0..2047).
constexpr uint16_t kMaxSegmentsPerSdu = 2048u;

/// 3GPP TS 36.321 Table 6.1.3.1-1: 6-bit Buffer Size levels for Short BSR (bytes).
constexpr std::array<uint32_t, 64> kShortBsrTable = {
    0,     10,    12,    14,    17,    19,    22,    26,    31,     36,     42,     49,     57,
    67,    78,    91,    107,   125,   146,   171,   200,   234,    274,    321,    376,    440,
    515,   603,   706,   826,   967,   1132,  1326,  1552,  1817,   2127,   2490,   2915,   3413,
    3995,  4677,  5476,  6411,  7505,  8787,  10287, 12043, 14099,  16507,  19325,  22624,  26487,
    31009, 36304, 42502, 49759, 58255, 68201, 79846, 93479, 109439, 128125, 150000, 150000,
};

} // namespace

TypeId
NbIotMacHeader::GetTypeId()
{
    static TypeId tid = TypeId("ns3::NbIotMacHeader")
                            .SetParent<Header>()
                            .SetGroupName("NbIot")
                            .AddConstructor<NbIotMacHeader>();
    return tid;
}

uint32_t
NbIotMacHeader::GetDataHeaderSize(bool withBsr)
{
    // Without BSR: 1B DTCH R/R/E/LCID subheader + 2B compact RLC-SAR header = 3B
    // With BSR:    1B Short BSR subheader + 1B DTCH subheader + 1B Short BSR CE + 2B RLC-SAR = 5B
    return withBsr ? 5u : 3u;
}

uint32_t
NbIotMacHeader::GetMinSerializedSize()
{
    // Standalone Short BSR MAC PDU: 1B R/R/E/LCID subheader + 1B Short BSR CE = 2B
    return 2u;
}

uint16_t
NbIotMacHeader::GetMaxSegmentsPerSdu()
{
    return kMaxSegmentsPerSdu;
}

uint8_t
NbIotMacHeader::EncodeShortBsrIndex(uint32_t bytes)
{
    if (bytes == 0)
    {
        return 0;
    }
    if (bytes > kShortBsrTable[62])
    {
        return 63;
    }
    auto it = std::lower_bound(kShortBsrTable.begin() + 1, kShortBsrTable.begin() + 63, bytes);
    return static_cast<uint8_t>(std::distance(kShortBsrTable.begin(), it));
}

uint32_t
NbIotMacHeader::DecodeShortBsrIndex(uint8_t index)
{
    return kShortBsrTable[std::min<uint8_t>(index, 63)];
}

NbIotMacHeader::NbIotMacHeader()
    : m_pduType(static_cast<uint8_t>(NbIotMacPduType::DATA_SEGMENT)),
      m_ceLevel(0),
      m_rnti(0),
      m_assignedRnti(0),
      m_preambleId(0),
      m_segmentIndex(0),
      m_totalSegments(1),
      m_payloadBytes(0),
      m_sduId(0),
      m_bsrBytes(0),
      m_taCommandUs(0),
      m_imsi(0),
      m_isLastSegment(true),
      m_hasBsr(false)
{
}

NbIotMacHeader::~NbIotMacHeader()
{
}

TypeId
NbIotMacHeader::GetInstanceTypeId() const
{
    return GetTypeId();
}

uint32_t
NbIotMacHeader::GetSerializedSize() const
{
    switch (static_cast<NbIotMacPduType>(m_pduType))
    {
    case NbIotMacPduType::DATA_SEGMENT:
        return GetDataHeaderSize(m_hasBsr);
    case NbIotMacPduType::RAR:
        // 1B E/T/RAPID subheader + 6B MAC RAR (2B Temp C-RNTI + 4B CE/TA)
        return 7u;
    case NbIotMacPduType::MSG3_RRC_REQ:
        // Without BSR: 1B CCCH subheader + 1B CE + 8B IMSI = 10B (80 bits)
        // With BSR: 1B BSR subheader + 1B CCCH subheader + 1B CE/BSR CE + 8B IMSI = 11B (88 bits)
        return m_hasBsr ? 11u : 10u;
    case NbIotMacPduType::MSG4_CONTENTION_RES:
        // 1B UE Contention Resolution Identity subheader + 2B C-RNTI + 8B IMSI = 11B (88 bits)
        return 11u;
    case NbIotMacPduType::BSR:
        // 1B Short BSR subheader + 1B Short BSR MAC CE = 2B (16 bits)
        return 2u;
    case NbIotMacPduType::PAGING:
        // 1B Paging subheader + 8B IMSI = 9B (72 bits)
        return 9u;
    default:
        return GetDataHeaderSize(false);
    }
}

void
NbIotMacHeader::Serialize(Buffer::Iterator start) const
{
    switch (static_cast<NbIotMacPduType>(m_pduType))
    {
    case NbIotMacPduType::DATA_SEGMENT: {
        const bool isLast = m_isLastSegment;
        const uint16_t sarField =
            static_cast<uint16_t>(((m_sduId & 0x0Fu) << 12) | ((isLast ? 1u : 0u) << 11) |
                                  (m_segmentIndex & 0x07FFu));
        if (m_hasBsr)
        {
            start.WriteU8(kSubheaderExtBit | kLcidShortBsr);
            start.WriteU8(kLcidDtch);
            start.WriteU8(EncodeShortBsrIndex(m_bsrBytes));
            start.WriteHtonU16(sarField);
        }
        else
        {
            start.WriteU8(kLcidDtch);
            start.WriteHtonU16(sarField);
        }
        break;
    }
    case NbIotMacPduType::RAR: {
        start.WriteU8(kRarTypeBit | static_cast<uint8_t>(m_preambleId & 0x3Fu));
        start.WriteHtonU16(m_assignedRnti);
        // Bits 31..30: CE level, bits 29..28: upper 2 bits of Format 2 preamble ID (0..143),
        // bits 27..0: TA command in microseconds (up to ~268 s).
        const uint32_t cePreambleAndTa =
            (static_cast<uint32_t>(m_ceLevel & 0x03u) << 30) |
            (static_cast<uint32_t>((m_preambleId >> 6) & 0x03u) << 28) |
            (m_taCommandUs & 0x0FFFFFFFu);
        start.WriteHtonU32(cePreambleAndTa);
        break;
    }
    case NbIotMacPduType::MSG3_RRC_REQ: {
        if (m_hasBsr)
        {
            start.WriteU8(kSubheaderExtBit | kLcidShortBsr);
            start.WriteU8(kLcidCcch);
            const uint8_t ceAndBsr =
                static_cast<uint8_t>(((m_ceLevel & 0x03u) << 6) |
                                     (EncodeShortBsrIndex(m_bsrBytes) & 0x3Fu));
            start.WriteU8(ceAndBsr);
            start.WriteHtonU64(m_imsi);
        }
        else
        {
            start.WriteU8(kLcidCcch);
            start.WriteU8(m_ceLevel & 0x03u);
            start.WriteHtonU64(m_imsi);
        }
        break;
    }
    case NbIotMacPduType::MSG4_CONTENTION_RES: {
        start.WriteU8(kLcidUeContentionRes);
        start.WriteHtonU16(m_assignedRnti);
        start.WriteHtonU64(m_imsi);
        break;
    }
    case NbIotMacPduType::BSR: {
        start.WriteU8(kLcidShortBsr);
        start.WriteU8(EncodeShortBsrIndex(m_bsrBytes));
        break;
    }
    case NbIotMacPduType::PAGING: {
        start.WriteU8(kLcidPaging);
        start.WriteHtonU64(m_imsi);
        break;
    }
    default: {
        start.WriteU8(kLcidDtch);
        start.WriteHtonU16(0);
        break;
    }
    }
}

uint32_t
NbIotMacHeader::Deserialize(Buffer::Iterator start)
{
    m_pduType = static_cast<uint8_t>(NbIotMacPduType::DATA_SEGMENT);
    m_ceLevel = 0;
    m_rnti = 0;
    m_assignedRnti = 0;
    m_preambleId = 0;
    m_segmentIndex = 0;
    m_totalSegments = 1;
    m_payloadBytes = 0;
    m_sduId = 0;
    m_bsrBytes = 0;
    m_taCommandUs = 0;
    m_imsi = 0;
    m_isLastSegment = true;
    m_hasBsr = false;

    if (start.GetRemainingSize() < 1)
    {
        return 0;
    }

    const uint8_t b0 = start.ReadU8();

    // E/T/RAPID RAR subheader (T=1, bits 7..6 == 01)
    if ((b0 & 0xC0u) == kRarTypeBit)
    {
        if (start.GetRemainingSize() < 6)
        {
            return 1;
        }
        m_pduType = static_cast<uint8_t>(NbIotMacPduType::RAR);
        const uint16_t preambleLow = b0 & 0x3Fu;
        m_assignedRnti = start.ReadNtohU16();
        m_rnti = m_assignedRnti;
        const uint32_t cePreambleAndTa = start.ReadNtohU32();
        m_ceLevel = static_cast<uint8_t>((cePreambleAndTa >> 30) & 0x03u);
        const uint16_t preambleHigh = static_cast<uint16_t>((cePreambleAndTa >> 28) & 0x03u);
        m_preambleId = static_cast<uint16_t>((preambleHigh << 6) | preambleLow);
        m_taCommandUs = cePreambleAndTa & 0x0FFFFFFFu;
        return 7u;
    }

    const bool hasExt = (b0 & kSubheaderExtBit) != 0;
    const uint8_t lcid = b0 & 0x1Fu;

    if (!hasExt)
    {
        if (lcid == kLcidDtch)
        {
            if (start.GetRemainingSize() < 2)
            {
                return 1;
            }
            m_pduType = static_cast<uint8_t>(NbIotMacPduType::DATA_SEGMENT);
            const uint16_t sarField = start.ReadNtohU16();
            m_sduId = (sarField >> 12) & 0x0Fu;
            m_isLastSegment = ((sarField >> 11) & 0x01u) != 0;
            m_segmentIndex = sarField & 0x07FFu;
            m_totalSegments =
                m_isLastSegment ? static_cast<uint16_t>(m_segmentIndex + 1) : 0;
            return 3u;
        }
        if (lcid == kLcidShortBsr)
        {
            if (start.GetRemainingSize() < 1)
            {
                return 1;
            }
            m_pduType = static_cast<uint8_t>(NbIotMacPduType::BSR);
            const uint8_t bsrCe = start.ReadU8();
            m_bsrBytes = DecodeShortBsrIndex(bsrCe & 0x3Fu);
            m_hasBsr = true;
            return 2u;
        }
        if (lcid == kLcidCcch)
        {
            if (start.GetRemainingSize() < 9)
            {
                return 1;
            }
            m_pduType = static_cast<uint8_t>(NbIotMacPduType::MSG3_RRC_REQ);
            m_ceLevel = start.ReadU8() & 0x03u;
            m_imsi = start.ReadNtohU64();
            return 10u;
        }
        if (lcid == kLcidUeContentionRes)
        {
            if (start.GetRemainingSize() < 10)
            {
                return 1;
            }
            m_pduType = static_cast<uint8_t>(NbIotMacPduType::MSG4_CONTENTION_RES);
            m_assignedRnti = start.ReadNtohU16();
            m_rnti = m_assignedRnti;
            m_imsi = start.ReadNtohU64();
            return 11u;
        }
        if (lcid == kLcidPaging)
        {
            if (start.GetRemainingSize() < 8)
            {
                return 1;
            }
            m_pduType = static_cast<uint8_t>(NbIotMacPduType::PAGING);
            m_imsi = start.ReadNtohU64();
            return 9u;
        }
        return 1u;
    }

    // Extended MAC header: Short BSR MAC CE multiplexed with DTCH or CCCH
    if (lcid == kLcidShortBsr)
    {
        if (start.GetRemainingSize() < 2)
        {
            return 1;
        }
        const uint8_t b1 = start.ReadU8();
        const uint8_t lcid2 = b1 & 0x1Fu;
        const uint8_t bsrCe = start.ReadU8();
        m_bsrBytes = DecodeShortBsrIndex(bsrCe & 0x3Fu);
        m_hasBsr = true;

        if (lcid2 == kLcidDtch)
        {
            if (start.GetRemainingSize() < 2)
            {
                return 3u;
            }
            m_pduType = static_cast<uint8_t>(NbIotMacPduType::DATA_SEGMENT);
            const uint16_t sarField = start.ReadNtohU16();
            m_sduId = (sarField >> 12) & 0x0Fu;
            m_isLastSegment = ((sarField >> 11) & 0x01u) != 0;
            m_segmentIndex = sarField & 0x07FFu;
            m_totalSegments =
                m_isLastSegment ? static_cast<uint16_t>(m_segmentIndex + 1) : 0;
            return 5u;
        }
        if (lcid2 == kLcidCcch)
        {
            if (start.GetRemainingSize() < 8)
            {
                return 3u;
            }
            m_pduType = static_cast<uint8_t>(NbIotMacPduType::MSG3_RRC_REQ);
            m_ceLevel = static_cast<uint8_t>((bsrCe >> 6) & 0x03u);
            m_imsi = start.ReadNtohU64();
            return 11u;
        }
        return 3u;
    }

    return 1u;
}

void
NbIotMacHeader::Print(std::ostream& os) const
{
    os << "NbIotMacHeader(type=" << static_cast<int>(m_pduType) << ", rnti=" << m_rnti
       << ", imsi=" << m_imsi << ", sdu=" << m_sduId << ", seg=" << m_segmentIndex << "/"
       << m_totalSegments << ", last=" << m_isLastSegment << ", payload=" << m_payloadBytes
       << "B, bsr=";
    if (HasBsr())
    {
        os << m_bsrBytes << "B)";
    }
    else
    {
        os << "none)";
    }
}

void
NbIotMacHeader::SetPduType(NbIotMacPduType type)
{
    m_pduType = static_cast<uint8_t>(type);
}

NbIotMacPduType
NbIotMacHeader::GetPduType() const
{
    return static_cast<NbIotMacPduType>(m_pduType);
}

void
NbIotMacHeader::SetRnti(uint16_t rnti)
{
    m_rnti = rnti;
}

uint16_t
NbIotMacHeader::GetRnti() const
{
    return m_rnti;
}

void
NbIotMacHeader::SetImsi(uint64_t imsi)
{
    m_imsi = imsi;
}

uint64_t
NbIotMacHeader::GetImsi() const
{
    return m_imsi;
}

void
NbIotMacHeader::SetSduId(uint32_t sduId)
{
    m_sduId = sduId;
}

uint32_t
NbIotMacHeader::GetSduId() const
{
    return m_sduId;
}

void
NbIotMacHeader::SetSegmentIndex(uint16_t segIdx)
{
    m_segmentIndex = segIdx;
    if (m_totalSegments > 0)
    {
        m_isLastSegment = (m_segmentIndex + 1 >= m_totalSegments);
    }
}

uint16_t
NbIotMacHeader::GetSegmentIndex() const
{
    return m_segmentIndex;
}

void
NbIotMacHeader::SetTotalSegments(uint16_t totalSegs)
{
    m_totalSegments = totalSegs;
    m_isLastSegment = (m_totalSegments > 0) && (m_segmentIndex + 1 >= m_totalSegments);
}

uint16_t
NbIotMacHeader::GetTotalSegments() const
{
    return m_totalSegments;
}

void
NbIotMacHeader::SetIsLastSegment(bool isLast)
{
    m_isLastSegment = isLast;
    if (!isLast && m_totalSegments > 0 && m_segmentIndex + 1 >= m_totalSegments)
    {
        m_totalSegments = 0;
    }
    else if (isLast)
    {
        m_totalSegments = static_cast<uint16_t>(m_segmentIndex + 1);
    }
}

bool
NbIotMacHeader::IsLastSegment() const
{
    return m_isLastSegment;
}

void
NbIotMacHeader::SetBsrBytes(uint32_t bytes)
{
    m_bsrBytes = bytes;
    m_hasBsr = (bytes > 0);
}

uint32_t
NbIotMacHeader::GetBsrBytes() const
{
    return m_bsrBytes;
}

void
NbIotMacHeader::SetHasBsr(bool hasBsr)
{
    m_hasBsr = hasBsr;
    if (!hasBsr)
    {
        m_bsrBytes = 0;
    }
}

bool
NbIotMacHeader::HasBsr() const
{
    return m_hasBsr || (static_cast<NbIotMacPduType>(m_pduType) == NbIotMacPduType::BSR);
}

void
NbIotMacHeader::SetAssignedRnti(uint16_t rnti)
{
    m_assignedRnti = rnti;
}

uint16_t
NbIotMacHeader::GetAssignedRnti() const
{
    return m_assignedRnti;
}

void
NbIotMacHeader::SetPreambleId(uint16_t preambleId)
{
    m_preambleId = preambleId;
}

uint16_t
NbIotMacHeader::GetPreambleId() const
{
    return m_preambleId;
}

void
NbIotMacHeader::SetTaCommandUs(uint32_t taUs)
{
    m_taCommandUs = taUs;
}

uint32_t
NbIotMacHeader::GetTaCommandUs() const
{
    return m_taCommandUs;
}

void
NbIotMacHeader::SetCeLevel(NbIotCoverageLevel ce)
{
    m_ceLevel = static_cast<uint8_t>(ce);
}

NbIotCoverageLevel
NbIotMacHeader::GetCeLevel() const
{
    return static_cast<NbIotCoverageLevel>(m_ceLevel);
}

void
NbIotMacHeader::SetPayloadBytes(uint16_t bytes)
{
    m_payloadBytes = bytes;
}

uint16_t
NbIotMacHeader::GetPayloadBytes() const
{
    return m_payloadBytes;
}

} // namespace ns3
