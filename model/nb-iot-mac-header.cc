/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "nb-iot-mac-header.h"

#include "ns3/log.h"

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NbIotMacHeader");
NS_OBJECT_ENSURE_REGISTERED(NbIotMacHeader);

TypeId
NbIotMacHeader::GetTypeId()
{
    static TypeId tid = TypeId("ns3::NbIotMacHeader")
                            .SetParent<Header>()
                            .SetGroupName("NbIot")
                            .AddConstructor<NbIotMacHeader>();
    return tid;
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
      m_imsi(0)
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
    // 2 * 1 + 6 * 2 + 3 * 4 + 1 * 8 = 34 bytes fixed header
    return 34;
}

void
NbIotMacHeader::Serialize(Buffer::Iterator start) const
{
    start.WriteU8(m_pduType);
    start.WriteU8(m_ceLevel);
    start.WriteHtonU16(m_rnti);
    start.WriteHtonU16(m_assignedRnti);
    start.WriteHtonU16(m_preambleId);
    start.WriteHtonU16(m_segmentIndex);
    start.WriteHtonU16(m_totalSegments);
    start.WriteHtonU16(m_payloadBytes);
    start.WriteHtonU32(m_sduId);
    start.WriteHtonU32(m_bsrBytes);
    start.WriteHtonU32(m_taCommandUs);
    start.WriteHtonU64(m_imsi);
}

uint32_t
NbIotMacHeader::Deserialize(Buffer::Iterator start)
{
    m_pduType = start.ReadU8();
    m_ceLevel = start.ReadU8();
    m_rnti = start.ReadNtohU16();
    m_assignedRnti = start.ReadNtohU16();
    m_preambleId = start.ReadNtohU16();
    m_segmentIndex = start.ReadNtohU16();
    m_totalSegments = start.ReadNtohU16();
    m_payloadBytes = start.ReadNtohU16();
    m_sduId = start.ReadNtohU32();
    m_bsrBytes = start.ReadNtohU32();
    m_taCommandUs = start.ReadNtohU32();
    m_imsi = start.ReadNtohU64();
    return GetSerializedSize();
}

void
NbIotMacHeader::Print(std::ostream& os) const
{
    os << "NbIotMacHeader(type=" << static_cast<int>(m_pduType) << ", rnti=" << m_rnti
       << ", imsi=" << m_imsi << ", sdu=" << m_sduId << ", seg=" << m_segmentIndex << "/"
       << m_totalSegments << ", payload=" << m_payloadBytes << "B, bsr=" << m_bsrBytes << "B)";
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
}

uint16_t
NbIotMacHeader::GetTotalSegments() const
{
    return m_totalSegments;
}

void
NbIotMacHeader::SetBsrBytes(uint32_t bytes)
{
    m_bsrBytes = bytes;
}

uint32_t
NbIotMacHeader::GetBsrBytes() const
{
    return m_bsrBytes;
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
