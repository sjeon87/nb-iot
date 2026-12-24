/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "nb-iot-net-device.h"

#include "ns3/channel.h"
#include "ns3/iana-ieee802-numbers.h"
#include "ns3/ipv4-header.h"
#include "ns3/ipv6-header.h"
#include "ns3/log.h"
#include "ns3/node.h"
#include "ns3/uinteger.h"

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NbIotNetDevice");

// ========================================================================= //
// NbIotNetDevice
// ========================================================================= //

NS_OBJECT_ENSURE_REGISTERED(NbIotNetDevice);

TypeId
NbIotNetDevice::GetTypeId()
{
    static TypeId tid =
        TypeId("ns3::NbIotNetDevice")
            .SetParent<NetDevice>()
            .SetGroupName("NbIot")
            .AddAttribute("Mtu",
                          "Maximum Transmission Unit (bytes).",
                          UintegerValue(1500),
                          MakeUintegerAccessor(&NbIotNetDevice::SetMtu, &NbIotNetDevice::GetMtu),
                          MakeUintegerChecker<uint16_t>())
            .AddTraceSource("RxDrop",
                            "Packet dropped because no protocol handler consumed it.",
                            MakeTraceSourceAccessor(&NbIotNetDevice::m_rxDropTrace),
                            "ns3::Packet::TracedCallback");
    return tid;
}

NbIotNetDevice::NbIotNetDevice()
    : m_node(nullptr),
      m_ifIndex(0),
      m_mtu(1500),
      m_linkUp(true),
      m_address(Mac48Address::Allocate())
{
    NS_LOG_FUNCTION(this);
}

NbIotNetDevice::~NbIotNetDevice()
{
    NS_LOG_FUNCTION(this);
}

void
NbIotNetDevice::DoDispose()
{
    NS_LOG_FUNCTION(this);
    m_node = nullptr;
    m_rxCallback = MakeNullCallback<bool, Ptr<NetDevice>, Ptr<const Packet>, uint16_t, const Address&>();
    NetDevice::DoDispose();
}

void
NbIotNetDevice::SetIfIndex(const uint32_t index)
{
    m_ifIndex = index;
}

uint32_t
NbIotNetDevice::GetIfIndex() const
{
    return m_ifIndex;
}

Ptr<Channel>
NbIotNetDevice::GetChannel() const
{
    return nullptr;
}

void
NbIotNetDevice::SetAddress(Address address)
{
    if (Mac48Address::IsMatchingType(address))
    {
        m_address = Mac48Address::ConvertFrom(address);
    }
}

Address
NbIotNetDevice::GetAddress() const
{
    return m_address;
}

bool
NbIotNetDevice::SetMtu(const uint16_t mtu)
{
    m_mtu = mtu;
    return true;
}

uint16_t
NbIotNetDevice::GetMtu() const
{
    return m_mtu;
}

bool
NbIotNetDevice::IsLinkUp() const
{
    return m_linkUp;
}

void
NbIotNetDevice::AddLinkChangeCallback(Callback<void> callback)
{
    m_linkChangeCallbacks.ConnectWithoutContext(callback);
}

bool
NbIotNetDevice::IsBroadcast() const
{
    return true;
}

Address
NbIotNetDevice::GetBroadcast() const
{
    return Mac48Address::GetBroadcast();
}

bool
NbIotNetDevice::IsMulticast() const
{
    return false;
}

Address
NbIotNetDevice::GetMulticast(Ipv4Address multicastGroup) const
{
    return Mac48Address::GetMulticast(multicastGroup);
}

Address
NbIotNetDevice::GetMulticast(Ipv6Address addr) const
{
    return Mac48Address::GetMulticast(addr);
}

bool
NbIotNetDevice::IsBridge() const
{
    return false;
}

bool
NbIotNetDevice::IsPointToPoint() const
{
    return false;
}

bool
NbIotNetDevice::SendFrom(Ptr<Packet> /* packet */,
                         const Address& /* source */,
                         const Address& /* dest */,
                         uint16_t /* protocolNumber */)
{
    return false;
}

Ptr<Node>
NbIotNetDevice::GetNode() const
{
    return m_node;
}

void
NbIotNetDevice::SetNode(Ptr<Node> node)
{
    m_node = node;
}

bool
NbIotNetDevice::NeedsArp() const
{
    return false;
}

void
NbIotNetDevice::SetReceiveCallback(NetDevice::ReceiveCallback cb)
{
    m_rxCallback = cb;
}

void
NbIotNetDevice::SetPromiscReceiveCallback(PromiscReceiveCallback /* cb */)
{
}

bool
NbIotNetDevice::SupportsSendFrom() const
{
    return false;
}

void
NbIotNetDevice::ForwardUp(Ptr<Packet> packet)
{
    NS_LOG_FUNCTION(this << packet);
    if (!packet || m_rxCallback.IsNull())
    {
        return;
    }

    Ipv4Header ipv4Header;
    Ipv6Header ipv6Header;
    if (packet->PeekHeader(ipv4Header) != 0)
    {
        if (!m_rxCallback(this, packet, iana::ieee802numbers::IPV4, Address()))
        {
            m_rxDropTrace(packet);
        }
    }
    else if (packet->PeekHeader(ipv6Header) != 0)
    {
        if (!m_rxCallback(this, packet, iana::ieee802numbers::IPV6, Address()))
        {
            m_rxDropTrace(packet);
        }
    }
    else
    {
        m_rxDropTrace(packet);
    }
}

// ========================================================================= //
// NbIotEnbNetDevice
// ========================================================================= //

NS_OBJECT_ENSURE_REGISTERED(NbIotEnbNetDevice);

TypeId
NbIotEnbNetDevice::GetTypeId()
{
    static TypeId tid = TypeId("ns3::NbIotEnbNetDevice")
                            .SetParent<NbIotNetDevice>()
                            .SetGroupName("NbIot")
                            .AddConstructor<NbIotEnbNetDevice>();
    return tid;
}

NbIotEnbNetDevice::NbIotEnbNetDevice()
    : m_phy(nullptr),
      m_mac(nullptr),
      m_cellId(1),
      m_ulRxPackets(0),
      m_dlTxPackets(0)
{
    NS_LOG_FUNCTION(this);
}

NbIotEnbNetDevice::~NbIotEnbNetDevice()
{
    NS_LOG_FUNCTION(this);
}

void
NbIotEnbNetDevice::DoInitialize()
{
    NS_LOG_FUNCTION(this);
    if (m_phy)
    {
        m_phy->Initialize();
    }
    if (m_mac)
    {
        m_mac->Initialize();
    }
    NbIotNetDevice::DoInitialize();
}

void
NbIotEnbNetDevice::DoDispose()
{
    NS_LOG_FUNCTION(this);
    if (m_mac)
    {
        m_mac->Dispose();
        m_mac = nullptr;
    }
    if (m_phy)
    {
        m_phy->Dispose();
        m_phy = nullptr;
    }
    m_ipToImsi.clear();
    NbIotNetDevice::DoDispose();
}

void
NbIotEnbNetDevice::SetPhy(Ptr<NbIotEnbPhy> phy)
{
    m_phy = phy;
    if (m_phy)
    {
        m_phy->SetDevice(this);
        m_phy->SetCellId(m_cellId);
    }
}

Ptr<NbIotEnbPhy>
NbIotEnbNetDevice::GetPhy() const
{
    return m_phy;
}

void
NbIotEnbNetDevice::SetMac(Ptr<NbIotEnbMac> mac)
{
    m_mac = mac;
    if (m_mac)
    {
        m_mac->SetUlSduRxCallback(MakeCallback(&NbIotEnbNetDevice::HandleUlSdu, this));
    }
}

Ptr<NbIotEnbMac>
NbIotEnbNetDevice::GetMac() const
{
    return m_mac;
}

void
NbIotEnbNetDevice::SetCellId(uint16_t cellId)
{
    m_cellId = cellId;
    if (m_phy)
    {
        m_phy->SetCellId(cellId);
    }
}

uint16_t
NbIotEnbNetDevice::GetCellId() const
{
    return m_cellId;
}

void
NbIotEnbNetDevice::RegisterUeIp(Ipv4Address ueAddr, uint64_t imsi)
{
    m_ipToImsi[ueAddr] = imsi;
}

bool
NbIotEnbNetDevice::Send(Ptr<Packet> packet,
                        const Address& /* dest */,
                        uint16_t /* protocolNumber */)
{
    NS_LOG_FUNCTION(this << packet);
    if (!packet || !m_mac)
    {
        return false;
    }

    Ipv4Header ipHdr;
    if (packet->PeekHeader(ipHdr) == 0)
    {
        NS_LOG_WARN("NbIotEnbNetDevice::Send supports IPv4 packets");
        return false;
    }

    const Ipv4Address dstIp = ipHdr.GetDestination();
    auto it = m_ipToImsi.find(dstIp);
    if (it == m_ipToImsi.end())
    {
        NS_LOG_WARN("NbIotEnbNetDevice: no UE IMSI registered for destination IP " << dstIp);
        return false;
    }

    m_dlTxPackets++;
    return m_mac->EnqueueDlSdu(it->second, packet);
}

void
NbIotEnbNetDevice::HandleUlSdu(uint64_t imsi, uint16_t /* rnti */, Ptr<Packet> packet)
{
    NS_LOG_FUNCTION(this << imsi << packet);
    if (!packet)
    {
        return;
    }
    Ipv4Header ipHdr;
    if (packet->PeekHeader(ipHdr) != 0)
    {
        m_ipToImsi[ipHdr.GetSource()] = imsi;
    }
    m_ulRxPackets++;
    ForwardUp(packet);
}

uint64_t
NbIotEnbNetDevice::GetUlRxPacketCount() const
{
    return m_ulRxPackets;
}

uint64_t
NbIotEnbNetDevice::GetDlTxPacketCount() const
{
    return m_dlTxPackets;
}

// ========================================================================= //
// NbIotUeNetDevice
// ========================================================================= //

NS_OBJECT_ENSURE_REGISTERED(NbIotUeNetDevice);

TypeId
NbIotUeNetDevice::GetTypeId()
{
    static TypeId tid = TypeId("ns3::NbIotUeNetDevice")
                            .SetParent<NbIotNetDevice>()
                            .SetGroupName("NbIot")
                            .AddConstructor<NbIotUeNetDevice>();
    return tid;
}

NbIotUeNetDevice::NbIotUeNetDevice()
    : m_phy(nullptr),
      m_mac(nullptr),
      m_rrc(nullptr),
      m_energyModel(nullptr),
      m_imsi(1),
      m_ulTxPackets(0),
      m_dlRxPackets(0)
{
    NS_LOG_FUNCTION(this);
}

NbIotUeNetDevice::~NbIotUeNetDevice()
{
    NS_LOG_FUNCTION(this);
}

void
NbIotUeNetDevice::DoInitialize()
{
    NS_LOG_FUNCTION(this);
    if (m_phy)
    {
        m_phy->Initialize();
    }
    if (m_rrc)
    {
        m_rrc->Initialize();
    }
    if (m_mac)
    {
        m_mac->Initialize();
    }
    NbIotNetDevice::DoInitialize();
}

void
NbIotUeNetDevice::DoDispose()
{
    NS_LOG_FUNCTION(this);
    if (m_mac)
    {
        m_mac->Dispose();
        m_mac = nullptr;
    }
    if (m_rrc)
    {
        m_rrc->Dispose();
        m_rrc = nullptr;
    }
    if (m_phy)
    {
        m_phy->Dispose();
        m_phy = nullptr;
    }
    m_energyModel = nullptr;
    NbIotNetDevice::DoDispose();
}

void
NbIotUeNetDevice::SetPhy(Ptr<NbIotUePhy> phy)
{
    m_phy = phy;
    if (m_phy)
    {
        m_phy->SetDevice(this);
        m_phy->SetImsi(m_imsi);
    }
}

Ptr<NbIotUePhy>
NbIotUeNetDevice::GetPhy() const
{
    return m_phy;
}

void
NbIotUeNetDevice::SetMac(Ptr<NbIotUeMac> mac)
{
    m_mac = mac;
    if (m_mac)
    {
        m_mac->SetImsi(m_imsi);
        m_mac->SetDlSduRxCallback(MakeCallback(&NbIotUeNetDevice::HandleDlSdu, this));
    }
}

Ptr<NbIotUeMac>
NbIotUeNetDevice::GetMac() const
{
    return m_mac;
}

void
NbIotUeNetDevice::SetRrc(Ptr<NbIotUeRrc> rrc)
{
    m_rrc = rrc;
}

Ptr<NbIotUeRrc>
NbIotUeNetDevice::GetRrc() const
{
    return m_rrc;
}

void
NbIotUeNetDevice::SetEnergyModel(Ptr<NbIotUeEnergyModel> energyModel)
{
    m_energyModel = energyModel;
}

Ptr<NbIotUeEnergyModel>
NbIotUeNetDevice::GetEnergyModel() const
{
    return m_energyModel;
}

void
NbIotUeNetDevice::SetImsi(uint64_t imsi)
{
    m_imsi = imsi;
    if (m_phy)
    {
        m_phy->SetImsi(imsi);
    }
    if (m_mac)
    {
        m_mac->SetImsi(imsi);
    }
}

uint64_t
NbIotUeNetDevice::GetImsi() const
{
    return m_imsi;
}

bool
NbIotUeNetDevice::Send(Ptr<Packet> packet,
                       const Address& /* dest */,
                       uint16_t /* protocolNumber */)
{
    NS_LOG_FUNCTION(this << packet);
    if (!packet || !m_mac)
    {
        return false;
    }
    m_ulTxPackets++;
    return m_mac->EnqueueUlSdu(packet);
}

void
NbIotUeNetDevice::HandleDlSdu(Ptr<Packet> packet)
{
    NS_LOG_FUNCTION(this << packet);
    if (!packet)
    {
        return;
    }
    m_dlRxPackets++;
    ForwardUp(packet);
}

uint64_t
NbIotUeNetDevice::GetUlTxPacketCount() const
{
    return m_ulTxPackets;
}

uint64_t
NbIotUeNetDevice::GetDlRxPacketCount() const
{
    return m_dlRxPackets;
}

} // namespace ns3
