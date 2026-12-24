/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef NB_IOT_NET_DEVICE_H
#define NB_IOT_NET_DEVICE_H

#include "nb-iot-common.h"
#include "nb-iot-energy-model.h"
#include "nb-iot-mac.h"
#include "nb-iot-phy.h"
#include "nb-iot-rrc.h"

#include "ns3/ipv4-address.h"
#include "ns3/mac48-address.h"
#include "ns3/net-device.h"
#include "ns3/traced-callback.h"

#include <cstdint>
#include <map>

namespace ns3
{

/**
 * @ingroup nb-iot
 * @brief Base NetDevice for NB-IoT eNB and UE devices with full IPv4/UDP stack integration.
 *
 * Implements ns-3 NetDevice with NeedsArp() == false (standard cellular IP bearer model).
 */
class NbIotNetDevice : public NetDevice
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
    NbIotNetDevice();

    /**
     * @brief Destructor.
     */
    ~NbIotNetDevice() override;

    void DoDispose() override;

    // NetDevice interface overrides
    void SetIfIndex(const uint32_t index) override;
    uint32_t GetIfIndex() const override;
    Ptr<Channel> GetChannel() const override;
    void SetAddress(Address address) override;
    Address GetAddress() const override;
    bool SetMtu(const uint16_t mtu) override;
    uint16_t GetMtu() const override;
    bool IsLinkUp() const override;
    void AddLinkChangeCallback(Callback<void> callback) override;
    bool IsBroadcast() const override;
    Address GetBroadcast() const override;
    bool IsMulticast() const override;
    Address GetMulticast(Ipv4Address multicastGroup) const override;
    Address GetMulticast(Ipv6Address addr) const override;
    bool IsBridge() const override;
    bool IsPointToPoint() const override;
    bool SendFrom(Ptr<Packet> packet,
                  const Address& source,
                  const Address& dest,
                  uint16_t protocolNumber) override;
    Ptr<Node> GetNode() const override;
    void SetNode(Ptr<Node> node) override;
    bool NeedsArp() const override;
    void SetReceiveCallback(NetDevice::ReceiveCallback cb) override;
    void SetPromiscReceiveCallback(PromiscReceiveCallback cb) override;
    bool SupportsSendFrom() const override;

  protected:
    /**
     * @brief Forward a received IPv4/IPv6 packet up to the node's IP stack.
     * @param packet Received IP packet.
     */
    void ForwardUp(Ptr<Packet> packet);

    Ptr<Node> m_node;                       ///< Owning Node
    NetDevice::ReceiveCallback m_rxCallback;///< IP layer receive callback
    TracedCallback<> m_linkChangeCallbacks; ///< Link change callbacks
    TracedCallback<Ptr<const Packet>> m_rxDropTrace; ///< Dropped RX packet trace
    uint32_t m_ifIndex;                     ///< Interface index
    uint16_t m_mtu;                         ///< Device MTU (bytes)
    bool m_linkUp;                          ///< Link status
    Mac48Address m_address;                 ///< Device MAC address
};

/**
 * @ingroup nb-iot
 * @brief NB-IoT eNB / NTN Gateway-or-Satellite NetDevice.
 *
 * Bridges ns-3 IPv4 traffic to and from attached NB-IoT UEs via NbIotEnbMac and NbIotEnbPhy.
 */
class NbIotEnbNetDevice : public NbIotNetDevice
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
    NbIotEnbNetDevice();

    /**
     * @brief Destructor.
     */
    ~NbIotEnbNetDevice() override;

    void DoInitialize() override;
    void DoDispose() override;

    bool Send(Ptr<Packet> packet, const Address& dest, uint16_t protocolNumber) override;

    /**
     * @brief Set eNB PHY instance.
     * @param phy NbIotEnbPhy pointer.
     */
    void SetPhy(Ptr<NbIotEnbPhy> phy);

    /**
     * @brief Get eNB PHY instance.
     * @return NbIotEnbPhy pointer.
     */
    Ptr<NbIotEnbPhy> GetPhy() const;

    /**
     * @brief Set eNB MAC instance.
     * @param mac NbIotEnbMac pointer.
     */
    void SetMac(Ptr<NbIotEnbMac> mac);

    /**
     * @brief Get eNB MAC instance.
     * @return NbIotEnbMac pointer.
     */
    Ptr<NbIotEnbMac> GetMac() const;

    /**
     * @brief Set cell ID on device and PHY.
     * @param cellId Cell identifier.
     */
    void SetCellId(uint16_t cellId);

    /**
     * @brief Get cell ID.
     * @return Cell identifier.
     */
    uint16_t GetCellId() const;

    /**
     * @brief Register an IPv4 address -> UE IMSI mapping for downlink routing.
     * @param ueAddr UE IPv4 address.
     * @param imsi UE IMSI.
     */
    void RegisterUeIp(Ipv4Address ueAddr, uint64_t imsi);

    /**
     * @brief Get total UL IP packets received by this eNB.
     * @return UL IP packet count.
     */
    uint64_t GetUlRxPacketCount() const;

    /**
     * @brief Get total DL IP packets submitted to this eNB.
     * @return DL IP packet count.
     */
    uint64_t GetDlTxPacketCount() const;

  private:
    void HandleUlSdu(uint64_t imsi, uint16_t rnti, Ptr<Packet> packet);

    Ptr<NbIotEnbPhy> m_phy;                   ///< eNB PHY
    Ptr<NbIotEnbMac> m_mac;                   ///< eNB MAC
    uint16_t m_cellId;                        ///< Cell ID
    std::map<Ipv4Address, uint64_t> m_ipToImsi; ///< UE IPv4 -> IMSI lookup for DL routing
    uint64_t m_ulRxPackets;                   ///< Received UL IP packets
    uint64_t m_dlTxPackets;                   ///< Submitted DL IP packets
};

/**
 * @ingroup nb-iot
 * @brief NB-IoT UE NetDevice connecting ns-3 IPv4/UDP stack to NbIotUeRrc, NbIotUeMac,
 * NbIotUePhy, and optional NbIotUeEnergyModel.
 */
class NbIotUeNetDevice : public NbIotNetDevice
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
    NbIotUeNetDevice();

    /**
     * @brief Destructor.
     */
    ~NbIotUeNetDevice() override;

    void DoInitialize() override;
    void DoDispose() override;

    bool Send(Ptr<Packet> packet, const Address& dest, uint16_t protocolNumber) override;

    /**
     * @brief Set UE PHY instance.
     * @param phy NbIotUePhy pointer.
     */
    void SetPhy(Ptr<NbIotUePhy> phy);

    /**
     * @brief Get UE PHY instance.
     * @return NbIotUePhy pointer.
     */
    Ptr<NbIotUePhy> GetPhy() const;

    /**
     * @brief Set UE MAC instance.
     * @param mac NbIotUeMac pointer.
     */
    void SetMac(Ptr<NbIotUeMac> mac);

    /**
     * @brief Get UE MAC instance.
     * @return NbIotUeMac pointer.
     */
    Ptr<NbIotUeMac> GetMac() const;

    /**
     * @brief Set UE RRC instance.
     * @param rrc NbIotUeRrc pointer.
     */
    void SetRrc(Ptr<NbIotUeRrc> rrc);

    /**
     * @brief Get UE RRC instance.
     * @return NbIotUeRrc pointer.
     */
    Ptr<NbIotUeRrc> GetRrc() const;

    /**
     * @brief Set UE energy model (optional).
     * @param energyModel NbIotUeEnergyModel pointer.
     */
    void SetEnergyModel(Ptr<NbIotUeEnergyModel> energyModel);

    /**
     * @brief Get UE energy model (may be nullptr if not installed).
     * @return NbIotUeEnergyModel pointer.
     */
    Ptr<NbIotUeEnergyModel> GetEnergyModel() const;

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
     * @brief Get total UL IP packets submitted by this UE.
     * @return UL IP packet count.
     */
    uint64_t GetUlTxPacketCount() const;

    /**
     * @brief Get total DL IP packets received by this UE.
     * @return DL IP packet count.
     */
    uint64_t GetDlRxPacketCount() const;

  private:
    void HandleDlSdu(Ptr<Packet> packet);

    Ptr<NbIotUePhy> m_phy;                   ///< UE PHY
    Ptr<NbIotUeMac> m_mac;                   ///< UE MAC
    Ptr<NbIotUeRrc> m_rrc;                   ///< UE RRC
    Ptr<NbIotUeEnergyModel> m_energyModel;   ///< Optional UE energy model
    uint64_t m_imsi;                         ///< UE IMSI
    uint64_t m_ulTxPackets;                  ///< Submitted UL IP packets
    uint64_t m_dlRxPackets;                  ///< Received DL IP packets
};

} // namespace ns3

#endif /* NB_IOT_NET_DEVICE_H */
