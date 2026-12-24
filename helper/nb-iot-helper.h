/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef NB_IOT_HELPER_H
#define NB_IOT_HELPER_H

#include "ns3/basic-energy-source.h"
#include "ns3/device-energy-model-container.h"
#include "ns3/ipv4-address-helper.h"
#include "ns3/ipv4-interface-container.h"
#include "ns3/multi-model-spectrum-channel.h"
#include "ns3/nb-iot-common.h"
#include "ns3/nb-iot-energy-model.h"
#include "ns3/nb-iot-net-device.h"
#include "ns3/nb-iot-ntn-model.h"
#include "ns3/net-device-container.h"
#include "ns3/node-container.h"
#include "ns3/object-factory.h"
#include "ns3/propagation-loss-model.h"

#include <array>
#include <cstdint>
#include <string>

namespace ns3
{

/**
 * @ingroup nb-iot
 * @brief High-level helper for configuring and deploying Terrestrial NB-IoT and Rel-17 NB-IoT
 * NTN (LEO / MEO / GEO, Transparent / Regenerative) networks in ns-3.
 */
class NbIotHelper : public Object
{
  public:
    /**
     * @brief Get the TypeId.
     * @return The object TypeId.
     */
    static TypeId GetTypeId();

    /**
     * @brief Default constructor (initializes terrestrial defaults).
     */
    NbIotHelper();

    /**
     * @brief Destructor.
     */
    ~NbIotHelper() override;

    void DoDispose() override;

    /**
     * @brief Configure the helper for Terrestrial NB-IoT operation.
     *
     * Sets up FDD DL/UL MultiModelSpectrumChannels with ConstantSpeedPropagationDelayModel
     * and LogDistancePropagationLossModel (configurable via SetPathlossModelType).
     *
     * @param dlFreqHz Downlink center frequency in Hz (default 925 MHz, Band 8).
     * @param ulFreqHz Uplink center frequency in Hz (default 880 MHz, Band 8).
     * @param deploymentMode Standalone, Guard-band, or In-band deployment.
     */
    void ConfigureTerrestrial(double dlFreqHz = 925.0e6,
                              double ulFreqHz = 880.0e6,
                              NbIotDeploymentMode deploymentMode = NbIotDeploymentMode::STANDALONE);

    /**
     * @brief Configure the helper for 3GPP Rel-17 NB-IoT NTN operation.
     *
     * Sets up FDD DL/UL MultiModelSpectrumChannels with 3GPP TR 38.811 NTN pathloss and
     * channel condition models, ConstantSpeedPropagationDelayModel, NTN link-budget antenna
     * gains (30 dBi LEO / 51 dBi GEO per TR 38.821), and NTN CE0-2 configurations.
     *
     * @param payloadMode NTN_TRANSPARENT (bent-pipe) or NTN_REGENERATIVE (on-board eNB).
     * @param orbitType LEO, MEO, or GEO.
     * @param ntnScenario One of "Rural", "Suburban", "Urban", "DenseUrban".
     * @param dlFreqHz Downlink center frequency in Hz (default 2170 MHz, S-band n256).
     * @param ulFreqHz Uplink center frequency in Hz (default 1980 MHz, S-band n256).
     * @param shadowingEnabled Enable log-normal shadow fading in TR 38.811 PLM.
     */
    void ConfigureNtn(NbIotNtnPayloadMode payloadMode,
                      NbIotNtnOrbitType orbitType,
                      const std::string& ntnScenario = "Rural",
                      double dlFreqHz = 2170.0e6,
                      double ulFreqHz = 1980.0e6,
                      bool shadowingEnabled = false);

    /**
     * @brief Override pathloss model TypeId used on both DL and UL channels.
     * @param typeIdName TypeId string (e.g., "ns3::LogDistancePropagationLossModel").
     */
    void SetPathlossModelType(const std::string& typeIdName);

    /**
     * @brief Set an attribute on the pathloss model factory.
     * @param name Attribute name.
     * @param value Attribute value.
     */
    void SetPathlossModelAttribute(const std::string& name, const AttributeValue& value);

    /**
     * @brief Set an attribute on NbIotNtnModel instances created by this helper.
     * @param name Attribute name.
     * @param value Attribute value.
     */
    void SetNtnAttribute(const std::string& name, const AttributeValue& value);

    /**
     * @brief Set an attribute on NbIotErrorModel instances.
     * @param name Attribute name.
     * @param value Attribute value.
     */
    void SetErrorModelAttribute(const std::string& name, const AttributeValue& value);

    /**
     * @brief Set an attribute on NbIotEnbPhy instances.
     * @param name Attribute name.
     * @param value Attribute value.
     */
    void SetEnbPhyAttribute(const std::string& name, const AttributeValue& value);

    /**
     * @brief Set an attribute on NbIotUePhy instances.
     * @param name Attribute name.
     * @param value Attribute value.
     */
    void SetUePhyAttribute(const std::string& name, const AttributeValue& value);

    /**
     * @brief Set an attribute on NbIotEnbMac instances.
     * @param name Attribute name.
     * @param value Attribute value.
     */
    void SetEnbMacAttribute(const std::string& name, const AttributeValue& value);

    /**
     * @brief Set an attribute on NbIotUeRrc instances.
     * @param name Attribute name.
     * @param value Attribute value.
     */
    void SetUeRrcAttribute(const std::string& name, const AttributeValue& value);

    /**
     * @brief Set eNB/satellite antenna gain (dBi) applied to IsotropicAntennaModel.
     * @param gainDb Antenna gain in dBi.
     */
    void SetEnbAntennaGainDb(double gainDb);

    /**
     * @brief Set UE antenna gain (dBi).
     * @param gainDb Antenna gain in dBi.
     */
    void SetUeAntennaGainDb(double gainDb);

    /**
     * @brief Set custom CE0/CE1/CE2 configurations.
     * @param configs Array of 3 CE configs.
     */
    void SetCeConfigs(const std::array<NbIotCeConfig, 3>& configs);

    /**
     * @brief Install NbIotEnbNetDevice on Terrestrial eNB or Regenerative Satellite-eNB nodes.
     * @param enbNodes NodeContainer of eNB / satellite nodes.
     * @return NetDeviceContainer of installed NbIotEnbNetDevices.
     */
    NetDeviceContainer InstallEnbDevice(NodeContainer enbNodes);

    /**
     * @brief Install an NTN Transparent (bent-pipe) NbIotEnbNetDevice on a ground gateway node
     * paired with an orbiting or geostationary satellite relay node.
     *
     * The IPv4/UDP NetDevice resides on gatewayNode while service-link RF propagation uses
     * satelliteNode's mobility and feeder-link propagation delay/elevation uses gatewayNode <->
     * satelliteNode geometry.
     *
     * @param gatewayNode Ground gateway/eNB node.
     * @param satelliteNode Relay satellite node (with LeoCircularOrbitMobilityModel or
     * GeocentricEcefMobilityModel).
     * @return Installed NbIotEnbNetDevice pointer.
     */
    Ptr<NbIotEnbNetDevice> InstallTransparentNtnEnbDevice(Ptr<Node> gatewayNode,
                                                          Ptr<Node> satelliteNode);

    /**
     * @brief Install NbIotUeNetDevice on UE nodes.
     * @param ueNodes NodeContainer of UE nodes.
     * @return NetDeviceContainer of installed NbIotUeNetDevices.
     */
    NetDeviceContainer InstallUeDevice(NodeContainer ueNodes);

    /**
     * @brief Attach UEs to a serving eNB/NTN cell (syncs cellId, CE configs, and NTN model).
     * @param ueDevs UE NetDeviceContainer.
     * @param enbDev Serving NbIotEnbNetDevice.
     */
    void Attach(NetDeviceContainer ueDevs, Ptr<NetDevice> enbDev);

    /**
     * @brief Attach a single UE device to a serving eNB/NTN cell.
     * @param ueDev UE NetDevice.
     * @param enbDev Serving NbIotEnbNetDevice.
     */
    void Attach(Ptr<NetDevice> ueDev, Ptr<NetDevice> enbDev);

    /**
     * @brief Assign IPv4 addresses to eNB and UE devices and register UE IP->IMSI routes on eNB.
     *
     * Nodes must already have InternetStackHelper installed.
     *
     * @param enbDevs eNB NetDeviceContainer.
     * @param ueDevs UE NetDeviceContainer.
     * @param network Network base address (default "10.1.0.0").
     * @param mask Network mask (default "255.255.255.0").
     * @return Ipv4InterfaceContainer (eNB interfaces first, then UE interfaces).
     */
    Ipv4InterfaceContainer AssignIpv4Addresses(NetDeviceContainer enbDevs,
                                               NetDeviceContainer ueDevs,
                                               Ipv4Address network = Ipv4Address("10.1.0.0"),
                                               Ipv4Mask mask = Ipv4Mask("255.255.255.0"));

    /**
     * @brief Install BasicEnergySource + NbIotUeEnergyModel on each UE node and attach to UE PHY.
     *
     * @param ueDevs UE NetDeviceContainer.
     * @param initialEnergyJ Initial battery energy in Joules (default 10000 J).
     * @param supplyVoltageV Supply voltage in Volts (default 3.6 V).
     * @return Container of installed NbIotUeEnergyModel instances.
     */
    energy::DeviceEnergyModelContainer InstallUeEnergyModel(NetDeviceContainer ueDevs,
                                                            double initialEnergyJ = 10000.0,
                                                            double supplyVoltageV = 3.6);

    /**
     * @brief Get downlink SpectrumChannel.
     * @return DL MultiModelSpectrumChannel.
     */
    Ptr<MultiModelSpectrumChannel> GetDownlinkChannel() const;

    /**
     * @brief Get uplink SpectrumChannel.
     * @return UL MultiModelSpectrumChannel.
     */
    Ptr<MultiModelSpectrumChannel> GetUplinkChannel() const;

    /**
     * @brief Install a LEO circular orbit mobility model on a satellite node.
     *
     * @param satNode Target satellite node.
     * @param altitudeKm Orbit altitude in km (e.g., 600.0 or 1200.0).
     * @param inclinationDeg Orbital inclination in degrees (e.g., 53.0 or 87.5).
     * @param ascendingNodeLonDeg Ascending node longitude at t=0 (degrees).
     * @param argOfLatDeg Argument of latitude at t=0 (degrees).
     * @return Installed MobilityModel pointer.
     */
    static Ptr<MobilityModel> InstallLeoSatelliteMobility(Ptr<Node> satNode,
                                                          double altitudeKm,
                                                          double inclinationDeg,
                                                          double ascendingNodeLonDeg,
                                                          double argOfLatDeg);

    /**
     * @brief Install a stationary GEO satellite mobility model (GeocentricEcefMobilityModel).
     *
     * @param satNode Target satellite node.
     * @param satLonDeg Sub-satellite longitude in degrees.
     * @param altitudeKm Geostationary altitude in km (default 35786.0).
     * @return Installed MobilityModel pointer.
     */
    static Ptr<MobilityModel> InstallGeoSatelliteMobility(Ptr<Node> satNode,
                                                          double satLonDeg,
                                                          double altitudeKm = 35786.0);

    /**
     * @brief Install a fixed ground GeocentricEcefMobilityModel (compatible with LEO/GEO ECEF
     * and ThreeGppNTNPropagationLossModel).
     *
     * @param node Ground UE or gateway node.
     * @param latDeg Latitude in degrees [-90, 90].
     * @param lonDeg Longitude in degrees [-180, 180].
     * @param altM Altitude above sea level in meters.
     * @return Installed MobilityModel pointer.
     */
    static Ptr<MobilityModel> InstallGroundGeocentricMobility(Ptr<Node> node,
                                                              double latDeg,
                                                              double lonDeg,
                                                              double altM = 0.0);

    /**
     * @brief Assign deterministic random variable streams across channels and installed devices.
     *
     * @param enbDevs eNB devices.
     * @param ueDevs UE devices.
     * @param stream Starting stream index.
     * @return Number of streams assigned.
     */
    int64_t AssignStreams(NetDeviceContainer enbDevs, NetDeviceContainer ueDevs, int64_t stream);

  private:
    void InitializeChannels();
    Ptr<PropagationLossModel> CreatePathlossModel(double freqHz) const;

    NbIotNtnPayloadMode m_payloadMode;
    NbIotNtnOrbitType m_orbitType;
    NbIotDeploymentMode m_deploymentMode;
    std::string m_ntnScenario;
    bool m_ntnShadowingEnabled;
    double m_dlFreqHz;
    double m_ulFreqHz;
    double m_enbAntennaGainDb;
    double m_ueAntennaGainDb;
    uint16_t m_nextCellId;
    uint64_t m_nextImsi;
    std::array<NbIotCeConfig, 3> m_ceConfigs;

    Ptr<MultiModelSpectrumChannel> m_dlChannel;
    Ptr<MultiModelSpectrumChannel> m_ulChannel;

    ObjectFactory m_pathlossFactory;
    ObjectFactory m_ntnFactory;
    ObjectFactory m_errorFactory;
    ObjectFactory m_enbPhyFactory;
    ObjectFactory m_uePhyFactory;
    ObjectFactory m_enbMacFactory;
    ObjectFactory m_ueRrcFactory;
};

} // namespace ns3

#endif /* NB_IOT_HELPER_H */
