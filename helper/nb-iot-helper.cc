/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "nb-iot-helper.h"

#include "ns3/boolean.h"
#include "ns3/channel-condition-model.h"
#include "ns3/double.h"
#include "ns3/enum.h"
#include "ns3/geocentric-ecef-mobility-model.h"
#include "ns3/ipv4.h"
#include "ns3/isotropic-antenna-model.h"
#include "ns3/leo-circular-orbit-mobility-model.h"
#include "ns3/log.h"
#include "ns3/propagation-delay-model.h"
#include "ns3/three-gpp-propagation-loss-model.h"

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NbIotHelper");
NS_OBJECT_ENSURE_REGISTERED(NbIotHelper);

TypeId
NbIotHelper::GetTypeId()
{
    static TypeId tid = TypeId("ns3::NbIotHelper")
                            .SetParent<Object>()
                            .SetGroupName("NbIot")
                            .AddConstructor<NbIotHelper>();
    return tid;
}

NbIotHelper::NbIotHelper()
    : m_payloadMode(NbIotNtnPayloadMode::TERRESTRIAL),
      m_orbitType(NbIotNtnOrbitType::NONE),
      m_deploymentMode(NbIotDeploymentMode::STANDALONE),
      m_ntnScenario("Rural"),
      m_ntnShadowingEnabled(false),
      m_dlFreqHz(925.0e6),
      m_ulFreqHz(880.0e6),
      m_enbAntennaGainDb(15.0),
      m_ueAntennaGainDb(0.0),
      m_nextCellId(1),
      m_nextImsi(1),
      m_ceConfigs(NbIotSpec::GetDefaultTerrestrialCeConfigs())
{
    NS_LOG_FUNCTION(this);
    m_pathlossFactory.SetTypeId("ns3::LogDistancePropagationLossModel");
    m_ntnFactory.SetTypeId("ns3::NbIotNtnModel");
    m_errorFactory.SetTypeId("ns3::NbIotErrorModel");
    m_enbPhyFactory.SetTypeId("ns3::NbIotEnbPhy");
    m_uePhyFactory.SetTypeId("ns3::NbIotUePhy");
    m_enbMacFactory.SetTypeId("ns3::NbIotEnbMac");
    m_ueRrcFactory.SetTypeId("ns3::NbIotUeRrc");
    ConfigureTerrestrial();
}

NbIotHelper::~NbIotHelper()
{
    NS_LOG_FUNCTION(this);
}

void
NbIotHelper::DoDispose()
{
    NS_LOG_FUNCTION(this);
    m_dlChannel = nullptr;
    m_ulChannel = nullptr;
    Object::DoDispose();
}

void
NbIotHelper::ConfigureTerrestrial(double dlFreqHz,
                                  double ulFreqHz,
                                  NbIotDeploymentMode deploymentMode)
{
    NS_LOG_FUNCTION(this << dlFreqHz << ulFreqHz << deploymentMode);
    m_payloadMode = NbIotNtnPayloadMode::TERRESTRIAL;
    m_orbitType = NbIotNtnOrbitType::NONE;
    m_deploymentMode = deploymentMode;
    m_dlFreqHz = dlFreqHz;
    m_ulFreqHz = ulFreqHz;
    m_enbAntennaGainDb = 15.0;
    m_ueAntennaGainDb = 0.0;
    m_ceConfigs = NbIotSpec::GetDefaultTerrestrialCeConfigs();

    m_pathlossFactory.SetTypeId("ns3::LogDistancePropagationLossModel");
    m_pathlossFactory.Set("Exponent", DoubleValue(3.5));
    m_pathlossFactory.Set("ReferenceDistance", DoubleValue(1.0));
    m_pathlossFactory.Set("ReferenceLoss", DoubleValue(32.0));

    m_enbPhyFactory.Set("TxPowerDbm",
                        DoubleValue((deploymentMode == NbIotDeploymentMode::GUARD_BAND) ? 35.0
                                                                                        : 43.0));
    m_enbPhyFactory.Set("NoiseFigureDb", DoubleValue(5.0));
    m_uePhyFactory.Set("TxPowerDbm", DoubleValue(23.0));
    m_uePhyFactory.Set("NoiseFigureDb", DoubleValue(7.0));

    m_dlChannel = nullptr;
    m_ulChannel = nullptr;
}

void
NbIotHelper::ConfigureNtn(NbIotNtnPayloadMode payloadMode,
                          NbIotNtnOrbitType orbitType,
                          const std::string& ntnScenario,
                          double dlFreqHz,
                          double ulFreqHz,
                          bool shadowingEnabled)
{
    NS_LOG_FUNCTION(this << payloadMode << orbitType << ntnScenario << dlFreqHz << ulFreqHz);
    m_payloadMode = payloadMode;
    m_orbitType = orbitType;
    m_deploymentMode = NbIotDeploymentMode::STANDALONE;
    m_ntnScenario = ntnScenario;
    m_ntnShadowingEnabled = shadowingEnabled;
    m_dlFreqHz = dlFreqHz;
    m_ulFreqHz = ulFreqHz;
    m_ceConfigs = NbIotSpec::GetDefaultNtnCeConfigs(orbitType);

    if (ntnScenario == "DenseUrban")
    {
        m_pathlossFactory.SetTypeId("ns3::ThreeGppNTNDenseUrbanPropagationLossModel");
    }
    else if (ntnScenario == "Urban")
    {
        m_pathlossFactory.SetTypeId("ns3::ThreeGppNTNUrbanPropagationLossModel");
    }
    else if (ntnScenario == "Suburban")
    {
        m_pathlossFactory.SetTypeId("ns3::ThreeGppNTNSuburbanPropagationLossModel");
    }
    else
    {
        m_pathlossFactory.SetTypeId("ns3::ThreeGppNTNRuralPropagationLossModel");
    }

    // 3GPP TR 38.821 Table 6.1.1.1-1 S-band Set-1 satellite antenna gain & EIRP calibration
    if (orbitType == NbIotNtnOrbitType::GEO)
    {
        m_enbAntennaGainDb = 51.0;
        m_enbPhyFactory.Set("TxPowerDbm", DoubleValue(35.0)); // 86 dBm EIRP in 180 kHz
    }
    else if (orbitType == NbIotNtnOrbitType::MEO)
    {
        m_enbAntennaGainDb = 40.0;
        m_enbPhyFactory.Set("TxPowerDbm", DoubleValue(33.0));
    }
    else
    {
        // LEO 600-1200 km
        m_enbAntennaGainDb = 30.0;
        m_enbPhyFactory.Set("TxPowerDbm", DoubleValue(30.0)); // 60 dBm EIRP in 180 kHz
    }

    m_ueAntennaGainDb = 0.0;
    m_enbPhyFactory.Set("NoiseFigureDb", DoubleValue(5.0));
    m_uePhyFactory.Set("TxPowerDbm", DoubleValue(23.0)); // NB-IoT Power Class 3
    m_uePhyFactory.Set("NoiseFigureDb", DoubleValue(7.0));

    m_ntnFactory.Set("PayloadMode", EnumValue(payloadMode));
    m_ntnFactory.Set("OrbitType", EnumValue(orbitType));
    m_ntnFactory.Set("CarrierFrequencyHz", DoubleValue(0.5 * (dlFreqHz + ulFreqHz)));

    m_dlChannel = nullptr;
    m_ulChannel = nullptr;
}

void
NbIotHelper::SetPathlossModelType(const std::string& typeIdName)
{
    m_pathlossFactory.SetTypeId(typeIdName);
    m_dlChannel = nullptr;
    m_ulChannel = nullptr;
}

void
NbIotHelper::SetPathlossModelAttribute(const std::string& name, const AttributeValue& value)
{
    m_pathlossFactory.Set(name, value);
    m_dlChannel = nullptr;
    m_ulChannel = nullptr;
}

void
NbIotHelper::SetNtnAttribute(const std::string& name, const AttributeValue& value)
{
    m_ntnFactory.Set(name, value);
}

void
NbIotHelper::SetErrorModelAttribute(const std::string& name, const AttributeValue& value)
{
    m_errorFactory.Set(name, value);
}

void
NbIotHelper::SetEnbPhyAttribute(const std::string& name, const AttributeValue& value)
{
    m_enbPhyFactory.Set(name, value);
}

void
NbIotHelper::SetUePhyAttribute(const std::string& name, const AttributeValue& value)
{
    m_uePhyFactory.Set(name, value);
}

void
NbIotHelper::SetEnbMacAttribute(const std::string& name, const AttributeValue& value)
{
    m_enbMacFactory.Set(name, value);
}

void
NbIotHelper::SetUeRrcAttribute(const std::string& name, const AttributeValue& value)
{
    m_ueRrcFactory.Set(name, value);
}

void
NbIotHelper::SetEnbAntennaGainDb(double gainDb)
{
    m_enbAntennaGainDb = gainDb;
}

void
NbIotHelper::SetUeAntennaGainDb(double gainDb)
{
    m_ueAntennaGainDb = gainDb;
}

void
NbIotHelper::SetCeConfigs(const std::array<NbIotCeConfig, 3>& configs)
{
    m_ceConfigs = configs;
}

Ptr<PropagationLossModel>
NbIotHelper::CreatePathlossModel(double freqHz) const
{
    Ptr<PropagationLossModel> plm = m_pathlossFactory.Create<PropagationLossModel>();
    if (auto tgpp = DynamicCast<ThreeGppPropagationLossModel>(plm))
    {
        tgpp->SetAttribute("Frequency", DoubleValue(freqHz));
        tgpp->SetAttribute("ShadowingEnabled", BooleanValue(m_ntnShadowingEnabled));

        if (m_payloadMode != NbIotNtnPayloadMode::TERRESTRIAL)
        {
            Ptr<ChannelConditionModel> cond;
            if (m_ntnScenario == "DenseUrban")
            {
                cond = CreateObject<ThreeGppNTNDenseUrbanChannelConditionModel>();
            }
            else if (m_ntnScenario == "Urban")
            {
                cond = CreateObject<ThreeGppNTNUrbanChannelConditionModel>();
            }
            else if (m_ntnScenario == "Suburban")
            {
                cond = CreateObject<ThreeGppNTNSuburbanChannelConditionModel>();
            }
            else
            {
                cond = CreateObject<ThreeGppNTNRuralChannelConditionModel>();
            }
            tgpp->SetChannelConditionModel(cond);
        }
    }
    return plm;
}

void
NbIotHelper::InitializeChannels()
{
    if (m_dlChannel && m_ulChannel)
    {
        return;
    }

    m_dlChannel = CreateObject<MultiModelSpectrumChannel>();
    m_dlChannel->SetPropagationDelayModel(CreateObject<ConstantSpeedPropagationDelayModel>());
    m_dlChannel->AddPropagationLossModel(CreatePathlossModel(m_dlFreqHz));

    m_ulChannel = CreateObject<MultiModelSpectrumChannel>();
    m_ulChannel->SetPropagationDelayModel(CreateObject<ConstantSpeedPropagationDelayModel>());
    m_ulChannel->AddPropagationLossModel(CreatePathlossModel(m_ulFreqHz));
}

NetDeviceContainer
NbIotHelper::InstallEnbDevice(NodeContainer enbNodes)
{
    NS_LOG_FUNCTION(this << enbNodes.GetN());
    InitializeChannels();

    NetDeviceContainer devices;
    for (uint32_t i = 0; i < enbNodes.GetN(); ++i)
    {
        Ptr<Node> node = enbNodes.Get(i);
        Ptr<NbIotEnbNetDevice> dev = CreateObject<NbIotEnbNetDevice>();
        Ptr<NbIotEnbPhy> phy = m_enbPhyFactory.Create<NbIotEnbPhy>();
        Ptr<NbIotEnbMac> mac = m_enbMacFactory.Create<NbIotEnbMac>();
        Ptr<NbIotErrorModel> err = m_errorFactory.Create<NbIotErrorModel>();
        Ptr<IsotropicAntennaModel> ant = CreateObject<IsotropicAntennaModel>();
        ant->SetAttribute("Gain", DoubleValue(m_enbAntennaGainDb));

        phy->SetDlCenterFrequencyHz(m_dlFreqHz);
        phy->SetUlCenterFrequencyHz(m_ulFreqHz);
        phy->SetDeploymentMode(m_deploymentMode);
        phy->SetTxChannel(m_dlChannel);
        phy->SetChannel(m_ulChannel);
        phy->SetAntenna(ant);
        phy->SetErrorModel(err);
        phy->SetMobility(node->GetObject<MobilityModel>());

        if (m_payloadMode != NbIotNtnPayloadMode::TERRESTRIAL)
        {
            Ptr<NbIotNtnModel> ntn = m_ntnFactory.Create<NbIotNtnModel>();
            ntn->SetPayloadMode(m_payloadMode);
            ntn->SetOrbitType(m_orbitType);
            ntn->SetSatelliteMobility(node->GetObject<MobilityModel>());
            phy->SetNtnModel(ntn);
        }

        mac->SetCeConfigs(m_ceConfigs);
        mac->SetPhy(phy);

        dev->SetCellId(m_nextCellId++);
        dev->SetPhy(phy);
        dev->SetMac(mac);
        dev->SetNode(node);
        node->AddDevice(dev);

        phy->StartOperation();
        devices.Add(dev);
    }

    return devices;
}

Ptr<NbIotEnbNetDevice>
NbIotHelper::InstallTransparentNtnEnbDevice(Ptr<Node> gatewayNode, Ptr<Node> satelliteNode)
{
    NS_LOG_FUNCTION(this << gatewayNode << satelliteNode);
    InitializeChannels();

    Ptr<NbIotEnbNetDevice> dev = CreateObject<NbIotEnbNetDevice>();
    Ptr<NbIotEnbPhy> phy = m_enbPhyFactory.Create<NbIotEnbPhy>();
    Ptr<NbIotEnbMac> mac = m_enbMacFactory.Create<NbIotEnbMac>();
    Ptr<NbIotErrorModel> err = m_errorFactory.Create<NbIotErrorModel>();
    Ptr<NbIotNtnModel> ntn = m_ntnFactory.Create<NbIotNtnModel>();
    Ptr<IsotropicAntennaModel> ant = CreateObject<IsotropicAntennaModel>();
    ant->SetAttribute("Gain", DoubleValue(m_enbAntennaGainDb));

    ntn->SetPayloadMode(NbIotNtnPayloadMode::NTN_TRANSPARENT);
    ntn->SetOrbitType(m_orbitType);
    ntn->SetGatewayMobility(gatewayNode->GetObject<MobilityModel>());
    ntn->SetSatelliteMobility(satelliteNode->GetObject<MobilityModel>());

    phy->SetDlCenterFrequencyHz(m_dlFreqHz);
    phy->SetUlCenterFrequencyHz(m_ulFreqHz);
    phy->SetDeploymentMode(m_deploymentMode);
    phy->SetTxChannel(m_dlChannel);
    phy->SetChannel(m_ulChannel);
    phy->SetAntenna(ant);
    phy->SetErrorModel(err);
    phy->SetMobility(gatewayNode->GetObject<MobilityModel>());
    phy->SetNtnModel(ntn);

    mac->SetCeConfigs(m_ceConfigs);
    mac->SetPhy(phy);

    dev->SetCellId(m_nextCellId++);
    dev->SetPhy(phy);
    dev->SetMac(mac);
    dev->SetNode(gatewayNode);
    gatewayNode->AddDevice(dev);

    phy->StartOperation();
    return dev;
}

NetDeviceContainer
NbIotHelper::InstallUeDevice(NodeContainer ueNodes)
{
    NS_LOG_FUNCTION(this << ueNodes.GetN());
    InitializeChannels();

    NetDeviceContainer devices;
    for (uint32_t i = 0; i < ueNodes.GetN(); ++i)
    {
        Ptr<Node> node = ueNodes.Get(i);
        Ptr<NbIotUeNetDevice> dev = CreateObject<NbIotUeNetDevice>();
        Ptr<NbIotUePhy> phy = m_uePhyFactory.Create<NbIotUePhy>();
        Ptr<NbIotUeMac> mac = CreateObject<NbIotUeMac>();
        Ptr<NbIotUeRrc> rrc = m_ueRrcFactory.Create<NbIotUeRrc>();
        Ptr<NbIotErrorModel> err = m_errorFactory.Create<NbIotErrorModel>();
        Ptr<IsotropicAntennaModel> ant = CreateObject<IsotropicAntennaModel>();
        ant->SetAttribute("Gain", DoubleValue(m_ueAntennaGainDb));

        const uint64_t imsi = m_nextImsi++;

        phy->SetImsi(imsi);
        phy->SetDlCenterFrequencyHz(m_dlFreqHz);
        phy->SetUlCenterFrequencyHz(m_ulFreqHz);
        phy->SetDeploymentMode(m_deploymentMode);
        phy->SetTxChannel(m_ulChannel);
        phy->SetChannel(m_dlChannel);
        phy->SetAntenna(ant);
        phy->SetErrorModel(err);
        phy->SetMobility(node->GetObject<MobilityModel>());

        rrc->SetPhy(phy);
        mac->SetImsi(imsi);
        mac->SetCeConfigs(m_ceConfigs);
        mac->SetPhy(phy);
        mac->SetRrc(rrc);

        dev->SetImsi(imsi);
        dev->SetPhy(phy);
        dev->SetMac(mac);
        dev->SetRrc(rrc);
        dev->SetNode(node);
        node->AddDevice(dev);

        phy->StartOperation();
        devices.Add(dev);
    }

    return devices;
}

void
NbIotHelper::Attach(NetDeviceContainer ueDevs, Ptr<NetDevice> enbDev)
{
    for (uint32_t i = 0; i < ueDevs.GetN(); ++i)
    {
        Attach(ueDevs.Get(i), enbDev);
    }
}

void
NbIotHelper::Attach(Ptr<NetDevice> ueDev, Ptr<NetDevice> enbDev)
{
    auto ue = DynamicCast<NbIotUeNetDevice>(ueDev);
    auto enb = DynamicCast<NbIotEnbNetDevice>(enbDev);
    NS_ASSERT_MSG(ue && enb, "Attach requires NbIotUeNetDevice and NbIotEnbNetDevice");

    const uint16_t cellId = enb->GetCellId();
    ue->GetPhy()->SetCellId(cellId);
    if (ue->GetRrc())
    {
        ue->GetRrc()->SetServingCellId(cellId);
    }
    ue->GetMac()->SetCeConfigs(enb->GetMac()->GetCeConfigs());
    if (enb->GetPhy()->GetNtnModel())
    {
        ue->GetPhy()->SetNtnModel(enb->GetPhy()->GetNtnModel());
    }
}

Ipv4InterfaceContainer
NbIotHelper::AssignIpv4Addresses(NetDeviceContainer enbDevs,
                                 NetDeviceContainer ueDevs,
                                 Ipv4Address network,
                                 Ipv4Mask mask)
{
    Ipv4AddressHelper ipv4;
    ipv4.SetBase(network, mask);

    NetDeviceContainer allDevs;
    allDevs.Add(enbDevs);
    allDevs.Add(ueDevs);
    Ipv4InterfaceContainer ifaces = ipv4.Assign(allDevs);

    // Register UE IPv4 -> IMSI mappings on all eNB devices for downlink routing
    for (uint32_t e = 0; e < enbDevs.GetN(); ++e)
    {
        auto enb = DynamicCast<NbIotEnbNetDevice>(enbDevs.Get(e));
        if (!enb)
        {
            continue;
        }
        for (uint32_t u = 0; u < ueDevs.GetN(); ++u)
        {
            auto ue = DynamicCast<NbIotUeNetDevice>(ueDevs.Get(u));
            if (!ue)
            {
                continue;
            }
            const Ipv4Address ueIp = ifaces.GetAddress(enbDevs.GetN() + u);
            enb->RegisterUeIp(ueIp, ue->GetImsi());
        }
    }

    return ifaces;
}

energy::DeviceEnergyModelContainer
NbIotHelper::InstallUeEnergyModel(NetDeviceContainer ueDevs,
                                  double initialEnergyJ,
                                  double supplyVoltageV)
{
    energy::DeviceEnergyModelContainer models;
    for (uint32_t i = 0; i < ueDevs.GetN(); ++i)
    {
        auto ue = DynamicCast<NbIotUeNetDevice>(ueDevs.Get(i));
        if (!ue || !ue->GetNode())
        {
            continue;
        }
        Ptr<Node> node = ue->GetNode();
        Ptr<energy::BasicEnergySource> src = CreateObject<energy::BasicEnergySource>();
        src->SetInitialEnergy(initialEnergyJ);
        src->SetSupplyVoltage(supplyVoltageV);
        src->SetNode(node);
        node->AggregateObject(src);

        Ptr<NbIotUeEnergyModel> model = CreateObject<NbIotUeEnergyModel>();
        model->SetEnergySource(src);
        src->AppendDeviceEnergyModel(model);
        model->AttachToPhy(ue->GetPhy());
        ue->SetEnergyModel(model);

        models.Add(model);
    }
    return models;
}

Ptr<MultiModelSpectrumChannel>
NbIotHelper::GetDownlinkChannel() const
{
    return m_dlChannel;
}

Ptr<MultiModelSpectrumChannel>
NbIotHelper::GetUplinkChannel() const
{
    return m_ulChannel;
}

Ptr<MobilityModel>
NbIotHelper::InstallLeoSatelliteMobility(Ptr<Node> satNode,
                                         double altitudeKm,
                                         double inclinationDeg,
                                         double ascendingNodeLonDeg,
                                         double argOfLatDeg)
{
    Ptr<LeoCircularOrbitMobilityModel> mob = CreateObject<LeoCircularOrbitMobilityModel>();
    mob->SetAttribute("Altitude", DoubleValue(altitudeKm));
    mob->SetAttribute("Inclination", DoubleValue(inclinationDeg));
    mob->SetAttribute("Resolution", TimeValue(MilliSeconds(500)));
    mob->SetPosition(Vector(ascendingNodeLonDeg, argOfLatDeg, 0.0));
    satNode->AggregateObject(mob);
    return mob;
}

Ptr<MobilityModel>
NbIotHelper::InstallGeoSatelliteMobility(Ptr<Node> satNode, double satLonDeg, double altitudeKm)
{
    Ptr<GeocentricEcefMobilityModel> mob = CreateObject<GeocentricEcefMobilityModel>();
    mob->SetGeographicPosition(Vector(0.0, satLonDeg, altitudeKm * 1000.0));
    satNode->AggregateObject(mob);
    return mob;
}

Ptr<MobilityModel>
NbIotHelper::InstallGroundGeocentricMobility(Ptr<Node> node,
                                             double latDeg,
                                             double lonDeg,
                                             double altM)
{
    Ptr<GeocentricEcefMobilityModel> mob = CreateObject<GeocentricEcefMobilityModel>();
    mob->SetGeographicPosition(Vector(latDeg, lonDeg, altM));
    node->AggregateObject(mob);
    return mob;
}

int64_t
NbIotHelper::AssignStreams(NetDeviceContainer enbDevs, NetDeviceContainer ueDevs, int64_t stream)
{
    int64_t current = stream;
    for (uint32_t i = 0; i < enbDevs.GetN(); ++i)
    {
        auto enb = DynamicCast<NbIotEnbNetDevice>(enbDevs.Get(i));
        if (!enb || !enb->GetPhy())
        {
            continue;
        }
        if (auto err = enb->GetPhy()->GetErrorModel())
        {
            current += err->AssignStreams(current);
        }
        if (auto ntn = enb->GetPhy()->GetNtnModel())
        {
            current += ntn->AssignStreams(current);
        }
    }
    for (uint32_t i = 0; i < ueDevs.GetN(); ++i)
    {
        auto ue = DynamicCast<NbIotUeNetDevice>(ueDevs.Get(i));
        if (!ue)
        {
            continue;
        }
        if (ue->GetPhy() && ue->GetPhy()->GetErrorModel())
        {
            current += ue->GetPhy()->GetErrorModel()->AssignStreams(current);
        }
        if (ue->GetMac())
        {
            current += ue->GetMac()->AssignStreams(current);
        }
    }
    return current - stream;
}

} // namespace ns3
