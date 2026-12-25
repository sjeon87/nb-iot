/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef NB_IOT_SPECTRUM_SIGNAL_PARAMETERS_H
#define NB_IOT_SPECTRUM_SIGNAL_PARAMETERS_H

#include "nb-iot-common.h"

#include "ns3/packet.h"
#include "ns3/spectrum-signal-parameters.h"

#include <cstdint>

namespace ns3
{

/**
 * @ingroup nb-iot
 * @brief SpectrumSignalParameters subclass carrying NB-IoT / NB-IoT NTN burst metadata.
 */
struct NbIotSpectrumSignalParameters : public SpectrumSignalParameters
{
    /**
     * @brief Default constructor.
     */
    NbIotSpectrumSignalParameters();

    /**
     * @brief Copy constructor.
     *
     * @param p Source parameters to copy.
     */
    NbIotSpectrumSignalParameters(const NbIotSpectrumSignalParameters& p);

    /**
     * @brief Deep-copy helper required by SpectrumChannel.
     *
     * @return Cloned SpectrumSignalParameters.
     */
    Ptr<SpectrumSignalParameters> Copy() const override;

    uint16_t cellId{0};                                             ///< Serving cell ID
    uint16_t rnti{0};                                               ///< UE C-RNTI / RA-RNTI
    uint64_t senderImsi{0};                                         ///< Sender IMSI (UL)
    NbIotChannelType channelType{NbIotChannelType::NPDSCH};         ///< NB-IoT physical channel
    NbIotSubcarrierSpacing scs{NbIotSubcarrierSpacing::SCS_15_KHZ}; ///< Subcarrier spacing
    NbIotNprachFormat nprachFormat{NbIotNprachFormat::NPRACH_FORMAT_0}; ///< NPRACH format
    uint8_t startTone{0};                                           ///< First active subcarrier
    uint8_t numTones{12};                                           ///< Active tone count
    uint8_t mcs{0};                                                 ///< MCS index
    uint8_t resourceIndex{0};                                       ///< I_SF or I_RU
    uint16_t repetitions{1};                                        ///< Repetition factor R
    uint8_t harqProcessId{0};                                       ///< HARQ process index
    bool ndi{false};                                                ///< New Data Indicator
    bool harqAck{true};                                             ///< HARQ-ACK value (NPUSCH F2)
    uint32_t tbsBits{0};                                            ///< Transport block size (bits)
    uint32_t preambleId{0};                                         ///< NPRACH preamble index
    uint32_t nprachOccasionId{0};                                   ///< NPRACH occasion sequence ID
    NbIotCoverageLevel ceLevel{NbIotCoverageLevel::CE0};            ///< Coverage enhancement level
    double txDopplerPreCompHz{0.0};                                 ///< Applied TX Doppler pre-comp
    double txAppliedTaMs{0.0};                                      ///< Applied TX Timing Advance
    double residualCfoHz{0.0};                                      ///< Residual CFO (Hz)
    double residualTimingErrorUs{0.0};                              ///< Residual TA error (us)
    double extraBeamGainDb{0.0};                                    ///< Additional beam gain (dB)
    NbIotDci dci{};                                                 ///< DCI payload (NPDCCH)
    NbIotSib31Ntn sib31{};                                          ///< NTN SIB31-NB payload (broadcast NPDSCH)
    Ptr<Packet> packet{nullptr};                                    ///< MAC PDU payload (data/ctrl)
};

} // namespace ns3

#endif /* NB_IOT_SPECTRUM_SIGNAL_PARAMETERS_H */
