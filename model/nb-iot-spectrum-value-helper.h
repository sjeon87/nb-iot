/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef NB_IOT_SPECTRUM_VALUE_HELPER_H
#define NB_IOT_SPECTRUM_VALUE_HELPER_H

#include "nb-iot-common.h"

#include "ns3/spectrum-model.h"
#include "ns3/spectrum-value.h"

#include <cstdint>
#include <vector>

namespace ns3
{

/**
 * @ingroup nb-iot
 * @brief Creates 180 kHz NB-IoT SpectrumModels (15 kHz, 3.75 kHz, and 1.25 kHz SCS) and
 * TX/Noise PSDs.
 *
 * A single 180 kHz NB-IoT PRB is represented as:
 * - 12 subbands of 15 kHz each (DL channels and UL 15 kHz single/multi-tone)
 * - 48 subbands of 3.75 kHz each (UL 3.75 kHz single-tone and NPRACH Format 0/1)
 * - 144 subbands of 1.25 kHz each (NPRACH Format 2 per 3GPP TS 36.211 Table 10.1.6.1-1)
 */
class NbIotSpectrumValueHelper
{
  public:
    /**
     * @brief Get or create a cached SpectrumModel for an NB-IoT 180 kHz carrier.
     *
     * @param centerFreqHz Carrier center frequency in Hz.
     * @param scs Subcarrier spacing (15 kHz, 3.75 kHz, or 1.25 kHz).
     * @return Ptr to the SpectrumModel.
     */
    static Ptr<SpectrumModel> GetSpectrumModel(double centerFreqHz, NbIotSubcarrierSpacing scs);

    /**
     * @brief Create a TX Power Spectral Density (W/Hz) over the active subcarriers.
     *
     * Total transmit power txPowerDbm is uniformly distributed across the allocated
     * subcarriers [startTone, startTone + numTones).
     *
     * @param centerFreqHz Carrier center frequency in Hz.
     * @param scs Subcarrier spacing.
     * @param txPowerDbm Total transmit power in dBm.
     * @param startTone Index of the first active subcarrier.
     * @param numTones Number of active subcarriers.
     * @return TX PSD SpectrumValue in W/Hz.
     */
    static Ptr<SpectrumValue> CreateTxPowerSpectralDensity(double centerFreqHz,
                                                           NbIotSubcarrierSpacing scs,
                                                           double txPowerDbm,
                                                           uint8_t startTone,
                                                           uint8_t numTones);

    /**
     * @brief Create a thermal noise Power Spectral Density (W/Hz) across the 180 kHz carrier.
     *
     * @param centerFreqHz Carrier center frequency in Hz.
     * @param scs Subcarrier spacing.
     * @param noiseFigureDb Receiver noise figure in dB.
     * @return Noise PSD SpectrumValue in W/Hz.
     */
    static Ptr<SpectrumValue> CreateNoisePowerSpectralDensity(double centerFreqHz,
                                                              NbIotSubcarrierSpacing scs,
                                                              double noiseFigureDb);

    /**
     * @brief Integrate total power in Watts across a subset of tones [startTone, startTone+numTones).
     *
     * @param psd Power spectral density (W/Hz).
     * @param startTone Starting tone index.
     * @param numTones Number of tones to integrate (0 means all tones in model).
     * @return Total power in Watts.
     */
    static double IntegratePowerWatts(Ptr<const SpectrumValue> psd,
                                      uint8_t startTone = 0,
                                      uint8_t numTones = 0);

    /**
     * @brief Clear the internal SpectrumModel cache (for test isolation if needed).
     */
    static void ClearCache();
};

} // namespace ns3

#endif /* NB_IOT_SPECTRUM_VALUE_HELPER_H */
