/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#ifndef NB_IOT_ERROR_MODEL_H
#define NB_IOT_ERROR_MODEL_H

#include "nb-iot-common.h"

#include "ns3/object.h"
#include "ns3/random-variable-stream.h"

#include <cstdint>

namespace ns3
{

/**
 * @ingroup nb-iot
 * @brief Link-to-System (L2S) PHY error model for Terrestrial NB-IoT and Rel-17 NB-IoT NTN.
 *
 * Models:
 * - Repetition combining gain (MRC/Chase combining with configurable combining exponent)
 * - HARQ soft-combining across retransmissions
 * - NTN residual carrier frequency offset (CFO) inter-carrier interference (ICI) degradation
 * - NTN residual timing advance error inter-symbol interference (ISI) degradation
 * - Channel- and MCS-specific BLER / missed-detection probability curves calibrated to
 *   3GPP TS 36.213, TR 36.824, and TR 36.763
 */
class NbIotErrorModel : public Object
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
    NbIotErrorModel();

    /**
     * @brief Destructor.
     */
    ~NbIotErrorModel() override;

    /**
     * @brief Compute effective SINR (linear) after NTN residual CFO/ICI degradation.
     *
     * Uses OFDM ICI formula based on normalized frequency offset eps = |cfoHz| / scsHz:
     *   SINR_eff = (SINR * sinc(eps)^2) / (1 + SINR * (1 - sinc(eps)^2))
     *
     * @param sinrLinear Input SINR in linear scale.
     * @param residualCfoHz Residual carrier frequency offset in Hz.
     * @param scsHz Subcarrier spacing in Hz (15000.0 or 3750.0).
     * @return Effective SINR in linear scale.
     */
    double ApplyCfoDegradation(double sinrLinear, double residualCfoHz, double scsHz) const;

    /**
     * @brief Compute effective SINR (linear) after residual timing error (ISI) degradation.
     *
     * Timing errors within the cyclic prefix incur no penalty. Errors exceeding the CP
     * reduce useful signal energy and add ISI proportional to excess delay / symbol time.
     *
     * @param sinrLinear Input SINR in linear scale.
     * @param residualTimingErrorUs Absolute timing offset in microseconds.
     * @param cpDurationUs Cyclic prefix duration in microseconds.
     * @param scsHz Subcarrier spacing in Hz.
     * @return Effective SINR in linear scale.
     */
    double ApplyTimingErrorDegradation(double sinrLinear,
                                       double residualTimingErrorUs,
                                       double cpDurationUs,
                                       double scsHz) const;

    /**
     * @brief Compute combined effective SINR (linear) across R repetitions and optional
     * previous HARQ transmission SINR.
     *
     * @param singleRepSinrLinear Single-repetition effective SINR (linear).
     * @param repetitions Number of repetitions R (>= 1).
     * @param priorHarqSinrLinear Accumulated linear SINR from prior HARQ transmissions.
     * @return Combined effective SINR in linear scale.
     */
    double CombineRepetitionsAndHarq(double singleRepSinrLinear,
                                     uint16_t repetitions,
                                     double priorHarqSinrLinear = 0.0) const;

    /**
     * @brief Compute Block Error Rate (BLER) for NPDSCH.
     *
     * @param combinedSinrDb Combined effective SINR in dB.
     * @param mcs MCS index (0..13).
     * @return BLER in [0.0, 1.0].
     */
    double GetNpdschBler(double combinedSinrDb, uint8_t mcs) const;

    /**
     * @brief Compute Block Error Rate (BLER) for NPUSCH Format 1 (UL data).
     *
     * @param combinedSinrDb Combined effective SINR in dB.
     * @param mcs MCS index (0..13).
     * @return BLER in [0.0, 1.0].
     */
    double GetNpuschF1Bler(double combinedSinrDb, uint8_t mcs) const;

    /**
     * @brief Compute Block Error Rate (BLER) for NPDCCH control messages.
     *
     * @param combinedSinrDb Combined effective SINR in dB.
     * @return BLER in [0.0, 1.0].
     */
    double GetNpdcchBler(double combinedSinrDb) const;

    /**
     * @brief Compute error probability for NPUSCH Format 2 (HARQ-ACK feedback).
     *
     * @param combinedSinrDb Combined effective SINR in dB.
     * @return Error probability in [0.0, 1.0].
     */
    double GetNpuschF2ErrorProb(double combinedSinrDb) const;

    /**
     * @brief Compute missed-detection probability for an NPRACH preamble.
     *
     * @param combinedSinrDb Combined effective SINR in dB.
     * @param format NPRACH preamble format.
     * @param residualTimingErrorUs Residual timing advance error in microseconds.
     * @return Missed-detection probability in [0.0, 1.0].
     */
    double GetNprachMissProb(double combinedSinrDb,
                             NbIotNprachFormat format,
                             double residualTimingErrorUs = 0.0) const;

    /**
     * @brief Compute BLER for any NB-IoT channel given single-rep SINR and link impairments.
     *
     * @param channelType NB-IoT physical channel type.
     * @param singleRepSinrLinear Single-repetition SINR (linear).
     * @param mcs MCS index (used for NPDSCH/NPUSCH_F1).
     * @param repetitions Number of repetitions R.
     * @param scs Subcarrier spacing.
     * @param residualCfoHz Residual CFO in Hz.
     * @param residualTimingErrorUs Residual timing error in microseconds.
     * @param nprachFormat NPRACH format (used when channelType == NPRACH).
     * @param priorHarqSinrLinear Accumulated linear SINR from prior HARQ attempts.
     * @param outCombinedSinrLinear Optional output for the resulting combined linear SINR.
     * @return Error / missed-detection probability in [0.0, 1.0].
     */
    double ComputeErrorProbability(NbIotChannelType channelType,
                                   double singleRepSinrLinear,
                                   uint8_t mcs,
                                   uint16_t repetitions,
                                   NbIotSubcarrierSpacing scs,
                                   double residualCfoHz = 0.0,
                                   double residualTimingErrorUs = 0.0,
                                   NbIotNprachFormat nprachFormat = NbIotNprachFormat::NPRACH_FORMAT_0,
                                   double priorHarqSinrLinear = 0.0,
                                   double* outCombinedSinrLinear = nullptr) const;

    /**
     * @brief Draw a Bernoulli decoding decision (true = success, false = error).
     *
     * @param errorProbability BLER / error probability in [0.0, 1.0].
     * @return True if reception succeeds, false otherwise.
     */
    bool IsDecodingSuccessful(double errorProbability);

    /**
     * @brief Assign fixed random variable stream numbers.
     *
     * @param stream First stream index.
     * @return Number of streams assigned.
     */
    int64_t AssignStreams(int64_t stream);

  private:
    /**
     * @brief Evaluate logistic BLER waterfall curve.
     *
     * @param sinrDb Effective SINR in dB.
     * @param sinr50Db SINR at 50% BLER (dB).
     * @param slope Steepness parameter k (> 0).
     * @return BLER in [0.0, 1.0].
     */
    static double LogisticBler(double sinrDb, double sinr50Db, double slope);

    double m_repetitionCombiningExp;        ///< Exponent beta in R^beta repetition combining
    bool m_cfoDegradationEnabled;           ///< Enable OFDM CFO/ICI SINR degradation
    bool m_timingErrorDegradationEnabled;   ///< Enable CP timing error ISI degradation
    Ptr<UniformRandomVariable> m_rng;       ///< Uniform RNG for packet error draws
};

} // namespace ns3

#endif /* NB_IOT_ERROR_MODEL_H */
