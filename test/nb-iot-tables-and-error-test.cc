/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "ns3/nb-iot-common.h"
#include "ns3/nb-iot-error-model.h"
#include "ns3/nb-iot-spectrum-value-helper.h"
#include "ns3/test.h"

#include <cmath>

using namespace ns3;

/**
 * @ingroup nb-iot
 * @defgroup nb-iot-tests NB-IoT module tests
 */

/**
 * @ingroup nb-iot-tests
 * @brief Verify 3GPP TS 36.213 TBS/RU/NPRACH lookup tables and SpectrumValueHelper power math.
 */
class NbIotTablesAndSpectrumTestCase : public TestCase
{
  public:
    NbIotTablesAndSpectrumTestCase()
        : TestCase("NB-IoT 3GPP tables and 180 kHz SpectrumValueHelper verification")
    {
    }

  private:
    void DoRun() override
    {
        // Verify 3GPP TS 36.213 Table 16.4.1.5.1-1 DL TBS entries
        NS_TEST_ASSERT_MSG_EQ(NbIotSpec::GetDlTbsBits(0, 0), 16, "DL TBS(0,0) must be 16 bits");
        NS_TEST_ASSERT_MSG_EQ(NbIotSpec::GetDlTbsBits(10, 3), 680, "DL TBS(10,3) must be 680 bits");
        NS_TEST_ASSERT_MSG_EQ(NbIotSpec::GetDlTbsBits(13, 7),
                              2536,
                              "DL Rel-14 max TBS(13,7) must be 2536 bits");

        // Verify 3GPP TS 36.213 Table 16.5.1.2-2 UL TBS entries
        NS_TEST_ASSERT_MSG_EQ(NbIotSpec::GetUlTbsBits(6, 7),
                              1000,
                              "UL Rel-13 max TBS(6,7) must be 1000 bits");
        NS_TEST_ASSERT_MSG_EQ(NbIotSpec::GetUlTbsBits(13, 7),
                              2536,
                              "UL Rel-14 max TBS(13,7) must be 2536 bits");

        // Verify UL RU durations per 3GPP TS 36.211 Table 10.1.2.3-1
        NS_TEST_ASSERT_MSG_EQ_TOL(
            NbIotSpec::GetUlRuDurationMs(NbIotSubcarrierSpacing::SCS_3_75_KHZ, 1),
            32.0,
            1e-9,
            "3.75 kHz 1-tone RU must be 32 ms");
        NS_TEST_ASSERT_MSG_EQ_TOL(
            NbIotSpec::GetUlRuDurationMs(NbIotSubcarrierSpacing::SCS_15_KHZ, 1),
            8.0,
            1e-9,
            "15 kHz 1-tone RU must be 8 ms");
        NS_TEST_ASSERT_MSG_EQ_TOL(
            NbIotSpec::GetUlRuDurationMs(NbIotSubcarrierSpacing::SCS_15_KHZ, 3),
            4.0,
            1e-9,
            "15 kHz 3-tone RU must be 4 ms");
        NS_TEST_ASSERT_MSG_EQ_TOL(
            NbIotSpec::GetUlRuDurationMs(NbIotSubcarrierSpacing::SCS_15_KHZ, 6),
            2.0,
            1e-9,
            "15 kHz 6-tone RU must be 2 ms");
        NS_TEST_ASSERT_MSG_EQ_TOL(
            NbIotSpec::GetUlRuDurationMs(NbIotSubcarrierSpacing::SCS_15_KHZ, 12),
            1.0,
            1e-9,
            "15 kHz 12-tone RU must be 1 ms");

        // Verify NPRACH formats
        NS_TEST_ASSERT_MSG_EQ_TOL(
            NbIotSpec::GetNprachRepetitionDurationMs(NbIotNprachFormat::NPRACH_FORMAT_0),
            5.6,
            1e-9,
            "NPRACH Format 0 rep duration must be 5.6 ms");
        NS_TEST_ASSERT_MSG_EQ_TOL(
            NbIotSpec::GetNprachRepetitionDurationMs(NbIotNprachFormat::NPRACH_FORMAT_2),
            19.2,
            1e-9,
            "NPRACH Format 2 rep duration must be 19.2 ms");
        NS_TEST_ASSERT_MSG_EQ_TOL(
            NbIotSpec::GetNprachCpDurationUs(NbIotNprachFormat::NPRACH_FORMAT_2),
            800.0,
            1e-9,
            "NPRACH Format 2 CP must be 800 us");

        // Verify 180 kHz SpectrumModels (12 x 15 kHz and 48 x 3.75 kHz)
        auto m15 =
            NbIotSpectrumValueHelper::GetSpectrumModel(2170.0e6, NbIotSubcarrierSpacing::SCS_15_KHZ);
        auto m375 = NbIotSpectrumValueHelper::GetSpectrumModel(
            1980.0e6,
            NbIotSubcarrierSpacing::SCS_3_75_KHZ);
        NS_TEST_ASSERT_MSG_EQ(m15->GetNumBands(), 12, "15 kHz PRB must have 12 subcarriers");
        NS_TEST_ASSERT_MSG_EQ(m375->GetNumBands(), 48, "3.75 kHz PRB must have 48 subcarriers");

        // Verify TX power conservation (23 dBm = 0.199526 W) for both single-tone and 12-tone
        auto txPsd12 = NbIotSpectrumValueHelper::CreateTxPowerSpectralDensity(
            1980.0e6,
            NbIotSubcarrierSpacing::SCS_15_KHZ,
            23.0,
            0,
            12);
        auto txPsd1 = NbIotSpectrumValueHelper::CreateTxPowerSpectralDensity(
            1980.0e6,
            NbIotSubcarrierSpacing::SCS_3_75_KHZ,
            23.0,
            5,
            1);
        const double expectedW = NbIotSpec::DbmToWatts(23.0);
        NS_TEST_ASSERT_MSG_EQ_TOL(NbIotSpectrumValueHelper::IntegratePowerWatts(txPsd12, 0, 12),
                                  expectedW,
                                  1e-6,
                                  "12-tone TX power must integrate to 23 dBm");
        NS_TEST_ASSERT_MSG_EQ_TOL(NbIotSpectrumValueHelper::IntegratePowerWatts(txPsd1, 5, 1),
                                  expectedW,
                                  1e-6,
                                  "Single-tone 3.75 kHz TX power must integrate to 23 dBm");

        // Verify thermal noise floor over 180 kHz with 7 dB NF: -174 + 7 + 52.5527 = -114.447 dBm
        auto noisePsd = NbIotSpectrumValueHelper::CreateNoisePowerSpectralDensity(
            2170.0e6,
            NbIotSubcarrierSpacing::SCS_15_KHZ,
            7.0);
        const double noiseDbm =
            NbIotSpec::WattsToDbm(NbIotSpectrumValueHelper::IntegratePowerWatts(noisePsd));
        NS_TEST_ASSERT_MSG_EQ_TOL(noiseDbm,
                                  -174.0 + 7.0 + 10.0 * std::log10(180000.0),
                                  1e-3,
                                  "180 kHz noise floor with 7 dB NF mismatch");
    }
};

/**
 * @ingroup nb-iot-tests
 * @brief Verify L2S NbIotErrorModel repetition combining, CFO/ICI degradation, and timing error.
 */
class NbIotErrorModelTestCase : public TestCase
{
  public:
    NbIotErrorModelTestCase()
        : TestCase("NB-IoT ErrorModel repetition combining, CFO degradation, and BLER curves")
    {
    }

  private:
    void DoRun() override
    {
        Ptr<NbIotErrorModel> err = CreateObject<NbIotErrorModel>();

        // 1. BLER monotonically decreases with increasing SINR
        double bLow = err->GetNpdschBler(-10.0, 4);
        double bMid = err->GetNpdschBler(-2.4, 4);
        double bHigh = err->GetNpdschBler(10.0, 4);
        NS_TEST_ASSERT_MSG_GT(bLow, bMid, "BLER must decrease as SINR increases");
        NS_TEST_ASSERT_MSG_GT(bMid, bHigh, "BLER must decrease as SINR increases");
        NS_TEST_ASSERT_MSG_LT(bHigh, 1e-4, "High SINR BLER should approach zero");

        // 2. Repetition combining improves BLER at negative SNR (-10 dB)
        const double negSinrLin = NbIotSpec::DbToLinear(-10.0);
        double blerR1 = err->ComputeErrorProbability(NbIotChannelType::NPDSCH,
                                                     negSinrLin,
                                                     0,
                                                     1,
                                                     NbIotSubcarrierSpacing::SCS_15_KHZ);
        double blerR32 = err->ComputeErrorProbability(NbIotChannelType::NPDSCH,
                                                      negSinrLin,
                                                      0,
                                                      32,
                                                      NbIotSubcarrierSpacing::SCS_15_KHZ);
        NS_TEST_ASSERT_MSG_GT(blerR1, 0.9, "MCS 0 R=1 at -10 dB should have high BLER");
        NS_TEST_ASSERT_MSG_LT(blerR32, 0.01, "MCS 0 R=32 at -10 dB should combine to low BLER");

        // 3. Residual CFO degrades 3.75 kHz SCS much more severely than 15 kHz SCS
        const double highSinrLin = NbIotSpec::DbToLinear(15.0);
        double sinr15k = err->ApplyCfoDegradation(highSinrLin, 1500.0, 15000.0);
        double sinr375 = err->ApplyCfoDegradation(highSinrLin, 1500.0, 3750.0);
        NS_TEST_ASSERT_MSG_GT(sinr15k,
                              sinr375,
                              "3.75 kHz SCS must suffer stronger ICI than 15 kHz at 1500 Hz CFO");

        // Severe uncompensated LEO Doppler (35 kHz) must collapse SINR
        double sinrUncomp = err->ApplyCfoDegradation(highSinrLin, 35000.0, 15000.0);
        NS_TEST_ASSERT_MSG_LT(NbIotSpec::LinearToDb(sinrUncomp),
                              -20.0,
                              "Uncompensated 35 kHz Doppler must collapse effective SINR");

        // 4. Residual timing error inside CP causes zero penalty; beyond CP causes ISI
        double sinrWithinCp = err->ApplyTimingErrorDegradation(highSinrLin, 3.0, 4.7, 15000.0);
        double sinrBeyondCp = err->ApplyTimingErrorDegradation(highSinrLin, 40.0, 4.7, 15000.0);
        NS_TEST_ASSERT_MSG_EQ_TOL(sinrWithinCp,
                                  highSinrLin,
                                  1e-9,
                                  "Timing error inside CP must have zero penalty");
        NS_TEST_ASSERT_MSG_LT(sinrBeyondCp,
                              highSinrLin * 0.5,
                              "Timing error far beyond CP must significantly degrade SINR");

        // 5. NPRACH Format 2 tolerates 600 us residual error whereas Format 0 (66.7 us CP) rejects
        double missFmt0 =
            err->GetNprachMissProb(10.0, NbIotNprachFormat::NPRACH_FORMAT_0, 600.0);
        double missFmt2 =
            err->GetNprachMissProb(10.0, NbIotNprachFormat::NPRACH_FORMAT_2, 600.0);
        NS_TEST_ASSERT_MSG_EQ_TOL(missFmt0, 1.0, 1e-9, "Format 0 must miss at 600 us TA error");
        NS_TEST_ASSERT_MSG_LT(missFmt2, 0.01, "Format 2 (800 us CP) must detect at 600 us TA error");
    }
};

/**
 * @ingroup nb-iot-tests
 * @brief Test suite for NB-IoT 3GPP tables, spectrum helper, and PHY error model.
 */
class NbIotTablesAndErrorTestSuite : public TestSuite
{
  public:
    NbIotTablesAndErrorTestSuite()
        : TestSuite("nb-iot-tables-and-error", Type::UNIT)
    {
        AddTestCase(new NbIotTablesAndSpectrumTestCase(), TestCase::Duration::QUICK);
        AddTestCase(new NbIotErrorModelTestCase(), TestCase::Duration::QUICK);
    }
};

static NbIotTablesAndErrorTestSuite g_nbIotTablesAndErrorTestSuite;
