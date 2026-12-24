# ns-3 NB-IoT and NB-IoT NTN Module (`contrib/nb-iot`)

Standalone 3GPP Rel-13/14 Terrestrial NB-IoT and Rel-17 IoT Non-Terrestrial
Networks (NB-IoT NTN) module for ns-3.

## Highlights

- **Terrestrial NB-IoT (Rel-13/14)**:
  - 180 kHz PRB SpectrumModels (12 x 15 kHz and 48 x 3.75 kHz), Standalone / Guard-band / In-band modes
  - 3GPP TS 36.213 DL/UL TBS tables, TS 36.211 UL RU durations (32/8/4/2/1 ms), NPRACH Formats 0/1/2
  - Coverage Enhancement levels (CE0/CE1/CE2) with RSRP selection, repetitions, and CE escalation
  - 4-step contention-based NPRACH Random Access with same-preamble collision detection and backoff
  - Half-Duplex FDD (HD-FDD Type B) enforcement and UE TX-window-aware eNB scheduling
  - RLC-style Segmentation and Reassembly (SAR) with full IPv4/UDP `NetDevice` integration
  - PSM (`T3324`/`T3412`), eDRX (`PTW`/`eDRX cycle`), and `NbIotUeEnergyModel` (`ns3::energy::DeviceEnergyModel`)
- **Rel-17 NB-IoT NTN (TR 36.763 / TR 38.811 / TR 38.821)**:
  - Both **Transparent** (bent-pipe: Ground Gateway <-> Satellite <-> UE, Feeder + Service links) and **Regenerative** (on-board eNB satellite) payload architectures
  - Integration with `LeoCircularOrbitMobilityModel`, `GeocentricEcefMobilityModel`, and `ThreeGppNTN*PropagationLossModel`
  - SIB31-NB satellite ephemeris & common TA drift, UE GNSS open-loop Timing Advance & Doppler pre-compensation, configurable GNSS error / oscillator drift / ephemeris aging
  - Residual CFO OFDM ICI and CP timing error ISI SINR degradation
  - Dynamic `K_offset` / `K_mac`, extended RA/HARQ timers, and Rel-17 `harq-FeedbackDisabled` mode

## Build and Test

Place this repository at `contrib/nb-iot` inside an ns-3-dev tree, then run:

```bash
./ns3 configure --enable-examples --enable-tests
./ns3 build nb-iot nb-iot-test nb-iot-terrestrial-example nb-iot-ntn-leo-example nb-iot-ntn-geo-example

./test.py -s nb-iot-tables-and-error
./test.py -s nb-iot-ntn-model
./test.py -s nb-iot-harq-and-energy
./test.py -s nb-iot-system
```

## Examples

```bash
./ns3 run "nb-iot-terrestrial-example"
./ns3 run "nb-iot-ntn-leo-example --payloadMode=transparent"
./ns3 run "nb-iot-ntn-leo-example --payloadMode=regenerative"
./ns3 run "nb-iot-ntn-geo-example --payloadMode=transparent --harqFeedbackDisabled=true"
```
