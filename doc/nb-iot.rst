NB-IoT and NB-IoT NTN Module
----------------------------

.. include:: replace.txt
.. highlight:: cpp

.. heading hierarchy:
   ------------- Chapter
   ************* Section (#.#)
   ============= Subsection (#.#.#)
   ############# Paragraph (no number)

Overview
********

The ``nb-iot`` contrib module implements a standalone, end-to-end 3GPP Rel-13/14
Terrestrial Narrowband Internet of Things (NB-IoT) and 3GPP Rel-17 IoT
Non-Terrestrial Networks (NB-IoT NTN) simulation stack for ns-3.

It integrates directly with ns-3 ``spectrum``, ``propagation``, ``mobility``,
``antenna``, ``energy``, and ``internet`` modules so standard IPv4/UDP
applications run unmodified over both terrestrial cells and LEO/MEO/GEO
satellite links.

Key Features
************

Terrestrial NB-IoT (3GPP Rel-13/14)
===================================

* **180 kHz PRB Spectrum Model**: Supports both 15 kHz SCS (12 subcarriers for
  DL and UL multi-tone 1/3/6/12 tones) and 3.75 kHz SCS (48 subcarriers for UL
  single-tone and NPRACH), with Standalone, Guard-band, and In-band deployment
  modes.
* **Physical Channels & 3GPP Tables**: Models NPBCH, NPDCCH (DCI N0/N1/N2),
  NPDSCH, NPRACH (Formats 0, 1, and 2), NPUSCH Format 1 (RU durations of 32, 8,
  4, 2, and 1 ms), and NPUSCH Format 2 (HARQ-ACK), using 3GPP TS 36.213 DL/UL
  TBS lookup tables.
* **Coverage Enhancement (CE0/CE1/CE2)**: RSRP-based CE selection, configurable
  repetition factors, NPRACH pools, and automatic CE escalation upon retry
  exhaustion.
* **4-Step Contention-Based Random Access**: NPRACH preamble selection,
  same-preamble collision detection, RAR (Msg2), RRC Connection Request + BSR
  (Msg3), and Contention Resolution (Msg4).
* **Half-Duplex FDD (HD-FDD Type B)**: Enforces single-direction UE TX/RX with
  1 ms switching guard periods and UE TX-window-aware eNB DL scheduling.
* **RLC-style Segmentation and Reassembly (SAR)**: Transparently segments
  arbitrary IPv4/UDP packets into scheduled NB-IoT transport blocks and
  reassembles them at the receiver.
* **Power Saving & Energy Model**: Implements RRC inactivity timer, PSM
  (T3324 Active Timer and T3412 Periodic TAU Timer), eDRX (PTW and eDRX cycle),
  and ``NbIotUeEnergyModel`` integrated with ``ns3::energy::BasicEnergySource``.

Rel-17 IoT-NTN Extensions (3GPP TR 36.763 / TR 38.811 / TR 38.821)
==================================================================

* **Transparent & Regenerative Payloads**: Supports both Transparent bent-pipe
  relays (Ground Gateway <-> Satellite <-> UE, modeling Feeder + Service link
  delays, visibility, and ``N_TA_common``) and Regenerative on-board eNB
  satellites (Service link only).
* **Orbit & Channel Integration**: Directly uses ``LeoCircularOrbitMobilityModel``,
  ``GeocentricEcefMobilityModel``, and ``ThreeGppNTN*PropagationLossModel``
  (Rural, Suburban, Urban, DenseUrban).
* **SIB31-NB Ephemeris & Open-Loop Pre-Compensation**: Broadcasts satellite
  ECEF position, velocity, orbital acceleration, and common TA drift; UEs apply
  GNSS-based open-loop Timing Advance and Doppler pre-compensation with
  configurable GNSS position error, oscillator drift, and ephemeris aging.
* **CFO/ICI & Timing Error ISI Modeling**: Applies OFDM sinc-based ICI SINR
  degradation from residual CFO (reflecting the 4x tighter tolerance of 3.75 kHz
  versus 15 kHz SCS) and ISI degradation beyond the cyclic prefix.
* **K_offset & Extended Timers**: Automatically scales UL grant offsets, RAR
  windows, contention resolution timers, and HARQ ACK timeouts for LEO/MEO/GEO
  round-trip delays.
* **Rel-17 HARQ Feedback Disabling**: Supports ``harq-FeedbackDisabled`` per
  HARQ process or globally to eliminate GEO (~500 ms RTT) HARQ stalling.

Usage
*****

Examples
========

Three runnable examples are provided under ``contrib/nb-iot/examples/``:

* ``nb-iot-terrestrial-example``: Multi-UE Terrestrial NB-IoT across CE0-CE2
  with UDP traffic and PSM/eDRX energy reporting.
* ``nb-iot-ntn-leo-example``: LEO 600 km NB-IoT NTN supporting
  ``--payloadMode=transparent|regenerative`` and ``--gnssPreComp=true|false``.
* ``nb-iot-ntn-geo-example``: GEO 35,786 km NB-IoT NTN comparing HARQ enabled
  versus Rel-17 ``--harqFeedbackDisabled=true``.

Tests
=====

Run all NB-IoT unit and system tests with:

.. sourcecode:: bash

   ./test.py -s nb-iot-tables-and-error
   ./test.py -s nb-iot-ntn-model
   ./test.py -s nb-iot-harq-and-energy
   ./test.py -s nb-iot-system
