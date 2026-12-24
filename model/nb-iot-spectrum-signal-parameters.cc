/*
 * Copyright (c) 2026
 *
 * SPDX-License-Identifier: GPL-2.0-only
 */

#include "nb-iot-spectrum-signal-parameters.h"

#include "ns3/log.h"

namespace ns3
{

NS_LOG_COMPONENT_DEFINE("NbIotSpectrumSignalParameters");

NbIotSpectrumSignalParameters::NbIotSpectrumSignalParameters()
{
    NS_LOG_FUNCTION(this);
}

NbIotSpectrumSignalParameters::NbIotSpectrumSignalParameters(
    const NbIotSpectrumSignalParameters& p)
    : SpectrumSignalParameters(p),
      cellId(p.cellId),
      rnti(p.rnti),
      senderImsi(p.senderImsi),
      channelType(p.channelType),
      scs(p.scs),
      nprachFormat(p.nprachFormat),
      startTone(p.startTone),
      numTones(p.numTones),
      mcs(p.mcs),
      resourceIndex(p.resourceIndex),
      repetitions(p.repetitions),
      harqProcessId(p.harqProcessId),
      ndi(p.ndi),
      harqAck(p.harqAck),
      tbsBits(p.tbsBits),
      preambleId(p.preambleId),
      nprachOccasionId(p.nprachOccasionId),
      ceLevel(p.ceLevel),
      txDopplerPreCompHz(p.txDopplerPreCompHz),
      txAppliedTaMs(p.txAppliedTaMs),
      residualCfoHz(p.residualCfoHz),
      residualTimingErrorUs(p.residualTimingErrorUs),
      extraBeamGainDb(p.extraBeamGainDb),
      dci(p.dci),
      sib31(p.sib31),
      packet(p.packet ? p.packet->Copy() : nullptr)
{
    NS_LOG_FUNCTION(this << &p);
}

Ptr<SpectrumSignalParameters>
NbIotSpectrumSignalParameters::Copy() const
{
    NS_LOG_FUNCTION(this);
    return Create<NbIotSpectrumSignalParameters>(*this);
}

} // namespace ns3
