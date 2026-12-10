/***********************************************************************************************************************
*                                                                                                                      *
* libscopehal                                                                                                          *
*                                                                                                                      *
* Copyright (c) 2012-2026 Andrew D. Zonenberg and contributors                                                         *
* All rights reserved.                                                                                                 *
*                                                                                                                      *
* Redistribution and use in source and binary forms, with or without modification, are permitted provided that the     *
* following conditions are met:                                                                                        *
*                                                                                                                      *
*    * Redistributions of source code must retain the above copyright notice, this list of conditions, and the         *
*      following disclaimer.                                                                                           *
*                                                                                                                      *
*    * Redistributions in binary form must reproduce the above copyright notice, this list of conditions, and the      *
*      following disclaimer in the documentation and/or other materials provided with the distribution.                *
*                                                                                                                      *
*    * Neither the name of the author nor the names of any contributors may be used to endorse or promote products     *
*      derived from this software without specific prior written permission.                                           *
*                                                                                                                      *
* THIS SOFTWARE IS PROVIDED BY THE AUTHORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED   *
* TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL *
* THE AUTHORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, *
* BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS          *
* INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT          *
* (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE       *
* POSSIBILITY OF SUCH DAMAGE.                                                                                          *
*                                                                                                                      *
***********************************************************************************************************************/

/**
	@file
	@brief Implementation of DSTouchOscilloscope
 */

#include "scopehal.h"
#include "DSTouchOscilloscope.h"
#include "EdgeTrigger.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <thread>

using namespace std;

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Hardware constants

///@brief The instrument maps the vertical position (offset, trigger level) to 10..245, i.e. 235 codes over 8 divisions
static const double ADC_MID             = 127.5;
static const double ADC_CODES_PER_DIV   = 235.0 / 8.0;

///@brief The scope always runs at full sample rate unless it has to slow down to fill the requested window
static const uint64_t DS4T252_MAX_RATE  = 200000000ULL;
static const uint64_t DS4T1012_MAX_RATE = 1000000000ULL;

///@brief The scope closes a relay when RUN starts and opens it on STOP; the input needs roughly
/// 200 ms to settle, so every acquisition waits at least this long before capturing anything.
static const uint64_t SETTLE_MS = 1000;

static const uint64_t TIMEBASE_252[] =
{
	5000ULL, 10000ULL, 20000ULL, 50000ULL, 100000ULL, 200000ULL, 500000ULL,
	1000000ULL, 2000000ULL, 5000000ULL, 10000000ULL, 20000000ULL, 50000000ULL, 100000000ULL, 200000000ULL, 500000000ULL,
	1000000000ULL, 2000000000ULL, 5000000000ULL, 10000000000ULL, 20000000000ULL, 50000000000ULL, 100000000000ULL,
	200000000000ULL, 500000000000ULL,
	1000000000000ULL, 2000000000000ULL, 5000000000000ULL, 10000000000000ULL,
	0
};

static const uint64_t TIMEBASE_1012[] =
{
	1000ULL, 2000ULL, 5000ULL, 10000ULL, 20000ULL, 50000ULL, 100000ULL, 200000ULL, 500000ULL,
	1000000ULL, 2000000ULL, 5000000ULL, 10000000ULL, 20000000ULL, 50000000ULL, 100000000ULL, 200000000ULL, 500000000ULL,
	1000000000ULL, 2000000000ULL, 5000000000ULL, 10000000000ULL, 20000000000ULL, 50000000000ULL, 100000000000ULL,
	200000000000ULL, 500000000000ULL,
	1000000000000ULL, 2000000000000ULL, 5000000000000ULL, 10000000000000ULL,
	0
};

static const uint64_t DEPTH_252[]  = { 20000ULL, 200000ULL, 2000000ULL, 0 };
static const uint64_t DEPTH_1012[] = { 20000ULL, 200000ULL, 2000000ULL, 8000000ULL, 16000000ULL, 0 };

static const uint64_t VDIV_252[] =
{
	1000ULL, 2000ULL, 5000ULL, 10000ULL, 20000ULL, 50000ULL, 100000ULL, 200000ULL, 500000ULL,
	1000000ULL, 2000000ULL, 5000000ULL,
	0
};

static const uint64_t VDIV_1012[] =
{
	10000ULL, 20000ULL, 50000ULL, 100000ULL, 200000ULL, 500000ULL,
	1000000ULL, 2000000ULL, 5000000ULL,
	0
};

static const uint64_t RATIO_X1000[] =
{
	100ULL, 200ULL, 500ULL, 1000ULL, 2000ULL, 5000ULL, 10000ULL, 20000ULL, 50000ULL,
	100000ULL, 200000ULL, 500000ULL, 1000000ULL,
	0
};

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Construction / destruction

DSTouchOscilloscope::DSTouchOscilloscope(SCPITransport* transport)
	: SCPIDevice(transport, false)
	, SCPIInstrument(transport, false)
	, m_modelId(MODEL_DS4T252)
	, m_maxSampleRate(DS4T252_MAX_RATE)
	, m_tr(dynamic_cast<DSTouchTransport*>(transport))
	, m_triggerMargin(9)
	, m_acqMode(ACQ_NONE)
	, m_continuous(false)
	, m_stopSent(false)
	, m_captureStartMs(0)
	, m_cycleStartMs(0)
	, m_delayMs(0)
	, m_triggerLevelCode(127)
	, m_triggerTypeCode(0)
	, m_sentinelActive(false)
	, m_lastUploadRequestMs(0)
	, m_lastRestoreMs(0)
	, m_firstPollMs(0)
	, m_lastFrameTime(0)
	, m_holdoffOverrideMs(0)
{
	m_requestedRange[0] = m_requestedRange[1] = 0;
	m_requestedRangeValid[0] = m_requestedRangeValid[1] = false;
	// Debug aid: DSTOUCH_HOLDOFF_MS lets us stretch the RUN to STOP delay to study whether the
	// instrument pushes frames on its own when the scope signals a completed acquisition.
	const char* holdoffEnv = getenv("DSTOUCH_HOLDOFF_MS");
	if(holdoffEnv)
		m_holdoffOverrideMs = strtoull(holdoffEnv, nullptr, 10);

	if(!m_tr)
	{
		LogError("DSTouchOscilloscope: transport is not a DSTouchTransport\n");
		return;
	}

	// Identity: the protocol has no *IDN?, so synthesize a stable one from what we know
	m_vendor = "DSTouch";
	m_serial = transport->GetConnectionString();

	// Create channels
	m_channels.push_back(new OscilloscopeChannel(
		this, "CH1", "#ffff00", Unit(Unit::UNIT_FS), Unit(Unit::UNIT_VOLTS),
		Stream::STREAM_TYPE_ANALOG, 0));
	m_channels.push_back(new OscilloscopeChannel(
		this, "CH2", "#ff6abc", Unit(Unit::UNIT_FS), Unit(Unit::UNIT_VOLTS),
		Stream::STREAM_TYPE_ANALOG, 1));
	PullTrigger();

	// Fetch the current configuration, which also tells us which model we're talking to
	if(!RefreshParams())
	{
		LogError("DSTouchOscilloscope: failed to read the initial parameter block\n");
		return;
	}

	m_modelId = (m_params.maxSampleRate >= DS4T1012_MAX_RATE) ? MODEL_DS4T1012 : MODEL_DS4T252;
	m_maxSampleRate = m_params.maxSampleRate ? m_params.maxSampleRate :
		((m_modelId == MODEL_DS4T1012) ? DS4T1012_MAX_RATE : DS4T252_MAX_RATE);
	m_model_name = (m_modelId == MODEL_DS4T1012) ? "DS4T1012" : "DS4T252";
	m_model = m_model_name;
	LogDebug("DSTouchOscilloscope: connected to %s, max sample rate %llu Sa/s\n",
		m_model_name.c_str(), (unsigned long long)m_maxSampleRate);

	// Seed the requested vertical range from the instrument's current settings
	for(size_t i = 0; i < 2; i++)
	{
		double vdiv = m_params.channels[i].vdivUv / 1000000.0;
		double atten = m_params.channels[i].ratio1000 / 1000.0;
		m_requestedRange[i] = (float)(vdiv * atten * 8.0);
		m_requestedRangeValid[i] = true;
	}

	// Take control of the instrument
	SendSCPI(":CONTROLenabled 0x%llX,0x%llX", 0ULL, 1ULL);
	SendSCPI(":TRIGger:Mode 0x%llX", 0ULL);
	SendSCPI(":TRIGger:Margin 0x%llX", m_triggerMargin);

	// Our channels are voltage channels; make sure the instrument isn't left in current mode
	// from a previous panel session, otherwise the scope shows uA/div and the scaling is wrong.
	for(size_t i = 0; i < 2; i++)
	{
		SendSCPI(":PROBEunit 0x%llX,0x%llX", (unsigned long long)i, 0ULL);
		m_params.channels[i].unit = 0;
	}

	// Make sure the trigger position is valid for the current depth / channel count.
	// This must never be skipped: the module would compute an out of range percentage and the
	// instrument would reject the entire configuration with 0xF5, leaving us reading stale data.
	SyncTriggerPosition();
}

DSTouchOscilloscope::~DSTouchOscilloscope()
{
	if(!m_tr || !m_tr->IsConnected())
		return;

	// Stop the instrument and let the final upload finish. If we just log out while a transfer is
	// in flight the module stops getting ACKs, retries a few times and then reports a wireless
	// transfer error on the scope.
	if(!m_tr->IsTransferActive())
		SendSCPI(":Work:STOP 0x%llX,0x%llX", 2ULL, 0ULL);

	// A 200 kSa frame takes a couple of seconds on this link; give it enough time to finish
	// rather than tearing down the session mid transfer.
	m_tr->Drain(5000);

	// Leave the instrument in local (panel) mode
	SendSCPI(":CONTROLenabled 0x%llX,0x%llX", 0ULL, 0ULL);
	m_tr->Drain(300);
}

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Basic information

unsigned int DSTouchOscilloscope::GetInstrumentTypes() const
{
	return Instrument::INST_OSCILLOSCOPE;
}

uint32_t DSTouchOscilloscope::GetInstrumentTypesForChannel(size_t /*i*/) const
{
	return Instrument::INST_OSCILLOSCOPE;
}

string DSTouchOscilloscope::GetDriverNameInternal()
{
	return "dstouch";
}

vector<SCPIInstrumentModel> DSTouchOscilloscope::GetDriverSupportedModels()
{
	return
	{
		{ "DS4T252",  { { SCPITransportType::TRANSPORT_DSTOUCH, "<ip_address>" } } },
		{ "DS4T1012", { { SCPITransportType::TRANSPORT_DSTOUCH, "<ip_address>" } } }
	};
}

void DSTouchOscilloscope::SendSCPI(const char* fmt, ...)
{
	if(!m_tr)
		return;

	char buf[256];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);

	LogDebug("DSTouchOscilloscope: SCPI \"%s\"\n", buf);
	m_tr->SendSCPI(buf);
}

void DSTouchOscilloscope::BackgroundProcessing()
{
	// Dash the receive path: datagrams, ACK bookkeeping and heartbeats
	if(m_tr)
		m_tr->Poll();
}

bool DSTouchOscilloscope::RefreshParams()
{
	if(!m_tr)
		return false;

	DSTouchTransport::Parameters p;
	if(!m_tr->RequestParameters(p))
		return false;

	m_params = p;

	// Keep the trigger away from a channel that isn't being captured
	if(m_params.trigChannel >= 2)
		m_params.trigChannel = 0;

	{
		size_t ch = m_params.trigChannel;
		if(m_sentinelActive)
		{
			// The instrument is holding our arming sentinel; do not let it leak into the cached
			// trigger settings, and do not let it overwrite what we still have to restore.
			m_params.channels[ch].triggerLevelCode = m_triggerLevelCode;
			m_params.trigType = m_triggerTypeCode;
		}
		else
		{
			// A level at the top of the scale that we did not ask for is a leftover sentinel from
			// an interrupted cycle (crash, timeout, older build). Fall back to the channel offset
			// (screen centre) so the scope can trigger again.
			if(m_params.channels[ch].triggerLevelCode >= 245)
			{
				LogWarning("DSTouchOscilloscope: stored trigger level %u looks like a leftover "
					"arming sentinel, using the channel offset instead\n",
					m_params.channels[ch].triggerLevelCode);
				m_params.channels[ch].triggerLevelCode = m_params.channels[ch].offsetCode;

				// The sentinel also forces a falling edge with maximum hysteresis; go back to the
				// driver defaults so the scope can trigger again.
				m_params.trigType = 0;
			}
			m_triggerLevelCode = m_params.channels[ch].triggerLevelCode;
			m_triggerTypeCode = m_params.trigType;
		}
	}

	return true;
}

void DSTouchOscilloscope::FlushConfigCache()
{
	lock_guard<recursive_mutex> lock(m_cacheMutex);
	RefreshParams();
}

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Channels

bool DSTouchOscilloscope::IsValidChannel(size_t i)
{
	return i < 2;
}

bool DSTouchOscilloscope::IsChannelEnabled(size_t i)
{
	if(!IsValidChannel(i))
		return false;
	return m_params.channels[i].enabled != 0;
}

size_t DSTouchOscilloscope::EnabledChannelCount()
{
	size_t n = 0;
	for(size_t i = 0; i < 2; i++)
	{
		if(m_params.channels[i].enabled)
			n++;
	}
	return n ? n : 1;
}

void DSTouchOscilloscope::EnableChannel(size_t i)
{
	if(!IsValidChannel(i))
		return;
	SendSCPI(":ANALOG:CHANNEL:Enable 0x%llX,0x%llX", (unsigned long long)i, 1ULL);
	m_params.channels[i].enabled = 1;
	SyncTriggerPosition();
}

void DSTouchOscilloscope::DisableChannel(size_t i)
{
	if(!IsValidChannel(i))
		return;
	SendSCPI(":ANALOG:CHANNEL:Enable 0x%llX,0x%llX", (unsigned long long)i, 0ULL);
	m_params.channels[i].enabled = 0;

	// If we just turned off the trigger source, move the trigger to the other channel
	if((m_params.trigChannel == i) && m_params.channels[1 - i].enabled)
	{
		SendSCPI(":TRIGger:Channel 0x%llX,0x%llX", (unsigned long long)(1 - i), 1ULL);
		m_params.trigChannel = 1 - i;
	}

	SyncTriggerPosition();
}

OscilloscopeChannel::CouplingType DSTouchOscilloscope::GetChannelCoupling(size_t i)
{
	if(!IsValidChannel(i))
		return OscilloscopeChannel::COUPLE_DC_1M;
	return m_params.channels[i].coupling ? OscilloscopeChannel::COUPLE_AC_1M : OscilloscopeChannel::COUPLE_DC_1M;
}

void DSTouchOscilloscope::SetChannelCoupling(size_t i, OscilloscopeChannel::CouplingType type)
{
	if(!IsValidChannel(i))
		return;

	uint64_t code = 0;
	if(type == OscilloscopeChannel::COUPLE_AC_1M)
		code = 1;
	else if(type != OscilloscopeChannel::COUPLE_DC_1M)
	{
		LogWarning("DSTouchOscilloscope: unsupported coupling type %d\n", (int)type);
		return;
	}

	SendSCPI(":ANALOG:CHANNEL:Coupling 0x%llX,0x%llX", (unsigned long long)i, (unsigned long long)code);
	m_params.channels[i].coupling = (uint16_t)code;
}

vector<OscilloscopeChannel::CouplingType> DSTouchOscilloscope::GetAvailableCouplings(size_t /*i*/)
{
	return { OscilloscopeChannel::COUPLE_DC_1M, OscilloscopeChannel::COUPLE_AC_1M };
}

double DSTouchOscilloscope::GetChannelAttenuation(size_t i)
{
	if(!IsValidChannel(i))
		return 1;
	return m_params.channels[i].ratio1000 / 1000.0;
}

void DSTouchOscilloscope::SetChannelAttenuation(size_t i, double atten)
{
	if(!IsValidChannel(i) || (atten <= 0))
		return;

	uint64_t ratio = NearestTableValue(RATIO_X1000, (uint64_t)llround(atten * 1000.0));
	if(!ratio)
	{
		LogWarning("DSTouchOscilloscope: unsupported probe ratio %f\n", atten);
		return;
	}

	SendSCPI(":PROBEfactor 0x%llX,0x%llX", (unsigned long long)i, (unsigned long long)ratio);
	m_params.channels[i].ratio1000 = ratio;

	// The range at the probe tip scales with the attenuation, keep the reported value consistent
	double vdiv = m_params.channels[i].vdivUv / 1000000.0;
	m_requestedRange[i] = (float)(vdiv * (ratio / 1000.0) * 8.0);
	m_requestedRangeValid[i] = true;
}

unsigned int DSTouchOscilloscope::GetChannelBandwidthLimit(size_t i)
{
	if(!IsValidChannel(i))
		return 0;
	return m_params.channels[i].bandwidth ? 20 : 0;
}

void DSTouchOscilloscope::SetChannelBandwidthLimit(size_t i, unsigned int limit_mhz)
{
	if(!IsValidChannel(i))
		return;
	if((limit_mhz != 0) && (limit_mhz != 20))
	{
		LogWarning("DSTouchOscilloscope: unsupported bandwidth limit %u MHz\n", limit_mhz);
		return;
	}

	SendSCPI(":ANALOG:CHANNEL:BWlimit 0x%llX,0x%llX", (unsigned long long)i,
		(unsigned long long)(limit_mhz ? 1 : 0));
	m_params.channels[i].bandwidth = limit_mhz ? 1 : 0;
}

vector<unsigned int> DSTouchOscilloscope::GetChannelBandwidthLimiters(size_t /*i*/)
{
	return { 0, 20 };
}

double DSTouchOscilloscope::VoltsPerCode(size_t i)
{
	if(!IsValidChannel(i))
		return 1;
	double vdiv = m_params.channels[i].vdivUv / 1000000.0;	// V/div at the BNC
	double atten = m_params.channels[i].ratio1000 / 1000.0;	// probe attenuation
	return vdiv * atten / ADC_CODES_PER_DIV;
}

double DSTouchOscilloscope::AdcCodeToVolts(size_t i, uint16_t code)
{
	return (code - ADC_MID) * VoltsPerCode(i);
}

uint16_t DSTouchOscilloscope::VoltsToAdcCode(size_t i, double volts)
{
	double perCode = VoltsPerCode(i);
	if(perCode <= 0)
		return 127;

	double code = ADC_MID + volts / perCode;
	if(code < 10)
		code = 10;
	if(code > 245)
		code = 245;
	return (uint16_t)llround(code);
}

float DSTouchOscilloscope::GetChannelVoltageRange(size_t i, size_t /*stream*/)
{
	if(!IsValidChannel(i))
		return 1;
	if(m_requestedRangeValid[i])
		return m_requestedRange[i];

	double vdiv = m_params.channels[i].vdivUv / 1000000.0;
	double atten = m_params.channels[i].ratio1000 / 1000.0;
	return (float)(vdiv * atten * 8.0);
}

void DSTouchOscilloscope::SetChannelVoltageRange(size_t i, size_t /*stream*/, float range)
{
	if(!IsValidChannel(i) || (range <= 0))
		return;

	// Remember the exact value the UI asked for; GetChannelVoltageRange() returns it so that
	// repeated zoom steps accumulate instead of snapping back to the discrete hardware step.
	m_requestedRange[i] = range;
	m_requestedRangeValid[i] = true;

	double atten = m_params.channels[i].ratio1000 / 1000.0;
	double vdiv = range / (8.0 * atten);
	uint64_t uv = (uint64_t)llround(vdiv * 1000000.0);
	uint64_t sel = NearestTableValue(VdivTable(), uv);
	if(!sel)
	{
		LogWarning("DSTouchOscilloscope: no vertical gain available for range %f V\n", range);
		return;
	}

	// Only touch the instrument when the discrete step actually changes
	if(sel == m_params.channels[i].vdivUv)
		return;

	SendSCPI(":ANALOG:CHANNEL:Vdiv 0x%llX,0x%llX", (unsigned long long)i, (unsigned long long)sel);
	m_params.channels[i].vdivUv = sel;
}

OscilloscopeChannel* DSTouchOscilloscope::GetExternalTrigger()
{
	return nullptr;
}

float DSTouchOscilloscope::GetChannelOffset(size_t i, size_t /*stream*/)
{
	if(!IsValidChannel(i))
		return 0;
	return (float)AdcCodeToVolts(i, m_params.channels[i].offsetCode);
}

void DSTouchOscilloscope::SetChannelOffset(size_t i, size_t /*stream*/, float offset)
{
	if(!IsValidChannel(i))
		return;
	uint16_t code = VoltsToAdcCode(i, offset);
	SendSCPI(":ANALOG:CHANNEL:Offset 0x%llX,0x%llX", (unsigned long long)i, (unsigned long long)code);
	m_params.channels[i].offsetCode = code;
}

bool DSTouchOscilloscope::CanInvert(size_t /*i*/)
{
	return true;
}

void DSTouchOscilloscope::Invert(size_t i, bool invert)
{
	if(!IsValidChannel(i))
		return;
	SendSCPI(":ANALOG:CHANNEL:Invert 0x%llX,0x%llX", (unsigned long long)i,
		(unsigned long long)(invert ? 1 : 0));
	m_params.channels[i].invert = invert ? 1 : 0;
}

bool DSTouchOscilloscope::IsInverted(size_t i)
{
	if(!IsValidChannel(i))
		return false;
	return m_params.channels[i].invert != 0;
}

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Triggering

void DSTouchOscilloscope::SyncTriggerPosition()
{
	uint64_t perChannel = DepthPerChannel();
	uint64_t maxPos = perChannel ? (perChannel - 1) : 0;
	uint64_t pos = m_params.trigPosition;
	if(pos > maxPos)
		pos = maxPos;

	SendSCPI(":TRIGger:SAMPLEindex 0x%llX", (unsigned long long)pos);
	m_params.trigPosition = pos;
}

vector<string> DSTouchOscilloscope::GetTriggerTypes()
{
	return { EdgeTrigger::GetTriggerName() };
}

void DSTouchOscilloscope::PushTrigger()
{
	auto et = dynamic_cast<EdgeTrigger*>(m_trigger);
	if(!et)
	{
		LogWarning("DSTouchOscilloscope: only edge triggering is supported\n");
		return;
	}

	auto src = et->GetInput(0).m_channel;
	if(!src)
		return;

	size_t ch = src->GetIndex();
	if(!IsValidChannel(ch))
		return;

	uint64_t edge = (et->GetType() == EdgeTrigger::EDGE_FALLING) ? 1 : 0;
	SendSCPI(":TRIGger:Channel 0x%llX,0x%llX", (unsigned long long)ch, 1ULL);
	SendSCPI(":TRIGger:Type 0x%llX", (unsigned long long)edge);
	SendSCPI(":TRIGger:Margin 0x%llX", m_triggerMargin);

	uint16_t code = VoltsToAdcCode(ch, et->GetLevel());
	SendSCPI(":ANALOG:CHANNEL:TRIGGERlevel 0x%llX,0x%llX", (unsigned long long)ch, (unsigned long long)code);

	m_params.trigChannel = (uint16_t)ch;
	m_params.trigType = (uint16_t)edge;
	m_params.channels[ch].triggerLevelCode = code;
	m_triggerLevelCode = code;
	m_triggerTypeCode = (uint16_t)edge;
}

void DSTouchOscilloscope::PullTrigger()
{
	if(!dynamic_cast<EdgeTrigger*>(m_trigger))
	{
		delete m_trigger;
		m_trigger = new EdgeTrigger(this);
	}
	auto et = dynamic_cast<EdgeTrigger*>(m_trigger);

	size_t ch = m_params.trigChannel;
	if(ch >= 2)
		ch = 0;

	et->SetType(m_params.trigType ? EdgeTrigger::EDGE_FALLING : EdgeTrigger::EDGE_RISING);
	et->SetInput(0, StreamDescriptor(GetOscilloscopeChannel(ch), 0), true);
	et->SetLevel((float)AdcCodeToVolts(ch, m_params.channels[ch].triggerLevelCode));
}

Oscilloscope::TriggerMode DSTouchOscilloscope::PollTrigger()
{
	lock_guard<recursive_mutex> lock(m_acqMutex);

	if(m_tr && m_tr->HasFrame())
		return TRIGGER_MODE_TRIGGERED;

	// The instrument aborted the transfer (or the scope cancelled it). Stop waiting immediately
	// instead of sitting here until the 30 s timeout.
	if(m_tr && m_tr->ConsumeTransferError())
	{
		LogWarning("DSTouchOscilloscope: waveform transfer aborted by the instrument\n");
		if(m_sentinelActive)
			RestoreTriggerLevel();
		m_triggerArmed = false;
		m_stopSent = false;
		return TRIGGER_MODE_STOP;
	}

	if(!m_triggerArmed)
	{
		// Never leave the arming sentinel behind if the acquisition is abandoned
		if(m_sentinelActive)
			RestoreTriggerLevel();
		return TRIGGER_MODE_STOP;
	}

	// Normal and single: the instrument is armed with an unreachable trigger level so it cannot
	// capture while the relay is still settling. Drop to the real level once it has settled,
	// then poll for the upload; the scope answers as soon as the trigger has fired.
	if((m_acqMode == ACQ_NORMAL) || (m_acqMode == ACQ_SINGLE))
	{
		uint64_t now = DSTouchTransport::now_ms();

		// Hard deadline, independent of whether a transfer looks active. If the link stalls, or the
		// scope powers off in the middle of an upload, nothing ever clears that flag and we would
		// sit here until the UI's own timeout.
		if((now - m_cycleStartMs) > (m_delayMs + 10000))
		{
			LogStatus("stalled");
			LogWarning("DSTouchOscilloscope: acquisition stalled, giving up\n");
			if(m_tr)
				m_tr->AbortTransfer();
			RestoreTriggerLevel();
			m_triggerArmed = false;
			m_stopSent = false;
			return TRIGGER_MODE_STOP;
		}

		if(m_sentinelActive)
		{
			if((now - m_captureStartMs) >= SETTLE_MS)
			{
				// Check that RUN actually reached the scope. If the module is still waiting for the
				// configuration confirm, the scope never started and waiting longer cannot produce
				// a waveform: fail fast, the next cycle resets the module.
				DSTouchTransport::Status status;
				if(m_tr->RequestStatus(status) && status.waitingConfirm)
				{
					LogWarning("DSTouchOscilloscope: instrument never started (waiting for config "
						"confirm)\n");
					RestoreTriggerLevel();
					m_triggerArmed = false;
					m_stopSent = false;
					return TRIGGER_MODE_STOP;
				}

				// The capture requested by the STOP at the start of the cycle may still be in
				// flight. Wait for it to finish, then throw it away: nothing can have triggered
				// yet, the sentinel is still armed.
				if(m_tr->IsTransferActive() && ((now - m_captureStartMs) < (SETTLE_MS + 3000)))
					return TRIGGER_MODE_WAIT;

				DSTouchTransport::Frame stale;
				while(m_tr->TakeFrame(stale))
				{
				}
				RestoreTriggerLevel();
			}
			return TRIGGER_MODE_WAIT;
		}

		// Only start asking once a capture can plausibly be finished: the scope rejects an upload
		// request while it is still collecting and pops up "system busy" on its own screen, and
		// that dialog then swallows every later request until someone touches the instrument. So
		// wait generously for the level to be applied and the capture to finish.
		if(!m_stopSent && (now >= m_firstPollMs))
		{
			// The module can drop a parameter written while it is still busy with the RUN
			// configuration write. Re-sending the level is harmless, so repeat it until the
			// waveform arrives.
			if((now - m_lastRestoreMs) >= 1000)
				RestoreTriggerLevel();

			if(!m_tr->IsTransferActive() && ((now - m_lastUploadRequestMs) >= 400))
			{
				m_tr->RequestUpload();
				m_lastUploadRequestMs = now;
			}

			// The trigger never fired. Stop and keep whatever the instrument has instead of
			// leaving the user without a waveform (a STOP fetches the buffer as well).
			else if(!m_tr->IsTransferActive() && ((now - m_captureStartMs) > (m_delayMs + 6000)))
			{
				LogStatus("trigger did not fire");
				LogWarning("DSTouchOscilloscope: trigger did not fire, stopping to collect\n");
				SendSCPI(":Work:STOP 0x%llX,0x%llX", 2ULL, 0ULL);
				m_stopSent = true;
				m_captureStartMs = now;
			}
		}
		else if(m_stopSent && !m_tr->IsTransferActive() && ((now - m_captureStartMs) > 8000))
		{
			LogStatus("no upload after the stop");
			LogWarning("DSTouchOscilloscope: timed out waiting for the waveform upload\n");
			m_triggerArmed = false;
			m_stopSent = false;
			return TRIGGER_MODE_STOP;
		}
		return TRIGGER_MODE_WAIT;
	}

	// Auto and force: let the instrument run for the mode specific delay, then ask for the upload
	uint64_t now = DSTouchTransport::now_ms();

	// Same hard deadline as above: a stalled transfer must not hang the acquisition forever
	if(!m_stopSent && ((now - m_cycleStartMs) > (m_delayMs + 12000)))
	{
		LogStatus("stalled");
		LogWarning("DSTouchOscilloscope: acquisition stalled, giving up\n");
		if(m_tr)
			m_tr->AbortTransfer();
		m_triggerArmed = false;
		m_stopSent = false;
		return TRIGGER_MODE_STOP;
	}

	if(!m_stopSent)
	{
		if((now - m_captureStartMs) >= m_delayMs)
		{
			SendSCPI(":Work:STOP 0x%llX,0x%llX", 2ULL, 0ULL);
			m_stopSent = true;

			// m_captureStartMs is reused as the "stop requested at" timestamp from here on
			m_captureStartMs = now;
		}
	}

	// Give up if the upload never starts. Retrying immediately just piles more RUN requests on a
	// possibly wedged instrument, so stop and let the user restart.
	else if(!m_tr->IsTransferActive() && ((now - m_captureStartMs) > 8000))
	{
		LogStatus("no upload after the stop");
		LogWarning("DSTouchOscilloscope: timed out waiting for the waveform upload\n");
		m_triggerArmed = false;
		return TRIGGER_MODE_STOP;
	}

	return TRIGGER_MODE_WAIT;
}

bool DSTouchOscilloscope::AcquireData()
{
	lock_guard<recursive_mutex> lock(m_acqMutex);

	DSTouchTransport::Frame frame;
	if(!m_tr || !m_tr->TakeFrame(frame))
		return false;

	if(!DSTouchTransport::ValidateFrame(frame))
	{
		LogWarning("DSTouchOscilloscope: dropping malformed frame (%zu bytes, depth %llu)\n",
			frame.data.size(), (unsigned long long)frame.head.selectDepth);
		return true;
	}

	uint64_t totalDepth = frame.head.selectDepth;
	size_t nch = frame.head.enabledChannels;
	if((nch == 0) || (nch > 2))
		nch = 1;

	(void)totalDepth;

	// The transfer starts with a fixed prefix of stale data; the live capture is the tail.
	// Slow timebases are stopped before the memory is full, so the capture can be shorter than
	// the configured depth - use the size the instrument actually reported.
	static const uint64_t WAVE_PREFIX_BYTES = 9986;
	uint64_t captureBytes = frame.head.selectDepth;
	if(frame.head.bytesNum > WAVE_PREFIX_BYTES)
	{
		uint64_t actual = frame.head.bytesNum - WAVE_PREFIX_BYTES;
		if(actual < captureBytes)
			captureBytes = actual;
	}
	if(captureBytes > frame.data.size())
		captureBytes = frame.data.size();

	uint64_t samplesPerChannel = captureBytes / nch;

	// The transfer always starts with a fixed prefix of stale data; the live capture is the tail
	size_t offset = frame.data.size() - (size_t)captureBytes;

	// Sample rate: the header divider is updated asynchronously by the instrument, so sanity check
	// it against the requested window and fall back to depth/window if they disagree.
	uint64_t rate = 0;
	if(frame.head.sampleRateDivider && frame.head.maxSampleRate)
		rate = frame.head.maxSampleRate / frame.head.sampleRateDivider;
	if(m_params.timeBasePs && samplesPerChannel)
	{
		uint64_t fromWindow = (uint64_t)llround((double)samplesPerChannel * 1e12 / (double)m_params.timeBasePs);
		if(fromWindow && (!rate || (fromWindow > (rate * 5 / 4)) || (fromWindow < (rate * 4 / 5))))
			rate = fromWindow;
	}
	if(!rate)
		rate = 1;

	int64_t fsPerSample = (int64_t)llround((double)FS_PER_SECOND / (double)rate);

	int64_t trigPos = (int64_t)m_params.trigPosition;
	if(trigPos > (int64_t)samplesPerChannel)
		trigPos = (int64_t)samplesPerChannel;

	ChannelsDownloadStarted();

	SequenceSet s;
	double now = GetTime();
	time_t sec = (time_t)now;
	int64_t frac = (int64_t)((now - (double)sec) * FS_PER_SECOND);

	vector<uint8_t> raw(samplesPerChannel);

	// The frame tells us how many lanes it actually carries. If the instrument ended up with
	// a different channel count than our cache (a change that didn't take effect yet), only
	// render the channels that are really present instead of duplicating data across lanes.
	size_t firstEnabled = 2;
	for(size_t c = 0; c < 2; c++)
	{
		if(m_params.channels[c].enabled)
		{
			firstEnabled = c;
			break;
		}
	}

	for(size_t c = 0; c < 2; c++)
	{
		if(!m_params.channels[c].enabled)
			continue;
		if((nch == 1) && (c != firstEnabled))
			continue;

		ChannelsDownloadStatusUpdate(c, InstrumentChannel::DownloadState::DOWNLOAD_IN_PROGRESS, 0.0);

		size_t lane = (nch == 2) ? c : 0;

		for(uint64_t i = 0; i < samplesPerChannel; i++)
			raw[i] = frame.data[offset + (size_t)i * nch + lane];

		auto wfm = AllocateAnalogWaveform(m_channels[c]->GetHwname());
		wfm->m_timescale = fsPerSample;
		wfm->m_triggerPhase = -trigPos * fsPerSample;
		wfm->m_startTimestamp = sec;
		wfm->m_startFemtoseconds = frac;
		wfm->Resize(samplesPerChannel);
		wfm->PrepareForCpuAccess();

		double gain = VoltsPerCode(c);

		// ConvertUnsigned8BitSamples() computes (sample * gain - offset), so a positive offset
		// puts the ADC mid code at zero volts.
		ConvertUnsigned8BitSamples(
			wfm->m_samples.GetCpuPointer(),
			raw.data(),
			(float)gain,
			(float)(ADC_MID * gain),
			samplesPerChannel);

		wfm->MarkSamplesModifiedFromCpu();
		s[GetOscilloscopeChannel(c)] = wfm;

		ChannelsDownloadStatusUpdate(c, InstrumentChannel::DownloadState::DOWNLOAD_FINISHED, 1.0);
	}

	m_pendingWaveformsMutex.lock();
	m_pendingWaveforms.push_back(s);
	m_pendingWaveformsMutex.unlock();

	ChannelsDownloadFinished();

	m_lastFrameTime = now;

	// Normal and auto repeat, single and force are one shot
	// Let the module finish acknowledging the frame we just consumed before we ask for another
	// one; overlapping cycles make it abort the next transfer. This matters for every mode: the
	// UI can start the next single/force acquisition as soon as this one is displayed.
	m_tr->Drain(250);
	if((m_acqMode == ACQ_NORMAL) || (m_acqMode == ACQ_AUTO))
		BeginAcquisition();
	else
		m_triggerArmed = false;

	return true;
}

double DSTouchOscilloscope::CaptureTimeSeconds()
{
	uint64_t perChannel = DepthPerChannel();
	uint64_t rate = GetSampleRate();
	if(!perChannel || !rate)
		return 0.001;

	double ts = (double)perChannel / (double)rate;
	if(ts <= 0)
		ts = 0.001;
	return ts;
}

uint64_t DSTouchOscilloscope::ComputeDelayMs()
{
	if(m_holdoffOverrideMs)
		return m_holdoffOverrideMs;

	double ts = CaptureTimeSeconds();

	if((m_acqMode == ACQ_NORMAL) || (m_acqMode == ACQ_SINGLE))
		return (uint64_t)llround(ts * 2000.0 + (double)SETTLE_MS);

	// Auto and force: free running, stop after one capture time
	if(ts <= 0.2)
		return (uint64_t)llround(ts * 2000.0 + (double)SETTLE_MS);

	// Slow captures are stopped slightly before the memory is full to keep the update rate
	// usable; the frame is then partial. The larger window already covers the relay settling.
	return (uint64_t)llround(ts * 1900.0);
}

void DSTouchOscilloscope::BeginAcquisition()
{
	lock_guard<recursive_mutex> lock(m_acqMutex);

	// Stamp the cycle before anything else: PollTrigger runs on the acquisition thread and can be
	// called while the UI thread is starting a new cycle, so it must not compare the hard deadline
	// against the previous cycle's timestamps.
	m_cycleStartMs = DSTouchTransport::now_ms();
	m_stopSent = false;
	m_lastUploadRequestMs = 0;
	m_lastRestoreMs = 0;

	switch(m_acqMode)
	{
		case ACQ_SINGLE:
		case ACQ_NORMAL:
			// The module can be left waiting for the configuration confirm that RUN depends on.
			// While it waits the scope is never started, so the acquisition would sit there until
			// the timeout. Ask the module first and only pay for the reset when it is needed: the
			// reset STOP also asks for the previous waveform, and that upload has to finish before
			// we may arm again.
			{
				bool needStop = true;
				bool needDrain = false;
				DSTouchTransport::Status status;
				if(m_tr && m_tr->RequestStatus(status))
				{
					// Firmware before 1.2.0 reports no flags at all. Without them we cannot tell a
					// healthy module from a wedged one, so keep resetting every cycle.
					// A stuck confirm needs a STOP: RUN never reached the scope and nothing else
					// clears that state.
					needStop = !status.controlMode || status.waitingConfirm;

					// The scope stops by itself after a single capture but the module does not
					// notice, so RUNNING is often stale. It still means the previous cycle may be
					// finishing its acknowledgements, and starting a RUN on top of that makes the
					// scope abort the new transfer. A drain is enough and costs nothing when idle.
					needDrain = status.running;

					if(needStop)
						LogDebug("DSTouchOscilloscope: resetting instrument (waiting=%u)\n",
							status.waitingConfirm ? 1u : 0u);
				}

				if(m_tr && (needStop || needDrain))
				{
					if(needStop)
						SendSCPI(":Work:STOP 0x%llX,0x%llX", 2ULL, 0ULL);

					// A STOP also asks for the previous waveform; either way that transfer has to
					// finish before we arm again. Throw the stale capture away.
					m_tr->Drain(needStop ? 1500 : 800);
					DSTouchTransport::Frame stale;
					while(m_tr->TakeFrame(stale))
					{
					}
				}
			}

			// Single acquisition with a normal trigger. The scope closes a relay on RUN and the
			// input needs ~200 ms to settle, so arm with a trigger the signal cannot produce and
			// only restore the real one once the relay has settled (see PollTrigger).
			SendSCPI(":COLLECTmode 0x%llX,0x%llX", 0ULL, 1ULL);
			SendSCPI(":TRIGger:Mode 0x%llX", 1ULL);
			m_params.collectMode = 1;

			{
				size_t ch = (m_params.trigChannel < 2) ? m_params.trigChannel : 0;

				// Falling edge at the top of the scale with the largest hysteresis (0xF is the
				// 4-bit maximum): the signal never goes above the level and then down through it,
				// so no trigger can fire while the relay is settling.
				// The real level lives outside the parameter cache: while the sentinel is
				// programmed the instrument reports the sentinel back, and a refresh in the middle
				// of that window would otherwise overwrite the level we still have to restore.
				m_sentinelActive = true;
				SendSCPI(":TRIGger:Type 0x%llX", 1ULL);
				SendSCPI(":TRIGger:Margin 0x%llX", 0xFULL);
				SendSCPI(":ANALOG:CHANNEL:TRIGGERlevel 0x%llX,0x%llX",
					(unsigned long long)ch, 245ULL);
			}
			break;

		case ACQ_AUTO:
		case ACQ_FORCE:
			// free running acquisition with the instrument's auto trigger
			SendSCPI(":COLLECTmode 0x%llX,0x%llX", 0ULL, 0ULL);
			SendSCPI(":TRIGger:Mode 0x%llX", 0ULL);
			m_params.collectMode = 0;
			break;

		case ACQ_NONE:
		default:
			break;
	}

	SendSCPI(":Work:RUN 0x%llX,0x%llX", 2ULL, 0ULL);
	m_captureStartMs = DSTouchTransport::now_ms();
	m_stopSent = false;
	m_delayMs = ComputeDelayMs();
	m_lastUploadRequestMs = 0;
	m_lastRestoreMs = 0;
}

void DSTouchOscilloscope::LogStatus(const char* why)
{
	DSTouchTransport::Status st;
	if(m_tr && m_tr->RequestStatus(st, 300))
	{
		LogWarning("DSTouchOscilloscope: %s (ready=%u transferring=%u running=%u waiting=%u "
			"control=%u state=0x%02x)\n", why,
			st.ready ? 1u : 0u, st.transferring ? 1u : 0u, st.running ? 1u : 0u,
			st.waitingConfirm ? 1u : 0u, st.controlMode ? 1u : 0u, st.rawState);
	}
	else
		LogWarning("DSTouchOscilloscope: %s (no status reply from the module)\n", why);
}

void DSTouchOscilloscope::RestoreTriggerLevel()
{
	size_t ch = (m_params.trigChannel < 2) ? m_params.trigChannel : 0;

	// Undo the arming sentinel in reverse order: the real edge type and hysteresis first, so the
	// level is interpreted the way the user configured it.
	SendSCPI(":TRIGger:Type 0x%llX", (unsigned long long)m_triggerTypeCode);
	SendSCPI(":TRIGger:Margin 0x%llX", (unsigned long long)m_triggerMargin);
	SendSCPI(":ANALOG:CHANNEL:TRIGGERlevel 0x%llX,0x%llX",
		(unsigned long long)ch, (unsigned long long)m_triggerLevelCode);

	m_params.channels[ch].triggerLevelCode = m_triggerLevelCode;
	m_sentinelActive = false;
	m_lastRestoreMs = DSTouchTransport::now_ms();

	// The scope cannot have finished capturing before one capture time has passed, and an upload
	// request that arrives while it is still busy pops a dialog that blocks all further requests
	// until someone touches the instrument. Leave a generous margin on top of the capture time.
	m_firstPollMs = m_lastRestoreMs +
		(uint64_t)llround(CaptureTimeSeconds() * 1000.0) + 800;
}

void DSTouchOscilloscope::Start()
{
	lock_guard<recursive_mutex> lock(m_acqMutex);

	// Normal trigger mode, repeat
	if(m_triggerArmed && (m_acqMode == ACQ_NORMAL))
		return;

	m_acqMode = ACQ_NORMAL;
	m_continuous = true;
	m_triggerOneShot = false;
	m_triggerArmed = true;
	BeginAcquisition();
}

void DSTouchOscilloscope::StartSingleTrigger()
{
	lock_guard<recursive_mutex> lock(m_acqMutex);

	// Single acquisition: normal trigger, the instrument stops itself after the trigger
	if(m_triggerArmed && (m_acqMode == ACQ_SINGLE))
		return;

	m_acqMode = ACQ_SINGLE;
	m_continuous = false;
	m_triggerOneShot = true;
	m_triggerArmed = true;
	BeginAcquisition();
}

void DSTouchOscilloscope::Stop()
{
	lock_guard<recursive_mutex> lock(m_acqMutex);

	m_continuous = false;
	m_acqMode = ACQ_NONE;

	// Ignore the request while a waveform is being transferred
	if(m_tr && m_tr->IsTransferActive())
		return;

	if(m_stopSent)
		return;
	if(!m_triggerArmed && (m_captureStartMs == 0))
		return;

	// Put the real level back before stopping, otherwise the scope stays armed with the sentinel
	// and will not trigger again until something rewrites it.
	if(m_sentinelActive)
		RestoreTriggerLevel();

	SendSCPI(":Work:STOP 0x%llX,0x%llX", 2ULL, 0ULL);
	m_stopSent = true;
	m_captureStartMs = DSTouchTransport::now_ms();

	// Stay armed so the upload this STOP triggers is still collected and displayed
	m_triggerArmed = true;
}

void DSTouchOscilloscope::ForceTrigger()
{
	lock_guard<recursive_mutex> lock(m_acqMutex);

	// Immediate one shot acquisition: auto trigger, run for one capture time, stop, display
	if(m_triggerArmed && (m_acqMode == ACQ_FORCE))
		return;

	m_acqMode = ACQ_FORCE;
	m_continuous = false;
	m_triggerOneShot = true;
	m_triggerArmed = true;
	BeginAcquisition();
}

bool DSTouchOscilloscope::HasAutoTrigger()
{
	// The instrument has a native auto trigger mode (":TRIGger:Mode 0"), so there is no need for
	// ngscopeclient to emulate one by forcing a trigger every 250 ms.
	return true;
}

void DSTouchOscilloscope::StartAutoTrigger()
{
	lock_guard<recursive_mutex> lock(m_acqMutex);

	// Auto trigger mode, repeat
	if(m_triggerArmed && (m_acqMode == ACQ_AUTO))
		return;

	m_acqMode = ACQ_AUTO;
	m_continuous = true;
	m_triggerOneShot = false;
	m_triggerArmed = true;
	BeginAcquisition();
}

bool DSTouchOscilloscope::IsTriggerArmed()
{
	return m_triggerArmed;
}

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Timebase

const uint64_t* DSTouchOscilloscope::TimebaseTable()
{
	return (m_modelId == MODEL_DS4T1012) ? TIMEBASE_1012 : TIMEBASE_252;
}

const uint64_t* DSTouchOscilloscope::VdivTable()
{
	return (m_modelId == MODEL_DS4T1012) ? VDIV_1012 : VDIV_252;
}

const uint64_t* DSTouchOscilloscope::DepthTable()
{
	return (m_modelId == MODEL_DS4T1012) ? DEPTH_1012 : DEPTH_252;
}

const uint64_t* DSTouchOscilloscope::RatioTable()
{
	return RATIO_X1000;
}

uint64_t DSTouchOscilloscope::NearestTableValue(const uint64_t* table, uint64_t value)
{
	uint64_t best = 0;
	uint64_t bestDelta = 0;
	for(size_t i = 0; table[i] != 0; i++)
	{
		uint64_t delta = (table[i] > value) ? (table[i] - value) : (value - table[i]);
		if((best == 0) || (delta < bestDelta))
		{
			best = table[i];
			bestDelta = delta;
		}
	}
	return best;
}

int DSTouchOscilloscope::TableIndex(const uint64_t* table, uint64_t value)
{
	for(size_t i = 0; table[i] != 0; i++)
	{
		if(table[i] == value)
			return (int)i;
	}
	return -1;
}

uint64_t DSTouchOscilloscope::DepthPerChannel()
{
	size_t n = EnabledChannelCount();
	if(!n)
		return 0;
	return m_params.depth / n;
}

vector<uint64_t> DSTouchOscilloscope::GetSampleRatesNonInterleaved()
{
	vector<uint64_t> rates;

	uint64_t perChannel = DepthPerChannel();
	if(!perChannel)
		return rates;

	for(size_t i = 0; TimebaseTable()[i] != 0; i++)
	{
		uint64_t totalPs = TimebaseTable()[i] * 10;	// the protocol timebase is 10 divisions
		if(!totalPs)
			continue;
		uint64_t rate = (uint64_t)llround((double)perChannel * 1e12 / (double)totalPs);
		if(rate > m_maxSampleRate)
			rate = m_maxSampleRate;
		if(rate < 1)
			continue;

		bool dup = false;
		for(auto r : rates)
		{
			if(r == rate)
			{
				dup = true;
				break;
			}
		}
		if(!dup)
			rates.push_back(rate);
	}

	sort(rates.begin(), rates.end());
	return rates;
}

vector<uint64_t> DSTouchOscilloscope::GetSampleRatesInterleaved()
{
	return {};
}

set<Oscilloscope::InterleaveConflict> DSTouchOscilloscope::GetInterleaveConflicts()
{
	return {};
}

vector<uint64_t> DSTouchOscilloscope::GetSampleDepthsNonInterleaved()
{
	vector<uint64_t> depths;
	uint64_t n = EnabledChannelCount();
	for(size_t i = 0; DepthTable()[i] != 0; i++)
		depths.push_back(DepthTable()[i] / n);
	return depths;
}

vector<uint64_t> DSTouchOscilloscope::GetSampleDepthsInterleaved()
{
	return {};
}

uint64_t DSTouchOscilloscope::GetSampleRate()
{
	// Prefer the divider reported by the instrument, but sanity check it against the requested
	// window: the divider is updated asynchronously and can lag behind a depth change.
	uint64_t rate = 0;
	if(m_params.sampleRateDivider && m_params.maxSampleRate)
		rate = m_params.maxSampleRate / m_params.sampleRateDivider;

	uint64_t perChannel = DepthPerChannel();
	if(m_params.timeBasePs && perChannel)
	{
		uint64_t fromWindow = (uint64_t)llround((double)perChannel * 1e12 / (double)m_params.timeBasePs);
		if(fromWindow && (!rate || (fromWindow > (rate * 5 / 4)) || (fromWindow < (rate * 4 / 5))))
			rate = fromWindow;
	}

	return rate ? rate : 1;
}

uint64_t DSTouchOscilloscope::GetSampleDepth()
{
	return DepthPerChannel();
}

void DSTouchOscilloscope::SetSampleDepth(uint64_t depth)
{
	uint64_t n = EnabledChannelCount();
	uint64_t total = NearestTableValue(DepthTable(), depth * n);
	if(!total)
		return;

	SendSCPI(":STORAGEdepth 0x%llX", (unsigned long long)total);
	m_params.depth = total;

	// Changing the depth invalidates the trigger position; the instrument rejects the whole
	// configuration if the resulting percentage overflows, so fix it immediately.
	SyncTriggerPosition();
}

void DSTouchOscilloscope::SetSampleRate(uint64_t rate)
{
	if(!rate)
		return;

	uint64_t perChannel = DepthPerChannel();
	if(!perChannel)
		return;

	// Window = samples / rate; the protocol takes the total 10 division time in picoseconds
	double windowSeconds = (double)perChannel / (double)rate;
	uint64_t totalPs = (uint64_t)llround(windowSeconds * 1e12);
	uint64_t tdiv = totalPs / 10;

	uint64_t sel = NearestTableValue(TimebaseTable(), tdiv);
	if(!sel)
		return;

	SendSCPI(":SAMPLEtime 0x%llX", (unsigned long long)(sel * 10));
	m_params.timeBasePs = sel * 10;
}

bool DSTouchOscilloscope::IsInterleaving()
{
	return false;
}

bool DSTouchOscilloscope::SetInterleaving(bool /*combine*/)
{
	// Channel interleaving is handled inside the instrument and not user selectable
	return true;
}

void DSTouchOscilloscope::SetTriggerOffset(int64_t offset)
{
	uint64_t perChannel = DepthPerChannel();
	if(!perChannel)
		return;

	int64_t fsPerSample = (int64_t)llround((double)FS_PER_SECOND / (double)GetSampleRate());
	int64_t pos = (int64_t)(perChannel / 2) + (offset / fsPerSample);
	if(pos < 0)
		pos = 0;
	if(pos >= (int64_t)perChannel)
		pos = (int64_t)perChannel - 1;

	SendSCPI(":TRIGger:SAMPLEindex 0x%llX", (unsigned long long)pos);
	m_params.trigPosition = (uint64_t)pos;
}

int64_t DSTouchOscilloscope::GetTriggerOffset()
{
	uint64_t perChannel = DepthPerChannel();
	if(!perChannel)
		return 0;

	int64_t fsPerSample = (int64_t)llround((double)FS_PER_SECOND / (double)GetSampleRate());
	int64_t pos = (int64_t)m_params.trigPosition;
	return (pos - (int64_t)(perChannel / 2)) * fsPerSample;
}
