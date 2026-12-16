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

///@brief The instrument maps 235 codes (10..245) over 8 divisions; 0 V is code 128 when offset is centered
static const double ADC_MID             = 128.0;
static const double ADC_CODES_PER_DIV   = 235.0 / 8.0;

///@brief Fallback hysteresis step used only when no valid value is stored (matches the instrument default)
static const uint64_t TRIGGER_MARGIN_DEFAULT = 9;

///@brief The scope always runs at full sample rate unless it has to slow down to fill the requested window
static const uint64_t DS4T252_MAX_RATE  = 200000000ULL;
static const uint64_t DS4T1012_MAX_RATE = 1000000000ULL;

///@brief The scope closes a relay when RUN starts and opens it on STOP; the input needs roughly
/// 200 ms to settle, so every acquisition waits at least this long before capturing anything.
static const uint64_t SETTLE_MS = 1000;

///@brief How often the waveform is requested while waiting for the trigger to fire
static const uint64_t UPLOAD_POLL_MS = 250;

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
	, m_triggerMargin(TRIGGER_MARGIN_DEFAULT)
	, m_acqMode(ACQ_NONE)
	, m_stopSent(false)
	, m_captureStartMs(0)
	, m_sessionActive(false)
	, m_scopeStopped(false)
	, m_cycleStartMs(0)
	, m_delayMs(0)
	, m_triggerLevelCode(127)
	, m_triggerTypeCode(0)
	, m_sentinelActive(false)
	, m_configDirty(false)
	, m_exitWaitActive(false)
	, m_exitWaitStartMs(0)
	, m_lastUploadRequestMs(0)
	, m_lastRestoreMs(0)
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
	if(!RefreshParams(RefreshMode::Initial))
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

	// The instrument is not put into sync mode here: it is entered when the user starts sampling
	// and left again as soon as sampling stops, so the panel stays usable while we are idle.
	// Do not overwrite the instrument's triggering mode, hysteresis or channel units here: the
	// parameter block read by RefreshParams() is the source of truth and has already been synced
	// into the software trigger and channel settings.
	//
	// Make sure the trigger position is valid for the current depth / channel count.
	// This must never be skipped: the module would compute an out of range percentage and the
	// instrument would reject the entire configuration with 0xF5, leaving us reading stale data.
	SyncTriggerPosition();
}

DSTouchOscilloscope::~DSTouchOscilloscope()
{
	if(!m_tr || !m_tr->IsConnected())
		return;

	// Never leave the panel armed with the arming sentinel (an unreachable trigger level)
	if(m_sentinelActive)
		RestoreTriggerLevel();

	// Stop without asking for an upload we would have to receive and throw away
	if(m_sessionActive)
		SendSCPI(":Work:STOPONLY 0x%016llX,0x%016llX", 2ULL, 0ULL);

	// If a transfer is still in flight, let it finish: dropping the session mid transfer makes
	// the module retry, give up and report a wireless transfer error on the scope.
	if(m_tr->IsTransferActive())
		m_tr->Drain(5000);

	// Leave the instrument in local (panel) mode
	SendSCPI(":CONTROLenabled 0x%016llX,0x%016llX", 0ULL, 0ULL);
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

void DSTouchOscilloscope::SendConfigSCPI(const char* fmt, ...)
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

	// The module has one receive queue; pacing a configuration burst keeps a later command (in
	// practice :TRIGger:Mode) from being dropped while it is still ingesting the previous ones.
	// 10 ms also leaves the module enough time to service its logging path at the normal level.
	this_thread::sleep_for(chrono::milliseconds(10));
}

void DSTouchOscilloscope::BackgroundProcessing()
{
	// Dash the receive path: datagrams, ACK bookkeeping and heartbeats
	if(m_tr)
		m_tr->Poll();
}

bool DSTouchOscilloscope::RefreshParams(RefreshMode mode)
{
	if(!m_tr)
		return false;

	lock_guard<recursive_mutex> acqLock(m_acqMutex);

	DSTouchTransport::Parameters p;
	bool haveParams = false;
	bool tryCache = false;

	// A panel-mode scope that is sitting stopped does not answer the module's FF03 read-config
	// request, which makes cmd=14 return status 2. Enter sync mode for the query when we are not
	// already in an acquisition session, then leave it again even if the query fails.
	bool temporarySync = !m_sessionActive;
	if(temporarySync)
	{
		SendSCPI(":CONTROLenabled 0x%016llX,0x%016llX", 0ULL, 1ULL);
		this_thread::sleep_for(chrono::milliseconds(50));
	}

	uint16_t status = 0;
	auto result = m_tr->RequestDeviceParameters(p, status);

	if(temporarySync)
	{
		SendSCPI(":CONTROLenabled 0x%016llX,0x%016llX", 0ULL, 0ULL);
		this_thread::sleep_for(chrono::milliseconds(10));
	}

	if(result == DSTouchTransport::DeviceParamResult::Ok)
		haveParams = true;
	else if(result == DSTouchTransport::DeviceParamResult::StatusError)
	{
		const char* reason = "unknown";
		if(status == 1)
			reason = "busy";
		else if(status == 2)
			reason = "instrument timeout";
		else if(status == 3)
			reason = "not available";
		LogWarning("DSTouchOscilloscope: device parameter readback failed (status %u: %s)\n",
			status, reason);

		// Initial connection keeps working with the module cache; a manual refresh must not
		// silently replace the current software values with cached data.
		if(mode == RefreshMode::Initial)
			tryCache = true;
		else
			return false;
	}
	else
	{
		LogWarning("DSTouchOscilloscope: no response to device parameter readback, "
			"falling back to the module parameter cache\n");
		tryCache = true;
	}

	if(!haveParams && tryCache)
	{
		if(!m_tr->RequestParameters(p))
			return false;
		haveParams = true;
	}

	if(!haveParams)
		return false;

	m_params = p;

	// Keep the trigger away from a channel that isn't being captured
	if(m_params.trigChannel >= 2)
		m_params.trigChannel = 0;

	// Reset the UI's requested range to what the instrument reports. On refresh this replaces any
	// previous zoom state so front-panel range/probe changes become visible in software.
	for(size_t i = 0; i < 2; i++)
	{
		double vdiv = m_params.channels[i].vdivUv / 1000000.0;
		double atten = m_params.channels[i].ratio1000 / 1000.0;
		m_requestedRange[i] = (float)(vdiv * atten * 8.0);
		m_requestedRangeValid[i] = true;
	}

	// Import the channel measurement units from the instrument
	SyncChannelUnitsFromParams();

	{
		size_t ch = m_params.trigChannel;
		if(m_sentinelActive)
		{
			// The instrument is holding our arming sentinel; do not let it leak into the cached
			// trigger settings, and do not let it overwrite what we still have to restore.
			m_params.channels[ch].triggerLevelCode = m_triggerLevelCode;
			m_params.trigType = m_triggerTypeCode;
			m_params.trigMargin = m_triggerMargin;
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
				m_params.trigMargin = TRIGGER_MARGIN_DEFAULT;
			}
			m_triggerLevelCode = m_params.channels[ch].triggerLevelCode;
			m_triggerTypeCode = m_params.trigType;
			m_triggerMargin = m_params.trigMargin & 0xF;
			m_params.trigMargin = m_triggerMargin;
		}
	}

	// Reflect the readback in the software trigger settings
	PullTrigger();

	return true;
}

void DSTouchOscilloscope::SyncChannelUnitsFromParams()
{
	for(size_t i = 0; i < 2; i++)
	{
		uint16_t code = (m_params.channels[i].unit == 1) ? 1 : 0;
		m_params.channels[i].unit = code;
		m_channels[i]->SetYAxisUnits(Unit(code ? Unit::UNIT_AMPS : Unit::UNIT_VOLTS), 0);
	}
}

void DSTouchOscilloscope::UpdateTriggerLevelUnits()
{
	auto et = dynamic_cast<EdgeTrigger*>(m_trigger);
	if(!et)
		return;

	auto src = et->GetInput(0).m_channel;
	if(!src)
		return;

	size_t ch = src->GetIndex();
	if(!IsValidChannel(ch))
		return;

	Unit unit = (m_params.channels[ch].unit == 1) ? Unit(Unit::UNIT_AMPS) : Unit(Unit::UNIT_VOLTS);
	et->GetParameter("Lower Level").SetUnit(unit);
	et->GetParameter("Level Trigger").SetUnit(unit);
	et->GetParameter("Level Upper").SetUnit(unit);
}

void DSTouchOscilloscope::FlushConfigCache()
{
	lock_guard<recursive_mutex> lock(m_cacheMutex);

	// The module's reliable layer rejects parameter requests while it is uploading a waveform;
	// asking then would only block the caller (the UI thread) for the whole timeout.
	if(m_tr && m_tr->IsTransferActive())
	{
		LogWarning("DSTouchOscilloscope: skipping parameter refresh during an active transfer\n");
		return;
	}

	RefreshParams(RefreshMode::UserRefresh);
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
	SendSCPI(":ANALOG:CHANNEL:Enable 0x%016llX,0x%016llX", (unsigned long long)i, 1ULL);
	m_params.channels[i].enabled = 1;
	m_configDirty = true;
	SyncTriggerPosition();
}

void DSTouchOscilloscope::DisableChannel(size_t i)
{
	if(!IsValidChannel(i))
		return;
	SendSCPI(":ANALOG:CHANNEL:Enable 0x%016llX,0x%016llX", (unsigned long long)i, 0ULL);
	m_params.channels[i].enabled = 0;
	m_configDirty = true;

	// If we just turned off the trigger source, move the trigger to the other channel
	if((m_params.trigChannel == i) && m_params.channels[1 - i].enabled)
	{
		SendSCPI(":TRIGger:Channel 0x%016llX,0x%016llX", (unsigned long long)(1 - i), 1ULL);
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

	SendSCPI(":ANALOG:CHANNEL:Coupling 0x%016llX,0x%016llX", (unsigned long long)i, (unsigned long long)code);
	m_params.channels[i].coupling = (uint16_t)code;
	m_configDirty = true;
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

	SendSCPI(":PROBEfactor 0x%016llX,0x%016llX", (unsigned long long)i, (unsigned long long)ratio);
	m_params.channels[i].ratio1000 = ratio;
	m_configDirty = true;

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

	SendSCPI(":ANALOG:CHANNEL:BWlimit 0x%016llX,0x%016llX", (unsigned long long)i,
		(unsigned long long)(limit_mhz ? 1 : 0));
	m_params.channels[i].bandwidth = limit_mhz ? 1 : 0;
	m_configDirty = true;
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
		return (uint16_t)ADC_MID;

	double code = ADC_MID + volts / perCode;
	if(code < 10)
		code = 10;
	if(code > 245)
		code = 245;
	return (uint16_t)llround(code);
}

double DSTouchOscilloscope::TriggerCodeToVolts(size_t i, uint16_t code)
{
	if(!IsValidChannel(i))
		return 0;

	// The trigger level is an absolute ADC code. Its value depends on where the channel's
	// zero code currently is, which moves with the vertical offset.
	return (code - m_params.channels[i].offsetCode) * VoltsPerCode(i);
}

uint16_t DSTouchOscilloscope::VoltsToTriggerCode(size_t i, double volts)
{
	if(!IsValidChannel(i))
		return (uint16_t)ADC_MID;

	double perCode = VoltsPerCode(i);
	if(perCode <= 0)
		return (uint16_t)ADC_MID;

	double code = m_params.channels[i].offsetCode + volts / perCode;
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
		LogWarning("DSTouchOscilloscope: no vertical gain available for range %f\n", range);
		return;
	}

	// Only touch the instrument when the discrete step actually changes
	if(sel == m_params.channels[i].vdivUv)
		return;

	SendSCPI(":ANALOG:CHANNEL:Vdiv 0x%016llX,0x%016llX", (unsigned long long)i, (unsigned long long)sel);
	m_params.channels[i].vdivUv = sel;
	m_configDirty = true;
}

/**
	@brief Returns the full-scale ranges the current probe ratio can produce

	The protocol's V/div table is at the BNC; the range reported to the UI is at the probe tip,
	so it scales with the probe attenuation.
 */
vector<float> DSTouchOscilloscope::GetAvailableVoltageRanges(size_t i, size_t /*stream*/)
{
	vector<float> ret;
	if(!IsValidChannel(i))
		return ret;

	double atten = m_params.channels[i].ratio1000 / 1000.0;
	for(size_t k = 0; VdivTable()[k] != 0; k++)
		ret.push_back((float)(((double)VdivTable()[k] / 1000000.0) * atten * 8.0));

	sort(ret.begin(), ret.end());
	return ret;
}

vector<Unit> DSTouchOscilloscope::GetAvailableChannelUnits(size_t i)
{
	if(!IsValidChannel(i))
		return {};
	return { Unit(Unit::UNIT_VOLTS), Unit(Unit::UNIT_AMPS) };
}

void DSTouchOscilloscope::SetChannelUnit(size_t i, Unit unit)
{
	if(!IsValidChannel(i))
		return;

	uint16_t code = 0;
	if(unit.GetType() == Unit::UNIT_AMPS)
		code = 1;
	else if(unit.GetType() != Unit::UNIT_VOLTS)
	{
		LogWarning("DSTouchOscilloscope: unsupported channel unit \"%s\"\n", unit.ToString().c_str());
		return;
	}

	if(m_params.channels[i].unit != code)
	{
		SendSCPI(":PROBEunit 0x%016llX,0x%016llX", (unsigned long long)i, (unsigned long long)code);
		m_params.channels[i].unit = code;
		m_configDirty = true;
	}

	// Keep the software representation in sync even if the instrument was already in this mode
	m_channels[i]->SetYAxisUnits(unit, 0);
	UpdateTriggerLevelUnits();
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
	SendSCPI(":ANALOG:CHANNEL:Offset 0x%016llX,0x%016llX", (unsigned long long)i, (unsigned long long)code);
	m_params.channels[i].offsetCode = code;
	m_configDirty = true;
}

bool DSTouchOscilloscope::CanInvert(size_t /*i*/)
{
	return true;
}

void DSTouchOscilloscope::Invert(size_t i, bool invert)
{
	if(!IsValidChannel(i))
		return;
	SendSCPI(":ANALOG:CHANNEL:Invert 0x%016llX,0x%016llX", (unsigned long long)i,
		(unsigned long long)(invert ? 1 : 0));
	m_params.channels[i].invert = invert ? 1 : 0;
	m_configDirty = true;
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

	SendSCPI(":TRIGger:SAMPLEindex 0x%016llX", (unsigned long long)pos);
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

	int margin = et->GetHysteresis();
	if(margin < 0)
		margin = 0;
	if(margin > 15)
		margin = 15;
	m_triggerMargin = (uint64_t)margin;
	if(et->GetHysteresis() != margin)
		et->SetHysteresis(margin);
	UpdateTriggerLevelUnits();

	uint64_t edge = (et->GetType() == EdgeTrigger::EDGE_FALLING) ? 1 : 0;
	SendSCPI(":TRIGger:Channel 0x%016llX,0x%016llX", (unsigned long long)ch, 1ULL);
	SendSCPI(":TRIGger:Type 0x%016llX", (unsigned long long)edge);
	SendSCPI(":TRIGger:Margin 0x%016llX", (unsigned long long)m_triggerMargin);

	uint16_t code = VoltsToTriggerCode(ch, et->GetLevel());
	SendSCPI(":ANALOG:CHANNEL:TRIGGERlevel 0x%016llX,0x%016llX", (unsigned long long)ch, (unsigned long long)code);

	m_params.trigChannel = (uint16_t)ch;
	m_params.trigType = (uint16_t)edge;
	m_params.trigMargin = m_triggerMargin;
	m_params.channels[ch].triggerLevelCode = code;
	m_triggerLevelCode = code;
	m_triggerTypeCode = (uint16_t)edge;
	m_configDirty = true;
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
	et->SetLevel((float)TriggerCodeToVolts(ch, m_params.channels[ch].triggerLevelCode));
	et->SetHysteresis((int)m_triggerMargin);
	UpdateTriggerLevelUnits();
}

Oscilloscope::TriggerMode DSTouchOscilloscope::PollTrigger()
{
	lock_guard<recursive_mutex> lock(m_acqMutex);

	if(!m_tr)
		return TRIGGER_MODE_STOP;

	if(m_tr->HasFrame())
		return TRIGGER_MODE_TRIGGERED;

	// The instrument asked to leave sync mode (power button on the scope). Do not fight it:
	// stop acquiring, but keep the session and finish acknowledging the transfer in flight.
	if(m_tr && m_tr->IsExitRequested())
	{
		LogWarning("DSTouchOscilloscope: instrument left sync mode, stopping acquisition\n");
		BeginExitWait();
	}

	if(m_exitWaitActive)
	{
		if(!m_tr->IsTransferActive() && m_tr->WaitForTransferIdle(500, 150))
		{
			m_exitWaitActive = false;
			EndSession(false);
			return TRIGGER_MODE_STOP;
		}
		if((DSTouchTransport::now_ms() - m_exitWaitStartMs) > 30000)
		{
			LogWarning("DSTouchOscilloscope: transfer did not settle after the exit request\n");
			m_exitWaitActive = false;
			EndSession(false);
			return TRIGGER_MODE_STOP;
		}
		return TRIGGER_MODE_WAIT;
	}

	// The instrument aborted the transfer (or the scope cancelled it)
	if(m_tr && m_tr->ConsumeTransferError())
	{
		LogWarning("DSTouchOscilloscope: waveform transfer aborted by the instrument\n");
		EndSession(true);
		return TRIGGER_MODE_STOP;
	}

	if(!m_triggerArmed)
	{
		// Never leave the arming sentinel behind if the acquisition is abandoned
		if(m_sentinelActive)
			RestoreTriggerLevel();
		return TRIGGER_MODE_STOP;
	}

	// Nothing can arrive any more if the link is gone
	if(m_tr && !m_tr->IsConnected())
	{
		LogWarning("DSTouchOscilloscope: link lost, stopping acquisition\n");
		EndSession(false);
		return TRIGGER_MODE_STOP;
	}

	uint64_t now = DSTouchTransport::now_ms();

	// Stopped by the user: the STOP already asked for the current waveform, wait for it
	if(m_acqMode == ACQ_NONE)
	{
		// Nothing in flight and nothing arrived: give up instead of sitting here forever
		if(!m_tr->IsTransferActive() && ((now - m_captureStartMs) > 8000))
		{
			LogStatus("no upload after the stop");
			EndSession(true);
			return TRIGGER_MODE_STOP;
		}
		return TRIGGER_MODE_WAIT;
	}

	// Normal and single: a single acquisition with a normal trigger. The scope closes a relay on
	// RUN, so it is armed on an unreachable level until the input has settled; after that the real
	// level is restored and the waveform is polled for. There is no timeout: normal mode simply
	// keeps waiting for the trigger, and the user can stop at any time.
	if((m_acqMode == ACQ_NORMAL) || (m_acqMode == ACQ_SINGLE))
	{
		if(m_sentinelActive)
		{
			if((now - m_captureStartMs) >= SETTLE_MS)
			{
				// Throw away anything that arrived before the real level was armed
				DSTouchTransport::Frame stale;
				while(m_tr->TakeFrame(stale))
				{
				}
				RestoreTriggerLevel();
			}
			return TRIGGER_MODE_WAIT;
		}

		// The module can drop a parameter written while it is still busy with the RUN
		// configuration write. Re-sending the real settings is harmless, so repeat them every
		// second while no transfer is in flight.
		if(!m_tr->IsTransferActive() && ((now - m_lastRestoreMs) >= 1000))
			RestoreTriggerLevel();

		// Asking for the waveform while the scope is still collecting is ignored by the module
		// and pops a "system busy" note on the scope; it does not disturb sampling, so keep asking
		// until a frame comes back. That is the only reliable way to notice a completed capture,
		// because the instrument never reports one on its own. Never ask while a transfer is
		// already coming in.
		if(!m_tr->IsTransferActive() && ((now - m_lastUploadRequestMs) >= UPLOAD_POLL_MS))
		{
			SendSCPI(":Work:REQWAVE 0x%016llX,0x%016llX", 2ULL, 0ULL);
			m_lastUploadRequestMs = now;
		}

		return TRIGGER_MODE_WAIT;
	}

	// Auto and force: let the instrument run for the mode specific delay, then stop it
	// (":Work:STOP" stops and requests the upload in one go)
	if(!m_stopSent && ((now - m_cycleStartMs) > (m_delayMs + 12000)))
	{
		LogStatus("stalled");
		if(m_tr)
			m_tr->AbortTransfer();
		EndSession(true);
		return TRIGGER_MODE_STOP;
	}

	if(!m_stopSent)
	{
		if((now - m_captureStartMs) >= m_delayMs)
		{
			SendSCPI(":Work:STOP 0x%016llX,0x%016llX", 2ULL, 0ULL);
			m_stopSent = true;

			// m_captureStartMs is reused as the "stop requested at" timestamp from here on
			m_captureStartMs = now;
		}
	}
	else if(!m_tr->IsTransferActive() && ((now - m_captureStartMs) > 8000))
	{
		LogStatus("no upload after the stop");
		EndSession(true);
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

		// The transfer did finish, so the scope is stopped; just move on to the next cycle
		m_scopeStopped = true;
		if((m_acqMode == ACQ_NORMAL) || (m_acqMode == ACQ_AUTO))
		{
			// Let the module finish its ACK wait before the next RUN rewrites the configuration
			if(!m_tr->WaitForTransferIdle())
				LogWarning("DSTouchOscilloscope: transfer did not settle before re-arming\n");
			BeginAcquisition();
		}
		else
			EndSession(true);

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

		// The offset code is the ADC code of 0 V for this channel. It is not always the center:
		// moving the vertical offset moves the zero position in the captured codes.
		uint16_t zeroCode = m_params.channels[c].offsetCode;

		// ConvertUnsigned8BitSamples() computes (sample * gain - offset), so a positive offset
		// puts the ADC zero code at zero volts.
		ConvertUnsigned8BitSamples(
			wfm->m_samples.GetCpuPointer(),
			raw.data(),
			(float)gain,
			(float)(zeroCode * gain),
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

	// A completed single capture always leaves the scope stopped, so the next cycle can arm again
	// without stopping or draining it first.
	m_scopeStopped = true;

	// Never re-arm on top of an exit request: the instrument already left sync mode. Keep ACKing
	// the tail of this transfer, PollTrigger finishes the exit once the link is quiet.
	if(m_tr->IsExitRequested())
		BeginExitWait();

	if(m_exitWaitActive)
	{
		if(!m_tr->IsTransferActive() && m_tr->WaitForTransferIdle(500, 150))
		{
			m_exitWaitActive = false;
			EndSession(false);
		}
		return true;
	}

	// Normal and auto repeat; single, force and "user pressed stop" end the session
	if((m_acqMode == ACQ_NORMAL) || (m_acqMode == ACQ_AUTO))
	{
		// The frame is delivered as soon as WAVE_END arrives, but the module still waits for the
		// ACKs of the last sections and the instrument is still finishing. Re-arming inside that
		// window makes the next RUN's configuration write miss the 0xF0 confirmation, so the
		// scope never starts and the following REQWAVE returns its previous buffer.
		if(!m_tr->WaitForTransferIdle())
			LogWarning("DSTouchOscilloscope: transfer did not settle before re-arming\n");
		BeginAcquisition();
	}
	else
		EndSession(true);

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

/**
	@brief Enters sync mode and puts the instrument into a known stopped state

	Called once when the user starts sampling. The stop is a STOPONLY on purpose: a normal
	:Work:STOP also asks for the previous waveform, which we would have to receive and throw away.
 */
void DSTouchOscilloscope::BeginSession()
{
	if(!m_tr)
		return;

	SendSCPI(":CONTROLenabled 0x%016llX,0x%016llX", 0ULL, 1ULL);

	// The module has one receive queue; pacing the two session commands keeps the stop from being
	// dropped while it is still ingesting the mode change.
	this_thread::sleep_for(chrono::milliseconds(10));
	SendSCPI(":Work:STOPONLY 0x%016llX,0x%016llX", 2ULL, 0ULL);

	// Throw away anything that was already queued
	DSTouchTransport::Frame stale;
	while(m_tr->TakeFrame(stale))
	{
	}

	m_sessionActive = true;
	m_scopeStopped = true;
	m_stopSent = false;
}

/**
	@brief Leaves sync mode and forgets the session state

	Restores the real trigger level first so the panel is never left armed with the unreachable
	arming sentinel. sendExit is false when the instrument already asked us to leave sync mode:
	there is no point (and no way) to talk to it in that case.
 */
void DSTouchOscilloscope::EndSession(bool sendExit)
{
	if(sendExit && m_sentinelActive)
		RestoreTriggerLevel();

	if(sendExit && m_sessionActive)
		SendSCPI(":CONTROLenabled 0x%016llX,0x%016llX", 0ULL, 0ULL);

	m_sentinelActive = false;
	m_sessionActive = false;
	m_scopeStopped = false;
	m_triggerArmed = false;
	m_stopSent = false;
	m_exitWaitActive = false;

	// Nothing is armed any more. Without this a late frame could trigger a re-arm in AcquireData()
	// and quietly restart acquisition after the user (or the instrument) stopped it.
	m_acqMode = ACQ_NONE;
}

/**
	@brief Handles the instrument leaving sync mode (user_cmd=11)

	The module tells us the panel took over. Stop acquiring and put the instrument in a stopped
	state, but keep the session and keep acknowledging the transfer that is already in flight:
	abandoning it makes the module retry, give up and report a wireless transfer error. The
	caller waits for the receive path to settle before calling EndSession(false).
 */
void DSTouchOscilloscope::BeginExitWait()
{
	if(m_exitWaitActive || !m_tr)
		return;

	m_tr->ClearExitRequest();
	m_exitWaitActive = true;
	m_exitWaitStartMs = DSTouchTransport::now_ms();
	m_triggerArmed = false;

	// Never leave the panel armed with the unreachable arming sentinel
	if(m_sentinelActive)
		RestoreTriggerLevel();

	// A normal :Work:STOP would ask for another upload; STOPONLY just stops the instrument.
	if(m_sessionActive)
		SendSCPI(":Work:STOPONLY 0x%016llX,0x%016llX", 2ULL, 0ULL);
}

void DSTouchOscilloscope::BeginAcquisition()
{
	lock_guard<recursive_mutex> lock(m_acqMutex);

	if(!m_tr)
		return;

	// Stamp the cycle before anything else: PollTrigger runs on the acquisition thread and can be
	// called while the UI thread is starting a new cycle.
	m_cycleStartMs = DSTouchTransport::now_ms();
	m_stopSent = false;
	m_exitWaitActive = false;
	m_lastUploadRequestMs = 0;
	m_lastRestoreMs = 0;

	bool entered = false;
	if(!m_sessionActive)
	{
		BeginSession();
		entered = true;
	}

	// Normal and single start every cycle from a known stopped module. Besides clearing a pending
	// configuration confirm, this keeps the arming sentinel out of the live panel: while the module
	// is not running, the sentinel writes only update its parameter table and reach the instrument
	// through the RUN configuration bundle. A cycle that never produced a frame may also have left
	// the scope collecting, so stop it without asking for the upload (which would be stale data).
	bool singleShot = (m_acqMode == ACQ_NORMAL) || (m_acqMode == ACQ_SINGLE);
	if(!entered && (singleShot || !m_scopeStopped))
	{
		SendSCPI(":Work:STOPONLY 0x%016llX,0x%016llX", 2ULL, 0ULL);
		DSTouchTransport::Frame stale;
		while(m_tr->TakeFrame(stale))
		{
		}
		m_scopeStopped = true;
	}
	m_scopeStopped = false;

	// Push and verify the whole configuration when the session starts or after a setting changed.
	// If it cannot be made consistent, do not arm: leaving control mode tells the user something is
	// wrong instead of hiding it behind a stale frame from the instrument's previous capture.
	if(entered || m_configDirty)
	{
		if(!SyncFullConfig())
		{
			LogError("DSTouchOscilloscope: configuration readback never matched, leaving sync mode\n");
			EndSession(true);
			return;
		}
		m_configDirty = false;
	}

	switch(m_acqMode)
	{
		case ACQ_SINGLE:
		case ACQ_NORMAL:
			// Single acquisition with a normal trigger. The scope closes a relay on RUN and the
			// input needs ~200 ms to settle, so arm with a trigger the signal cannot produce and
			// only restore the real one once the relay has settled (see PollTrigger).
			SendSCPI(":COLLECTmode 0x%016llX,0x%016llX", 0ULL, 1ULL);
			SendSCPI(":TRIGger:Mode 0x%016llX", 1ULL);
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
				SendSCPI(":TRIGger:Type 0x%016llX", 1ULL);
				SendSCPI(":TRIGger:Margin 0x%016llX", 0xFULL);
				SendSCPI(":ANALOG:CHANNEL:TRIGGERlevel 0x%016llX,0x%016llX",
					(unsigned long long)ch, 245ULL);
			}
			break;

		case ACQ_AUTO:
		case ACQ_FORCE:
			// Free running acquisition with the instrument's auto trigger
			SendSCPI(":COLLECTmode 0x%016llX,0x%016llX", 0ULL, 0ULL);
			SendSCPI(":TRIGger:Mode 0x%016llX", 0ULL);
			m_params.collectMode = 0;
			break;

		case ACQ_NONE:
		default:
			break;
	}

	// Give the module time to consume the preceding mode/sentinel/configuration SCPIs before RUN
	// turns them into the instrument's register bundle. Without this gap the RUN datagram can
	// overtake the tail of the burst (or arrive while the module is still busy), and the
	// instrument never confirms the configuration.
	this_thread::sleep_for(chrono::milliseconds(50));

	SendSCPI(":Work:RUN 0x%016llX,0x%016llX", 2ULL, 0ULL);
	m_captureStartMs = DSTouchTransport::now_ms();
	m_stopSent = false;
	m_delayMs = ComputeDelayMs();
	m_lastUploadRequestMs = 0;
	m_lastRestoreMs = 0;
}

void DSTouchOscilloscope::LogStatus(const char* why)
{
	LogWarning("DSTouchOscilloscope: %s (session=%d armed=%d stopped=%d mode=%d)\n",
		why, m_sessionActive ? 1 : 0, m_triggerArmed ? 1 : 0, m_scopeStopped ? 1 : 0,
		(int)m_acqMode);
}

void DSTouchOscilloscope::RestoreTriggerLevel()
{
	size_t ch = (m_params.trigChannel < 2) ? m_params.trigChannel : 0;

	// Undo the arming sentinel in reverse order: the real edge type and hysteresis first, so the
	// level is interpreted the way the user configured it.
	SendSCPI(":TRIGger:Type 0x%016llX", (unsigned long long)m_triggerTypeCode);
	SendSCPI(":TRIGger:Margin 0x%016llX", (unsigned long long)m_triggerMargin);
	SendSCPI(":ANALOG:CHANNEL:TRIGGERlevel 0x%016llX,0x%016llX",
		(unsigned long long)ch, (unsigned long long)m_triggerLevelCode);

	m_params.channels[ch].triggerLevelCode = m_triggerLevelCode;
	m_sentinelActive = false;
	m_lastRestoreMs = DSTouchTransport::now_ms();
}

/**
	@brief Pushes every configuration field to the module

	The module keeps its own parameter table and only writes it to the instrument when RUN is
	received. Doing this while the module is stopped (after :Work:STOPONLY) means every field ends
	up in that table without being live-forwarded to the instrument first.
 */
void DSTouchOscilloscope::SendFullConfig()
{
	size_t trigCh = (m_params.trigChannel < 2) ? m_params.trigChannel : 0;
	bool singleShot = (m_acqMode == ACQ_NORMAL) || (m_acqMode == ACQ_SINGLE);

	// The instrument only accepts 0 or 1 here
	uint16_t interpolation = (m_params.interpolation > 1) ? 1 : m_params.interpolation;
	uint16_t collectMode = singleShot ? 1 : 0;
	uint16_t trigMode = singleShot ? 1 : 0;

	SendConfigSCPI(":SAMPLEtime 0x%016llX", (unsigned long long)m_params.timeBasePs);
	SendConfigSCPI(":STORAGEdepth 0x%016llX", (unsigned long long)m_params.depth);
	SendConfigSCPI(":Interpolation 0x%016llX,0x%016llX", 0ULL, (unsigned long long)interpolation);
	SendConfigSCPI(":COLLECTmode 0x%016llX,0x%016llX", 0ULL, (unsigned long long)collectMode);

	for(size_t i = 0; i < 2; i++)
	{
		auto& ch = m_params.channels[i];
		SendConfigSCPI(":ANALOG:CHANNEL:Enable 0x%016llX,0x%016llX",
			(unsigned long long)i, (unsigned long long)ch.enabled);
		SendConfigSCPI(":ANALOG:CHANNEL:Invert 0x%016llX,0x%016llX",
			(unsigned long long)i, (unsigned long long)ch.invert);
		SendConfigSCPI(":ANALOG:CHANNEL:Coupling 0x%016llX,0x%016llX",
			(unsigned long long)i, (unsigned long long)ch.coupling);
		SendConfigSCPI(":ANALOG:CHANNEL:BWlimit 0x%016llX,0x%016llX",
			(unsigned long long)i, (unsigned long long)ch.bandwidth);
		SendConfigSCPI(":ANALOG:CHANNEL:Vdiv 0x%016llX,0x%016llX",
			(unsigned long long)i, (unsigned long long)ch.vdivUv);
		SendConfigSCPI(":ANALOG:CHANNEL:Offset 0x%016llX,0x%016llX",
			(unsigned long long)i, (unsigned long long)ch.offsetCode);
		SendConfigSCPI(":PROBEunit 0x%016llX,0x%016llX",
			(unsigned long long)i, (unsigned long long)ch.unit);
		SendConfigSCPI(":PROBEfactor 0x%016llX,0x%016llX",
			(unsigned long long)i, (unsigned long long)ch.ratio1000);
	}

	// Keep the position inside the window before the module turns it into a percentage
	uint64_t perChannel = DepthPerChannel();
	uint64_t maxPos = perChannel ? (perChannel - 1) : 0;
	uint64_t pos = m_params.trigPosition;
	if(pos > maxPos)
		pos = maxPos;

	SendConfigSCPI(":TRIGger:Mode 0x%016llX", (unsigned long long)trigMode);
	SendConfigSCPI(":TRIGger:Channel 0x%016llX,0x%016llX", (unsigned long long)trigCh, 1ULL);
	SendConfigSCPI(":TRIGger:Type 0x%016llX", (unsigned long long)m_triggerTypeCode);
	SendConfigSCPI(":TRIGger:Margin 0x%016llX", (unsigned long long)(m_triggerMargin & 0xF));

	for(size_t i = 0; i < 2; i++)
	{
		uint16_t level = (i == trigCh) ? m_triggerLevelCode : m_params.channels[i].triggerLevelCode;

		// A level at the top of the scale on a channel we are not triggering from is a leftover
		// arming sentinel, not a value the user asked for.
		if((i != trigCh) && (level >= 245))
			level = m_params.channels[i].offsetCode;

		SendConfigSCPI(":ANALOG:CHANNEL:TRIGGERlevel 0x%016llX,0x%016llX",
			(unsigned long long)i, (unsigned long long)level);
		m_params.channels[i].triggerLevelCode = level;
	}

	SendConfigSCPI(":TRIGger:SAMPLEindex 0x%016llX", (unsigned long long)pos);
	SendConfigSCPI(":TRIGger:HOLDtime 0x%016llX", (unsigned long long)m_params.trigHoldoffPs);

	// Keep the cached copy identical to what we just programmed
	m_params.interpolation = interpolation;
	m_params.collectMode = collectMode;
	m_params.trigMode = trigMode;
	m_params.trigChannel = (uint16_t)trigCh;
	m_params.trigType = m_triggerTypeCode;
	m_params.trigMargin = m_triggerMargin & 0xF;
	m_params.trigPosition = pos;
}

/**
	@brief Compares a module parameter table readback with the configuration we asked for
 */
bool DSTouchOscilloscope::ConfigMatches(const DSTouchTransport::Parameters& rb)
{
	bool ok = true;

	auto check = [&ok](const char* name, uint64_t want, uint64_t got)
	{
		if(want != got)
		{
			LogWarning("DSTouchOscilloscope: config mismatch %s: expected %llu, module has %llu\n",
				name, (unsigned long long)want, (unsigned long long)got);
			ok = false;
		}
	};

	check("timebase", m_params.timeBasePs, rb.timeBasePs);
	check("depth", m_params.depth, rb.depth);
	check("interpolation", m_params.interpolation, rb.interpolation);
	check("collect mode", m_params.collectMode, rb.collectMode);

	for(size_t i = 0; i < 2; i++)
	{
		char name[64];
		snprintf(name, sizeof(name), "ch%zu enabled", i);
		check(name, m_params.channels[i].enabled, rb.channels[i].enabled);
		snprintf(name, sizeof(name), "ch%zu invert", i);
		check(name, m_params.channels[i].invert, rb.channels[i].invert);
		snprintf(name, sizeof(name), "ch%zu coupling", i);
		check(name, m_params.channels[i].coupling, rb.channels[i].coupling);
		snprintf(name, sizeof(name), "ch%zu bandwidth", i);
		check(name, m_params.channels[i].bandwidth, rb.channels[i].bandwidth);
		snprintf(name, sizeof(name), "ch%zu vdiv", i);
		check(name, m_params.channels[i].vdivUv, rb.channels[i].vdivUv);
		snprintf(name, sizeof(name), "ch%zu offset", i);
		check(name, m_params.channels[i].offsetCode, rb.channels[i].offsetCode);
		snprintf(name, sizeof(name), "ch%zu unit", i);
		check(name, m_params.channels[i].unit, rb.channels[i].unit);
		snprintf(name, sizeof(name), "ch%zu ratio", i);
		check(name, m_params.channels[i].ratio1000, rb.channels[i].ratio1000);
		snprintf(name, sizeof(name), "ch%zu trigger level", i);
		check(name, m_params.channels[i].triggerLevelCode, rb.channels[i].triggerLevelCode);
	}

	check("trigger mode", m_params.trigMode, rb.trigMode);
	check("trigger type", m_params.trigType, rb.trigType);
	check("trigger channel", m_params.trigChannel, rb.trigChannel);
	check("trigger margin", m_params.trigMargin, rb.trigMargin);
	check("trigger position", m_params.trigPosition, rb.trigPosition);
	check("trigger holdoff", m_params.trigHoldoffPs, rb.trigHoldoffPs);

	return ok;
}

/**
	@brief Sends the complete configuration and verifies it by reading the module table back

	The module processes incoming SCPIs and the readback request in order, but a datagram can be
	lost, so mismatched attempts are retried a few times.
 */
bool DSTouchOscilloscope::SyncFullConfig()
{
	if(!m_tr)
		return false;

	for(unsigned int attempt = 0; attempt < 3; attempt++)
	{
		SendFullConfig();

		// Let the module drain the configuration burst before the readback request: the packets are
		// separate datagrams and can otherwise overtake each other, which makes the readback stale.
		this_thread::sleep_for(chrono::milliseconds(300));

		DSTouchTransport::Parameters rb;
		if(m_tr->RequestParameters(rb, 3000))
		{
			if(ConfigMatches(rb))
			{
				m_params = rb;
				return true;
			}
		}
		else
			LogWarning("DSTouchOscilloscope: no parameter readback (attempt %u)\n", attempt + 1);

		this_thread::sleep_for(chrono::milliseconds(100));
	}

	return false;
}

void DSTouchOscilloscope::Start()
{
	lock_guard<recursive_mutex> lock(m_acqMutex);

	// Normal trigger mode, repeat
	if(m_triggerArmed && (m_acqMode == ACQ_NORMAL))
		return;

	m_acqMode = ACQ_NORMAL;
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
	m_triggerOneShot = true;
	m_triggerArmed = true;
	BeginAcquisition();
}

void DSTouchOscilloscope::Stop()
{
	lock_guard<recursive_mutex> lock(m_acqMutex);


	// Nothing is running, nothing to stop
	if(!m_sessionActive)
		return;

	m_acqMode = ACQ_NONE;

	// A transfer is already in flight: let it finish, AcquireData() ends the session afterwards
	if(m_tr && m_tr->IsTransferActive())
		return;

	if(m_stopSent)
		return;

	// Put the real level back before stopping, otherwise the scope stays armed with the sentinel
	// and will not trigger again until something rewrites it.
	if(m_sentinelActive)
		RestoreTriggerLevel();

	SendSCPI(":Work:STOP 0x%016llX,0x%016llX", 2ULL, 0ULL);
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

	SendSCPI(":STORAGEdepth 0x%016llX", (unsigned long long)total);
	m_params.depth = total;
	m_configDirty = true;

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

	SendSCPI(":SAMPLEtime 0x%016llX", (unsigned long long)(sel * 10));
	m_params.timeBasePs = sel * 10;
	m_configDirty = true;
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

	SendSCPI(":TRIGger:SAMPLEindex 0x%016llX", (unsigned long long)pos);
	m_params.trigPosition = (uint64_t)pos;
	m_configDirty = true;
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
