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
	@brief Declaration of DSTouchOscilloscope
 */

#ifndef DSTouchOscilloscope_h
#define DSTouchOscilloscope_h

#include "SCPIOscilloscope.h"
#include "SCPIInstrument.h"
#include "DSTouchTransport.h"

#include <mutex>

/**
	@brief DSTouch (Pushi) DS4T252 / DS4T1012 handheld oscilloscope, reached through its Wi-Fi module
 */
class DSTouchOscilloscope : public SCPIOscilloscope
{
public:
	DSTouchOscilloscope(SCPITransport* transport);
	virtual ~DSTouchOscilloscope();

	//not copyable or assignable
	DSTouchOscilloscope(const DSTouchOscilloscope& rhs) = delete;
	DSTouchOscilloscope& operator=(const DSTouchOscilloscope& rhs) = delete;

	enum Model
	{
		MODEL_DS4T252,
		MODEL_DS4T1012
	};

	///@brief Which acquisition cycle the trigger group asked for
	enum AcqMode
	{
		ACQ_NONE,		//stopped
		ACQ_NORMAL,		//native normal trigger, repeat
		ACQ_AUTO,		//native auto trigger, repeat
		ACQ_SINGLE,		//one normal-triggered acquisition
		ACQ_FORCE		//immediate one-shot acquisition
	};

	//Device information
	virtual unsigned int GetInstrumentTypes() const override;
	virtual uint32_t GetInstrumentTypesForChannel(size_t i) const override;

	virtual void FlushConfigCache() override;
	virtual void BackgroundProcessing() override;

	//Channel configuration
	virtual bool IsChannelEnabled(size_t i) override;
	virtual void EnableChannel(size_t i) override;
	virtual void DisableChannel(size_t i) override;
	virtual OscilloscopeChannel::CouplingType GetChannelCoupling(size_t i) override;
	virtual void SetChannelCoupling(size_t i, OscilloscopeChannel::CouplingType type) override;
	virtual std::vector<OscilloscopeChannel::CouplingType> GetAvailableCouplings(size_t i) override;
	virtual double GetChannelAttenuation(size_t i) override;
	virtual void SetChannelAttenuation(size_t i, double atten) override;
	virtual unsigned int GetChannelBandwidthLimit(size_t i) override;
	virtual void SetChannelBandwidthLimit(size_t i, unsigned int limit_mhz) override;
	virtual std::vector<unsigned int> GetChannelBandwidthLimiters(size_t i) override;
	virtual float GetChannelVoltageRange(size_t i, size_t stream) override;
	virtual void SetChannelVoltageRange(size_t i, size_t stream, float range) override;
	virtual std::vector<float> GetAvailableVoltageRanges(size_t i, size_t stream) override;
	virtual std::vector<Unit> GetAvailableChannelUnits(size_t i) override;
	virtual void SetChannelUnit(size_t i, Unit unit) override;

	///@brief The driver knows the acquisition window as depth / sample rate
	virtual bool HasTimebaseTimeControls() override
	{ return true; }
	virtual OscilloscopeChannel* GetExternalTrigger() override;
	virtual float GetChannelOffset(size_t i, size_t stream) override;
	virtual void SetChannelOffset(size_t i, size_t stream, float offset) override;
	virtual bool CanInvert(size_t i) override;
	virtual void Invert(size_t i, bool invert) override;
	virtual bool IsInverted(size_t i) override;

	//Triggering
	virtual Oscilloscope::TriggerMode PollTrigger() override;
	virtual bool AcquireData() override;
	virtual void Start() override;
	virtual void StartSingleTrigger() override;
	virtual void Stop() override;
	virtual void ForceTrigger() override;
	virtual bool IsTriggerArmed() override;
	virtual bool HasAutoTrigger() override;
	virtual void StartAutoTrigger() override;
	virtual void PushTrigger() override;
	virtual void PullTrigger() override;
	virtual std::vector<std::string> GetTriggerTypes() override;

	//Timebase
	virtual std::vector<uint64_t> GetSampleRatesNonInterleaved() override;
	virtual std::vector<uint64_t> GetSampleRatesInterleaved() override;
	virtual std::set<InterleaveConflict> GetInterleaveConflicts() override;
	virtual std::vector<uint64_t> GetSampleDepthsNonInterleaved() override;
	virtual std::vector<uint64_t> GetSampleDepthsInterleaved() override;
	virtual uint64_t GetSampleRate() override;
	virtual uint64_t GetSampleDepth() override;
	virtual void SetSampleDepth(uint64_t depth) override;
	virtual void SetSampleRate(uint64_t rate) override;
	virtual bool IsInterleaving() override;
	virtual bool SetInterleaving(bool combine) override;
	virtual void SetTriggerOffset(int64_t offset) override;
	virtual int64_t GetTriggerOffset() override;

	//Driver identification
	static std::string GetDriverNameInternal();
	static std::vector<SCPIInstrumentModel> GetDriverSupportedModels();

	OSCILLOSCOPE_INITPROC(DSTouchOscilloscope)

protected:
	///@brief Send a SCPI command to the module, with printf style formatting
	void SendSCPI(const char* fmt, ...);

	///@brief Send one configuration SCPI, paced so the module's receive queue is not overrun
	void SendConfigSCPI(const char* fmt, ...);

	///@brief How RefreshParams() obtains the parameter block
	enum class RefreshMode
	{
		///@brief Initial connection: try the instrument, fall back to the module cache on any failure
		Initial,

		///@brief User refresh: non-zero status is a failure, missing response falls back to the cache
		UserRefresh
	};

	///@brief Re-read the whole parameter block, preferring the instrument's real configuration
	bool RefreshParams(RefreshMode mode);

	///@brief Apply the channel voltage/current units from m_params to the software channels
	void SyncChannelUnitsFromParams();

	///@brief Keep the trigger level parameter units in sync with the trigger source channel
	void UpdateTriggerLevelUnits();

	///@brief True if the given channel is physically present
	bool IsValidChannel(size_t i);

	///@brief Number of enabled analog channels (1 or 2), the protocol always captures both if both are on
	size_t EnabledChannelCount();

	///@brief Samples per channel for the current depth / channel count
	uint64_t DepthPerChannel();

	///@brief Numeric scale per ADC code at the probe tip for a channel (V or A, depending on channel unit)
	double VoltsPerCode(size_t i);

	///@brief ADC code (10..245) for a value at the probe tip on a channel
	uint16_t VoltsToAdcCode(size_t i, double volts);

	///@brief Value at the probe tip for an ADC code on a channel
	double AdcCodeToVolts(size_t i, uint16_t code);

	///@brief ADC code for a trigger level, using the channel's current zero code
	uint16_t VoltsToTriggerCode(size_t i, double volts);

	///@brief Trigger level for an ADC code, using the channel's current zero code
	double TriggerCodeToVolts(size_t i, uint16_t code);

	///@brief Re-send the trigger position after changing depth or channel count.
	///The module computes trig_pos_percent = pos * 100 / (depth / nch) as a uint8 and the
	///instrument rejects the whole configuration if that overflows, so we must keep it in range.
	void SyncTriggerPosition();

	///@brief Nearest value in a table (tables are sorted ascending, terminated by 0)
	static uint64_t NearestTableValue(const uint64_t* table, uint64_t value);

	///@brief Index of a value in a table, or -1
	static int TableIndex(const uint64_t* table, uint64_t value);

	///@brief Start one acquisition cycle (RUN) and arm our stop timer
	void BeginAcquisition();

	///@brief Enter sync mode and put the instrument into a known stopped state (once per session)
	void BeginSession();

	///@brief Leave sync mode and forget the session state

	//Restores the real trigger level first so the panel is never left armed with the unreachable
	//arming sentinel. sendExit is false when the instrument already asked us to leave sync mode:
	//there is no point (and no way) to talk to it in that case.
	void EndSession(bool sendExit);

	///@brief Restore the real trigger level after the relay has settled (normal/single)
	void RestoreTriggerLevel();

	///@brief Handles the instrument leaving sync mode: stop, keep ACKing the in-flight transfer
	void BeginExitWait();

	///@brief Push every configuration field in m_params to the module (cached until RUN)
	void SendFullConfig();

	///@brief Send the full config and verify it against the module's parameter table
	bool SyncFullConfig();

	///@brief Compare a module parameter table readback against the expected configuration
	bool ConfigMatches(const DSTouchTransport::Parameters& readback);

	///@brief Log why an acquisition gave up
	void LogStatus(const char* why);

	///@brief Time needed to fill the configured memory, in seconds
	double CaptureTimeSeconds();

	///@brief Delay between RUN and STOP for the current mode, in milliseconds
	uint64_t ComputeDelayMs();

	///@brief Timebase table for our model, in picoseconds per division
	const uint64_t* TimebaseTable();

	///@brief Vertical gain table for our model, in microvolts per division at the BNC
	const uint64_t* VdivTable();

	///@brief Sample depth table for our model
	const uint64_t* DepthTable();

	///@brief Probe ratio table (ratio * 1000)
	const uint64_t* RatioTable();

	///@brief Model specific settings
	Model m_modelId;
	uint64_t m_maxSampleRate;

	///@brief Model name as reported to the UI ("DS4T252" / "DS4T1012")
	std::string m_model_name;

	///@brief Cached parameter block (source of truth for everything we can't change on the fly)
	DSTouchTransport::Parameters m_params;

	///@brief Transport, cast to our concrete type
	DSTouchTransport* m_tr;

	///@brief Guards the whole acquisition state machine

	//BeginAcquisition()/Start()/Stop() run on the UI thread while PollTrigger()/AcquireData() run on
	//the acquisition thread, and they share the sentinel/arming state. Without this lock the
	//acquisition thread can restore the real trigger level in the window between
	//"m_sentinelActive = true" and the sentinel SCPIs actually going out, after which the sentinel
	//overwrites the real level again and the instrument stays armed with an unreachable trigger.
	//Recursive because AcquireData() re-arms by calling BeginAcquisition().
	std::recursive_mutex m_acqMutex;

	///@brief Trigger hysteresis step (0..15), matches the instrument's own UI
	uint64_t m_triggerMargin;

	///@brief Acquisition state
	AcqMode m_acqMode;
	bool m_stopSent;
	uint64_t m_captureStartMs;

	///@brief True once BeginSession() has entered sync mode and stopped the instrument
	bool m_sessionActive;

	///@brief True when we know the instrument is not collecting

	//Set when a frame was received (a completed single capture always leaves the scope stopped),
	//or after a :Work:STOPONLY. A cycle that never produced a frame leaves it false, so the next
	//cycle stops the instrument again before it re-arms.
	bool m_scopeStopped;

	///@brief When the current acquisition cycle was requested (set before any SCPI is sent)

	//m_captureStartMs is only valid once RUN has been sent, and PollTrigger can run concurrently
	//on the acquisition thread while the UI thread starts a new cycle. The hard deadline must not
	//compare against the previous cycle's timestamp, so it uses this one instead.
	uint64_t m_cycleStartMs;

	///@brief Delay between RUN and STOP for the cycle in progress
	uint64_t m_delayMs;

	///@brief The trigger level the user asked for, in ADC codes. Kept out of the parameter cache
	/// so that reading the arming sentinel back from the instrument cannot destroy it.
	uint16_t m_triggerLevelCode;

	///@brief The trigger edge the user asked for (0 rising, 1 falling), kept out of the parameter
	/// cache for the same reason as m_triggerLevelCode
	uint16_t m_triggerTypeCode;

	///@brief True while the arming sentinel is programmed instead of the real trigger level
	bool m_sentinelActive;

	///@brief True when a setter changed the configuration and it has not been verified before RUN
	bool m_configDirty;

	///@brief True while waiting for the transfer to settle after the instrument left sync mode
	bool m_exitWaitActive;
	uint64_t m_exitWaitStartMs;

	///@brief Time of the last :Work:REQWAVE while waiting for the trigger
	uint64_t m_lastUploadRequestMs;

	///@brief Time the real trigger level was last (re)sent while waiting for the trigger
	uint64_t m_lastRestoreMs;

	///@brief Requested vertical range per channel, at the probe tip (V or A depending on channel unit)

	//The instrument only accepts discrete vertical gain steps, but the UI zooms by multiplying
	//the current range by 0.9 per wheel tick. Reporting the quantized hardware value makes every
	//tick snap back to the same step, so we track what the user asked for and only reprogram the
	//hardware when the nearest available step changes.
	float m_requestedRange[2];
	bool m_requestedRangeValid[2];

	///@brief Time of the last frame, used for waveform timestamps
	double m_lastFrameTime;

	///@brief Debug override for the RUN to STOP delay (0 = use the default); set via DSTOUCH_HOLDOFF_MS
	uint64_t m_holdoffOverrideMs;
};

#endif
