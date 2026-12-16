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
	@brief Declaration of DSTouchTransport
	@ingroup transports
 */

#ifndef DSTouchTransport_h
#define DSTouchTransport_h

#include "SCPITransport.h"
#include "../xptools/Socket.h"

#include <deque>
#include <map>
#include <mutex>
#include <set>
#include <vector>

/**
	@brief Transport for the DSTouch (Pushi) wireless extension module's proprietary UDP protocol

	This is not a SCPI transport. It owns the whole UDP session (discovery, login, heartbeat,
	reliable chunk reassembly and ACK bookkeeping) and exposes a small packet-level API that
	DSTouchOscilloscope uses through dynamic_cast.

	The SCPITransport text API is only implemented as far as needed to satisfy the base class:
	SendCommand() maps to the protocol's SCPI passthrough command, and nothing on the receive
	side is textual.
 */
class DSTouchTransport : public SCPITransport
{
public:
	explicit DSTouchTransport(const std::string& args);
	virtual ~DSTouchTransport();

	///@brief Name used by the transport registry / Add Instrument dialog
	static std::string GetTransportName();

	///@brief Broadcast a discovery request and list any modules that answer
	static std::vector<TransportEndpoint> EnumTransportEndpoints();

	////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
	// SCPITransport implementation

	virtual std::string GetConnectionString() override;
	virtual bool SetTimeouts(unsigned int txUs, unsigned int rxUs) override;
	virtual void FlushRXBuffer(void) override;
	virtual bool SendCommand(const std::string& cmd) override;
	virtual std::string ReadReply(bool endOnSemicolon = true, std::function<void(float)> progress = nullptr) override;
	virtual size_t ReadRawData(size_t len, unsigned char* buf, std::function<void(float)> progress = nullptr) override;
	virtual void SendRawData(size_t len, const unsigned char* buf) override;
	virtual bool IsCommandBatchingSupported() override;
	virtual bool IsConnected() override;

	////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
	// Packet level API used by DSTouchOscilloscope

	/**
		@brief Device parameter block (mirrors the 152 byte cmd=1 payload)
	 */
	struct Parameters
	{
		struct Channel
		{
			uint16_t enabled = 0;
			uint16_t invert = 0;
			uint16_t coupling = 0;
			uint16_t bandwidth = 0;
			uint16_t offsetCode = 127;
			uint16_t triggerLevelCode = 127;
			uint64_t vdivUv = 0;
			uint16_t unit = 0;
			uint64_t ratio1000 = 1000;
		};

		uint64_t timeBasePs = 0;
		uint64_t depth = 0;
		uint16_t interpolation = 0;
		uint16_t collectMode = 0;
		uint32_t sampleRateDivider = 0;
		uint64_t maxSampleRate = 0;
		Channel channels[2];
		uint16_t trigMode = 0;
		uint16_t trigType = 0;
		uint16_t trigChannel = 0;
		uint64_t trigMargin = 0;
		uint64_t trigPosition = 0;
		uint64_t trigHoldoffPs = 0;
	};

	/**
		@brief Waveform frame header (40 byte user_cmd=6 payload)
	 */
	struct WaveHead
	{
		uint16_t isCross = 0;
		uint16_t enabledChannels = 0;
		uint32_t sampleRateDivider = 0;
		uint64_t bytesNum = 0;
		uint64_t selectDepth = 0;
		uint64_t maxSampleRate = 0;
	};

	struct Frame
	{
		WaveHead head;
		std::vector<uint8_t> data;
	};

	/**
		@brief Service the UDP socket: receive, reassemble, ACK, heartbeat. Never blocks.
	 */
	void Poll();

	/**
		@brief Service the socket until no waveform transfer is in flight (or the timeout expires)

		Used at shutdown so the module doesn't give up on an unacknowledged transfer and report a
		wireless transfer error on the instrument.
	 */
	void Drain(unsigned int maxMs);

	///@brief True if at least one complete waveform frame is queued
	bool HasFrame();

	///@brief True while a waveform transfer is being received
	bool IsTransferActive();

	/**
		@brief Pop the oldest complete waveform frame

		@param frame	Receives the frame
		@return True if a frame was available
	 */
	bool TakeFrame(Frame& frame);

	/**
		@brief Request the current parameter block and wait for the reply

		Retries the request up to three times, and never sends it while a waveform transfer is in
		progress (the module's reliable layer rejects it then). If a transfer is running it waits
		for it to finish first, up to the timeout.
	 */
	bool RequestParameters(Parameters& params, unsigned int timeoutMs = 3000);

	/**
		@brief Result of a device parameter readback query (cmd=14)
	 */
	enum class DeviceParamResult
	{
		///@brief The instrument answered with status=0 and valid parameters
		Ok,

		///@brief The module answered, but the query failed with a non-zero status
		StatusError,

		///@brief No valid response arrived (old firmware, timeout or malformed reply)
		NoResponse
	};

	/**
		@brief Request the parameter block from the instrument itself (cmd=14)

		Sends a single query without retrying, as required by the protocol. Unlike RequestParameters()
		this does not return the module's cached parameter table: the module forwards the request to
		the instrument and replies with the configuration it read back.

		@param params	Receives the parameters when the result is Ok
		@param status	Receives the protocol status word when a reply arrived
		@param timeoutMs	How long to wait for the reply
	 */
	DeviceParamResult RequestDeviceParameters(
		Parameters& params, uint16_t& status, unsigned int timeoutMs = 2500);

	/**
		@brief Wait until the waveform transfer and its ACK exchange have settled

		A frame is handed to the caller as soon as WAVE_END arrives, but the module is still
		waiting for the ACKs of the last sections and the instrument is still finishing. Starting
		the next RUN inside that window makes the module's configuration write miss the
		instrument's 0xF0 confirmation. Wait for the receive path to be idle for a quiet period.

		@return true if the link settled before the timeout
	 */
	bool WaitForTransferIdle(unsigned int timeoutMs = 2000, unsigned int quietMs = 150);

	///@brief Sends a SCPI command through the protocol's cmd=4 passthrough
	bool SendSCPI(const std::string& text);

	///@brief True if the instrument asked us to leave sync mode (user_cmd=11)
	bool IsExitRequested()
	{ return m_exitRequested; }

	///@brief True if the last transfer was aborted by the instrument; clears the flag
	bool ConsumeTransferError();

	/**
		@brief Give up on the transfer in progress and forget its partial frame

		Needed when the link stalls (Wi-Fi drop, or the scope powering off in the middle of an
		upload): nothing else would ever clear the in-flight state.
	 */
	void AbortTransfer();

	void ClearExitRequest()
	{ m_exitRequested = false; }

	///@brief Human readable name of the module, from discovery (may be empty if we only have an IP)
	std::string GetDeviceName()
	{ return m_deviceName; }

	///@brief Firmware version string from discovery (may be empty)
	std::string GetFirmwareVersion()
	{ return m_fwVersion; }

	/**
		@brief Returns true if the given frame appears to be complete and usable
	 */
	static bool ValidateFrame(const Frame& frame);

	///@brief Millisecond monotonic clock
	static uint64_t now_ms();

	TRANSPORT_INITPROC(DSTouchTransport)

protected:
	///@brief Open the UDP socket, log in and fetch parameters
	bool Connect();

	///@brief Send a 2 byte command plus our session token and a payload
	void SendWithToken(uint16_t cmd, const uint8_t* payload, size_t len);
	///@brief Process one received datagram
	void OnPacket(const uint8_t* data, size_t len);

	///@brief Process a reassembled reliable packet payload
	void OnBusiness(uint32_t batch, uint16_t section, uint16_t userCmd, const uint8_t* payload, size_t len);

	///@brief Handle one reliable fragment: drop stale/duplicate sections, ACK and dispatch it
	void OnFragment(uint32_t batch, uint16_t section, uint16_t userCmd, const uint8_t* payload, size_t len);

	///@brief Send one ACK packet for a batch
	void SendAck(uint32_t batch, uint32_t mask);

	///@brief Send every ACK that is still pending
	void FlushAcks();

	///@brief Forget all per-session receive/ACK state (called after a new login)
	void ResetSessionState();

	///@brief Parse the 152 byte parameter block
	static void ParseParameters(const uint8_t* payload, size_t len, Parameters& out);

	////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
	// Session state

	///@brief Socket connected to the module's service port
	Socket m_socket;

	///@brief Guards all receive path state; the UI thread and the instrument thread can both poll
	std::recursive_mutex m_rxMutex;

	///@brief Address text as entered by the user (and persisted in the session file)
	std::string m_args;

	///@brief Module address
	std::string m_host;
	uint16_t m_port;

	///@brief Session token, zero if not logged in
	uint32_t m_token;

	///@brief Set when the LOGIN reply arrived, and its error code
	bool m_loginDone;
	int m_loginError;

	///@brief Last time we got any datagram from the module
	uint64_t m_lastRxMs;

	///@brief Last time we sent a heartbeat
	uint64_t m_lastHeartbeatMs;

	///@brief Last time we flushed ACKs
	uint64_t m_lastAckMs;

	///@brief Count of heartbeat replies since login
	size_t m_heartbeatReplies;

	///@brief Set when the instrument asks us to leave sync mode
	bool m_exitRequested;

	///@brief Set when the instrument aborts a waveform transfer (user_cmd 9 or 10)
	bool m_transferError;

	std::string m_deviceName;
	std::string m_fwVersion;

	////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
	// Reliable receive state

	///@brief Per batch receive and ACK bookkeeping
	struct RxBatchState
	{
		///@brief Received section bitmap
		uint32_t mask = 0;

		///@brief Bitmap of the last ACK sent for this batch
		uint32_t lastAckMask = 0;

		///@brief Time the last ACK for this batch was sent
		uint64_t lastAckMs = 0;

		///@brief True once an ACK was sent for this batch
		bool acked = false;
	};

	///@brief Per batch state, keyed by batch id (monotonic)
	std::map<uint32_t, RxBatchState> m_rxBatches;

	///@brief Batches with a pending ACK
	std::set<uint32_t> m_ackPending;

	///@brief Highest batch seen so far; late fragments from older batches are dropped
	uint32_t m_newestBatch;
	bool m_haveBatch;

	///@brief Parameter block most recently received
	Parameters m_params;
	bool m_haveParams;

	///@brief Device parameter query (user_cmd=14) response
	Parameters m_deviceParams;
	uint16_t m_deviceParamStatus;
	bool m_haveDeviceParamResponse;


	///@brief Frame currently being reassembled
	bool m_inFrame;
	Frame m_partialFrame;

	///@brief Position of the last fragment appended to the frame, used to detect reordering
	uint32_t m_frameBatch;
	uint16_t m_frameSection;
	bool m_frameOutOfOrder;

	///@brief Raw data sections of the frame being assembled, sorted by (batch, section) at WAVE_END
	struct FrameSection
	{
		uint32_t batch;
		uint16_t section;
		std::vector<uint8_t> data;
	};
	std::vector<FrameSection> m_frameSections;

	///@brief Completed frames waiting for the driver
	std::deque<Frame> m_frames;
};

#endif
