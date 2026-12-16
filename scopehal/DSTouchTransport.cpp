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
	@brief Implementation of DSTouchTransport
	@ingroup transports
 */

#include "scopehal.h"
#include "DSTouchTransport.h"

#include <cctype>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <algorithm>
#include <string>
#include <thread>
#include <utility>

#ifdef _WIN32
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/in.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

using namespace std;

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Protocol constants (see dstouch_wireless_extension docs/protocols/02_network_protocol.md)

static const uint16_t CMD_PARAM_LIST          = 1;
static const uint16_t CMD_SCPI                = 4;
static const uint16_t CMD_WAVE_HEAD           = 6;
static const uint16_t CMD_WAVE_DATA_SECTION   = 7;
static const uint16_t CMD_WAVE_END            = 8;
static const uint16_t CMD_ERROR               = 9;
static const uint16_t CMD_WAVE_CANCEL         = 10;
static const uint16_t CMD_EXIT_CTRL_MODE      = 11;
static const uint16_t CMD_DEVICE_PARAM_QUERY  = 14;
static const uint16_t CMD_LOGIN               = 100;
static const uint16_t CMD_LOGOUT              = 101;
static const uint16_t CMD_HEARTBEAT           = 102;
static const uint16_t CMD_ACK                 = 103;
static const uint16_t CMD_HEARTBEAT_ANSWER    = 104;
static const uint16_t CMD_INDEX_PACKET        = 500;
static const uint16_t CMD_DISCOVER            = 666;

static const uint64_t LOGIN_KEY = 0x18192A3B4C5D6FBBULL;

static const uint16_t DISCOVERY_PORT = 63333;
static const uint16_t SERVICE_PORT   = 8888;

static const uint64_t HEARTBEAT_INTERVAL_MS = 1000;

/**
	@brief How long the receive path must be quiet before incomplete batches are acknowledged

	The official client examples coalesce partial ACKs on ~200 ms of receive idle. Sending them
	while the module is still streaming makes the module's reliable layer wake up early and
	retransmit the tail of the window it is still sending.
 */
static const uint64_t ACK_IDLE_MS           = 200;

/**
	@brief Minimum interval between two ACKs carrying the same bitmap for the same batch

	A retransmitted fragment normally means the module did not get our ACK; but when it has
	already moved on, replying to every copy produces a burst of stale ACKs. Answer at most once
	per interval, which still recovers a lost ACK (the module retries after 3 s).
 */
static const uint64_t ACK_REPEAT_MS         = 500;

///@brief Bitmap value that means the whole 32 section window was received
static const uint32_t ACK_WINDOW_MASK       = 0xffffffffu;

static const uint64_t LINK_TIMEOUT_MS       = 5000;

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Little endian helpers (the protocol is little endian, hosts are too, but be explicit)

static inline uint16_t rd16(const uint8_t* p)
{ return (uint16_t)(p[0] | (p[1] << 8)); }

static inline uint32_t rd32(const uint8_t* p)
{ return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }

static inline uint64_t rd64(const uint8_t* p)
{ return (uint64_t)rd32(p) | ((uint64_t)rd32(p + 4) << 32); }

static inline void wr16(uint8_t* p, uint16_t v)
{ p[0] = v & 0xff; p[1] = (v >> 8) & 0xff; }

static inline void wr32(uint8_t* p, uint32_t v)
{ p[0] = v & 0xff; p[1] = (v >> 8) & 0xff; p[2] = (v >> 16) & 0xff; p[3] = (v >> 24) & 0xff; }

static inline void wr64(uint8_t* p, uint64_t v)
{ wr32(p, (uint32_t)(v & 0xffffffff)); wr32(p + 4, (uint32_t)(v >> 32)); }

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Construction / destruction

DSTouchTransport::DSTouchTransport(const string& args)
	: m_socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP)
	, m_args(args)
	, m_port(SERVICE_PORT)
	, m_token(0)
	, m_loginDone(false)
	, m_loginError(-1)
	, m_lastRxMs(0)
	, m_lastHeartbeatMs(0)
	, m_lastAckMs(0)
	, m_heartbeatReplies(0)
	, m_exitRequested(false)
	, m_transferError(false)
	, m_newestBatch(0)
	, m_haveBatch(false)
	, m_haveParams(false)
	, m_deviceParamStatus(0)
	, m_haveDeviceParamResponse(false)
	, m_inFrame(false)
	, m_frameBatch(0)
	, m_frameSection(0)
	, m_frameOutOfOrder(false)
{
	// Parse "host[:port]"
	string host = args;
	auto colon = host.rfind(':');
	if(colon != string::npos)
	{
		string port = host.substr(colon + 1);
		if(!port.empty() && (port.find_first_not_of("0123456789") == string::npos))
		{
			m_port = (uint16_t)stoi(port);
			host = host.substr(0, colon);
		}
	}
	m_host = host;

	// Trim surrounding whitespace so a stray space in the dialog doesn't break us
	while(!m_host.empty() && isspace((unsigned char)m_host.front()))
		m_host.erase(m_host.begin());
	while(!m_host.empty() && isspace((unsigned char)m_host.back()))
		m_host.pop_back();

	if(m_host.empty())
	{
		LogWarning("DSTouchTransport: no address specified\n");
		return;
	}

	Connect();
}

DSTouchTransport::~DSTouchTransport()
{
	// Politely close the session so the instrument exits sync mode and unlocks its touchscreen
	if(m_token && m_socket.IsValid())
	{
		uint8_t packet[6];
		wr16(packet, CMD_LOGOUT);
		wr32(packet + 2, m_token);
		m_socket.SendLooped(packet, (int)sizeof(packet));
	}
}

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Discovery / connection

string DSTouchTransport::GetTransportName()
{
	return "dstouch";
}

/**
	@brief Reads a NUL terminated ASCII field out of a fixed width protocol string
 */
static string ReadFixedString(const uint8_t* p, size_t offset, size_t len)
{
	string out;
	for(size_t i = offset; (i < (offset + len)) && p[i]; i++)
		out.push_back((char)p[i]);
	return out;
}

/**
	@brief Parses a discovery response

	@return true if the packet is a current (214 byte) discovery reply with usable fields
 */
static bool ParseDiscoveryResponse(
	const uint8_t* buf, size_t len, string& ip, string& name, string& firmware)
{
	if(len < 214)
		return false;
	if(rd16(buf) != CMD_DISCOVER)
		return false;

	ip = ReadFixedString(buf, 52, 16);
	name = ReadFixedString(buf, 17, 15);
	firmware = ReadFixedString(buf, 68, 16);

	return !ip.empty() && !name.empty();
}

/**
	@brief Asks a single module (by address) for its discovery response, to learn its firmware version

	This is only used before login: the module does not answer discovery while a client is
	connected, so it cannot be used once the session is up.
 */
static bool QueryModuleInfo(
	const string& host, unsigned int timeoutMs, string& name, string& firmware)
{
	Socket sock(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
	if(!sock.IsValid() || !sock.Bind(0))
		return false;

	ZSOCKET fd = sock;

	struct sockaddr_in addr;
	memset(&addr, 0, sizeof(addr));
	addr.sin_family = AF_INET;
	addr.sin_port = htons(DISCOVERY_PORT);
	if(1 != inet_pton(AF_INET, host.c_str(), &addr.sin_addr))
		return false;

	uint8_t request[4];
	wr16(request, CMD_DISCOVER);
	wr16(request + 2, 0);
	if(sendto(fd, (const char*)request, (int)sizeof(request), 0,
		(struct sockaddr*)&addr, sizeof(addr)) < 0)
	{
		return false;
	}

	uint64_t start = DSTouchTransport::now_ms();
	while((DSTouchTransport::now_ms() - start) < timeoutMs)
	{
		fd_set rfds;
		FD_ZERO(&rfds);
		FD_SET(fd, &rfds);
		struct timeval tv;
		tv.tv_sec = 0;
		tv.tv_usec = 20000;
#ifdef _WIN32
		int ready = select(0, &rfds, nullptr, nullptr, &tv);
#else
		int ready = select((int)fd + 1, &rfds, nullptr, nullptr, &tv);
#endif
		if(ready <= 0)
			continue;

		uint8_t buf[512];
		struct sockaddr_in from;
#ifdef _WIN32
		int fromlen = sizeof(from);
#else
		socklen_t fromlen = sizeof(from);
#endif
		int n = recvfrom(fd, (char*)buf, sizeof(buf), 0,
			(struct sockaddr*)&from, &fromlen);

		string ip;
		string deviceName;
		string version;
		if(!ParseDiscoveryResponse(buf, (size_t)n, ip, deviceName, version))
			continue;

		name = deviceName;
		firmware = version;
		return true;
	}

	return false;
}

/**
	@brief Sends a broadcast discovery request to every broadcast address we can guess

	The module does not answer the limited broadcast 255.255.255.255 on all networks, so we also
	try the directed broadcast address of each local IPv4 interface (assuming a /24). Requests are
	repeated for two seconds, since Wi-Fi broadcast delivery is lossy.
 */
vector<TransportEndpoint> DSTouchTransport::EnumTransportEndpoints()
{
	vector<TransportEndpoint> ret;

	Socket sock(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
	if(!sock.IsValid())
		return ret;
	if(!sock.Bind(0))
		return ret;

	// Allow broadcast
	ZSOCKET fd = sock;
	int one = 1;
	setsockopt(fd, SOL_SOCKET, SO_BROADCAST, (const char*)&one, sizeof(one));

	// The ask_port field is a compatibility field (the current firmware replies to the source
	// address and port), but the protocol documents it as the client's local port.
	uint16_t localPort = 0;
	{
		struct sockaddr_in local;
		memset(&local, 0, sizeof(local));
#ifdef _WIN32
		int ll = sizeof(local);
#else
		socklen_t ll = sizeof(local);
#endif
		if(0 == getsockname(fd, (struct sockaddr*)&local, &ll))
			localPort = ntohs(local.sin_port);
	}

	// Build a list of targets: limited broadcast plus x.y.z.255 for each local address
	set<string> targets;
	targets.insert("255.255.255.255");

	char hostname[256] = "";
	if(0 == gethostname(hostname, (int)sizeof(hostname)))
	{
		struct addrinfo hints;
		memset(&hints, 0, sizeof(hints));
		hints.ai_family = AF_INET;
		hints.ai_socktype = SOCK_DGRAM;

		struct addrinfo* result = nullptr;
		if(0 == getaddrinfo(hostname, nullptr, &hints, &result))
		{
			for(auto p = result; p; p = p->ai_next)
			{
				auto sin = (struct sockaddr_in*)p->ai_addr;
				uint32_t ip = ntohl(sin->sin_addr.s_addr);
				// Skip loopback and link-local
				if((ip >> 24) == 127)
					continue;
				if((ip >> 16) == 0xa9fe)
					continue;
				char buf[64];
				snprintf(buf, sizeof(buf), "%u.%u.%u.255",
					(ip >> 24) & 0xff, (ip >> 16) & 0xff, (ip >> 8) & 0xff);
				targets.insert(buf);
			}
			freeaddrinfo(result);
		}
	}

	uint8_t request[4];
	wr16(request, CMD_DISCOVER);
	wr16(request + 2, localPort);

	uint64_t start = now_ms();
	uint64_t nextQuery = start;
	set<string> seen;
	while((now_ms() - start) < 2000)
	{
		uint64_t now = now_ms();
		if(now >= nextQuery)
		{
			for(auto& t : targets)
			{
				struct sockaddr_in addr;
				memset(&addr, 0, sizeof(addr));
				addr.sin_family = AF_INET;
				addr.sin_port = htons(DISCOVERY_PORT);
				if(1 != inet_pton(AF_INET, t.c_str(), &addr.sin_addr))
					continue;
				sendto(fd, (const char*)request, (int)sizeof(request), 0,
					(struct sockaddr*)&addr, sizeof(addr));
			}
			nextQuery = now + 500;
		}

		fd_set rfds;
		FD_ZERO(&rfds);
		FD_SET(fd, &rfds);
		struct timeval tv;
		tv.tv_sec = 0;
		tv.tv_usec = 50000;
#ifdef _WIN32
		int ready = select(0, &rfds, nullptr, nullptr, &tv);
#else
		int ready = select(fd + 1, &rfds, nullptr, nullptr, &tv);
#endif
		if(ready <= 0)
			continue;

		uint8_t buf[512];
		struct sockaddr_in from;
#ifdef _WIN32
		int fromlen = sizeof(from);
#else
		socklen_t fromlen = sizeof(from);
#endif
		int n = recvfrom(fd, (char*)buf, sizeof(buf), 0, (struct sockaddr*)&from, &fromlen);

		// Only accept a real discovery reply: it comes from the discovery port and its own
		// address field has to match the datagram's source address.
		if(ntohs(from.sin_port) != DISCOVERY_PORT)
			continue;

		string ip;
		string name;
		string firmware;
		if(!ParseDiscoveryResponse(buf, (size_t)n, ip, name, firmware))
			continue;

		struct in_addr claimed;
		if(1 != inet_pton(AF_INET, ip.c_str(), &claimed))
			continue;
		if(claimed.s_addr != from.sin_addr.s_addr)
			continue;

		if(seen.find(ip) != seen.end())
			continue;
		seen.insert(ip);

		TransportEndpoint ep;
		ep.path = ip;
		ep.description = name + " (DSTouch" +
			(firmware.empty() ? string() : (" " + firmware)) + ")";
		ret.push_back(ep);
	}

	return ret;
}

bool DSTouchTransport::Connect()
{
	if(!m_socket.IsValid())
	{
		LogError("DSTouchTransport: failed to create UDP socket\n");
		return false;
	}

	// Give ourselves plenty of receive buffering: the module bursts 32 x 1462 byte datagrams
	m_socket.SetRxBuffer(4 * 1024 * 1024);
	m_socket.SetTxBuffer(1 * 1024 * 1024);

	if(!m_socket.Connect(m_host, m_port))
	{
		LogError("DSTouchTransport: failed to connect UDP socket to %s:%u\n", m_host.c_str(), m_port);
		return false;
	}
	LogDebug("DSTouchTransport: opened session to %s:%u\n", m_host.c_str(), m_port);

	// The driver needs :Work:STOPONLY and :Work:REQWAVE, which stock 1.0.0 firmware does not
	// implement. Discovery works before login, so use it to learn the version and warn early
	// instead of silently receiving no waveforms later.
	{
		string name;
		string firmware;
		if(QueryModuleInfo(m_host, 300, name, firmware))
		{
			m_deviceName = name;
			m_fwVersion = firmware;
			LogDebug("DSTouchTransport: module \"%s\" firmware %s\n", name.c_str(), firmware.c_str());
			if(firmware == "1.0.0")
			{
				LogWarning("DSTouchTransport: module firmware %s lacks :Work:STOPONLY/:Work:REQWAVE; "
					"waveform acquisition needs firmware 1.0.0+gzy.1 or newer\n", firmware.c_str());
			}
		}
	}

	// LOGIN: cmd(2), reserved(6), key(8), token(4), reserved(4)
	uint8_t request[24];
	memset(request, 0, sizeof(request));
	wr16(request, CMD_LOGIN);
	wr64(request + 8, LOGIN_KEY);
	wr32(request + 16, 0);
	wr32(request + 20, 0);
	if(!m_socket.SendLooped(request, (int)sizeof(request)))
	{
		LogError("DSTouchTransport: failed to send LOGIN\n");
		return false;
	}

	m_loginDone = false;
	m_loginError = -1;
	uint64_t start = now_ms();
	while(!m_loginDone && ((now_ms() - start) < 3000))
	{
		Poll();
		this_thread::sleep_for(chrono::milliseconds(1));
	}

	if(!m_loginDone)
	{
		LogError("DSTouchTransport: timed out waiting for LOGIN reply from %s\n", m_host.c_str());
		return false;
	}
	if(m_loginError != 0)
	{
		static const char* reasons[] =
		{
			"ok", "another client is connected", "reconnect protection active", "invalid token"
		};
		const char* why = (m_loginError >= 0 && m_loginError <= 3) ? reasons[m_loginError] : "unknown";
		LogError("DSTouchTransport: login rejected (%s)\n", why);
		return false;
	}
	if(m_token == 0)
	{
		// The session token is what makes every later command legal; a zero token means the
		// login reply was not usable even though its error code said success.
		LogError("DSTouchTransport: login reply carried a zero session token\n");
		return false;
	}

	LogDebug("DSTouchTransport: session token 0x%08X\n", m_token);

	// A previous session may have died in the middle of a transfer; the module keeps its own
	// state, but ours must not start out believing a frame is being assembled or carry ACK
	// bookkeeping for batches of the old session.
	ResetSessionState();

	// Fetch the initial parameter block
	// The driver performs a device parameter query (cmd=14) in its constructor and falls back to
	// cmd=1 if needed, so no cached parameter request is needed here.

	return true;
}

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// SCPITransport API

string DSTouchTransport::GetConnectionString()
{
	return m_args;
}

bool DSTouchTransport::SetTimeouts(unsigned int /*txUs*/, unsigned int /*rxUs*/)
{
	// Datagram oriented, no per-read timeout
	return true;
}

void DSTouchTransport::FlushRXBuffer()
{
	m_socket.FlushRxBuffer();
}

bool DSTouchTransport::SendCommand(const string& cmd)
{
	return SendSCPI(cmd);
}

string DSTouchTransport::ReadReply(bool /*endOnSemicolon*/, function<void(float)> /*progress*/)
{
	// The DSTouch protocol has no textual replies. Drivers must use the packet API.
	return "";
}

size_t DSTouchTransport::ReadRawData(size_t /*len*/, unsigned char* /*buf*/, function<void(float)> /*progress*/)
{
	return 0;
}

void DSTouchTransport::SendRawData(size_t /*len*/, const unsigned char* /*buf*/)
{
	// Not used; everything goes through SendSCPI() or the packet API
}

bool DSTouchTransport::IsCommandBatchingSupported()
{
	return false;
}

bool DSTouchTransport::IsConnected()
{
	lock_guard<recursive_mutex> lock(m_rxMutex);
	if(!m_token)
		return false;
	return (now_ms() - m_lastRxMs) < LINK_TIMEOUT_MS;
}

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Packet level API

bool DSTouchTransport::SendSCPI(const string& text){
	lock_guard<recursive_mutex> lock(m_rxMutex);
	if(!m_token)
		return false;

	string cmd = text;
	if(cmd.empty() || cmd.back() != '\n')
		cmd += "\n";

	// Whole datagram must stay at or under 100 bytes, including the 6 byte header. The official
	// clients reject longer commands instead of truncating them: a cut off command can still
	// parse as a different, valid command.
	if((cmd.size() + 6) > 100)
	{
		LogWarning("DSTouchTransport: SCPI command too long (%zu bytes of text, max 94): %s\n",
			cmd.size(), cmd.c_str());
		return false;
	}

	SendWithToken(CMD_SCPI, (const uint8_t*)cmd.data(), cmd.size());
	return true;
}

bool DSTouchTransport::RequestParameters(Parameters& params, unsigned int timeoutMs)
{
	{
		lock_guard<recursive_mutex> lock(m_rxMutex);
		if(!m_token)
			return false;
		m_haveParams = false;
	}

	// The official examples re-ask a few times: UDP requests get dropped, and the module does
	// not answer at all while its reliable layer is waiting for ACKs.
	const int maxRequests = 3;
	int requests = 0;
	uint64_t start = now_ms();
	uint64_t nextRequestMs = start;

	while((now_ms() - start) < timeoutMs)
	{
		uint64_t now = now_ms();

		bool transferActive;
		{
			lock_guard<recursive_mutex> lock(m_rxMutex);
			transferActive = m_inFrame;
		}

		if(!transferActive && (requests < maxRequests) && (now >= nextRequestMs))
		{
			{
				lock_guard<recursive_mutex> lock(m_rxMutex);
				m_haveParams = false;
			}
			SendWithToken(CMD_PARAM_LIST, nullptr, 0);
			requests++;
			nextRequestMs = now + 1000;
		}

		Poll();

		// Do not sleep while holding the lock: the acquisition thread polls the same socket and
		// must not be stalled by a waiting UI thread.
		{
			lock_guard<recursive_mutex> lock(m_rxMutex);
			if(m_haveParams)
			{
				m_haveParams = false;
				params = m_params;
				return true;
			}
		}

		this_thread::sleep_for(chrono::milliseconds(1));
	}

	LogWarning("DSTouchTransport: timed out waiting for parameter block\n");
	return false;
}

DSTouchTransport::DeviceParamResult DSTouchTransport::RequestDeviceParameters(
	Parameters& params, uint16_t& status, unsigned int timeoutMs)
{
	status = 0;
	{
		lock_guard<recursive_mutex> lock(m_rxMutex);
		if(!m_token)
			return DeviceParamResult::NoResponse;
		m_haveDeviceParamResponse = false;
		m_deviceParamStatus = 0;
	}

	// The protocol asks for a single query; the module itself waits up to 1 s for the instrument.
	SendWithToken(CMD_DEVICE_PARAM_QUERY, nullptr, 0);

	uint64_t start = now_ms();
	while((now_ms() - start) < timeoutMs)
	{
		Poll();

		{
			lock_guard<recursive_mutex> lock(m_rxMutex);
			if(m_haveDeviceParamResponse)
			{
				m_haveDeviceParamResponse = false;
				status = m_deviceParamStatus;
				if(status == 0)
				{
					params = m_deviceParams;
					return DeviceParamResult::Ok;
				}
				return DeviceParamResult::StatusError;
			}
		}

		this_thread::sleep_for(chrono::milliseconds(1));
	}

	return DeviceParamResult::NoResponse;
}

bool DSTouchTransport::HasFrame()
{
	lock_guard<recursive_mutex> lock(m_rxMutex);
	return !m_frames.empty();
}

bool DSTouchTransport::IsTransferActive()
{
	lock_guard<recursive_mutex> lock(m_rxMutex);
	return m_inFrame;
}

bool DSTouchTransport::ConsumeTransferError()
{
	lock_guard<recursive_mutex> lock(m_rxMutex);
	bool ret = m_transferError;
	m_transferError = false;
	return ret;
}

void DSTouchTransport::AbortTransfer()
{
	lock_guard<recursive_mutex> lock(m_rxMutex);
	m_partialFrame = Frame();
	m_frameSections.clear();
	m_inFrame = false;
	m_frameOutOfOrder = false;
	m_transferError = false;
}

void DSTouchTransport::Drain(unsigned int maxMs)
{
	uint64_t start = now_ms();
	int idleTicks = 0;

	while((now_ms() - start) < maxMs)
	{
		bool busy;
		{
			lock_guard<recursive_mutex> lock(m_rxMutex);
			busy = m_inFrame;
		}

		// ~200 ms without an in-flight frame means the transfer has finished (or never started)
		if(busy)
			idleTicks = 0;
		else if(++idleTicks > 100)
			break;

		Poll();
		this_thread::sleep_for(chrono::milliseconds(2));
	}
}

bool DSTouchTransport::TakeFrame(Frame& frame)
{
	lock_guard<recursive_mutex> lock(m_rxMutex);
	if(m_frames.empty())
		return false;
	frame = std::move(m_frames.front());
	m_frames.pop_front();
	return true;
}

bool DSTouchTransport::ValidateFrame(const Frame& frame)
{
	if(frame.head.selectDepth == 0)
		return false;

	// The transfer size must match the header exactly. A short frame means we lost a chunk and
	// the valid samples would be read from the wrong offset (the data is the tail of the blob),
	// so drop it rather than render garbage.
	if(frame.head.bytesNum == 0)
		return false;
	if(frame.data.size() != frame.head.bytesNum)
	{
		LogWarning("DSTouchTransport: frame size mismatch (%zu received, %llu expected), dropping\n",
			frame.data.size(), (unsigned long long)frame.head.bytesNum);
		return false;
	}

	if(frame.head.enabledChannels == 0)
		return false;
	return true;
}

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Transmit helpers

void DSTouchTransport::SendWithToken(uint16_t cmd, const uint8_t* payload, size_t len)
{
	uint8_t packet[256];
	if(len > (sizeof(packet) - 6))
		len = sizeof(packet) - 6;

	wr16(packet, cmd);
	wr32(packet + 2, m_token);
	if(len)
		memcpy(packet + 6, payload, len);

	LogDebug("DSTouchTransport: tx cmd=%u token=0x%08X len=%zu\n", cmd, m_token, len);

	m_socket.SendLooped(packet, (int)(6 + len));
}

void DSTouchTransport::SendAck(uint32_t batch, uint32_t mask)
{
	// cmd(2) + token(4) + reserved(2) + batch(4) + bitmap(4)
	uint8_t packet[16];
	wr16(packet, CMD_ACK);
	wr32(packet + 2, m_token);
	wr16(packet + 6, 0);
	wr32(packet + 8, batch);
	wr32(packet + 12, mask);
	m_socket.SendLooped(packet, (int)sizeof(packet));
}

void DSTouchTransport::FlushAcks()
{
	if(m_ackPending.empty())
		return;

	uint64_t now = now_ms();
	for(auto it = m_ackPending.begin(); it != m_ackPending.end(); )
	{
		uint32_t batch = *it;
		auto state = m_rxBatches.find(batch);
		if(state == m_rxBatches.end())
		{
			it = m_ackPending.erase(it);
			continue;
		}

		// Never repeat the same bitmap back to back. A retransmitted section is usually a copy we
		// already acknowledged; answering every copy produces a burst of stale ACKs, and the
		// module logs each one after it has advanced the batch. Retrying after ACK_REPEAT_MS still
		// recovers a genuinely lost ACK from the module's own retransmission.
		if(state->second.acked && (state->second.lastAckMask == state->second.mask) &&
			((now - state->second.lastAckMs) < ACK_REPEAT_MS))
		{
			it = m_ackPending.erase(it);
			continue;
		}

		SendAck(batch, state->second.mask);
		state->second.lastAckMask = state->second.mask;
		state->second.lastAckMs = now;
		state->second.acked = true;
		m_lastAckMs = now;
		it = m_ackPending.erase(it);
	}
}

/**
	@brief Handles one reliable fragment: drop stale/duplicate sections, ACK it, dispatch its payload

	The module advances a batch as soon as one ACK covers its remaining sections. Anything sent
	for that batch afterwards is logged by the module as "the ack packet is delayed", so
	retransmissions are acknowledged in a coalesced way instead of one packet at a time.
 */
void DSTouchTransport::OnFragment(
	uint32_t batch, uint16_t section, uint16_t userCmd, const uint8_t* payload, size_t len)
{
	if(section > 31)
		return;

	// Drop anything the module has already moved past: there is no useful ACK for it and its
	// data does not belong to the frame being assembled.
	if(m_haveBatch)
	{
		int32_t delta = (int32_t)(batch - m_newestBatch);
		if(delta < 0)
			return;
		if(delta > 0)
		{
			m_newestBatch = batch;
			m_ackPending.clear();

			// Keep the bookkeeping bounded: only the last few batches can still matter
			if(m_rxBatches.size() > 16)
			{
				for(auto it = m_rxBatches.begin(); it != m_rxBatches.end(); )
				{
					if((int32_t)(it->first - m_newestBatch) < -8)
						it = m_rxBatches.erase(it);
					else
						++it;
				}
			}
		}
	}
	else
	{
		m_newestBatch = batch;
		m_haveBatch = true;
	}

	auto& state = m_rxBatches[batch];
	uint32_t bit = 1u << section;
	bool duplicate = (state.mask & bit) != 0;
	if(!duplicate)
		state.mask |= bit;

	// Always queue the batch: when the module retransmits sections because our completion ACK was
	// lost, this is what acknowledges them again (coalesced, once the receive path is quiet).
	m_ackPending.insert(batch);

	if(!duplicate)
	{
		// A complete window or a parameter/terminal event is acknowledged right away; incomplete
		// windows wait for the receive path to go quiet so the module is not woken mid-window.
		if((state.mask == ACK_WINDOW_MASK) ||
			(userCmd == CMD_PARAM_LIST) ||
			(userCmd == CMD_DEVICE_PARAM_QUERY) ||
			(userCmd == CMD_WAVE_END) ||
			(userCmd == CMD_ERROR) ||
			(userCmd == CMD_WAVE_CANCEL) ||
			(userCmd == CMD_EXIT_CTRL_MODE))
		{
			FlushAcks();
		}
	}

	if(duplicate)
	{
		LogDebug("DSTouchTransport: duplicate section %u of batch %u\n", section, batch);
		return;
	}

	OnBusiness(batch, section, userCmd, payload, len);
}

void DSTouchTransport::ResetSessionState()
{
	lock_guard<recursive_mutex> lock(m_rxMutex);
	m_rxBatches.clear();
	m_ackPending.clear();
	m_newestBatch = 0;
	m_haveBatch = false;
	m_partialFrame = Frame();
	m_frameSections.clear();
	m_inFrame = false;
	m_frameBatch = 0;
	m_frameSection = 0;
	m_frameOutOfOrder = false;
	m_transferError = false;
	m_exitRequested = false;
	m_haveDeviceParamResponse = false;
	m_deviceParamStatus = 0;
	m_deviceParams = Parameters();
}

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Receive path

void DSTouchTransport::Poll()
{
	lock_guard<recursive_mutex> lock(m_rxMutex);

	if(!m_socket.IsValid())
		return;

	// Drain everything currently queued (bounded so we can't spin forever on a flood)
	uint8_t buf[2048];
	for(int i = 0; i < 512; i++)
	{
		fd_set rfds;
		FD_ZERO(&rfds);
		FD_SET(m_socket, &rfds);
		struct timeval tv;
		tv.tv_sec = 0;
		tv.tv_usec = 0;
#ifdef _WIN32
		int ready = select(0, &rfds, nullptr, nullptr, &tv);
#else
		int ready = select((int)(ZSOCKET)m_socket + 1, &rfds, nullptr, nullptr, &tv);
#endif
		if(ready <= 0)
			break;

		int n = recv(m_socket, (char*)buf, sizeof(buf), 0);
		if(n <= 0)
			break;
		OnPacket(buf, (size_t)n);
	}

	uint64_t now = now_ms();

	// Heartbeat
	if(m_token && ((now - m_lastHeartbeatMs) >= HEARTBEAT_INTERVAL_MS))
	{
		SendWithToken(CMD_HEARTBEAT, nullptr, 0);
		m_lastHeartbeatMs = now;
	}

	// Deferred ACKs: only once the receive path has been quiet for a while. This keeps the module
	// from being woken in the middle of a window it is still sending (which makes its reliable
	// layer retransmit the tail), while still answering lost or partially received windows.
	if(!m_ackPending.empty() && ((now - m_lastRxMs) >= ACK_IDLE_MS))
		FlushAcks();
}

bool DSTouchTransport::WaitForTransferIdle(unsigned int timeoutMs, unsigned int quietMs)
{
	uint64_t start = now_ms();
	uint64_t lastActivity = start;

	while((now_ms() - start) < timeoutMs)
	{
		// Keep the receive path serviced: retransmissions and the last ACK batch may still be
		// arriving while the module waits for the transfer to be acknowledged.
		Poll();

		bool busy = false;
		uint64_t now = now_ms();
		{
			lock_guard<recursive_mutex> lock(m_rxMutex);
			busy = m_inFrame || !m_ackPending.empty();
			if(m_lastAckMs > lastActivity)
				lastActivity = m_lastAckMs;
			if(m_lastRxMs > lastActivity)
				lastActivity = m_lastRxMs;
		}

		if(!busy && ((now - lastActivity) >= quietMs))
			return true;

		this_thread::sleep_for(chrono::milliseconds(5));
	}

	return false;
}

void DSTouchTransport::OnPacket(const uint8_t* data, size_t len)
{
	if(len < 2)
		return;

	uint16_t cmd = rd16(data);

	if(cmd == CMD_HEARTBEAT_ANSWER)
	{
		m_heartbeatReplies++;
		m_lastRxMs = now_ms();
		return;
	}

	if(cmd == CMD_LOGIN)
	{
		if(len >= 16)
		{
			m_loginError = (int)rd32(data + 4);
			uint32_t token = rd32(data + 8);
			if(m_loginError == 0)
				m_token = token;
			m_loginDone = true;
			m_lastRxMs = now_ms();
		}
		return;
	}

	if(cmd == CMD_INDEX_PACKET)
	{
		// Reliable fragment: cmd(2) + section(2) + batch(4) + user_cmd(2) + payload
		if((len < 10) || (len > 1472))
		{
			LogWarning("DSTouchTransport: bad fragment length %zu\n", len);
			return;
		}
		uint16_t section = rd16(data + 2);
		uint32_t batch = rd32(data + 4);
		uint16_t userCmd = rd16(data + 8);
		if(section > 31)
			return;

		m_lastRxMs = now_ms();

		OnFragment(batch, section, userCmd, data + 10, len - 10);
		return;
	}

	// Unknown/uninteresting command
	LogTrace("DSTouchTransport: ignoring cmd %u (%zu bytes)\n", cmd, len);
}

void DSTouchTransport::OnBusiness(
	uint32_t batch, uint16_t section, uint16_t userCmd, const uint8_t* payload, size_t len)
{
	switch(userCmd)
	{
		case CMD_PARAM_LIST:
			if((len == 152) && (rd16(payload) == CMD_PARAM_LIST))
			{
				ParseParameters(payload, len, m_params);
				m_haveParams = true;
			}
			else
				LogWarning("DSTouchTransport: invalid parameter block (%zu bytes)\n", len);
			break;

		case CMD_DEVICE_PARAM_QUERY:
			if((len == 152) && (rd16(payload) == CMD_DEVICE_PARAM_QUERY))
			{
				uint16_t status = rd16(payload + 2);
				if(status == 0)
					ParseParameters(payload, len, m_deviceParams);
				m_deviceParamStatus = status;
				m_haveDeviceParamResponse = true;
			}
			else
				LogWarning("DSTouchTransport: invalid device parameter query response (%zu bytes)\n", len);
			break;

		case CMD_WAVE_HEAD:
			{
				if((len < 40) || (rd16(payload) != CMD_WAVE_HEAD))
				{
					LogWarning("DSTouchTransport: invalid waveform header (%zu bytes)\n", len);
					break;
				}

				// A new frame starts here. Batches are monotonic, so the per batch masks can stay
				// as they are; they keep deduplicating sections of this frame that span batches.
				m_partialFrame = Frame();
				m_partialFrame.head.isCross            = rd16(payload + 2);
				m_partialFrame.head.enabledChannels    = rd16(payload + 4);
				m_partialFrame.head.sampleRateDivider  = rd32(payload + 8);
				m_partialFrame.head.bytesNum           = rd64(payload + 16);
				m_partialFrame.head.selectDepth        = rd64(payload + 24);
				m_partialFrame.head.maxSampleRate      = rd64(payload + 32);
				m_inFrame = true;

				// Data sections are reassembled by (batch, section) at WAVE_END: a lost section is
				// retransmitted after the ones behind it, so arrival order is not the byte order.
				m_frameSections.clear();
				if((m_partialFrame.head.bytesNum > 0) &&
					(m_partialFrame.head.bytesNum < (64u * 1024u * 1024u)))
				{
					m_frameSections.reserve((size_t)(m_partialFrame.head.bytesNum / 1462 + 16));
				}

				m_frameBatch = batch;
				m_frameSection = section;
				m_frameOutOfOrder = false;

				LogDebug("DSTouchTransport: frame start, %llu bytes, depth %llu, %u channels\n",
					(unsigned long long)m_partialFrame.head.bytesNum,
					(unsigned long long)m_partialFrame.head.selectDepth,
					m_partialFrame.head.enabledChannels);
			}
			break;

		case CMD_WAVE_DATA_SECTION:
			if(!m_inFrame)
			{
				LogWarning("DSTouchTransport: waveform data without a header, dropping\n");
				break;
			}
			{
				// Track arrival order only for diagnostics; the assembly sorts at WAVE_END.
				int32_t batchDelta = (int32_t)(batch - m_frameBatch);
				if((batchDelta < 0) || ((batchDelta == 0) && (section <= m_frameSection)))
					m_frameOutOfOrder = true;
				m_frameBatch = batch;
				m_frameSection = section;

				FrameSection s;
				s.batch = batch;
				s.section = section;
				s.data.assign(payload, payload + len);
				m_frameSections.push_back(std::move(s));
			}
			break;

		case CMD_WAVE_END:
			if(m_inFrame)
			{
				// Put the sections back into wire order before handing the frame over
				stable_sort(m_frameSections.begin(), m_frameSections.end(),
					[](const FrameSection& a, const FrameSection& b)
					{
						if(a.batch != b.batch)
							return a.batch < b.batch;
						return a.section < b.section;
					});

				size_t total = 0;
				for(auto& s : m_frameSections)
					total += s.data.size();
				m_partialFrame.data.clear();
				m_partialFrame.data.reserve(total);
				for(auto& s : m_frameSections)
					m_partialFrame.data.insert(m_partialFrame.data.end(), s.data.begin(), s.data.end());

				if(m_frameOutOfOrder)
				{
					LogDebug("DSTouchTransport: frame had out of order sections, reassembled by index\n");
				}

				// Keep a small backlog so the UI thread never starves, but don't grow without bound
				while(m_frames.size() >= 2)
					m_frames.pop_front();
				m_frames.push_back(std::move(m_partialFrame));
				m_partialFrame = Frame();
				m_frameSections.clear();
				m_inFrame = false;
				LogDebug("DSTouchTransport: frame complete (%zu bytes)\n",
					m_frames.back().data.size());
			}
			break;

		case CMD_ERROR:
			LogWarning("DSTouchTransport: instrument reported a waveform transfer error\n");
			m_partialFrame = Frame();
			m_frameSections.clear();
			m_inFrame = false;
			m_transferError = true;
			break;

		case CMD_WAVE_CANCEL:
			LogDebug("DSTouchTransport: waveform transfer cancelled\n");
			m_partialFrame = Frame();
			m_frameSections.clear();
			m_inFrame = false;
			m_transferError = true;
			break;

		case CMD_EXIT_CTRL_MODE:
			LogDebug("DSTouchTransport: instrument requested exit from sync mode\n");
			if(!m_exitRequested)
				m_exitRequested = true;
			break;

		default:
			LogTrace("DSTouchTransport: unhandled user_cmd %u (%zu bytes)\n", userCmd, len);
			break;
	}
}

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Parameter parsing

void DSTouchTransport::ParseParameters(const uint8_t* p, size_t len, Parameters& out)
{
	if(len < 152)
		return;

	out.timeBasePs          = rd64(p + 8);
	out.depth               = rd64(p + 16);
	out.interpolation       = rd16(p + 24);
	out.collectMode         = rd16(p + 26);
	out.sampleRateDivider   = rd32(p + 28);
	out.maxSampleRate       = rd64(p + 32);

	for(int i = 0; i < 2; i++)
	{
		const uint8_t* c = p + 40 + i * 40;
		auto& ch = out.channels[i];
		ch.enabled          = rd16(c + 0);
		ch.invert           = rd16(c + 2);
		ch.coupling         = rd16(c + 4);
		ch.bandwidth        = rd16(c + 6);
		ch.offsetCode       = rd16(c + 8);
		ch.triggerLevelCode = rd16(c + 10);
		ch.vdivUv           = rd64(c + 16);
		ch.unit             = rd16(c + 24);
		ch.ratio1000        = rd64(c + 32);
	}

	out.trigMode        = rd16(p + 120);
	out.trigType        = rd16(p + 122);
	out.trigChannel     = rd16(p + 124);
	out.trigMargin      = rd64(p + 128);
	out.trigPosition    = rd64(p + 136);
	out.trigHoldoffPs   = rd64(p + 144);
}

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

uint64_t DSTouchTransport::now_ms()
{
	using namespace chrono;
	return (uint64_t)duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
}
