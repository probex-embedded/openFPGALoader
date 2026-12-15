// SPDX-License-Identifier: Apache-2.0
#include "probexJtag.hpp"

#include <algorithm>
#include <cstring>
#include <stdexcept>

namespace {
constexpr uint8_t control = 0;
constexpr uint8_t raw_jtag = 2;

unsigned load16(const uint8_t *bytes)
{
	return unsigned(bytes[0]) | (unsigned(bytes[1]) << 8);
}

uint32_t load32(const uint8_t *bytes)
{
	return load16(bytes) | (uint32_t(load16(bytes + 2)) << 16);
}
constexpr uint8_t spread[] = {
	0x00, 0x01, 0x04, 0x05, 0x10, 0x11, 0x14, 0x15,
	0x40, 0x41, 0x44, 0x45, 0x50, 0x51, 0x54, 0x55,
};
}

ProbeXJtag::ProbeXJtag(uint32_t hz, int8_t verbose, const cable_t &cable, const std::string &serial)
	: ProbeXUsb(verbose, cable, serial)
{
	const auto hello = command(control, {1, 2, 2, 0, 0xf4, 0x1f}, 15);
	if (hello[2] != 2)
		throw std::runtime_error("ProbeX: USB protocol V2 required");
	const auto info = command(raw_jtag, {1}, 42);
	const unsigned limit = std::min(max_payload, load16(&hello[5]));
	if (limit < 8 || !(load32(&info[6]) & 1))
		throw std::runtime_error("ProbeX: packed Raw JTAG unavailable");
	_chunk_bits = std::min(load16(&info[4]), 4 * (limit - 4)) & ~7U;
	if (!_chunk_bits)
		throw std::runtime_error("ProbeX: invalid Raw JTAG scan limit");

	const auto available = [&info](unsigned bit) {
		return info[10 + bit / 8] & (1U << (bit % 8));
	};
	constexpr unsigned sub_mhz_khz[] = {100, 125, 200, 250, 300, 400, 500, 600, 700, 750, 800, 900};
	for (unsigned i = 0; i < 12; ++i)
		if (available(101 + i))
			_rates.push_back(sub_mhz_khz[i] * 1000);
	if (_rates.empty() && available(0))
		_rates.push_back(100000);
	for (unsigned mhz = 1; mhz <= 100; ++mhz)
		if (available(mhz))
			_rates.push_back(mhz * 1000000);
	if (_rates.empty())
		throw std::runtime_error("ProbeX: no four-wire JTAG clocks advertised");

	_clkHZ = 0;
	setClkFreq(hz);
}

ProbeXJtag::~ProbeXJtag()
{
	if (healthy()) {
		try {
			command(control, {0x23}, 2);
		} catch (...) {
			// An unplugged or stalled probe can no longer receive release.
		}
	}
}

int ProbeXJtag::setClkFreq(uint32_t hz)
{
	auto it = std::upper_bound(_rates.begin(), _rates.end(), hz ? hz : 1000000);
	if (it == _rates.begin())
		throw std::runtime_error("ProbeX: requested JTAG rate below the supported minimum");
	const uint32_t rate = *--it;
	// Firmware CONFIGURE resets the physical TAP.
	if (_scanned && rate < _clkHZ)
		throw std::runtime_error("ProbeX: reconnect with a lower --freq to avoid resetting the live TAP");
	if (_scanned || rate == _clkHZ)
		return _clkHZ;
	const auto reply = command(control, {0x21, 1, 0, 0, 0, uint8_t(rate), uint8_t(rate >> 8),
					     uint8_t(rate >> 16), uint8_t(rate >> 24)}, 14);
	if (reply[2] != 1 || load32(&reply[10]) != rate)
		throw std::runtime_error("ProbeX: unexpected JTAG clock response");
	return _clkHZ = rate;
}

void ProbeXJtag::shift(const uint8_t *tms, const uint8_t *tdi, uint8_t *tdo, uint32_t len,
		       bool tms_level, bool tdi_level, bool end)
{
	if (!len)
		return;
	_scanned = true;
	uint32_t sent = 0;
	uint32_t received = 0;
	const auto enqueue = [&]() {
		const unsigned bits = std::min(_chunk_bits, len - sent);
		Bytes request(4 + (bits + 3) / 4);
		request[0] = 2;
		request[2] = uint8_t(bits);
		request[3] = uint8_t(bits >> 8);
		for (unsigned i = 0; i < (bits + 3) / 4; ++i) {
			const unsigned byte = sent / 8 + i / 2;
			const unsigned offset = (i & 1) * 4;
			const unsigned ms = tms ? (tms[byte] >> offset) & 15 : (tms_level ? 15 : 0);
			const unsigned di = tdi ? (tdi[byte] >> offset) & 15 : (tdi_level ? 15 : 0);
			request[4 + i] = (spread[ms] << 1) | spread[di];
		}
		if (end && bits == len - sent)
			request.back() |= 2U << (2 * ((bits - 1) & 3));
		send(raw_jtag, request);
		sent += bits;
	};

	enqueue();
	if (sent < len)
		enqueue();
	bool scan_failed = false;
	while (received < sent) {
		const unsigned bits = std::min(_chunk_bits, len - received);
		const unsigned bytes = (bits + 7) / 8;
		const auto reply = receive(raw_jtag, 2);
		if (reply[1] != 0 || reply.size() != 4 + bytes || load16(&reply[2]) != bits)
			scan_failed = true;
		else if (tdo)
			std::memcpy(tdo + received / 8, reply.data() + 4, bytes);
		received += bits;
		if (!scan_failed && sent < len)
			enqueue();
	}
	if (scan_failed)
		throw std::runtime_error("ProbeX: Raw JTAG scan failed");
	if (tdo && len % 8)
		tdo[len / 8] &= (1U << (len % 8)) - 1;
}

int ProbeXJtag::writeTMS(const uint8_t *tms, uint32_t len, bool, uint8_t tdi)
{
	shift(tms, nullptr, nullptr, len, false, tdi, false);
	return len;
}

int ProbeXJtag::writeTDI(const uint8_t *tdi, uint8_t *tdo, uint32_t len, bool end)
{
	shift(nullptr, tdi, tdo, len, false, false, end);
	return len;
}

bool ProbeXJtag::writeTMSTDI(const uint8_t *tms, const uint8_t *tdi, uint8_t *tdo, uint32_t len)
{
	shift(tms, tdi, tdo, len, false, false, false);
	return true;
}

int ProbeXJtag::toggleClk(uint8_t tms, uint8_t tdi, uint32_t len)
{
	shift(nullptr, nullptr, nullptr, len, tms, tdi, false);
	return len;
}
