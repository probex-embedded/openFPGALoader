// SPDX-License-Identifier: Apache-2.0
#include "probexJtag.hpp"

#include <algorithm>
#include <array>
#include <cstring>
#include <stdexcept>

namespace {
constexpr uint8_t control = 0;
constexpr uint8_t raw_jtag = 2;
constexpr unsigned max_payload = 8180;
constexpr unsigned frame_header = 8;
constexpr uint8_t out_ep = 0x02;
constexpr uint8_t in_ep = 0x81;
constexpr int timeout_ms = 5000;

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
	: libusb_ll(0, 0, verbose)
{
	if ((cable.bus_addr == 0) != (cable.device_addr == 0))
		throw std::runtime_error("ProbeX: specify both USB bus and device address");
	const int found = get_devices_list(cable.vid, cable.pid, cable.bus_addr, cable.device_addr, serial, false);
	if (found != 1)
		throw std::runtime_error(found > 1 ? "ProbeX: select a USB device" : "ProbeX: USB device not found");

	auto *device = usb_dev_list().front();
	if (libusb_open(device, &_dev_handle) != 0 || libusb_claim_interface(_dev_handle, 0) != 0)
		throw std::runtime_error("ProbeX: cannot open or claim USB interface 0");

	const int packet_size = libusb_get_max_packet_size(device, out_ep);
	if (packet_size <= 0)
		throw std::runtime_error("ProbeX: cannot read USB OUT packet size");
	_packet_size = packet_size;

	const auto hello = command(control, {1, 2, 2, 0, 0xf4, 0x1f}, 15);
	if (hello[2] != 2)
		throw std::runtime_error("ProbeX: USB protocol V2 required");
	const auto info = command(raw_jtag, {1, 1}, 42);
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
	if (_healthy) {
		try {
			command(control, {0x23}, 2);
		} catch (...) {
			// An unplugged or stalled probe can no longer receive release.
		}
	}
	libusb_release_interface(_dev_handle, 0);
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
	const auto reply = command(control, {0x21, 1, uint8_t(rate), uint8_t(rate >> 8),
					     uint8_t(rate >> 16), uint8_t(rate >> 24)}, 11);
	if (reply[2] != 1 || load32(&reply[7]) != rate)
		throw std::runtime_error("ProbeX: unexpected JTAG clock response");
	return _clkHZ = rate;
}

void ProbeXJtag::send(uint8_t tunnel, const Bytes &payload)
{
	if (payload.empty() || payload.size() - 1 > max_payload || _tags.size() >= 2)
		throw std::runtime_error("ProbeX: invalid request or full USB request queue");
	if (++_tag == 0)
		_tag = 1;
	const auto size = payload.size() - 1;
	Bytes packet{tunnel, 0, uint8_t(_tag), uint8_t(_tag >> 8),
		uint8_t(size), uint8_t(size >> 8), payload[0], 0};
	packet.insert(packet.end(), payload.begin() + 1, payload.end());
	int sent = 0;
	if (!_healthy || !bulk_write(out_ep, packet.data(), packet.size(), &sent, timeout_ms) ||
	    size_t(sent) != packet.size() ||
	    (packet.size() % _packet_size == 0 &&
	     (!bulk_write(out_ep, packet.data(), 0, &sent, timeout_ms) || sent != 0))) {
		_healthy = false;
		throw std::runtime_error("ProbeX: USB OUT failed");
	}
	_tags.push_back(_tag);
}

ProbeXJtag::Bytes ProbeXJtag::receive(uint8_t tunnel, uint8_t opcode)
{
	const auto read = [this]() {
		std::array<uint8_t, max_payload + frame_header> buffer;
		int count = 0;
		if (!bulk_read(in_ep, buffer.data(), buffer.size(), &count, timeout_ms) || count <= 0) {
			_healthy = false;
			throw std::runtime_error("ProbeX: USB IN failed");
		}
		_pending.insert(_pending.end(), buffer.begin(), buffer.begin() + count);
	};
	while (_pending.size() < frame_header)
		read();
	const unsigned size = load16(&_pending[4]);
	const uint8_t status = _pending[7];
	if (_tags.empty() || load16(&_pending[2]) != _tags.front() ||
	    _pending[0] != tunnel || _pending[6] != opcode || status > 0x0f ||
	    _pending[1] != (status ? 5 : 1) || size > max_payload) {
		_healthy = false;
		throw std::runtime_error("ProbeX: invalid V2 USB reply header");
	}
	while (_pending.size() < frame_header + size)
		read();
	Bytes reply{opcode, status};
	reply.insert(reply.end(), _pending.begin() + frame_header, _pending.begin() + frame_header + size);
	_pending.erase(_pending.begin(), _pending.begin() + frame_header + size);
	_tags.pop_front();
	return reply;
}

ProbeXJtag::Bytes ProbeXJtag::command(uint8_t tunnel, const Bytes &payload, size_t reply_size)
{
	send(tunnel, payload);
	auto reply = receive(tunnel, payload[0]);
	if (reply.size() != reply_size || reply[1] != 0)
		throw std::runtime_error("ProbeX: command " + std::to_string(payload[0]) +
					 " failed with status " + std::to_string(reply[1]));
	return reply;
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
