// SPDX-License-Identifier: Apache-2.0
#include "probexUsb.hpp"

#include <algorithm>
#include <array>
#include <stdexcept>

namespace {
constexpr unsigned frame_header = 8;
constexpr uint8_t out_ep = 0x02;
constexpr uint8_t in_ep = 0x81;
constexpr int timeout_ms = 5000;
}

ProbeXUsb::ProbeXUsb(int8_t verbose, const cable_t &cable, const std::string &serial)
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
}

ProbeXUsb::~ProbeXUsb()
{
	libusb_release_interface(_dev_handle, 0);
}

void ProbeXUsb::send(uint8_t tunnel, const Bytes &payload)
{
	if (payload.empty() || payload.size() - 1 > max_payload || _tags.size() >= request_depth)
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

ProbeXUsb::Bytes ProbeXUsb::receive(uint8_t tunnel, uint8_t opcode)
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
	const unsigned size = probexLoad16(&_pending[4]);
	const uint8_t status = _pending[7];
	if (_tags.empty() || probexLoad16(&_pending[2]) != _tags.front() ||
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

ProbeXUsb::Bytes ProbeXUsb::command(uint8_t tunnel, const Bytes &payload, size_t reply_size)
{
	send(tunnel, payload);
	auto reply = receive(tunnel, payload[0]);
	if (reply.size() != reply_size || reply[1] != 0)
		throw std::runtime_error("ProbeX: tunnel " + std::to_string(tunnel) +
					 " opcode " + std::to_string(payload[0]) +
					 " failed with status " + std::to_string(reply[1]));
	return reply;
}
