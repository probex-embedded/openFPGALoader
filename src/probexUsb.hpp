// SPDX-License-Identifier: Apache-2.0
#ifndef SRC_PROBEXUSB_HPP_
#define SRC_PROBEXUSB_HPP_

#include <deque>

#include "libusb_ll.hpp"

inline unsigned probexLoad16(const uint8_t *bytes)
{
	return unsigned(bytes[0]) | (unsigned(bytes[1]) << 8);
}

inline uint32_t probexLoad32(const uint8_t *bytes)
{
	return probexLoad16(bytes) | (uint32_t(probexLoad16(bytes + 2)) << 16);
}

class ProbeXUsb : private libusb_ll {
 protected:
	using Bytes = std::vector<uint8_t>;
	static constexpr unsigned max_payload = 8180;
	static constexpr size_t request_depth = 2;

	ProbeXUsb(int8_t verbose, const cable_t &cable, const std::string &serial);
	~ProbeXUsb();

	void send(uint8_t tunnel, const Bytes &payload);
	Bytes receive(uint8_t tunnel, uint8_t opcode);
	Bytes command(uint8_t tunnel, const Bytes &payload, size_t reply_size);
	bool healthy() const { return _healthy; }

 private:
	Bytes _pending;
	std::deque<uint16_t> _tags;
	uint16_t _tag = 0;
	unsigned _packet_size = 0;
	bool _healthy = true;
};

#endif  // SRC_PROBEXUSB_HPP_
