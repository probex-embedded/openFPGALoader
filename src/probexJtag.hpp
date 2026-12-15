// SPDX-License-Identifier: Apache-2.0
#ifndef SRC_PROBEXJTAG_HPP_
#define SRC_PROBEXJTAG_HPP_

#include "jtagInterface.hpp"
#include <deque>
#include "libusb_ll.hpp"

class ProbeXJtag : public JtagInterface, private libusb_ll {
 public:
	ProbeXJtag(uint32_t hz, int8_t verbose, const cable_t &cable, const std::string &serial);
	~ProbeXJtag() override;

	int setClkFreq(uint32_t hz) override;
	int writeTMS(const uint8_t *tms, uint32_t len, bool flush_buffer, uint8_t tdi) override;
	int writeTDI(const uint8_t *tdi, uint8_t *tdo, uint32_t len, bool end) override;
	bool writeTMSTDI(const uint8_t *tms, const uint8_t *tdi, uint8_t *tdo, uint32_t len) override;
	int toggleClk(uint8_t tms, uint8_t tdi, uint32_t len) override;
	int get_buffer_size() override { return 2 * _chunk_bits / 8; }
	uint32_t preferred_xfer_bits(uint32_t) override { return 2 * _chunk_bits; }
	bool isFull() override { return false; }
	int flush() override { return 0; }

 private:
	using Bytes = std::vector<uint8_t>;

	void send(uint8_t tunnel, const Bytes &payload);
	Bytes receive(uint8_t tunnel, uint8_t opcode);
	Bytes command(uint8_t tunnel, const Bytes &payload, size_t reply_size);
	void shift(const uint8_t *tms, const uint8_t *tdi, uint8_t *tdo, uint32_t len,
		   bool tms_level, bool tdi_level, bool end);

	Bytes _pending;
	std::deque<uint16_t> _tags;
	uint16_t _tag = 0;
	std::vector<uint32_t> _rates;
	unsigned _packet_size = 0;
	uint32_t _chunk_bits = 0;
	bool _scanned = false;
	bool _healthy = true;
};

#endif  // SRC_PROBEXJTAG_HPP_
