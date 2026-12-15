// SPDX-License-Identifier: Apache-2.0
#ifndef SRC_PROBEXJTAG_HPP_
#define SRC_PROBEXJTAG_HPP_

#include "jtagInterface.hpp"
#include "probexUsb.hpp"

class ProbeXJtag : public JtagInterface, private ProbeXUsb {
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
	void shift(const uint8_t *tms, const uint8_t *tdi, uint8_t *tdo, uint32_t len,
		   bool tms_level, bool tdi_level, bool end);

	std::vector<uint32_t> _rates;
	uint32_t _chunk_bits = 0;
	bool _scanned = false;
};

#endif  // SRC_PROBEXJTAG_HPP_
