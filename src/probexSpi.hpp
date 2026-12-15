// SPDX-License-Identifier: Apache-2.0
#ifndef SRC_PROBEXSPI_HPP_
#define SRC_PROBEXSPI_HPP_

#include "flashInterface.hpp"
#include "probexUsb.hpp"

class ProbeXSpi : public FlashInterface, private ProbeXUsb {
 public:
	enum class Use { Nor, Epcs64, Ice40, GateMate, EfinixTrion25, EfinixT120, EfinixTi60, Slg47910, LatticeTarget, Pgl22g, Logos2Serial, Ef3Serial };

	ProbeXSpi(uint32_t hz, int8_t verbose, const cable_t &cable, const std::string &serial,
		  Use use = Use::Nor);
	~ProbeXSpi() override;
	uint32_t epcs_probe_clock() const override { return _epcs_clock; }

	int spi_put(uint8_t cmd, const uint8_t *tx, uint8_t *rx, uint32_t len) override;
	int spi_put(const uint8_t *tx, uint8_t *rx, uint32_t len) override;
	int spi_wait(uint8_t cmd, uint8_t mask, uint8_t cond, uint32_t timeout, bool verbose = false) override;

	void configureIce40(const uint8_t *data, uint32_t length);
	void configureGateMate(const uint8_t *data, uint32_t length);
	void configureEfinix(const uint8_t *data, uint32_t length);
	void configureEf3Serial(const uint8_t *data, uint32_t length);
	void configureLogos2Serial(const uint8_t *data, uint32_t length);
	void configurePgl22g(const uint8_t *data, uint32_t length);
	void configureSlg47910(const uint8_t *data, uint32_t length);
	void configureLatticeTarget(uint32_t idcode, const uint8_t *data, uint32_t length);

 private:
	void transfer(const uint8_t *command_byte, const uint8_t *tx, uint8_t *rx, uint32_t len,
		      bool hold_selected = false);

	uint32_t _epcs_clock = 0;
	unsigned _max_tx = 0;
	unsigned _max_rx = 0;
	bool _open = false;
};

#endif  // SRC_PROBEXSPI_HPP_
