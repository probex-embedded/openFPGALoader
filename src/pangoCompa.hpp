// SPDX-License-Identifier: Apache-2.0

#ifndef SRC_PANGO_COMPA_HPP_
#define SRC_PANGO_COMPA_HPP_

#include <array>
#include "device.hpp"

class PangoCompa : public Device {
public:
	PangoCompa(Jtag *jtag, const std::string &filename, const std::string &type,
		   prog_type_t mode, bool verify, int8_t verbose);
	~PangoCompa() override;
	void program(unsigned offset, bool unprotect) override;
	bool detect_flash() override;
	bool dumpFlash(uint32_t offset, uint32_t length) override;
	bool protect_flash(uint32_t) override;
	bool unprotect_flash() override;
	bool bulk_erase_flash() override;
	uint32_t idCode() override;
	void reset() override;

private:
	static constexpr unsigned page_size = 256;
	using Page = std::array<uint8_t, page_size>;

	struct Profile {
		uint32_t id;
		const char *name;
		unsigned pages_per_heap;
		unsigned heaps;
		unsigned first_heap;
		unsigned heap_shift;
		unsigned program_setup_us;
		unsigned program_finish_us;
	};

	static const Profile &profile_for(uint32_t id);

	uint16_t instruction(uint16_t opcode, bool capture = false);
	uint32_t status();
	void wait_us(unsigned usec);
	void reset_tap();
	void prepare_flash();
	void require_flash_ready();
	void address_page(unsigned page);
	Page read_page(unsigned page);
	void erase_page(unsigned page);
	void write_page(unsigned page, const Page &data);
	void configure_sram(const uint8_t *data, unsigned length);

	const Profile &profile;
	const unsigned capacity;
	prog_type_t programming_mode;
};

#endif // SRC_PANGO_COMPA_HPP_
