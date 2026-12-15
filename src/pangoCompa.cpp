// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <fstream>
#include <stdexcept>
#include "pangoCompa.hpp"
#include "rawParser.hpp"

namespace {
// Pango UG030004 v1.7, table 8-1 and sections 8.6, 11 and 12.
constexpr uint32_t pgc1kg_id = 0x00499899;
constexpr uint32_t pgc2kg_id = 0x00419899;
constexpr uint32_t pgc4kd_id = 0x0042a899;
constexpr uint32_t id_mask = 0x0fffffff;
constexpr uint16_t idcode = 0x283, jrst = 0x28a, cfgi = 0x28b, cfgo = 0x28c, jwakeup = 0x28d;
constexpr uint16_t rdsr = 0x159, wadr = 0x15a, erase_page_op = 0x15e;
constexpr uint16_t program_op = 0x160, read_op = 0x162, flash_wakeup = 0x167;
constexpr uint32_t flash_busy = 1U << 21, flash_locked = 1U << 20;
constexpr uint32_t flash_awake = 1U << 19, flash_asleep = 1U << 18;
constexpr uint32_t config_done = 1U << 8, init_complete = 1U << 6, configuration_errors = 0x0f;

uint32_t little_word(const uint8_t *data)
{
	return uint32_t(data[0]) | uint32_t(data[1]) << 8 |
	       uint32_t(data[2]) << 16 | uint32_t(data[3]) << 24;
}

uint32_t big_word(const uint8_t *data)
{
	return uint32_t(data[0]) << 24 | uint32_t(data[1]) << 16 |
	       uint32_t(data[2]) << 8 | uint32_t(data[3]);
}
}

PangoCompa::PangoCompa(Jtag *jtag, const std::string &filename, const std::string &type,
		       prog_type_t mode, bool verify, int8_t verbose):
	Device(jtag, filename, type, verify, verbose), device_id(jtag->get_target_device_id()),
	device_name(device_id == pgc1kg_id ? "PGC1KG" : device_id == pgc2kg_id ? "PGC2KG" : "PGC4KD"),
	pages_per_heap(device_id == pgc4kd_id ? 320 : 332),
	capacity(pages_per_heap * page_size * (device_id == pgc4kd_id ? 4 : 1)),
	programming_mode(mode)
{
	if (_jtag->get_chain_len() != 1 ||
	    (device_id != pgc1kg_id && device_id != pgc2kg_id && device_id != pgc4kd_id))
		throw std::runtime_error("Compa programming requires a single PGC1KG, PGC2KG or PGC4KD");
}

PangoCompa::~PangoCompa()
{
	try {
		reset_tap();
	} catch (...) {
		// The USB transport can already be unavailable after a failed scan.
	}
}

uint16_t PangoCompa::instruction(uint16_t opcode, bool capture)
{
	uint8_t tx[] = {uint8_t(opcode), uint8_t(opcode >> 8)};
	uint8_t rx[2] = {};
	_jtag->shiftIR(tx, capture ? rx : nullptr, 10);
	return uint16_t(rx[0]) | uint16_t(rx[1]) << 8;
}

uint32_t PangoCompa::idCode()
{
	uint8_t data[4] = {};
	instruction(idcode);
	_jtag->shiftDR(nullptr, data, 32);
	return little_word(data);
}

uint32_t PangoCompa::status()
{
	uint8_t data[4] = {};
	instruction(rdsr);
	_jtag->shiftDR(nullptr, data, 32);
	return little_word(data);
}

void PangoCompa::reset_tap()
{
	_jtag->go_test_logic_reset();
	_jtag->flush();
}

void PangoCompa::reset()
{
	instruction(jrst);
	_jtag->toggleClk(1);
	reset_tap();
}

void PangoCompa::wait_us(unsigned usec)
{
	const uint64_t clocks = (uint64_t(_jtag->getClkFreq()) * usec + 999999) / 1000000;
	_jtag->toggleClk(static_cast<int>(clocks));
}

bool PangoCompa::detect_flash()
{
	std::cout << device_name << " embedded Flash: " << capacity << " bytes, "
		  << page_size << "-byte erase pages" << std::endl;
	return true;
}

void PangoCompa::require_flash_ready()
{
	const uint32_t state = status();
	if ((state & (flash_busy | flash_locked | flash_awake | flash_asleep)) != flash_awake)
		throw std::runtime_error(std::string(device_name) + " embedded Flash is busy, locked, or asleep");
}

void PangoCompa::prepare_flash()
{
	const uint32_t state = status();
	if (state & (flash_busy | flash_locked))
		throw std::runtime_error(std::string(device_name) + " embedded Flash is busy or locked");
	// Allow initialization to settle, then send the documented wake-up clocks.
	wait_us(100);
	instruction(flash_wakeup);
	wait_us(400);
	require_flash_ready();
}

void PangoCompa::address_page(unsigned page)
{
	// UG030004 table 8-4: WADR holds Ba[18:17], Ra[16:8], Ca[5:0].
	// PGC2KG requires Ba=3. PGC1KG reserves it and has one heap.
	const unsigned heap = device_id == pgc2kg_id ? 3 : page / pages_per_heap;
	const unsigned row = page % pages_per_heap;
	const uint32_t address = (heap << 17) | (row << 8);
	const uint8_t data[] = {0, uint8_t(address >> 8), uint8_t(address >> 16)};
	instruction(wadr);
	_jtag->shiftDR(data, nullptr, 24);
}

PangoCompa::Page PangoCompa::read_page(unsigned page)
{
	address_page(page);
	instruction(read_op);
	wait_us(1);
	Page data{};
	_jtag->shiftDR(nullptr, data.data(), page_size * 8);
	std::transform(data.begin(), data.end(), data.begin(), ConfigBitstreamParser::reverseByte);
	require_flash_ready();
	return data;
}

void PangoCompa::erase_page(unsigned page)
{
	address_page(page);
	instruction(erase_page_op);
	wait_us(6600);
	reset_tap();
	const Page erased = read_page(page);
	if (!std::all_of(erased.begin(), erased.end(), [](uint8_t byte) { return byte == 0xff; }))
		throw std::runtime_error(std::string(device_name) + " erase check failed at page " + std::to_string(page));
}

void PangoCompa::write_page(unsigned page, const Page &data)
{
	Page wire{};
	std::transform(data.begin(), data.end(), wire.begin(), ConfigBitstreamParser::reverseByte);
	address_page(page);
	instruction(program_op);
	for (unsigned word = 0; word < page_size; word += 4) {
		_jtag->shiftDR(wire.data() + word, nullptr, 32);
		_jtag->toggleClk(1);
	}
	wait_us(9400);
	require_flash_ready();
	if (_verify && read_page(page) != data)
		throw std::runtime_error(std::string(device_name) + " program verification failed at page " + std::to_string(page));
}

void PangoCompa::configure_sram(const uint8_t *data, unsigned length)
{
	// UG030004 table 7-11 gives a big-endian payload, after the .sbit header
	// has been removed by the PDS raw binary export.
	unsigned prefix = 0;
	while (length - prefix >= 4 && big_word(data + prefix) == 0xffffffffU)
		prefix += 4;
	if (length % 4 || prefix == 0 || length - prefix < 28 ||
	    big_word(data + prefix) != 0x01332d94U ||
	    big_word(data + prefix + 20) != 0xa8400001U ||
	    (big_word(data + prefix + 24) & id_mask) != device_id)
		throw std::runtime_error(std::string("Expected a ") + device_name + " raw PDS binary with the documented sync and ID");

	reset();
	bool initialized = false;
	for (unsigned attempt = 0; attempt < 2000; ++attempt) {
		const auto capture = instruction(cfgi, true);
		if ((capture & 3) != 1)
			throw std::runtime_error(std::string(device_name) + " invalid IR capture");
		if (capture & (1U << 5)) {
			initialized = true;
			break;
		}
		wait_us(10);
	}
	if (!initialized)
		throw std::runtime_error(std::string(device_name) + " INIT_FLAG_N did not rise");

	std::vector<uint8_t> wire(length);
	std::transform(data, data + length, wire.begin(), ConfigBitstreamParser::reverseByte);
	_jtag->shiftDR(wire.data(), nullptr, length * 8);
	reset_tap();
	instruction(jwakeup);
	_jtag->toggleClk(30);
	instruction(cfgi);
	_jtag->toggleClk(125);
	// CFGO returns the STATUSR selected by the four-word configuration packet.
	std::array<uint8_t, 16> status_request = {
		0xff, 0xff, 0xff, 0xff, 0x01, 0x33, 0x2d, 0x94,
		0, 0, 0, 0, 0xb2, 0x40, 0, 1,
	};
	std::transform(status_request.begin(), status_request.end(),
		       status_request.begin(), ConfigBitstreamParser::reverseByte);
	_jtag->shiftDR(status_request.data(), nullptr, 128);
	instruction(cfgo);
	uint8_t reply[4] = {};
	_jtag->shiftDR(nullptr, reply, 32);
	std::transform(reply, reply + 4, reply, ConfigBitstreamParser::reverseByte);
	const uint32_t state = big_word(reply);
	if ((state & (config_done | init_complete | configuration_errors)) != (config_done | init_complete))
		throw std::runtime_error(std::string(device_name) + " configuration STATUSR reported incomplete configuration or an error");
	reset_tap();
	printSuccess(std::string(device_name) + " CRAM configuration complete");
}

void PangoCompa::program(unsigned offset, bool unprotect)
{
	if (unprotect)
		throw std::runtime_error(std::string(device_name) + " Flash protection changes are unsupported");
	if (_file_extension != "bin")
		throw std::runtime_error(std::string(device_name) + " requires raw binary input (.bin)");
	RawParser image(_filename, false);
	image.parse();
	const unsigned length = image.getLength() / 8;
	const uint8_t *data = image.getData();
	if (length == 0)
		throw std::runtime_error(std::string(device_name) + " empty input image");
	if (programming_mode == WR_SRAM) {
		if (offset != 0)
			throw std::runtime_error(std::string(device_name) + " SRAM configuration starts at offset zero");
		configure_sram(data, length);
		return;
	}
	if (offset >= capacity || length > capacity - offset)
		throw std::runtime_error(std::string(device_name) + " write range exceeds embedded Flash");
	prepare_flash();
	for (unsigned pos = 0; pos < length;) {
		const unsigned address = offset + pos;
		const unsigned page = address / page_size, in_page = address % page_size;
		const unsigned count = std::min(page_size - in_page, length - pos);
		Page contents{};
		if (count != page_size)
			contents = read_page(page);
		std::copy_n(data + pos, count, contents.begin() + in_page);
		erase_page(page);
		write_page(page, contents);
		pos += count;
	}
	reset_tap();
}

bool PangoCompa::dumpFlash(uint32_t offset, uint32_t length)
{
	if (offset >= capacity || length == 0 || length > capacity - offset) {
		printError(std::string(device_name) + " read range exceeds embedded Flash");
		return false;
	}
	try {
		prepare_flash();
		std::ofstream output(_filename, std::ios::binary);
		for (uint32_t pos = 0; pos < length;) {
			const unsigned address = offset + pos, in_page = address % page_size;
			const unsigned count = std::min(page_size - in_page, length - pos);
			const Page data = read_page(address / page_size);
			output.write(reinterpret_cast<const char *>(data.data() + in_page), count);
			pos += count;
		}
		output.close();
		if (!output)
			throw std::runtime_error(std::string("Could not write ") + device_name + " readback file");
		reset_tap();
		return true;
	} catch (const std::exception &e) {
		printError(e.what());
		return false;
	}
}

bool PangoCompa::protect_flash(uint32_t)
{
	printError(std::string(device_name) + " Flash protection changes are unsupported");
	return false;
}

bool PangoCompa::unprotect_flash()
{
	return protect_flash(0);
}

bool PangoCompa::bulk_erase_flash()
{
	printError(std::string(device_name) + " erase uses an explicit write range");
	return false;
}
