// SPDX-License-Identifier: Apache-2.0
/*
 * Copyright (C) 2021 Gwenhael Goavec-Merou <gwenhael.goavec-merou@trabucayre.com>
 */

#include <cstdlib>
#include <cstring>
#include <iostream>
#include <vector>

#include "display.hpp"
#include "flashInterface.hpp"
#include "spiFlash.hpp"

FlashInterface::FlashInterface():_spif_verbose(0), _spif_rd_burst(0),
	_spif_verify(false), _skip_load_bridge(false),
	_spi_rx_buf(256+4+4, 0), _spi_tx_buf(256+4+4, 0)
{}

FlashInterface::FlashInterface(const std::string &filename, int8_t verbose,
		uint32_t rd_burst, bool verify, bool skip_load_bridge,
		bool skip_reset):
	_spif_verbose(verbose), _spif_rd_burst(rd_burst),
	_spif_verify(verify), _skip_load_bridge(skip_load_bridge),
	_skip_reset(skip_reset), _spif_filename(filename),
	_spi_rx_buf(256+4+4, 0), _spi_tx_buf(256+4+4, 0)
{}

void FlashInterface::resize_spi_buffers(size_t size)
{
	if (_spi_rx_buf.size() < size) {
		_spi_rx_buf.resize(size);
		_spi_tx_buf.resize(size);
	}
}

/* spiFlash generic acces */
bool FlashInterface::detect_flash()
{
	bool ret = true;

	printInfo("Detect flash:");

	/* move device to spi access */
	if (!prepare_flash_access()) {
		printError("Fail");
		return false;
	}

	/* spi flash access */
	try {
		// instanciate call (display flash ID is automatic)
		SPIFlash flash(this, false, _spif_verbose);
		// display status register
		flash.display_status_reg();

		printSuccess("Done");
	} catch (std::exception &e) {
		printError("Fail");
		printError(e.what());
		ret = false;
	}

	/* reload bitstream */
	return post_flash_access() && ret;
}

bool FlashInterface::protect_flash(uint32_t len)
{
	bool ret = true;
	printInfo("protect_flash:");

	/* move device to spi access */
	if (!prepare_flash_access()) {
		printError("Fail");
		return false;
	}

	/* spi flash access */
	try {
		SPIFlash flash(this, false, _spif_verbose);

		/* configure flash protection */
		ret = (flash.enable_protection(len) == 0);
		if (!ret)
			printError("Fail");
		else
			printSuccess("Done");
	} catch (std::exception &e) {
		printError("Fail");
		printError(e.what());
		ret = false;
	}

	/* reload bitstream */
	return post_flash_access() && ret;
}

bool FlashInterface::unprotect_flash()
{
	bool ret = true;

	/* move device to spi access */
	if (!prepare_flash_access()) {
		printError("SPI Flash prepare access failed");
		return false;
	}

	/* spi flash access */
	try {
		SPIFlash flash(this, false, _spif_verbose);

		/* configure flash protection */
		printInfo("unprotect_flash:");
		ret = (flash.disable_protection() == 0);
		if (!ret)
			printError("Fail");
		else
			printSuccess("Done");
	} catch (std::exception &e) {
		printError("SPI Flash access failed: ", false);
		printError(e.what());
		ret = false;
	}

	/* reload bitstream */
	return post_flash_access() && ret;
}

bool FlashInterface::set_quad_bit(bool set_quad)
{
	bool ret = true;

	/* move device to spi access */
	if (!prepare_flash_access()) {
		printError("SPI Flash prepare access failed");
		return false;
	}

	/* spi flash access */
	try {
		SPIFlash flash(this, false, _spif_verbose);

		/* configure flash protection */
		printInfo("set_quad_bit:");
		ret = flash.set_quad_bit(set_quad);
		if (!ret)
			printError("Fail");
		else
			printSuccess("Done");
	} catch (std::exception &e) {
		printError("SPI Flash access failed: ", false);
		printError(e.what());
		ret = false;
	}

	/* reload bitstream */
	return post_flash_access() && ret;
}

bool FlashInterface::bulk_erase_flash()
{
	bool ret = true;
	printInfo("bulk_erase:");

	/* move device to spi access */
	if (!prepare_flash_access()) {
		printError("Fail");
		return false;
	}

	/* spi flash access */
	try {
		SPIFlash flash(this, false, _spif_verbose);

		/* bulk erase flash */
		ret = (flash.bulk_erase() == 0);
		if (!ret)
			printError("Fail");
		else
			printSuccess("Done");
	} catch (std::exception &e) {
		printError("Fail");
		printError(e.what());
		ret = false;
	}

	/* reload bitstream */
	return post_flash_access() && ret;
}

namespace {

uint32_t required_nor_value(const char *name, int base, uint32_t maximum)
{
	const char *value = std::getenv(name);
	if (!value)
		return 0;
	char *end = nullptr;
	const auto parsed = std::strtoull(value, &end, base);
	if (end == value || *end != '\0' || parsed == 0 || parsed > maximum)
		throw std::runtime_error(std::string("Invalid board NOR value: ") + name);
	return static_cast<uint32_t>(parsed);
}

bool matches_board_nor(uint32_t detected)
{
	const char *value = std::getenv("OPENFPGALOADER_REQUIRED_NOR_JEDEC");
	if (!value)
		return true;
	bool match = false;
	for (;;) {
		if (std::strspn(value, "0123456789abcdefABCDEF") != 6 ||
				(value[6] && value[6] != ','))
			throw std::runtime_error("Invalid board NOR JEDEC list");
		const auto id = std::strtoul(value, nullptr, 16);
		if (!id)
			throw std::runtime_error("Invalid board NOR JEDEC list");
		match = match || id == detected;
		if (!value[6])
			return match;
		value += 7;
	}
}

void check_board_nor(SPIFlash &flash, uint32_t capacity)
{
	const auto required_capacity = required_nor_value("OPENFPGALOADER_REQUIRED_NOR_BYTES", 10, UINT32_MAX);
	if (!matches_board_nor(flash.jedec_id()))
		throw std::runtime_error("Detected NOR JEDEC ID does not match the board profile");
	if ((capacity && flash.capacity_bytes() != capacity) ||
			(required_capacity && flash.capacity_bytes() != required_capacity))
		throw std::runtime_error("Detected Flash capacity does not match the image");
}

} // namespace

bool FlashInterface::write(const std::vector<FlashDataSection>&sections,
		bool unprotect_flash, bool full_erase, bool preserve_neighbors)
{
	bool ret = true;
	if (!prepare_flash_access())
		return false;

	/* test SPI */
	try {
		SPIFlash flash(this, unprotect_flash, _spif_verbose);
		flash.read_status_reg();
		check_board_nor(flash, 0);
		if (preserve_neighbors) {
			restore_flash_access_frequency();
			const uint32_t capacity = flash.capacity_bytes();
			uint32_t end = 0;
			for (const auto &section : sections) {
				const uint32_t start = section.getStartAddr();
				if (start < end || start >= capacity || !section.getLength() ||
						section.getLength() > capacity - start) {
					throw std::runtime_error("SPI Flash image is unsorted, overlaps, or exceeds capacity");
				}
				end = start + section.getLength();
			}
			for (const auto &section : sections) {
				if (!flash.program_range(section.getStartAddr(), section.getRecord().data(),
						section.getLength(), _spif_verify, _spif_rd_burst)) {
					ret = false;
					break;
				}
			}
		} else {
			ret = flash.erase_and_prog(sections, full_erase);
			if (_spif_verify && ret)
				printInfo("Verify not supported in this mode");
		}
	} catch (std::exception &e) {
		printError(e.what());
		ret = false;
	}

	bool ret2 = post_flash_access();
	return ret && ret2;
}

bool FlashInterface::write(uint32_t offset, const uint8_t *data, uint32_t len,
		bool unprotect_flash, bool preserve_neighbors, uint32_t required_capacity)
{
	bool ret = true;
	if (!prepare_flash_access())
		return false;

	/* test SPI */
	try {
		SPIFlash flash(this, unprotect_flash, _spif_verbose);
		restore_flash_access_frequency();
		flash.read_status_reg();
		check_board_nor(flash, required_capacity);
		const auto write_end = required_nor_value("OPENFPGALOADER_NOR_WRITE_END", 10, UINT32_MAX);
		if (write_end && (!preserve_neighbors || write_end > flash.capacity_bytes() ||
				write_end % flash.erase_granularity() || uint64_t(offset) + len > write_end))
			throw std::runtime_error("Image or NOR erase geometry exceeds the board's writable region");
		if (preserve_neighbors) {
			ret = flash.program_range(offset, data, len, _spif_verify, _spif_rd_burst);
		} else {
			ret = flash.erase_and_prog(offset, data, len) == 0;
			if (_spif_verify && ret)
				ret = flash.verify(offset, data, len, _spif_rd_burst);
		}
	} catch (std::exception &e) {
		printError(e.what());
		ret = false;
	}

	bool ret2 = post_flash_access();
	return ret && ret2;
}

bool FlashInterface::read(uint8_t *data, uint32_t base_addr, uint32_t len)
{
	bool ret = true;
	/* enable SPI flash access */
	if (!prepare_flash_access())
		return false;

	try {
		SPIFlash flash(this, false, _spif_verbose);
		ret = flash.read(base_addr, data, len);
	} catch (std::exception &e) {
		printError(e.what());
		ret = false;
	}

	/* reload bitstream */
	return post_flash_access() && ret == 0;
}

bool FlashInterface::dump(uint32_t base_addr, uint32_t len)
{
	bool ret = true;
	/* enable SPI flash access */
	if (!prepare_flash_access())
		return false;

	try {
		SPIFlash flash(this, false, _spif_verbose);
		ret = flash.dump(_spif_filename, base_addr, len, _spif_rd_burst);
	} catch (std::exception &e) {
		printError(e.what());
		ret = false;
	}

	/* reload bitstream */
	return post_flash_access() && ret;
}

/* The spi_put method with 3 parameters is more or less never
 * used: so a simple approach for compat is to provides a generic
 * implementation as a glue with spi_put with 4 params
 */
int FlashInterface::spi_put(const uint8_t *tx, uint8_t *rx, uint32_t len)
{
	if (len == 0)  // Nothing to do
		return 0;
	if (!tx)  // Really nothing
		return -1;
	if (rx)  // the first value is ignored
		rx[0] = 0;
	return spi_put(tx[0], tx + 1, rx ? rx + 1 : NULL, len - 1);
}
