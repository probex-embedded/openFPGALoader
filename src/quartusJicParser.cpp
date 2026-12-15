// SPDX-License-Identifier: Apache-2.0
#include "quartusJicParser.hpp"

#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string_view>

#include "pofParser.hpp"

QuartusJicParser::QuartusJicParser(const std::string &filename, Model model) :
	ConfigBitstreamParser(filename, BIN_MODE), _model(model)
{}

int QuartusJicParser::parse()
{
	const auto *data = reinterpret_cast<const uint8_t *>(_raw_data.data());
	const size_t size = _raw_data.size();
	if (size < 20 || std::memcmp(data, "JIC", 4) || ARRAY2INT32((data + 4)) != 0)
		throw std::runtime_error("Invalid Quartus JIC header");

	// Quartus appends the complemented reflected CRC-16 (polynomial 0x1021).
	uint16_t crc = 0xffff;
	for (size_t i = 0; i < size - 2; ++i) {
		crc ^= data[i];
		for (unsigned bit = 0; bit < 8; ++bit)
			crc = (crc >> 1) ^ ((crc & 1) ? 0x8408 : 0);
	}
	if (uint16_t(~crc) != ARRAY2INT16((data + size - 2)))
		throw std::runtime_error("Invalid Quartus JIC checksum");

	std::string_view fpga, flash;
	std::string_view page;
	uint16_t page_tag = 0;
	bool has_checksum_record = false;
	const uint32_t records = ARRAY2INT32((data + 8));
	size_t pos = 12;
	for (uint32_t index = 0; index < records; ++index) {
		if (size - pos < 6)
			throw std::runtime_error("Truncated Quartus JIC record header");
		const uint16_t tag = ARRAY2INT16((data + pos));
		const uint32_t declared_length = ARRAY2INT32((data + pos + 2));
		pos += 6;
		// The AXE5000 0x42 Flash record omits its first four bytes from the length.
		const size_t extra = tag == 0x42 ? 4 : 0;
		if (extra > size - pos || declared_length > size - pos - extra)
			throw std::runtime_error("Truncated Quartus JIC record");
		const size_t length = declared_length + extra;
		const auto *record = data + pos;
		switch (tag) {
		case 0x02:
		case 0x1b: {
			auto &name = tag == 0x02 ? fpga : flash;
			if (!name.empty() || length < 2 || record[length - 1] != 0)
				throw std::runtime_error("Invalid Quartus JIC device record");
			name = std::string_view(reinterpret_cast<const char *>(record), length - 1);
			break;
		}
		case 0x1c:
		case 0x42:
			if (!page.empty() || !length)
				throw std::runtime_error("Unsupported Quartus JIC Flash layout");
			page = std::string_view(reinterpret_cast<const char *>(record), length);
			page_tag = tag;
			break;
		case 0x01: case 0x03: case 0x1a: case 0x1e:
			break;
		case 0x08:
			if (length != 2 || pos + length != size || index + 1 != records)
				throw std::runtime_error("Invalid Quartus JIC checksum record");
			has_checksum_record = true;
			break;
		default:
			throw std::runtime_error("Unsupported Quartus JIC record");
		}
		pos += length;
	}
	if (pos != size || page.empty() || !has_checksum_record)
		throw std::runtime_error("Expected a complete Quartus JIC");

	uint32_t capacity = 0;
	const bool axe5000 = _model == Model::DirectSpiNor && fpga == "A5EC008BM16A" && flash == "QSPI256";
	if (_model == Model::Ep4ce22 && fpga == "EP4CE22" && flash == "EPCS16") {
		capacity = 2U << 20;
	} else if (_model == Model::De10Nano && fpga == "5CSEBA6" && flash == "EPCS64") {
		capacity = 8U << 20;
	} else if (_model == Model::DirectSpiNor && fpga == "10CX220Y" && flash == "MT25QU01G") {
		capacity = 128U << 20;
		_flash_jedec = 0x20bb21;
	} else if (_model == Model::DirectSpiNor && fpga == "A5ED065BB32AR0" && flash == "MT25QU02G") {
		capacity = 256U << 20;
		_flash_jedec = 0x20bb22;
	} else if (axe5000) {
		capacity = 32U << 20;
		_flash_jedec = 0x20bb19;
	} else {
		throw std::runtime_error("Unexpected FPGA/Flash pair in Quartus JIC");
	}
	const uint8_t page_header[12] = {0, 0, 0, 0, 0, 0, 0, 0, 0,
		static_cast<uint8_t>(capacity >> 21), 1, 0};
	const uint8_t axe5000_header[14] = {0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 0x10, 0, 0};
	const uint8_t *header = axe5000 ? axe5000_header : page_header;
	const size_t header_size = axe5000 ? sizeof(axe5000_header) : sizeof(page_header);
	if (page_tag != (axe5000 ? 0x42 : 0x1c) || page.size() != capacity + header_size ||
			std::memcmp(page.data(), header, header_size))
		throw std::runtime_error("Unsupported Quartus JIC Flash layout");

	// JIC stores the payload in RPD order. SPI sends each byte MSB first.
	const auto *payload = reinterpret_cast<const uint8_t *>(page.data()) + header_size;
	_bit_data.resize(capacity);
	for (uint32_t i = 0; i < capacity; ++i)
		_bit_data[i] = reverseByte(payload[i]);
	_bit_length = int64_t(capacity) * 8;
	return EXIT_SUCCESS;
}
