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
	const bool de10 = _model == Model::De10Nano;
	const bool cyclone10 = _model == Model::Cyclone10Gx;
	const uint32_t capacity = (cyclone10 ? 128U : de10 ? 8U : 2U) << 20;
	const char *expected_fpga = cyclone10 ? "10CX220Y" : de10 ? "5CSEBA6" : "EP4CE22";
	const char *expected_flash = cyclone10 ? "MT25QU01G" : de10 ? "EPCS64" : "EPCS16";
	const uint8_t page_header[12] = {0, 0, 0, 0, 0, 0, 0, 0, 0,
		static_cast<uint8_t>(capacity >> 21), 1, 0};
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
	const uint8_t *payload = nullptr;
	bool has_checksum_record = false;
	const uint32_t records = ARRAY2INT32((data + 8));
	size_t pos = 12;
	for (uint32_t index = 0; index < records; ++index) {
		if (size - pos < 6)
			throw std::runtime_error("Truncated Quartus JIC record header");
		const uint16_t tag = ARRAY2INT16((data + pos));
		const uint32_t length = ARRAY2INT32((data + pos + 2));
		pos += 6;
		if (length > size - pos)
			throw std::runtime_error("Truncated Quartus JIC record");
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
			// Full address-zero image with Quartus's 12-byte page header.
			if (payload || length != capacity + sizeof(page_header) ||
					std::memcmp(record, page_header, sizeof(page_header)))
				throw std::runtime_error("Unsupported Quartus JIC Flash layout");
			payload = record + sizeof(page_header);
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
	if (pos != size || !payload || !has_checksum_record || fpga != expected_fpga || flash != expected_flash)
		throw std::runtime_error("Expected a complete " + std::string(expected_fpga) + "/" +
				expected_flash + " JIC");

	// JIC stores the payload in RPD order. SPI sends each byte MSB first.
	_bit_data.resize(capacity);
	for (uint32_t i = 0; i < capacity; ++i)
		_bit_data[i] = reverseByte(payload[i]);
	_bit_length = capacity * 8;
	return EXIT_SUCCESS;
}
