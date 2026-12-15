// SPDX-License-Identifier: Apache-2.0
/*
 * Copyright (C) 2020 Gwenhael Goavec-Merou <gwenhael.goavec-merou@trabucayre.com>
 * Based on Miodrag Milanovic https://github.com/mmicko/prjtang/
 */
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

#include <algorithm>
#include <functional>
#include <cctype>
#include <iostream>
#include <sstream>
#include <locale>
#include <vector>

#include "anlogicBitParser.hpp"
#include "display.hpp"


AnlogicBitParser::AnlogicBitParser(const std::string &filename, bool reverseOrder,
	bool verbose):
	ConfigBitstreamParser(filename, ConfigBitstreamParser::BIN_MODE, verbose),
	_reverseOrder(reverseOrder)
{}

AnlogicBitParser::~AnlogicBitParser()
{
}

/* read all ascii lines starting with '#'
 * stop when an empty line is found
 */
int AnlogicBitParser::parseHeader()
{
	int ret = 0;

	std::string buffer;
	std::istringstream lineStream(_raw_data);

	while (std::getline(lineStream, buffer, '\n')) {
		ret += buffer.size() + 1;

		if (!buffer.empty() && buffer.back() == '\r')
			buffer.pop_back();
		if (buffer.empty()) {
			printInfo("header end");
			break;
		}

		if (buffer.size() < 2 || buffer[0] != '#') {
			printError("header must start with #\n");
			return -1;
		}

		std::string content = buffer.substr(2); // drop '# '
		size_t pos = content.find(':');
		if (pos == std::string::npos) {
			_hdr["tool"] = content;
		} else {
			std::string entry = content.substr(0, pos);
			std::string val = content.substr(pos+2);
			_hdr[entry] = val;
		}
	}

	if (size_t(ret) >= _raw_data.size() || _raw_data[ret] != 0x00) {
		printError("Header must end with 0x00 (binary) bit");
		ret = -1;
	}

	return ret;
}

int AnlogicBitParser::parse()
{
	int end_header = 0;

	/* parse header */
	if ((end_header = parseHeader()) == -1)
		return EXIT_FAILURE;

	size_t pos = end_header;
	_bit_data.clear();
	while (pos < _raw_data.size()) {
		if (_raw_data.size() - pos < 2)
			return EXIT_FAILURE;
		const unsigned bits = (unsigned(uint8_t(_raw_data[pos])) << 8) |
			uint8_t(_raw_data[pos + 1]);
		const unsigned len = bits / 8;
		pos += 2;
		if ((bits & 7) || len > _raw_data.size() - pos)
			return EXIT_FAILURE;
		const size_t end = pos + len;
		for (; pos < end; ++pos) {
			const auto byte = uint8_t(_raw_data[pos]);
			_bit_data.push_back(_reverseOrder ? reverseByte(byte) : byte);
		}
	}
	if (_bit_data.empty())
		return EXIT_FAILURE;
	_bit_length = _bit_data.size() * 8;

	return 0;
}
