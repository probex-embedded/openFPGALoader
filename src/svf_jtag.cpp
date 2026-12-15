// SPDX-License-Identifier: Apache-2.0
/*
 * Copyright (C) 2019-2022 Gwenhael Goavec-Merou <gwenhael.goavec-merou@trabucayre.com>
 * Copyright (C) 2022 phdussud
 *
 */

#include "svf_jtag.hpp"

#include <stdexcept>

#include <algorithm>
#include <array>
#include <cctype>
#include <charconv>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <fstream>
#include <limits>
#include <map>
#include <thread>
#include <vector>

#include "jtag.hpp"
#include "progressBar.hpp"


void SVF_jtag::split_str(std::string const &str, std::vector<std::string> &vparse)
{
	constexpr auto delimiters = " \t\r\n\f\v()";
	size_t pos = 0;
	while ((pos = str.find_first_not_of(" \t\r\n\f\v", pos)) != std::string::npos) {
		if (str[pos] == '(' || str[pos] == ')') {
			vparse.emplace_back(1, str[pos++]);
			continue;
		}
		const auto end = str.find_first_of(delimiters, pos);
		vparse.emplace_back(str, pos, end == std::string::npos ? end : end - pos);
		pos = end;
	}
}

void SVF_jtag::clear_XYR(svf_XYR &t)
{
	t.len = 0;
	t.tdo.clear();
	t.tdi.clear();
	t.mask.clear();
	t.smask.clear();
}

static unsigned hex_digit(char digit)
{
	return digit <= '9' ? digit - '0' : digit - 'A' + 10;
}

static std::vector<uint8_t> parse_hex(const std::string &in, size_t byte_length,
		bool default_value)
{
	std::vector<uint8_t> bytes(byte_length, default_value ? 0xff : 0);
	size_t pos = 0;
	for (auto digit = in.rbegin(); digit != in.rend() && pos / 2 < byte_length; ++digit, ++pos)
		bytes[pos / 2] |= hex_digit(*digit) << (4 * (pos % 2));
	return bytes;
}

void SVF_jtag::parse_XYR(const std::vector<std::string> &tokens, svf_XYR &scan)
{
	if (tokens.size() < 2)
		throw std::runtime_error("SVF scan is missing its bit length");
	const auto &length = tokens[1];
	unsigned bits = 0;
	const auto parsed = std::from_chars(length.data(), length.data() + length.size(), bits);
	if (parsed.ec != std::errc{} || parsed.ptr != length.data() + length.size())
		throw std::runtime_error("invalid SVF scan bit length");
	if (bits > static_cast<unsigned>(std::numeric_limits<int>::max()))
		throw std::runtime_error("SVF scan exceeds the JTAG bit limit");

	const bool body = tokens[0][0] == 'S';
	if (!bits && body)
		throw std::runtime_error("zero SVF bit length is only valid for clearing chain padding");
	if (bits != scan.len)
		clear_XYR(scan);
	scan.len = bits;
	scan.tdo.clear();

	const std::array<std::string, 4> names{{"TDI", "TDO", "MASK", "SMASK"}};
	const std::array<std::string *, 4> fields{{&scan.tdi, &scan.tdo, &scan.mask, &scan.smask}};
	std::array<bool, 4> seen{};
	for (size_t pos = 2; pos < tokens.size();) {
		const auto &field = tokens[pos++];
		const auto name = std::find(names.begin(), names.end(), field);
		if (name == names.end())
			throw std::runtime_error("unknown SVF scan field " + field);
		const auto index = name - names.begin();
		if (seen[index])
			throw std::runtime_error("duplicate SVF scan field " + field);
		seen[index] = true;
		if (pos == tokens.size() || tokens[pos++] != "(")
			throw std::runtime_error("expected '(' after SVF scan field " + field);

		std::string value;
		while (pos < tokens.size() && tokens[pos] != ")") {
			if (tokens[pos].find_first_not_of("0123456789ABCDEF") != std::string::npos)
				throw std::runtime_error("invalid hexadecimal SVF scan field " + field);
			value += tokens[pos++];
		}
		if (pos == tokens.size() || value.empty())
			throw std::runtime_error("empty or unterminated SVF scan field " + field);
		++pos;
		const auto first = value.find_first_not_of('0');
		const auto digits = first == std::string::npos ? 0 : value.size() - first;
		const unsigned max_digits = (bits + 3) / 4;
		if (digits > max_digits ||
				(digits == max_digits && bits % 4 && hex_digit(value[first]) >= (1U << (bits % 4))))
			throw std::runtime_error("SVF scan field " + field + " exceeds its declared bit length");
		*fields[index] = std::move(value);
	}
	if (!bits) {
		clear_XYR(scan);
		return;
	}
	if (scan.tdi.empty())
		throw std::runtime_error("missing TDI for " + tokens[0] + " scan");
	if (body)
		shift_scan(scan, tokens[0][1] == 'I');
}

static void append_scan_bits(std::vector<uint8_t> &out, const uint8_t *in, size_t offset, size_t bits)
{
	const unsigned shift = offset % 8;
	size_t byte = offset / 8;
	for (size_t bit = 0; bit < bits; bit += 8, ++byte) {
		const size_t width = std::min<size_t>(8, bits - bit);
		const unsigned value = in[bit / 8] & ((1U << width) - 1);
		out[byte] |= value << shift;
		if (width + shift > 8)
			out[byte + 1] |= value >> (8 - shift);
	}
}

void SVF_jtag::shift_scan(const svf_XYR &scan, bool instruction)
{
	const auto &header = instruction ? hir : hdr;
	const auto &trailer = instruction ? tir : tdr;
	const bool padded = header.len || trailer.len;
	const bool capture = !header.tdo.empty() || !scan.tdo.empty() || !trailer.tdo.empty();
	const uint64_t bits = static_cast<uint64_t>(header.len) + scan.len + trailer.len;
	if (bits > std::numeric_limits<int>::max())
		throw std::runtime_error("SVF scan with padding exceeds the JTAG bit limit");
	const bool compares_dr = !instruction && !scan.tdo.empty() &&
		(scan.mask.empty() || scan.mask.find_first_not_of('0') != std::string::npos);
	if (!_jtag) {
		_dr_comparisons += compares_dr;
		return;
	}
	const size_t bytes = (bits + 7) / 8;
	const auto end_state = instruction ? _endir : _enddr;
	std::vector<uint8_t> data, expected, mask, captured;
	std::vector<uint8_t> target_data, target_expected, target_mask;

	if (capture)
		captured.resize(bytes);
	const auto apply_smask = [](const svf_XYR &part, uint8_t *tdi, size_t count) {
		if (!part.smask.empty()) {
			const auto smask = parse_hex(part.smask, count, false);
			for (size_t byte = 0; byte < count; ++byte)
				tdi[byte] &= smask[byte];
		}
	};

	if (padded) {
		data.resize(bytes);
		if (capture) {
			expected.resize(bytes);
			mask.resize(bytes);
		}
		size_t offset = 0;
		for (const auto *part : {&header, &scan, &trailer}) {
			if (!part->len)
				continue;
			const size_t count = (part->len + 7U) / 8;
			auto tdi = parse_hex(part->tdi, count, false);
			apply_smask(*part, tdi.data(), count);
			append_scan_bits(data, tdi.data(), offset, part->len);
			if (!part->tdo.empty()) {
				const auto tdo = parse_hex(part->tdo, count, false);
				const auto tdo_mask = parse_hex(part->mask, count, part->mask.empty());
				append_scan_bits(expected, tdo.data(), offset, part->len);
				append_scan_bits(mask, tdo_mask.data(), offset, part->len);
			}
			offset += part->len;
		}
		// The SVF already includes the complete chain. Do not insert the
		// implicit BYPASS padding of shiftIR/shiftDR a second time.
		const auto shift_state = instruction ? Jtag::SHIFT_IR : Jtag::SHIFT_DR;
		_jtag->set_state(shift_state);
		_jtag->read_write(data.data(), capture ? captured.data() : nullptr, bits, end_state != shift_state);
		_jtag->set_state(end_state);
	} else {
		target_data = parse_hex(scan.tdi, bytes, false);
		apply_smask(scan, target_data.data(), bytes);
		auto *tdo = capture ? captured.data() : nullptr;
		if (instruction)
			_jtag->shiftIR(target_data.data(), tdo, bits, end_state);
		else
			_jtag->shiftDR(target_data.data(), tdo, bits, end_state);
		if (capture) {
			target_expected = parse_hex(scan.tdo, bytes, false);
			target_mask = parse_hex(scan.mask, bytes, scan.mask.empty());
			if (bits % 8)
				target_mask[bytes - 1] &= (1U << (bits % 8)) - 1;
		}
	}

	if (!capture)
		return;
	const auto *check_mask = padded ? mask.data() : target_mask.data();
	const auto *check_tdo = padded ? expected.data() : target_expected.data();
	for (size_t byte = 0; byte < bytes; ++byte) {
		if ((captured[byte] ^ check_tdo[byte]) & check_mask[byte]) {
			std::cerr << "TDO value ";
			for (auto it = captured.rbegin(); it != captured.rend(); ++it)
				std::cerr << std::setw(2) << std::setfill('0') << std::uppercase << std::hex << int(*it);
			std::cerr << " isn't the one expected";
			if (!padded)
				std::cerr << ": " << std::uppercase << scan.tdo;
			std::cerr << std::dec << std::endl;
			throw std::runtime_error("SVF masked TDO mismatch");
		}
	}
	_dr_comparisons += compares_dr;
}

void SVF_jtag::parse_runtest(std::vector<std::string> const &vstr)
{
	auto run_state = _run_state;
	auto end_state = _end_state;
	const auto stable_state = [this](const std::string &name) {
		const auto state = fsm_state.find(name);
		if (state == fsm_state.end() ||
				(state->second != Jtag::TEST_LOGIC_RESET && state->second != Jtag::RUN_TEST_IDLE &&
				 state->second != Jtag::PAUSE_IR && state->second != Jtag::PAUSE_DR))
			throw std::runtime_error("RUNTEST requires a stable TAP state");
		return static_cast<Jtag::tapState_t>(state->second);
	};
	size_t pos = 1;
	if (pos < vstr.size() && std::isalpha(static_cast<unsigned char>(vstr[pos].front())))
		end_state = run_state = stable_state(vstr[pos++]);
	if (pos + 1 >= vstr.size())
		throw std::runtime_error("RUNTEST requires a clock count or minimum time");

	const auto seconds = [&]() {
		if (pos + 1 >= vstr.size() || vstr[pos + 1] != "SEC")
			throw std::runtime_error("RUNTEST requires a time in SEC");
		size_t consumed = 0;
		const double value = std::stod(vstr[pos], &consumed);
		if (consumed != vstr[pos].size() || !std::isfinite(value) || value < 0 ||
				value > std::numeric_limits<int>::max())
			throw std::runtime_error("RUNTEST invalid time");
		pos += 2;
		return value;
	};

	int clocks = 0;
	double minimum = 0;
	double maximum = 0;
	const bool timed_only = vstr[pos + 1] == "SEC";
	bool have_minimum = timed_only;
	if (!timed_only) {
		if (vstr[pos + 1] != "TCK")
			throw std::runtime_error("RUNTEST supports only TCK for an explicit clock count");
		const auto &count = vstr[pos];
		const auto parsed = std::from_chars(count.data(), count.data() + count.size(), clocks);
		if (parsed.ec != std::errc{} || parsed.ptr != count.data() + count.size() || clocks <= 0)
			throw std::runtime_error("RUNTEST invalid TCK count");
		pos += 2;
		have_minimum = pos + 1 < vstr.size() && vstr[pos + 1] == "SEC";
	}
	if (have_minimum)
		minimum = seconds();

	if (pos < vstr.size() && vstr[pos] == "MAXIMUM") {
		++pos;
		maximum = seconds();
		if (!have_minimum || maximum <= minimum)
			throw std::runtime_error("RUNTEST MAXIMUM must exceed minimum time");
	}
	if (pos + 1 < vstr.size() && vstr[pos] == "ENDSTATE") {
		end_state = stable_state(vstr[pos + 1]);
		pos += 2;
	}
	if (pos != vstr.size())
		throw std::runtime_error("RUNTEST unexpected arguments");

	const uint32_t hz = _jtag ? _jtag->getClkFreq() : _preflight_hz;
	if (timed_only && minimum > 0) {
		const double required = std::ceil(minimum * hz);
		if (!hz || required > std::numeric_limits<int>::max())
			throw std::runtime_error("RUNTEST timed clock count is outside the supported range");
		clocks = static_cast<int>(required);
	}
	if (maximum > 0) {
		if (!hz || static_cast<double>(clocks) / hz > maximum)
			throw std::runtime_error("RUNTEST TCK count cannot meet MAXIMUM time");
		if (_jtag)
			std::cerr << "Warning: RUNTEST MAXIMUM timing cannot be guaranteed over USB" << std::endl;
	}

	using Clock = std::chrono::steady_clock;
	using Seconds = std::chrono::duration<double>;
	_run_state = run_state;
	_end_state = end_state;
	if (!_jtag)
		return;
	_jtag->set_state(_run_state);
	_jtag->flush();
	const auto start = Clock::now();
	_jtag->toggleClk(clocks);
	_jtag->flush();
	if (minimum > 0)
		std::this_thread::sleep_until(start + Seconds(minimum));
	if (maximum > 0 && Clock::now() - start > Seconds(maximum))
		throw std::runtime_error("RUNTEST exceeded MAXIMUM time");
	_jtag->set_state(_end_state);
}

void SVF_jtag::handle_instruction(std::vector<std::string> const &vstr)
{
	if (!vstr[0].compare("FREQUENCY")) {
		uint32_t limit = _initial_hz;
		if (vstr.size() > 1) {
			if (vstr.size() != 3 || vstr[2] != "HZ")
				throw std::runtime_error("expected FREQUENCY [rate HZ]");
			size_t consumed = 0;
			const double rate = std::stod(vstr[1], &consumed);
			if (vstr[1].find_first_not_of("0123456789.E+-") != std::string::npos ||
					consumed != vstr[1].size() || rate < 1 ||
					rate > std::numeric_limits<uint32_t>::max())
				throw std::runtime_error("invalid SVF frequency");
			limit = std::min(_initial_hz, static_cast<uint32_t>(rate));
		}
		if (!_jtag) {
			_preflight_hz = limit;
			return;
		}
		if (limit == _jtag->getClkFreq())
			return;
		// Flush previously queued TCK edges at the old rate.
		_jtag->flush();
		if (_jtag->setClkFreq(limit) < 0 || _jtag->getClkFreq() > limit)
			throw std::runtime_error("adapter cannot meet the SVF frequency limit");
		if (_verbose)
			std::cout << "SVF TCK " << _jtag->getClkFreq() << " Hz" << std::endl;
	} else if (!vstr[0].compare("TRST")) {
		if (vstr.size() != 2)
			throw std::runtime_error("TRST requires one state");
		if (_verbose) std::cout << "trst value : " << vstr[1] << std::endl;
	} else if (!vstr[0].compare("ENDDR")) {
		if (vstr.size() != 2 || fsm_state.find(vstr[1]) == fsm_state.end())
			throw std::runtime_error("ENDDR requires a TAP state");
		if (_verbose) std::cout << "enddr value : " << vstr[1] << std::endl;
		_enddr = (Jtag::tapState_t)fsm_state[vstr[1]];
	} else if (!vstr[0].compare("ENDIR")) {
		if (vstr.size() != 2 || fsm_state.find(vstr[1]) == fsm_state.end())
			throw std::runtime_error("ENDIR requires a TAP state");
		if (_verbose) std::cout << "endir value : " << vstr[1] << std::endl;
		_endir = (Jtag::tapState_t)fsm_state[vstr[1]];
	} else if (!vstr[0].compare("STATE")) {
		if (vstr.size() < 2)
			throw std::runtime_error("STATE requires a TAP state");
		std::vector<Jtag::tapState_t> path;
		for (size_t i = 1; i < vstr.size(); ++i) {
			const auto state = fsm_state.find(vstr[i]);
			if (state == fsm_state.end())
				throw std::runtime_error("unknown SVF TAP state: " + vstr[i]);
			path.push_back(static_cast<Jtag::tapState_t>(state->second));
		}
		const auto last = path.back();
		if (last != Jtag::TEST_LOGIC_RESET && last != Jtag::RUN_TEST_IDLE &&
				last != Jtag::PAUSE_IR && last != Jtag::PAUSE_DR)
			throw std::runtime_error("STATE requires a stable endpoint");
		if (!_jtag)
			return;
		if (path.size() > 1 || last == Jtag::TEST_LOGIC_RESET)
			_jtag->set_state_path(path);
		else
			_jtag->set_state(last);
	} else if (!vstr[0].compare("RUNTEST")) {
		parse_runtest(vstr);
	} else if (!vstr[0].compare("HIR")) {
		parse_XYR(vstr, hir);
		if (_verbose) {
			std::cout << "HIR" << std::endl;
			std::cout << "\tlen   : " << hir.len << std::endl;
			std::cout << "\ttdo   : " << hir.tdo.size()*4 << std::endl;
			std::cout << "\ttdi   : " << hir.tdi.size()*4 << std::endl;
			std::cout << "\tmask  : " << hir.mask.size()*4 << std::endl;
			std::cout << "\tsmask : " << hir.smask.size()*4 << std::endl;
		}
	} else if (!vstr[0].compare("HDR")) {
		parse_XYR(vstr, hdr);
		if (_verbose) {
			std::cout << "HDR" << std::endl;
			std::cout << "\tlen   : " << hdr.len << std::endl;
			std::cout << "\ttdo   : " << hdr.tdo.size()*4 << std::endl;
			std::cout << "\ttdi   : " << hdr.tdi.size()*4 << std::endl;
			std::cout << "\tmask  : " << hdr.mask.size()*4 << std::endl;
			std::cout << "\tsmask : " << hdr.smask.size()*4 << std::endl;
		}
	} else if (!vstr[0].compare("SIR")) {
		parse_XYR(vstr, sir);
		if (_verbose) {
			for (auto &&t : vstr)
				std::cout << t << " ";
			std::cout << std::endl;
			std::cout << "\tlen   : " << sir.len << std::endl;
			std::cout << "\ttdo   : " << sir.tdo.size()*4 << std::endl;
			std::cout << "\ttdi   : " << sir.tdi.size()*4 << std::endl;
			std::cout << "\tmask  : " << sir.mask.size()*4 << std::endl;
			std::cout << "\tsmask : " << sir.smask.size()*4 << std::endl;
		}
	} else if (!vstr[0].compare("SDR")) {
		parse_XYR(vstr, sdr);
		if (_verbose) {
			std::cout << "SDR" << std::endl;
			std::cout << "\tlen   : " << sdr.len << std::endl;
			std::cout << "\ttdo   : " << sdr.tdo.size()*4 << std::endl;
			std::cout << "\ttdi   : " << sdr.tdi.size()*4 << std::endl;
			std::cout << "\tmask  : " << sdr.mask.size()*4 << std::endl;
			std::cout << "\tsmask : " << sdr.smask.size()*4 << std::endl;
		}
	} else if (!vstr[0].compare("TDR")) {
		parse_XYR(vstr, tdr);
		if (_verbose) {
			std::cout << "TDR" << std::endl;
			std::cout << "\tlen   : " << tdr.len << std::endl;
			std::cout << "\ttdo   : " << tdr.tdo.size() * 4 << std::endl;
			std::cout << "\ttdi   : " << tdr.tdi.size() * 4 << std::endl;
			std::cout << "\tmask  : " << tdr.mask.size() * 4 << std::endl;
			std::cout << "\tsmask : " << tdr.smask.size() * 4 << std::endl;
		}
	} else if (!vstr[0].compare("TIR")) {
		parse_XYR(vstr, tir);
		if (_verbose) {
			std::cout << "TIR" << std::endl;
			std::cout << "\tlen   : " << tir.len << std::endl;
			std::cout << "\ttdo   : " << tir.tdo.size() * 4 << std::endl;
			std::cout << "\ttdi   : " << tir.tdi.size() * 4 << std::endl;
			std::cout << "\tmask  : " << tir.mask.size() * 4 << std::endl;
			std::cout << "\tsmask : " << tir.smask.size() * 4 << std::endl;
		}
	} else {
		std::cout << "error: unhandled instruction " << vstr[0] << std::endl;
		throw std::exception();
	}
}

SVF_jtag::SVF_jtag(Jtag *jtag, bool verbose, uint32_t preflight_hz):
	_jtag(jtag), _verbose(verbose), _initial_hz(jtag ? jtag->getClkFreq() : preflight_hz),
	_preflight_hz(preflight_hz),
	_enddr((Jtag::tapState_t)fsm_state["IDLE"]), _endir((Jtag::tapState_t)fsm_state["IDLE"]),
	_run_state((Jtag::tapState_t)fsm_state["IDLE"]), _end_state((Jtag::tapState_t)fsm_state["IDLE"])

{
	if (_jtag)
		_jtag->go_test_logic_reset();
}

SVF_jtag::~SVF_jtag() {}

void SVF_jtag::parse(std::string filename)
{
	std::ifstream fs(filename);
	if (!fs.is_open()) {
		std::cerr << "Error opening svf file " << filename << std::endl;
		throw std::runtime_error("Cannot open SVF file");
	}
	unsigned int lineno = 0;
	int lines_total = std::count(std::istreambuf_iterator<char>(fs),
	             std::istreambuf_iterator<char>(), '\n') + 1;
	fs.clear();
	fs.seekg(0,std::ios::beg);
	printf("Reading %s with %d lines", filename.c_str(), lines_total);

	ProgressBar progress("Writing SVF " + filename, lines_total, 50, _verbose);
	std::string line;
	std::vector<std::string> tokens;
	try {
		while (std::getline(fs, line)) {
			++lineno;
			const auto comment = std::min(line.find('!'), line.find("//"));
			if (comment != std::string::npos)
				line.resize(comment);
			std::transform(line.begin(), line.end(), line.begin(),
				[](unsigned char ch) { return std::toupper(ch); });

			size_t start = 0;
			auto end = line.find(';');
			while (end != std::string::npos) {
				split_str(line.substr(start, end - start), tokens);
				if (!tokens.empty()) {
					handle_instruction(tokens);
					tokens.clear();
				}
				start = end + 1;
				end = line.find(';', start);
			}
			split_str(line.substr(start), tokens);
			progress.display(lineno);
		}
		if (fs.bad())
			throw std::runtime_error("error reading SVF file");
		if (!tokens.empty())
			throw std::runtime_error("SVF command missing terminating semicolon");
	}
	catch (std::exception &e)
	{
		std::cerr << "Cannot proceed because of error(s) at line " << std::dec << lineno << ": " << e.what() << std::endl;
		progress.fail();
		throw;
	}

	progress.done();
	std::cout << "end of SVF file" << std::endl;
}
