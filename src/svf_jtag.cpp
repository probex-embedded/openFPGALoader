// SPDX-License-Identifier: Apache-2.0
/*
 * Copyright (C) 2019-2022 Gwenhael Goavec-Merou <gwenhael.goavec-merou@trabucayre.com>
 * Copyright (C) 2022 phdussud
 *
 */

#include "svf_jtag.hpp"

#include <stdexcept>
#include <unistd.h>

#include <algorithm>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <fstream>
#include <limits>
#include <memory>
#include <map>
#include <vector>

#include "jtag.hpp"
#include "progressBar.hpp"


void SVF_jtag::split_str(std::string const &str, std::vector<std::string> &vparse)
{
	std::string token;
	std::istringstream tokenStream(str);
	while (tokenStream >> token){
		if(!token.empty()){
			vparse.push_back(token);
		}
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

static unsigned char *parse_hex(std::string const &in, size_t byte_length,
		bool default_value)
{
	unsigned char *txbuf = new unsigned char[byte_length];
	char c;
	ssize_t last_iter = in.size() - (2 * byte_length);
	for (ssize_t i = (in.size() - 1), pos = 0; i >= last_iter; i--, pos++) {
		if (i < 0) {
			c = default_value ? 0x0f : 0x00;
		} else {
			if (in[i] <= '9')
				c = 0x0f & (in[i] - '0');
			else
				c = 0x0f & (in[i] - 'A' + 10);
		}
		if (!(pos & 1))
			txbuf[pos / 2] = c;
		else
			txbuf[pos / 2] |= c << 4;
	}
	return txbuf;
}

/* pas clair:
* si length != previous length : tout est remis a zero
* tdi, mask et smask sont memorises. Si pas present c'est la memoire
* qui est utilise
* tdo si absent on s'en fout
* TODO: ameliorer l'analyse des chaines de caracteres
*/
void SVF_jtag::parse_XYR(std::vector<std::string> const &vstr, svf_XYR &t)
{
	if (_verbose)
		std::cout << std::endl;
	int mode = 0;
	std::string s;
	std::string full_line;
	full_line.reserve(1276);
	const auto new_length = stoul(vstr[1]);
	if (new_length > static_cast<unsigned long>(std::numeric_limits<int>::max()))
		throw std::runtime_error("SVF scan exceeds the JTAG bit limit");
	if (new_length != t.len) {
		clear_XYR(t);
	}
	t.len = new_length;
	t.tdo.clear();
	if (t.len == 0)
		return;
	for (size_t pos = 2; pos < vstr.size(); pos++) {
		s = vstr[pos];

		if (s.empty()){
			throw std::runtime_error("Error parsing instruction: extraneous spaces");
			return;
		}

		if (!s.compare("TDO")) {
			mode = 1;
			continue;
		} else if (!s.compare("TDI")) {
			mode = 2;
			continue;
		} else if (!s.compare("MASK")) {
			mode = 3;
			continue;
		} else if (!s.compare("SMASK")) {
			mode = 4;
			continue;
		}

		if (s.front() == '(')
			s = s.substr(1);
		if (s.front() == '\t')
			s = s.substr(1);
		if (s.back() == ')')
			s = s.substr(0, s.size() - 1);

		/* faut analyser et convertir le string ici
		 * quand s.back() == ')'
		 */

		full_line += s;
		s.clear();

		if (vstr[pos].back() == ')') {
			switch (mode) {
			case 1:
				t.tdo.clear();
				t.tdo = full_line;
				break;
			case 2:
				t.tdi = full_line;
				break;
			case 3:
				t.mask.clear();
				t.mask = full_line;
				break;
			case 4:
				t.smask.clear();
				t.smask = full_line;
				break;
			}
			full_line.clear();
		}
	}
	if (vstr[0][0] == 'S')
		shift_scan(t, vstr[0][1] == 'I');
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
	const size_t bytes = (bits + 7) / 8;
	const auto end_state = instruction ? _endir : _enddr;
	std::vector<uint8_t> data, expected, mask, captured;
	std::unique_ptr<uint8_t[]> target_data, target_expected, target_mask;

	if (capture)
		captured.resize(bytes);
	const auto apply_smask = [](const svf_XYR &part, uint8_t *tdi, size_t count) {
		if (!part.smask.empty()) {
			std::unique_ptr<uint8_t[]> smask(parse_hex(part.smask, count, false));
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
			std::unique_ptr<uint8_t[]> tdi(parse_hex(part->tdi, count, false));
			apply_smask(*part, tdi.get(), count);
			append_scan_bits(data, tdi.get(), offset, part->len);
			if (!part->tdo.empty()) {
				std::unique_ptr<uint8_t[]> tdo(parse_hex(part->tdo, count, false));
				std::unique_ptr<uint8_t[]> tdo_mask(parse_hex(part->mask, count, part->mask.empty()));
				append_scan_bits(expected, tdo.get(), offset, part->len);
				append_scan_bits(mask, tdo_mask.get(), offset, part->len);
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
		target_data.reset(parse_hex(scan.tdi, bytes, false));
		apply_smask(scan, target_data.get(), bytes);
		auto *tdo = capture ? captured.data() : nullptr;
		if (instruction)
			_jtag->shiftIR(target_data.get(), tdo, bits, end_state);
		else
			_jtag->shiftDR(target_data.get(), tdo, bits, end_state);
		if (capture) {
			target_expected.reset(parse_hex(scan.tdo, bytes, false));
			target_mask.reset(parse_hex(scan.mask, bytes, scan.mask.empty()));
			if (bits % 8)
				target_mask[bytes - 1] &= (1U << (bits % 8)) - 1;
		}
	}

	if (!capture)
		return;
	const auto *check_mask = padded ? mask.data() : target_mask.get();
	const auto *check_tdo = padded ? expected.data() : target_expected.get();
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
}

/* Implementation partielle de la spec */
void SVF_jtag::parse_runtest(std::vector<std::string> const &vstr)
{
	unsigned int pos = 1;
	int nb_iter = 0;
	int run_state = -1;
	int end_state = -1;
	double min_duration = -1;
	// 0 => RUNTEST
	// 1 => Ca depend
	if (isalpha(vstr[pos][0])) {
		run_state = fsm_state[vstr[1]];
		pos++;
	}
	if (!vstr[pos + 1].compare("SEC")) {
		min_duration = atof(vstr[pos].c_str());
		pos++;
		pos++;
	} else {
		nb_iter = atoi(vstr[pos].c_str());
		pos++;
		pos++;  // run_clk field, ignored.
		if (((pos + 1) < vstr.size()) &&
			(!vstr[pos + 1].compare("SEC"))) {
			min_duration = atof(vstr[pos].c_str());
			pos++;
			pos++;
		}
	}
	auto res = find(begin(vstr) + pos, end(vstr), "ENDSTATE");
	if (res != end(vstr)) {
		res++;
		end_state = fsm_state[*res];
	}
	if (run_state != -1) {
		_run_state = (Jtag::tapState_t)run_state;
	}
	if (end_state != -1) {
		_end_state = (Jtag::tapState_t)end_state;
	} else if (run_state != -1) {
		_end_state = (Jtag::tapState_t)run_state;
	}
	_jtag->set_state(_run_state);
	_jtag->toggleClk(nb_iter);
	_jtag->flush();
	if (min_duration > 0)
	{
		usleep((useconds_t)(min_duration * 1.0E6));
	}
	_jtag->set_state(_end_state);
	}

void SVF_jtag::handle_instruction(std::vector<std::string> const &vstr)
{
	if (!vstr[0].compare("FREQUENCY")) {
		_freq_hz = atof(vstr[1].c_str());
		if (_verbose) {
			std::cout << "frequency value " << vstr[1] << " unit " << vstr[2];
			std::cout << _freq_hz << std::endl;
		}
		_jtag->setClkFreq(_freq_hz);
	} else if (!vstr[0].compare("TRST")) {
		if (_verbose) std::cout << "trst value : " << vstr[1] << std::endl;
	} else if (!vstr[0].compare("ENDDR")) {
		if (_verbose) std::cout << "enddr value : " << vstr[1] << std::endl;
		_enddr = (Jtag::tapState_t)fsm_state[vstr[1]];
	} else if (!vstr[0].compare("ENDIR")) {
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

SVF_jtag::SVF_jtag(Jtag *jtag, bool verbose):_verbose(verbose), _freq_hz(0),
	_enddr((Jtag::tapState_t)fsm_state["IDLE"]), _endir((Jtag::tapState_t)fsm_state["IDLE"]),
	_run_state((Jtag::tapState_t)fsm_state["IDLE"]), _end_state((Jtag::tapState_t)fsm_state["IDLE"])

{
	_jtag = jtag;
	_jtag->go_test_logic_reset();
}

SVF_jtag::~SVF_jtag() {}

bool is_space(char x) {
	return !!isspace(x);
}
/* Read SVF file line by line
 * concat continuous lines
 * and pass instruction to handle_instruction
 */
void SVF_jtag::parse(std::string filename)
{
	std::string str;
	std::vector<std::string> vstr;
	bool is_complete;
	std::ifstream fs;

	fs.open(filename);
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

	try	{
		while (getline(fs, str)) {
			if(str.empty()){
				continue;
			}
			/* sanity check: DOS CR */
			if (str.back() == '\r')
				str.pop_back();
			lineno++;
			is_complete = false;
			if (str[0] == '!')  // comment
				continue;
			if (str.back() == ';') {
				str.pop_back();
				is_complete = true;
			}
			replace_if(begin(str), end(str), is_space, ' ');
			split_str(str, vstr);
			if (is_complete) {
				if (_verbose) {
					if (vstr[0].compare("HDR") && vstr[0].compare("HIR")
						&& vstr[0].compare("SDR") && vstr[0].compare("SIR")) {
						for (auto &&word : vstr)
							std::cout << word << " ";
						std::cout << std::endl;
					}
				}
				handle_instruction(vstr);
				vstr.clear();
			}
			progress.display(lineno);
		}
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
