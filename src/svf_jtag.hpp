// SPDX-License-Identifier: Apache-2.0
/*
 * Copyright (C) 2019-2022 Gwenhael Goavec-Merou <gwenhael.goavec-merou@trabucayre.com>
 */

#ifndef SRC_SVF_JTAG_HPP_
#define SRC_SVF_JTAG_HPP_
#include <iostream>
#include <string>
#include <vector>
#include <map>

#include "jtag.hpp"

class SVF_jtag {
 public:
	SVF_jtag(Jtag *jtag, bool verbose, uint32_t preflight_hz = 1000000);
	~SVF_jtag();
	void parse(std::string filename);
	uint64_t dr_comparisons() const { return _dr_comparisons; }
	void setVerbose(bool verbose) {_verbose = verbose;}

	private:
	typedef struct {
		uint32_t len = 0;
		std::string tdo;
		std::string tdi;
		std::string mask;
		std::string smask;
	} svf_XYR;

		void split_str(const std::string &str, std::vector<std::string> &vparse);
		void clear_XYR(svf_XYR &t);
		void parse_XYR(const std::vector<std::string> &vstr/*, svf_stat &svfs*/, svf_XYR &t);
		void shift_scan(const svf_XYR &scan, bool instruction);
		void parse_runtest(const std::vector<std::string> &vstr);
		void handle_instruction(const std::vector<std::string> &vstr);

	std::map<std::string, uint8_t> fsm_state = {
		{"RESET", 0},
		{"IDLE", 1},
		{"DRSELECT", 2},
		{"DRCAPTURE", 3},
		{"DRSHIFT", 4},
		{"DREXIT1", 5},
		{"DRPAUSE", 6},
		{"DREXIT2", 7},
		{"DRUPDATE", 8},
		{"IRSELECT", 9},
		{"IRCAPTURE", 10},
		{"IRSHIFT", 11},
		{"IREXIT1", 12},
		{"IRPAUSE", 13},
		{"IREXIT2", 14},
		{"IRUPDATE", 15}
	};

	Jtag *_jtag;
	bool _verbose;

	const uint32_t _initial_hz;
	uint32_t _preflight_hz;
	uint64_t _dr_comparisons = 0;
	Jtag::tapState_t _enddr;
	Jtag::tapState_t _endir;
	Jtag::tapState_t _run_state;
	Jtag::tapState_t _end_state;
	svf_XYR hdr;
	svf_XYR hir;
	svf_XYR sdr;
	svf_XYR sir;
	svf_XYR tdr;
	svf_XYR tir;
};
#endif  // SRC_SVF_JTAG_HPP_
