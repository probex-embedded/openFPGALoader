// SPDX-License-Identifier: Apache-2.0
/*
 * Copyright (C) 2019 Gwenhael Goavec-Merou <gwenhael.goavec-merou@trabucayre.com>
 */

#define __STDC_FORMAT_MACROS
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <cstring>
#include <string.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <fstream>
#include <chrono>
#include <thread>
#include <iomanip>
#include <map>
#include <iostream>
#include <list>
#include <stdexcept>

#include "jtag.hpp"
#include "lattice.hpp"
#include "latticeBitParser.hpp"
#include "mcsParser.hpp"
#include "progressBar.hpp"
#include "rawParser.hpp"
#include "display.hpp"
#include "part.hpp"
#include "spiFlash.hpp"


#define ISC_ENABLE					0xC6		/* ISC_ENABLE - Offline Mode */
#  define ISC_ENABLE_FLASH_MODE		(1 << 3)
#  define ISC_ENABLE_SRAM_MODE		(0 << 3)
#define ISC_ENABLE_TRANSPARENT		0x74		/* ISC_ENABLE_X This command is used to put the device in transparent mode */
#define LSC_BITSTREAM_BURST			0x7A        /* Program the device with the */
                                                /* bitstream sent in through the */
                                                /* JTAG port. */
#define ISC_DISABLE					0x26		/* ISC_DISABLE */
#define READ_DEVICE_ID_CODE			0xE0		/* IDCODE_PUB */
#define FLASH_ERASE					0x0E		/* ISC_ERASE */
/* Flash areas as defined for Lattice MachXO2,3L/LF */
#  define FLASH_ERASE_UFM			(1<<3)
#  define FLASH_ERASE_CFG   		(1<<2)
#  define FLASH_ERASE_FEATURE		(1<<1)
#  define FLASH_ERASE_SRAM			(1<<0)
#  define FLASH_ERASE_ALL       	0x0F
/* Flash areas as defined for Lattice MachXO3D, used with command: ISC_ERASE */
#  define FLASH_SEC_CFG0			(1<<8)
#  define FLASH_SEC_CFG1			(1<<9)
#  define FLASH_SEC_UFM0			(1<<10)
#  define FLASH_SEC_UFM1			(1<<11)
#  define FLASH_SEC_UFM2			(1<<12)
#  define FLASH_SEC_UFM3			(1<<13)
// #  define FLASH_SEC_CSEC			(1<<14)		/* not defined in later documentation */
// #  define FLASH_SEC_USEC			(1<<15)		/* not defined in later documentation */
#  define FLASH_SEC_PKEY			(1<<16)
#  define FLASH_SEC_AKEY			(1<<17)
#  define FLASH_SEC_FEA 			(1<<18)
#  define FLASH_SEC_ALL				0x7FF
/* This uses the same defines as above (for ISC_ERASE)
 * The Lattice Standard Doc for MachXO3D has incorrect list of operands for this
 * command.
 * This is document is more correct:
 *    fpga-tn-02119-1-1-using-hardened-control-functions-machxo3d-reference.pdf
 */
#define RESET_CFG_ADDR					0x46		/* LSC_INIT_ADDRESS */
/* Set the Page Address pointer to the Flash page specified */
#define LSC_WRITE_ADDRESS				0xB4
#  define FLASH_SET_ADDR_CFG0 			0x00
#  define FLASH_SET_ADDR_UFM0			0x01
#  define FLASH_SET_ADDR_FEA			0x03
#  define FLASH_SET_ADDR_CFG1			0x04
#  define FLASH_SET_ADDR_UFM1			0x05
#  define FLASH_SET_ADDR_PKEY			0x06
//#  define FLASH_SET_ADDR_CSEC			0x07		/* not defined in later documentation */
#  define FLASH_SET_ADDR_UFM2			0x08
#  define FLASH_SET_ADDR_UFM3 			0x09
#  define FLASH_SET_ADDR_AKEY			0x0A
//#  define FLASH_SET_ADDR_USEC			0x0B		/* not defined in later documentation */
/* Set the Page Address Pointer to the beginning of the UFM sectors.
 * It appears that this function is required when setting address to UFM sectors
 * The LSC_INIT_ADDRESS doesn't work when the sector is set to UFMx ... */
#define LSC_INIT_ADDR_UFM				0x47
#define PROG_CFG_FLASH					0x70		/* LSC_PROG_INCR_NV */
#define READ_BUSY_FLAG					0xF0		/* LSC_CHECK_BUSY */
#  define CHECK_BUSY_FLAG_BUSY          (1 << 7)
/* The busy flag defines bit 7 as busy, but busy flags returns 1 for busy (bit 0). */
#define REG_UFM_FLASH                   0xCA        /* LSC_READ_UFM */
#define REG_CFG_FLASH					0x73		/* LSC_READ_INCR_NV */
#define PROG_FEATURE_ROW				0xE4		/* LSC_PROG_FEATURE */
#define READ_FEATURE_ROW        		0xE7		/* LSC_READ_FEATURE */
/* See feaParser.hpp for FEATURE definitions */
#define PROG_FEABITS					0xF8		/* LSC_PROG_FEABITS */
#define READ_FEABITS            		0xFB		/* LSC_READ_FEABITS */
/* See feaParser.hpp for FEAbit definitions */
#define PROG_DONE						0x5E		/* ISC_PROGRAM_DONE - This command is used to program the done bit */
#define REFRESH							0x79		/* LSC_REFRESH - Equivalent to toggle PROGRAMN pin */
#define READ_STATUS_REGISTER    		0x3C		/* LSC_READ_STATUS */
#  define REG_STATUS_DONE				(1 << 8)	/* Flash or SRAM Done Flag (ISC_EN=0 -> 1 Successful Flash to SRAM transfer, ISC_EN=1 -> 1 Programmed) */
#  define REG_STATUS_ISC_EN				(1 << 9)	/* Enable Configuration Interface (1=Enable, 0=Disable) */
#  define REG_STATUS_BUSY				(1 << 12)	/* Busy Flag (1 = Busy) */
#  define REG_STATUS_FAIL				(1 << 13)	/* Fail Flag (1 = Operation failed) */
#  define REG_STATUS_PP_CFG				(1 << 15)	/* Password Protection All Enabled for CFG0 and CFG1 flash sectors 0=Disabled (Default), 1=Enabled */
#  define REG_STATUS_PP_FSK				(1 << 16)	/* Password Protection Enabled for Feature and Security Key flash sectors 0=Disabled (Default), 1=Enabled */
#  define REG_STATUS_PP_UFM				(1 << 17)	/* Password Protection enabled for all UFM flash sectors 0=Disabled (Default), 1=Enabled */
#  define REG_STATUS_AUTH_DONE			(1 << 18)	/* Authentication done */
#  define REG_STATUS_PRI_BOOT_FAIL		(1 << 21)	/* Primary boot failure (1= Fail) even though secondary boot successful */
#  define REG_STATUS_CNF_CHK_MASK		(0x0f << 23)	/* Configuration Status Check */
# define REG_STATUS_PRV_CNF_CHK_MASK	(UINT64_C(0x0f) << 34)	/* NEXUS_FAMILY: Configuration Status Check of previous bitstrem */
#  define REG_STATUS_MACHXO3D_CNF_CHK_MASK	(0x0f << 22)	/* Configuration Status Check */
#  define REG_STATUS_EXEC_ERR			(1 << 26)	/*** NOT specified for MachXO3D ***/
#  define REG_STATUS_DEV_VERIFIED		(1 << 27)	/* I=0 Device verified correct, I=1 Device failed to verify */
#define READ_STATUS_REGISTER_1			0x3D        	/* LSC_READ_STATUS_1 */
#  define REG_STATUS1_FLASH_SEL			(0x0f << 0)	/* Flash sector selection 1=CFG0, 2=CFG1, 4=FEATURE, 5=Pub Key, 6=AES Key, 8=UFM0, 10=UFM1, 11=UFM2, 12=UFM3 */
#  define REG_STATUS1_ERASE_DISABLE		(1 << 4)	/* Erase operation is prohibited (1 = Erase disable) */
#  define REG_STATUS1_PROG_DISABLE		(1 << 5)	/* Program operation is prohibited (1 = Programing disable) */
#  define REG_STATUS1_READ_DISABLE		(1 << 6)	/* Read operation is prohibited (1 = Read disable) */
#  define REG_STATUS1_HS_LOCK_SEL		(1 << 7)	/* Hard/Soft Lock Selection (1 = Hard Lock, 0 = Soft Lock) */
#  define REG_STATUS1_AUTH_MODE			(0x03 << 8)	/* Authentication mode: 0x: No Authentication, 10: HMAC Authentication, 11: ECDSA Signature Verification */
#  define REG_STATUS1_AUTH_DONE_CFG0		(1 << 10)	/* Authentication done for CFG0 (1 = Authentication successful) */
#  define REG_STATUS1_AUTH_DONE_CFG1		(1 << 11)	/* Authentication done for CFG1 (1 = Authentication successful) */
#  define REG_STATUS1_FLASH_DONE_CFG0		(1 << 12)	/* Flash done bit is programmed of CFG0 (1= Programmed, 0=Unprogrammed) */
#  define REG_STATUS1_FLASH_DONE_CFG1		(1 << 13)	/* Flash done bit is programmed of CFG1 (1= Programmed, 0=Unprogrammed) */
#  define REG_STATUS1_SEC_PLUS_EN_CFG0		(1 << 14)	/* Security Plus enabled for CFG0 (1 = Enabled, 0 = Disabled) */
#  define REG_STATUS1_SEC_PLUS_EN_CFG1		(1 << 15)	/* Security Plus enabled for CFG1 (1 = Enabled, 0 = Disabled) */
#  define REG_STATUS1_BITSTR_VERSION		(1 << 16)	/* Bitstream version: 1 = Bitstream in CFG0 is latter (newer) than CFG1, 0 = Bitstream in CFG1 is latter (newer) than CFG0 */
#  define REG_STATUS1_BOOT_SEQ_SEL		(0x03 << 17)	/* Boot Sequence selection (used along with Master SPI Port Persistence bit) */
#  define REG_STATUS1_MSPI_PERS			(1 << 20)	/* Master SPI Port Persistence 0=Disabled (Default), 1=Enabled */
#  define REG_STATUS1_I2C_DG_FILTER		(1 << 21)	/* I2C deglitch filter enable for Primary I2C Port 0=Disabled (Default), 1=Enabled */
#  define REG_STATUS1_I2C_DG_RANGE		(1 << 22)	/* I2C deglitch filter range selection on primary I2C port 0= 8 to 25 ns range (Default), 1= 16 to 50 ns range */
#define PROG_ECDSA_PUBKEY0				0x59		/* This command is used to program the first 128 bits of the ECDSA Public Key. */
#define READ_ECDSA_PUBKEY0				0x5A		/* This command is used to read the first 128 bits of the ECDSA Public Key. */
#define PROG_ECDSA_PUBKEY1				0x5B		/* This command is used to program the second 128 bits of the ECDSA Public Key. */
#define READ_ECDSA_PUBKEY1				0x5C		/* This command is used to read the second 128 bits of the ECDSA Public Key. */
#define PROG_ECDSA_PUBKEY2				0x61		/* This command is used to program the third 128 bits of the ECDSA Public Key. */
#define READ_ECDSA_PUBKEY2				0x62		/* This command is used to read the third 128 bits of the ECDSA Public Key. */
#define PROG_ECDSA_PUBKEY3				0x63		/* This command is used to program the fourth 128 bits of the ECDSA Public Key. */
#define READ_ECDSA_PUBKEY3				0x64		/* This command is used to read the fourth 128 bits of the ECDSA Public Key. */
#define ISC_ENABLE_X					0x74
#define ISC_NOOP						0xff		/* This command is no operation command (NOOP) or null operation. */
#define LSC_DEVICE_CONTROL  0x7D    /* Multiple commands. Bit 3: configuration reset */
#define PRELOAD_SAMPLE      0x1C    /* PRELOAD/SAMPLE JTAG opcode */
#define BYPASS              0xFF

#define PUBKEY_LENGTH_BYTES				64			/* length of the public key (MachXO3D) in bytes */

/* ECP3 */
#define ECP3_LSCC_BITSTREAM_BURST 0x02
#define ECP3_ISC_ERASE            0x03  /* ISC_ERASE */
#define ECP3_ISC_ENABLE           0x15
#define ECP3_IDCODE               0x16
#define ECP3_READ_USERCODE        0x17
#define ECP3_ISC_PROGRAM_USERCODE 0x1A
#define ECP3_RESET_ADDRESS        0x21
#define ECP3_LSCC_REFRESH         0x23
#define ECP3_READ_STATUS_REGISTER 0x53

/* Nexus */
#define REG_NEXUS_STATUS_BSE_ERR_MASK (0x0f << 24)
#define REG_NEXUS_STATUS_AUTH_DONE (UINT64_C(1) << 50)

constexpr uint32_t avant_e70_flash_capacity = 64U * 1024 * 1024;

Lattice::Lattice(Jtag *jtag, const std::string filename, const std::string &file_type,
	Device::prog_type_t prg_type, std::string flash_sector, bool verify, int8_t verbose, bool skip_load_bridge, bool skip_reset):
		Device(jtag, filename, file_type, verify, verbose),
		FlashInterface(filename, verbose, 0, verify, skip_load_bridge, skip_reset),
		_fpga_family(UNKNOWN_FAMILY), _flash_sector(LATTICE_FLASH_UNDEFINED)
{
	if (prg_type == Device::RD_FLASH) {
		_mode = READ_MODE;
	} else if (!_file_extension.empty()) {
		if (_file_extension == "jed" || _file_extension == "mcs" ||
				_file_extension == "fea" || _file_extension == "pub") {
			_mode = Device::FLASH_MODE;
		} else if (_file_extension == "bit" || _file_extension == "bin") {
			if (prg_type == Device::WR_FLASH)
				_mode = Device::FLASH_MODE;
			else
				_mode = Device::MEM_MODE;
		} else { /* unknown type: */
			if (prg_type == Device::WR_FLASH) /* to flash: OK */
				_mode = Device::FLASH_MODE;
			else /* otherwise: KO */
				throw std::runtime_error("incompatible file format");
		}
	}
	/* check device family */
	uint32_t idcode = _jtag->get_target_device_id();
	std::string family = fpga_list[idcode].family;
	if (family == "MachXO2") {
		_fpga_family = MACHXO2_FAMILY;
	} else if (family == "MachXO3L") {
		_fpga_family = MACHXO3_FAMILY;
	} else if (family == "MachXO3LF") {
		_fpga_family = MACHXO3LF_FAMILY;
	} else if (family == "MachXO3D") {
		_fpga_family = MACHXO3D_FAMILY;

		if (flash_sector == "CFG0") {
			_flash_sector = LATTICE_FLASH_CFG0;
			printInfo("Flash Sector: CFG0", true);
		} else if (flash_sector == "CFG1") {
			_flash_sector = LATTICE_FLASH_CFG1;
			printInfo("Flash Sector: CFG1", true);
		} else if (flash_sector == "UFM0") {
			_flash_sector = LATTICE_FLASH_UFM0;
			printInfo("Flash Sector: UFM0", true);
		} else if (flash_sector == "UFM1") {
			_flash_sector = LATTICE_FLASH_UFM1;
			printInfo("Flash Sector: UFM1", true);
		} else if (flash_sector == "UFM2") {
			_flash_sector = LATTICE_FLASH_UFM2;
			printInfo("Flash Sector: UFM2", true);
		} else if (flash_sector == "UFM3") {
			_flash_sector = LATTICE_FLASH_UFM3;
			printInfo("Flash Sector: UFM3", true);
		} else if (flash_sector == "FEA") {
			_flash_sector = LATTICE_FLASH_FEA;
			printInfo("Flash Sector: FEA", true);
		} else if (flash_sector == "PKEY") {
			_flash_sector = LATTICE_FLASH_PKEY;
			printInfo("Flash Sector: PKEY", true);
		} else if (_mode == Device::FLASH_MODE) {
			printError("Unknown flash sector");
			throw std::exception();
		}
	} else if (family == "ECP3") {
		_fpga_family = ECP3_FAMILY;
	} else if (family == "ECP5") {
		_fpga_family = ECP5_FAMILY;
	} else if (family == "AvantE70" || family == "CertusN2") {
		_fpga_family = KEYED_SYSCONFIG_FAMILY;
		if (_jtag->getClkFreq() > 25000000)
			throw std::runtime_error("Lattice sysCONFIG JTAG supports up to 25 MHz");
	} else if (family == "MachXO5NX") {
		_fpga_family = MACHXO5_FAMILY;
		if (_jtag->getClkFreq() > 25000000)
			throw std::runtime_error("MachXO5-NX JTAG supports up to 25 MHz");
	} else if (family == "CrosslinkNX") {
		_fpga_family = NEXUS_FAMILY;
	} else if (family == "CertusNX") {
		_fpga_family = NEXUS_FAMILY;
	} else if (family == "CertusProNX") {
		_fpga_family = NEXUS_FAMILY;
	} else {
		printError("Unknown device family");
		throw std::exception();
	}
}

void displayFeabits(uint16_t _featbits)
{
	uint8_t boot_sequence = (_featbits >> 12) & 0x03;
	uint8_t m = (_featbits >> 11) & 0x01;
	printf("\tboot mode                                :");
	switch (boot_sequence) {
		case 0:
			if (m != 0x01)
				printf(" Single Boot from NVCM/Flash\n");
			else
				printf(" Dual Boot from NVCM/Flash then External if there is a failure\n");
			break;
		case 1:
			if (m == 0x01)
				printf(" Single Boot from External Flash\n");
			else
				printf(" Error!\n");
			break;
		default:
			printf(" Error!\n");
	}
	printf("\tMaster Mode SPI                          : %s\n",
		(((_featbits>>11)&0x01)?"enable":"disable"));
	printf("\tI2c port                                 : %s\n",
		(((_featbits>>10)&0x01)?"disable":"enable"));
	printf("\tSlave SPI port                           : %s\n",
		(((_featbits>>9)&0x01)?"disable":"enable"));
	printf("\tJTAG port                                : %s\n",
		(((_featbits>>8)&0x01)?"disable":"enable"));
	printf("\tDONE                                     : %s\n",
		(((_featbits>>7)&0x01)?"enable":"disable"));
	printf("\tINITN                                    : %s\n",
		(((_featbits>>6)&0x01)?"enable":"disable"));
	printf("\tPROGRAMN                                 : %s\n",
		(((_featbits>>5)&0x01)?"disable":"enable"));
	printf("\tMy_ASSP                                  : %s\n",
		(((_featbits>>4)&0x01)?"enable":"disable"));
	printf("\tPassword (Flash Protect Key) Protect All : %s\n",
		(((_featbits>>3)&0x01)?"Enabled" : "Disabled"));
	printf("\tPassword (Flash Protect Key) Protect     : %s\n",
		(((_featbits>>2)&0x01)?"Enabled" : "Disabled"));
}

bool Lattice::checkStatus(uint64_t val, uint64_t mask)
{
	uint64_t reg = readStatusReg();

	return ((reg & mask) == val) ? true : false;
}

bool Lattice::preload()
{
	if (_fpga_family == MACHXO5_FAMILY) {
		// LFMXO5-25 BBG400 BSDL: 602 boundary cells.
		uint8_t ones[76];
		memset(ones, 0xff, sizeof(ones));
		_jtag->shiftIR(PRELOAD_SAMPLE, 8, Jtag::RUN_TEST_IDLE);
		_jtag->shiftDR(ones, NULL, 602, Jtag::RUN_TEST_IDLE);
	} else if (_fpga_family == NEXUS_FAMILY || _fpga_family == MACHXO3LF_FAMILY
			|| _fpga_family == MACHXO3D_FAMILY) {
		// Shift all ones through the complete boundary register. Its size
		// depends on the device, but only the final register contents matter.
		uint8_t ones[512];
		memset(ones, 0xff, sizeof(ones));
		_jtag->shiftIR(PRELOAD_SAMPLE, 8, Jtag::RUN_TEST_IDLE);
		_jtag->shiftDR(ones, NULL, sizeof(ones) * 8, Jtag::RUN_TEST_IDLE);
	} else {
		uint8_t ones[135];
		memset(ones, 0xff, sizeof(ones));
		wr_rd(PRELOAD_SAMPLE, ones, _fpga_family == ECP3_FAMILY ? 135 : 26, NULL, 0);
	}
	return true;
}

bool Lattice::program_mem()
{
	if (_fpga_family == KEYED_SYSCONFIG_FAMILY) {
		printError("Lattice sysCONFIG CRAM uses a Radiant Fast Configuration SVF over ProbeX Raw JTAG");
		return false;
	}
	bool err;

	LatticeBitParser _bit(_filename, false, false, _verbose);

	printInfo("Open file: ", false);
	printSuccess("DONE");

	err = _bit.parse();

	printInfo("Parse file: ", false);
	if (err == EXIT_FAILURE) {
		printError("FAIL");
		return false;
	} else {
		printSuccess("DONE");
	}

	if (_verbose)
		_bit.displayHeader();

	/* read ID Code 0xE0 and compare to bitstream */
	uint32_t bit_idcode = std::stoul(_bit.getHeaderVal("idcode").c_str(), NULL, 16);
	const bool xo5 = _fpga_family == MACHXO5_FAMILY;
	const bool nexus = _fpga_family == NEXUS_FAMILY || xo5;
	const bool xo_flash = _fpga_family == MACHXO2_FAMILY || _fpga_family == MACHXO3LF_FAMILY;
	const bool xo3d = _fpga_family == MACHXO3D_FAMILY;
	const bool encrypted = nexus && _bit.encrypted();
	uint32_t idcode = encrypted ? _jtag->get_target_device_id() : idCode();
	if ((xo5 ? (idcode ^ bit_idcode) & 0x0fffffffU : idcode ^ bit_idcode) != 0) {
		char mess[256];
		snprintf(mess, 256, "mismatch between target's idcode and bitstream idcode\n"
			"\tbitstream has 0x%08X hardware requires 0x%08x", bit_idcode, idcode);
		printError(mess);
		return false;
	}

	if (_verbose) {
		printf("IDCode : %x\n", idcode);
		displayReadReg(readStatusReg());
	}

	preload();
	const auto abort_after_enable = [this, xo5]() {
		if (xo5) {
			DisableISC();
			_jtag->go_test_logic_reset();
			_jtag->flush();
		}
		return false;
	};

	/* LSC_REFRESH 0x79 -- "Equivalent to toggle PROGRAMN pin"
	 * We REFRESH only if the fpga is in a status of error due to
	 * the previous bitstream. For example, this happens if
	 * no bitstream is present on the SPI FLASH
	 */
	/*flag to understand if we refreshed or not*/
	bool was_refreshed;
	(void)was_refreshed;
	switch (_fpga_family) {
		case NEXUS_FAMILY:
			//if (!checkStatus(0, REG_STATUS_PRV_CNF_CHK_MASK)) {
			//	printInfo("Error in previous bitstream execution. REFRESH: ", false);
			//	wr_rd(REFRESH, NULL, 0, NULL, 0);
			//	_jtag->set_state(Jtag::RUN_TEST_IDLE);
			//	_jtag->toggleClk(1000);
			//	/* In Lattice FPGA-TN-02099 document in a note it's reported that there
			//		 is a delay time after LSC_REFRESH where "Duration could be in
			//		 seconds". Without whis waiting time, busy flag can't be cleared.*/
			//	sleep(5);
			//	was_refreshed = true;
			//	if (!checkStatus(0, REG_STATUS_PRV_CNF_CHK_MASK)) {
			//		printError("FAIL");
			//		displayReadReg(readStatusReg());
			//		return false;
			//	} else {
			//		printSuccess("DONE");
			//	}
			//} else {
			//	was_refreshed = false;
			//	if (_verbose){
			//		printInfo("No error in previous bitstream execution.", true);
			//	}
			//}
			break;
		case ECP3_FAMILY:
			wr_rd(ECP3_LSCC_REFRESH, NULL, 0, NULL, 0);
			_jtag->set_state(Jtag::RUN_TEST_IDLE);
			_jtag->toggleClk(5, 1);
			usleep_ecp3(500000);  // 0.5s
			was_refreshed = false;
			break;
		default:
			was_refreshed = false;
	}

	/* ISC Enable 0xC6 */
	printInfo("Enable configuration: ", false);
	if (!EnableISC(0x00)) {
		printError("FAIL");
		displayReadReg(readStatusReg());
		return abort_after_enable();
	} else {
		printSuccess("DONE");
	}

	if (_fpga_family == NEXUS_FAMILY) {
		wr_rd(REFRESH, NULL, 0, NULL, 0);
		_jtag->set_state(Jtag::RUN_TEST_IDLE);
		_jtag->toggleClk(2);

		/* LSC_DEVICE_CONTROL 0x7D -- configuration reset */
		printInfo("Configuration Logic Reset: ", false);
		uint8_t tx_tmp[1] = {0x08};
		wr_rd(LSC_DEVICE_CONTROL, tx_tmp, 1, NULL, 0);
		_jtag->set_state(Jtag::RUN_TEST_IDLE);
		_jtag->toggleClk(1000);
		if(!pollBusyFlag()) {
			printError("FAIL");
			return false;
		}

		tx_tmp[0] = 0x00;
		wr_rd(LSC_DEVICE_CONTROL, tx_tmp, 1, NULL, 0);
		_jtag->set_state(Jtag::RUN_TEST_IDLE);
		_jtag->toggleClk(1000);
		if(!pollBusyFlag()) {
			printError("FAIL");
			return false;
		}
		printSuccess("DONE");
	}

	if (_fpga_family == ECP3_FAMILY) {
		if (!write_userCode(0xffffffff))
			return false;
	}

	/* ISC ERASE
	 * For Nexus family (from svf file): 1 byte to tx 0x00
	 */
	printInfo("SRAM erase: ", false);
	uint32_t mask_erase[1] = {FLASH_ERASE_SRAM};
	if (nexus) {
		mask_erase[0] = 0x00;
	}
	if (flashErase(mask_erase[0]) == false) {
		printError("FAIL");
		displayReadReg(readStatusReg());
		return abort_after_enable();
	} else {
		printSuccess("DONE");
	}

	if (nexus) {
		printInfo("SRAM erase check: ", false);
		uint64_t status = readStatusReg();
		if ((status & 0x000000000002100) != 0) {
			printError("FAIL");
			return abort_after_enable();
		} else {
			printSuccess("DONE");
		}
	}

	/* LSC_INIT_ADDRESS */
	if (_fpga_family == ECP3_FAMILY) {
		wr_rd(ECP3_RESET_ADDRESS, NULL, 0, NULL, 0);
		_jtag->set_state(Jtag::RUN_TEST_IDLE);
		_jtag->toggleClk(5);
		usleep_ecp3(2000); // 2ms

		/* read user code (User Code register must have all bit set cleared) */
		const uint32_t dummy = 0xffffffff;
		uint32_t rx = 0;
		wr_rd(ECP3_READ_USERCODE, (uint8_t *)&dummy, 4, (uint8_t *)&rx, 4);
		if (rx != 0x00000000) {
			char message[256];
			snprintf(message, 256, "failed: 0x%08x instead of 0xffffffff", rx);
			printError(message);
			return false;
		}
	} else {
		wr_rd(RESET_CFG_ADDR, NULL, 0, NULL, 0); // LSC_INIT_ADDRESS
		_jtag->set_state(Jtag::RUN_TEST_IDLE);
		_jtag->toggleClk(1000);
	}

	const uint8_t *data = _bit.getData();
	int length = _bit.getLength()/8;
	if (_fpga_family == ECP3_FAMILY) {
		/* Reset Address */
		wr_rd(ECP3_RESET_ADDRESS, NULL, 0, NULL, 0);
		_jtag->set_state(Jtag::RUN_TEST_IDLE);
		_jtag->toggleClk(5, 1);
		usleep_ecp3(2000); // 2ms

		wr_rd(ECP3_LSCC_BITSTREAM_BURST, NULL, 0, NULL, 0);
	} else {
		wr_rd(LSC_BITSTREAM_BURST, NULL, 0, NULL, 0);
		_jtag->set_state(Jtag::RUN_TEST_IDLE);
		_jtag->toggleClk(2);
	}

	// Fill both queued Raw JTAG USB transfers on MachXO2, MachXO3LF, MachXO3D and Nexus.
	uint8_t tmp[8192];
	int size = (xo_flash || xo3d || nexus) ? sizeof(tmp) : 1024;
	Jtag::tapState_t next_state = Jtag::SHIFT_DR;

	ProgressBar progress("Loading", length, 50, _quiet);

	for (int i = 0; i < length; i += size) {
		progress.display(i);

		if (length <= i + size) {
			size = length-i;
			next_state = nexus ? Jtag::EXIT1_DR : Jtag::RUN_TEST_IDLE;
		}

		for (int ii = 0; ii < size; ii++)
			tmp[ii] = ConfigBitstreamParser::reverseByte(data[i+ii]);

		_jtag->shiftDR(tmp, NULL, size * 8, next_state);
	}

	// Nexus must leave BITSTREAM_BURST before entering Run-Test/Idle.
	if (nexus) {
		_jtag->shiftIR(READ_STATUS_REGISTER, 8, Jtag::RUN_TEST_IDLE);
		_jtag->flush();
		// FPGA-TN-02099 specifies wall-clock time independent of TCK.
		std::this_thread::sleep_for(std::chrono::microseconds(encrypted ? 102060 : 60));
	} else {
		_jtag->set_state(Jtag::RUN_TEST_IDLE);
	}

	if (_fpga_family == ECP3_FAMILY) {
		_jtag->toggleClk(256, 1);
		usleep_ecp3(2000);

		/* Verifiy User Code register */
		uint32_t rx = userCode();
		if (rx != 0x00000000) {
			progress.fail();
			char message[256];
			snprintf(message, 256, "failed: 0x%08x instead of 0x00000000", rx);
			printError(message);
			return false;
		}
		progress.done();
	} else {
		if (!nexus)
			_jtag->toggleClk(1000);

		uint64_t status_mask;
		uint64_t status_val = 0;
		if (xo3d) {
			status_val = REG_STATUS_DONE;
			status_mask = REG_STATUS_DONE | REG_STATUS_BUSY | REG_STATUS_FAIL
				| REG_STATUS_MACHXO3D_CNF_CHK_MASK;
		}
		else if (xo_flash) {
			status_val = REG_STATUS_DONE;
			status_mask = REG_STATUS_DONE | REG_STATUS_BUSY | REG_STATUS_FAIL
				| REG_STATUS_CNF_CHK_MASK;
		}
		else if (nexus) {
			status_val = REG_STATUS_DONE;
			status_mask = REG_STATUS_DONE | REG_STATUS_BUSY | REG_STATUS_FAIL
				| REG_NEXUS_STATUS_BSE_ERR_MASK;
			if (xo5)
				status_mask |= UINT64_C(7) << 28; // EXEC, ID and invalid instruction.
			if (encrypted) {
				status_mask |= REG_NEXUS_STATUS_AUTH_DONE;
				status_val |= REG_NEXUS_STATUS_AUTH_DONE;
			}
		}
		else
			status_mask = REG_STATUS_CNF_CHK_MASK;

		if (checkStatus(status_val, status_mask)) {
			progress.done();
		} else {
			progress.fail();
			displayReadReg(readStatusReg());
			if (xo_flash || xo3d || nexus) {
				DisableISC();
				_jtag->go_test_logic_reset();
			}
			return false;
		}

		if (!nexus)
			wr_rd(BYPASS, NULL, 0, NULL, 0);
	}

	if (_verbose)
		printf("userCode: %08x\n", userCode());

	if (!nexus)
		wr_rd(BYPASS, NULL, 0, NULL, 0);
	/* disable configuration mode */
	printInfo("Disable configuration: ", false);
	if (!DisableISC()) {
		printError("FAIL");
		displayReadReg(readStatusReg());
		return false;
	} else {
		printSuccess("DONE");
	}

	if (_fpga_family == ECP3_FAMILY) {
		/* Bypass */
		wr_rd(0xff, NULL, 0, NULL, 0);
		_jtag->set_state(Jtag::RUN_TEST_IDLE);
		_jtag->toggleClk(100, 1);
		usleep_ecp3(1000);

		// Verify STATUS Register
		uint64_t status = readStatusReg();
		_jtag->toggleClk(5, 1);
		if ((status & 0x60007) != 0x20000) {
			char message[256];
			snprintf(message, 256, "Programming failed: status 0x%" PRIx64 "instead of 0x20000", status);
			printError(message);
			displayReadReg(status);
			return false;
		}
	}

	if (_verbose)
		displayReadReg(readStatusReg());

	/* bypass */
	wr_rd(0xff, NULL, 0, NULL, 0);
	if (_fpga_family == NEXUS_FAMILY) {
		_jtag->set_state(Jtag::RUN_TEST_IDLE);
		_jtag->toggleClk(100);
		usleep_ecp3(1000000);
	}
	_jtag->go_test_logic_reset();
	if (_fpga_family == NEXUS_FAMILY) {
		_jtag->flush();
		printSuccess("Nexus SRAM status verified");
	}
	return true;
}

/* A Diamond JEDEC can carry configuration, EBR initialization and TAG
 * pages. Use the actual die's address space, including parts sharing an ID.
 */
static bool machxo_flash_data(JedParser &jed, uint32_t id, bool machxo3lf,
		std::vector<std::string> &cfg,
		std::map<size_t, std::vector<std::string>> &ufm)
{
	const size_t cfg_pages[] = {575, 1151, 2175, 3198, 5758, 9211, 12539};
	const size_t ufm_pages[] = {0, 191, 511, 639, 767, 2046, 3582};
	const size_t density = (id >> 12) & 7;
	if (machxo3lf ? (density == 0 || density > 6) : density > 5)
		return false;

	for (size_t section = 0; section < jed.nb_section(); ++section) {
		const auto note = jed.noteForSection(section);
		if (note == "END CONFIG DATA")
			continue;
		const auto offset = jed.offset_for_section(section);
		auto rows = jed.data_for_section(section);
		if (rows.empty() || offset % 128 ||
			static_cast<size_t>(jed.len_for_section(section)) != rows.size() * 128 ||
			std::any_of(rows.begin(), rows.end(), [](const std::string &row) {
				return row.size() != 16;
			}))
			return false;

		size_t page = offset / 128;
		if (note == "TAG DATA") {
			// Diamond's 7000 TAG offsets include one extra padding page.
			const size_t first_tag = cfg_pages[density] + (!machxo3lf && density == 5);
			if (page < first_tag)
				return false;
			page -= first_tag;
		} else {
			if (page < cfg_pages[density]) {
				if (page != cfg.size())
					return false;
				const size_t count = std::min(cfg_pages[density] - page, rows.size());
				cfg.insert(cfg.end(), rows.begin(), rows.begin() + count);
				if (count == rows.size())
					continue;
				rows.erase(rows.begin(), rows.begin() + count);
				page += count;
			}
			page -= cfg_pages[density];
		}

		if (page >= ufm_pages[density] || rows.size() > ufm_pages[density] - page)
			return false;
		const auto next = ufm.lower_bound(page);
		if (next != ufm.end() && page + rows.size() > next->first)
			return false;
		if (next != ufm.begin()) {
			const auto prev = std::prev(next);
			if (prev->first + prev->second.size() > page)
				return false;
		}
		ufm.emplace_hint(next, page, std::move(rows));
	}
	return !cfg.empty();
}

bool Lattice::program_intFlash(ConfigBitstreamParser *_cbp)
{
	const bool machxo3lf = _fpga_family == MACHXO3LF_FAMILY;
	const bool partitioned_jedec = _fpga_family == MACHXO2_FAMILY || machxo3lf;
	bool update_features = true;
	uint64_t featuresRow;
	uint16_t feabits;
	uint8_t eraseMode = FLASH_ERASE_CFG;
	std::vector<std::string> cfg_data, ebr_data;
	std::map<size_t, std::vector<std::string>> ufm_sections;

	if (_file_extension == "jed") {
		auto &jed = *static_cast<JedParser *>(_cbp);
		if (partitioned_jedec) {
			if (!machxo_flash_data(jed, _jtag->get_target_device_id(), machxo3lf, cfg_data, ufm_sections)) {
				printError(machxo3lf ? "Invalid MachXO3LF JEDEC page layout for the detected device" :
					"Invalid MachXO2 JEDEC page layout for the detected device");
				return false;
			}
			update_features = jed.hasFeatureBits();
			if (!clearSRAM()) {
				DisableISC();
				_jtag->go_test_logic_reset();
				return false;
			}
		} else {
			for (size_t i = 0; i < jed.nb_section(); i++) {
				const auto note = jed.noteForSection(i);
				if (note == "TAG DATA") {
					const auto ufm_start = getUFMStartPageFromJEDEC(&jed, i);
					if (ufm_start > 2045) {
						printError("UFM start page in JEDEC file is out of bounds");
						return false;
					}
					ufm_sections.clear();
					ufm_sections.emplace(ufm_start, jed.data_for_section(i));
				} else if (note == "EBR_INIT DATA") {
					ebr_data = jed.data_for_section(i);
				} else if (note != "END CONFIG DATA") {
					cfg_data = jed.data_for_section(i);
				}
			}
		}
		featuresRow = jed.featuresRow();
		feabits = jed.feabits();
	} else {
		cfg_data = static_cast<LatticeBitParser *>(_cbp)->getDataArray();
		featuresRow = 0;
		feabits = 0x460;
	}

	const auto fail = [this, partitioned_jedec]() {
		if (partitioned_jedec) {
			DisableISC();
			_jtag->go_test_logic_reset();
		}
		return false;
	};

	wr_rd(BYPASS, NULL, 0, NULL, 0);
	printInfo("Enable configuration: ", false);
	if (!EnableISC(ISC_ENABLE_FLASH_MODE)) {
		printError("FAIL");
		displayReadReg(readStatusReg());
		return fail();
	}
	printSuccess("DONE");

	if (!ufm_sections.empty())
		eraseMode |= FLASH_ERASE_UFM;
	if (update_features && (featuresRow != readFeaturesRow() || feabits != readFeabits()))
		eraseMode |= FLASH_ERASE_FEATURE;

	/* ISC ERASE */
	printInfo("Flash erase: ", false);
	if (!flashErase(eraseMode)) {
		printError("FAIL");
		return fail();
	}
	printSuccess("DONE");

	/* LSC_INIT_ADDRESS */
	wr_rd(RESET_CFG_ADDR, NULL, 0, NULL, 0);
	_jtag->set_state(Jtag::RUN_TEST_IDLE);
	_jtag->toggleClk(1000);

	if (!flashProg(0, "data", cfg_data))
		return fail();
	if (!ebr_data.empty() && !flashProg(0, "EBR", ebr_data))
		return fail();
	if (_verify && !Verify(cfg_data))
		return fail();

	for (const auto &section : ufm_sections) {
		const auto page = section.first;
		const auto &data = section.second;
		uint8_t tx[4] = {
			static_cast<uint8_t>(page),
			static_cast<uint8_t>(page >> 8),
			0,
			0x40
		};

		wr_rd(LSC_WRITE_ADDRESS, tx, 4, NULL, 0);
		_jtag->set_state(Jtag::RUN_TEST_IDLE);
		_jtag->toggleClk(1000);
		if (!flashProg(0, "UFM", data))
			return fail();

		if (partitioned_jedec && _verify) {
			wr_rd(LSC_WRITE_ADDRESS, tx, 4, NULL, 0);
			_jtag->set_state(Jtag::RUN_TEST_IDLE);
			_jtag->toggleClk(1000);
			if (!verifyFlashPages(data, REG_UFM_FLASH))
				return fail();
		}
	}
	if (partitioned_jedec && !checkStatus(0, REG_STATUS_BUSY | REG_STATUS_FAIL))
		return fail();

	/* missing usercode update */

	/* LSC_INIT_ADDRESS */
	wr_rd(0x46, NULL, 0, NULL, 0);
	_jtag->set_state(Jtag::RUN_TEST_IDLE);
	_jtag->toggleClk(1000);

	if ((eraseMode & FLASH_ERASE_FEATURE) != 0) {
		/* write feature row */
		printInfo("Program features Row: ", false);
		if (writeFeaturesRow(featuresRow, true) == false) {
			printError("FAIL");
			return fail();
		} else {
			printSuccess("DONE");
		}
		/* write feabits */
		printInfo("Program feabits: ", false);
		if (writeFeabits(feabits, true) == false) {
			printError("FAIL");
			return fail();
		} else {
			printSuccess("DONE");
		}
	}

	/* ISC program done 0x5E */
	printInfo("Write program Done: ", false);
	if (writeProgramDone() == false) {
		printError("FAIL");
		return fail();
	} else {
		printSuccess("DONE");
	}

	/* bypass */
	wr_rd(0xff, NULL, 0, NULL, 0);
	/* disable configuration mode */
	printInfo("Disable configuration: ", false);
	const bool disabled = DisableISC();
	if (partitioned_jedec)
		_jtag->go_test_logic_reset();
	if (disabled)
		printSuccess("DONE");
	else
		printError("FAIL");
	return disabled;
}

bool Lattice::prepare_flash_access()
{
	if (_fpga_family == KEYED_SYSCONFIG_FAMILY) {
		if (_jtag->get_devices_list().size() != 1) {
			printError("Lattice sysCONFIG native SPI bridge requires a single TAP");
			return false;
		}
		if (readStatusReg() & (UINT64_C(1) << 57)) { // STATUS1[25]: JTAG bridge lock.
			_jtag->go_test_logic_reset();
			_jtag->flush();
			printError("Lattice sysCONFIG JTAG to SPI bridge is locked");
			return false;
		}
		// FPGA-TN-02299: Update-DR with this key connects the controller SPI port.
		const uint8_t key[] = {0x3a, 0x3a};
		_jtag->shiftIR(0x3a, 8);
		_jtag->shiftDR(key, nullptr, 16);
		return true;
	}
	if (_fpga_family == MACHXO5_FAMILY) {
		printError("MachXO5-NX uses the dedicated internal Flash operations");
		return false;
	}
	if (_skip_load_bridge) {
		printInfo("Skip switching to SPI access");
		return true;
	}
	/* clear SRAM before SPI access */
	if (!clearSRAM())
		return false;
	if (_fpga_family == ECP3_FAMILY) {
		if (!wr_rd(0x3A, 0, 0, 0, 0, false))
			return false;
		_jtag->set_state(Jtag::RUN_TEST_IDLE);
	} else {
		/*IR = 0h3A, DR=0hFE,0h68. Enter RUNTESTIDLE.
		 * thank @GregDavill
		 * https://twitter.com/GregDavill/status/1251786406441086977
		 */
		_jtag->shiftIR(0x3A, 8, Jtag::EXIT1_IR);
		uint8_t tmp[2] = {0xFE, 0x68};
		_jtag->shiftDR(tmp, NULL, 16);
	}
	return true;
}

bool Lattice::post_flash_access()
{
	if (_fpga_family == KEYED_SYSCONFIG_FAMILY) {
		_jtag->go_test_logic_reset();
		_jtag->flush();
		return true;
	}
	bool ret = true, flash_blank = false;
	if (_skip_reset) {
		printInfo("Skip resetting device");
		return true;
	}
	if (_fpga_family == ECP3_FAMILY) {
		_jtag->shiftIR(0xFF, 8, Jtag::RUN_TEST_IDLE);
		_jtag->shiftIR(0x23, 8, Jtag::RUN_TEST_IDLE);
	} else {
		/* ISC REFRESH 0x79 */
		if (loadConfiguration() == false) {
			/* when flash is blank status displays failure:
			 * try to check flash first sector
			 */
			_skip_reset = true;  // avoid infinite loop
			/* read flash 0 -> 255 */
			uint8_t buffer[256];
			ret = FlashInterface::read(buffer, 0, 256);
			loadConfiguration(); // reset again

			/* read ok? check if everything == 0xff */
			if (ret) {
				for (int i = 0; i < 256; i++) {
					/* not blank: fail */
					if (buffer[i] != 0xFF) {
						ret = false;
						break;
					}
				}
				/* to add a note */
				flash_blank = true;
			}
		}

		printInfo("Refresh: ", false);
		if (!ret) {
			printError("FAIL");
			displayReadReg(readStatusReg());
			_jtag->go_test_logic_reset();
			_jtag->flush();
			return false;
		} else {
			printSuccess("DONE");
			if (flash_blank)
				printWarn("Flash is blank");
		}

		/* bypass */
		wr_rd(0xff, NULL, 0, NULL, 0);
		_jtag->go_test_logic_reset();
		if (_fpga_family == NEXUS_FAMILY && !flash_blank) {
			_jtag->flush();
			printSuccess("Nexus boot reload status verified");
		}
	}
	return true;
}
void Lattice::reset()
{
	if (_fpga_family == KEYED_SYSCONFIG_FAMILY) {
		_jtag->shiftIR(REFRESH, 8, Jtag::RUN_TEST_IDLE);
		_jtag->go_test_logic_reset();
		_jtag->flush();
		return;
	}
	if (_fpga_family == ECP5_FAMILY || _fpga_family == ECP3_FAMILY
			|| _fpga_family == NEXUS_FAMILY)
		post_flash_access();
	else
		printError("Lattice Reset only tested on ECP5 Family.");
}

bool Lattice::clearSRAM()
{
	uint32_t erase_op;

	if (_fpga_family == NEXUS_FAMILY) {
		preload();
		wr_rd(REFRESH, NULL, 0, NULL, 0);
		_jtag->set_state(Jtag::RUN_TEST_IDLE);
		_jtag->toggleClk(2);
	} else if (_fpga_family == MACHXO3LF_FAMILY || _fpga_family == MACHXO3D_FAMILY) {
		preload();
		wr_rd(BYPASS, NULL, 0, NULL, 0);
	} else {
		uint8_t ones[26];
		memset(ones, 0xff, sizeof(ones));
		wr_rd(PRELOAD_SAMPLE, ones, sizeof(ones), NULL, 0);

		wr_rd(BYPASS, NULL, 0, NULL, 0);
	}

	/* ISC Enable 0xC6 */
	printInfo("Enable configuration: ", false);
	if (!EnableISC(0x00)) {
		printError("FAIL");
		displayReadReg(readStatusReg());
		return false;
	} else {
		printSuccess("DONE");
	}

	if (_fpga_family == MACHXO3D_FAMILY || _fpga_family == NEXUS_FAMILY)
		erase_op = 0x0;
	else
		erase_op = FLASH_ERASE_SRAM;

	/* ISC ERASE */
	printInfo("SRAM erase: ", false);
	if (flashErase(erase_op) == false) {
		printError("FAIL");
		displayReadReg(readStatusReg());
		return false;
	} else {
		printSuccess("DONE");
	}

	return DisableISC();
}

bool Lattice::program_extFlash(unsigned int offset, bool unprotect_flash)
{
	int ret;
	ConfigBitstreamParser *_bit;

	printInfo("Open file ", false);
	try {
		if (_file_extension == "mcs")
			_bit = new McsParser(_filename, true, _verbose);
		else if (_file_extension == "bit")
			_bit = new LatticeBitParser(_filename, false,
				_fpga_family == ECP3_FAMILY, _verbose, _fpga_family == NEXUS_FAMILY);
		else
			_bit = new RawParser(_filename, false);
		printSuccess("DONE");
	} catch (std::exception &e) {
		printError("FAIL");
		printError(e.what());
		return false;
	}

	printInfo("Parse file ", false);
	if (_bit->parse() == EXIT_FAILURE) {
		printError("FAIL");
		delete _bit;
		return false;
	} else {
		printSuccess("DONE");
	}

	if (_verbose)
		_bit->displayHeader();

	if (_file_extension == "bit") {
		uint32_t bit_idcode = std::stoul(_bit->getHeaderVal("idcode").c_str(), NULL, 16);
		const bool encrypted = _fpga_family == NEXUS_FAMILY &&
			static_cast<LatticeBitParser *>(_bit)->encrypted();
		uint32_t idcode = encrypted ? _jtag->get_target_device_id() : idCode();
		if (idcode != bit_idcode) {
			char mess[256];
			snprintf(mess, 256, "mismatch between target's idcode and bitstream idcode\n"
				"\tbitstream has 0x%08X hardware requires 0x%08x", bit_idcode, idcode);
			printError(mess);
			delete _bit;
			return false;
		}
	}

	if (_file_extension == "mcs") {
		McsParser *parser = (McsParser *)_bit;
		ret = FlashInterface::write(parser->getRecords(), unprotect_flash, true);
	} else {
		ret = FlashInterface::write(offset, _bit->getData(), _bit->getLength() / 8,
			unprotect_flash, _fpga_family == ECP5_FAMILY || _fpga_family == NEXUS_FAMILY);
	}

	delete _bit;
	return ret;
}

namespace {
constexpr uint32_t xo5_block = 64 * 1024;
constexpr uint32_t xo5_capacity = 4 * 1024 * 1024;
constexpr uint32_t xo5_page = 256;
constexpr uint32_t xo5_read_chunk = 4096;

std::array<uint8_t, 3> xo5_flash_address(uint32_t addr)
{
	return {uint8_t(addr >> 16), uint8_t(addr >> 8), uint8_t(addr)};
}
}

bool Lattice::open_machxo5_flash()
{
	if (_skip_load_bridge || _jtag->get_chain_len() != 1) {
		printError("MachXO5-NX internal Flash requires a single TAP and the built-in SPI bridge");
		return false;
	}
	if ((idCode() & 0x0fffffffU) != 0x010f7043) {
		printError("MachXO5-NX internal Flash requires LFMXO5-25");
		return false;
	}
	if (readStatusReg() & ((1U << 5) | (1U << 11))) {
		printError("MachXO5-NX internal Flash read access is protected");
		return false;
	}

	// FPGA-TN-02271 §§6.10, 7.3: SPI CS is driven by Shift-DR.
	_jtag->shiftIR(BYPASS, 8, Jtag::RUN_TEST_IDLE);
	_jtag->shiftIR(0x3a, 8, Jtag::RUN_TEST_IDLE);
	_jtag->toggleClk(1);
	try {
		uint8_t id[4] = {};
		spi_put(0xab, nullptr, id, sizeof(id));
		if (id[3] == 0x15) {
			_jtag->flush();
			std::this_thread::sleep_for(std::chrono::microseconds(50));
			return true;
		}
	} catch (...) {
		close_machxo5_flash();
		throw;
	}
	close_machxo5_flash();
	printError("MachXO5-NX unexpected internal Flash signature (expected 0x15)");
	return false;
}

void Lattice::close_machxo5_flash()
{
	_jtag->shiftIR(BYPASS, 8, Jtag::RUN_TEST_IDLE);
	_jtag->go_test_logic_reset();
	_jtag->flush();
}

void Lattice::read_machxo5_flash(uint32_t address, uint8_t *data, uint32_t length)
{
	uint8_t read[xo5_read_chunk + 4];
	while (length) {
		const uint32_t count = std::min(length, xo5_read_chunk);
		uint8_t tx[xo5_read_chunk + 4] = {};
		const auto addr = xo5_flash_address(address);
		std::copy(addr.begin(), addr.end(), tx);
		spi_put(0x0b, tx, read, count + 4);
		std::memcpy(data, read + 4, count);
		data += count;
		address += count;
		length -= count;
	}
}

void Lattice::wait_machxo5_flash()
{
	const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
	do {
		uint8_t status = 0;
		spi_put(0x05, nullptr, &status, 1);
		if (!(status & 1))
			return;
		std::this_thread::sleep_for(std::chrono::microseconds(100));
	} while (std::chrono::steady_clock::now() < deadline);
	throw std::runtime_error("MachXO5-NX internal Flash busy timeout");
}

bool Lattice::detect_flash()
{
	if (_fpga_family != MACHXO5_FAMILY)
		return FlashInterface::detect_flash();
	if (!open_machxo5_flash())
		return false;
	close_machxo5_flash();
	printInfo("MachXO5-NX internal Flash: ID 0x15, 4 MiB");
	return true;
}

bool Lattice::dumpFlash(uint32_t base_addr, uint32_t len)
{
	if (_fpga_family == KEYED_SYSCONFIG_FAMILY) {
		if (_jtag->get_target_device_id() == 0x710a4043 &&
				(!len || base_addr >= avant_e70_flash_capacity || len > avant_e70_flash_capacity - base_addr)) {
			printError("Avant-E70 Flash read range exceeds 64 MiB");
			return false;
		}
		if (!prepare_flash_access())
			return false;
		bool ok = false;
		try {
			SPIFlash flash(this, false, _spif_verbose);
			const auto capacity = flash.capacity_bytes();
			if (!len || base_addr >= capacity || len > capacity - base_addr)
				throw std::runtime_error("Lattice sysCONFIG Flash read range exceeds detected capacity");
			ok = flash.dump(_filename, base_addr, len, _spif_rd_burst);
		} catch (const std::exception &error) {
			printError(error.what());
		}
		return post_flash_access() && ok;
	}
	if (_fpga_family != MACHXO5_FAMILY)
		return FlashInterface::dump(base_addr, len);
	if (!len || base_addr >= xo5_capacity || len > xo5_capacity - base_addr) {
		printError("MachXO5-NX internal Flash read range exceeds 4 MiB");
		return false;
	}

	std::vector<uint8_t> data(len);
	if (!open_machxo5_flash())
		return false;
	try {
		wait_machxo5_flash();
		read_machxo5_flash(base_addr, data.data(), len);
	} catch (...) {
		close_machxo5_flash();
		throw;
	}
	close_machxo5_flash();
	std::ofstream file(_filename, std::ios::binary);
	file.write(reinterpret_cast<const char *>(data.data()), data.size());
	file.close();
	if (!file)
		printError("MachXO5-NX could not write Flash dump file");
	return bool(file);
}

bool Lattice::program_machxo5_flash(uint32_t offset, bool unprotect)
{
	if (unprotect || (_file_extension != "bin" && _file_extension != "mcs")) {
		printError("MachXO5-NX Flash requires a raw .bin or addressed .mcs image and ordinary write access");
		return false;
	}

	std::vector<FlashDataSection> sections;
	if (_file_extension == "mcs") {
		if (offset != 0) {
			printError("MachXO5-NX .mcs uses absolute Flash addresses");
			return false;
		}
		McsParser image(_filename, false, _verbose);
		if (image.parse() != EXIT_SUCCESS)
			return false;
		sections = image.getRecords();
	} else {
		RawParser image(_filename, false);
		if (image.parse() != EXIT_SUCCESS || image.getLength() <= 0)
			return false;
		sections.emplace_back(offset);
		sections.back().append(image.getData(), image.getLength() / 8U);
	}
	std::sort(sections.begin(), sections.end(), [](const auto &a, const auto &b) {
		return a.getStartAddr() < b.getStartAddr();
	});
	uint32_t previous_end = 0;
	for (const auto &section : sections) {
		const uint32_t address = section.getStartAddr();
		if (!section.getLength() || address < previous_end || address >= xo5_capacity ||
				section.getLength() > xo5_capacity - address) {
			printError("MachXO5-NX internal Flash image overlaps or exceeds 4 MiB");
			return false;
		}
		previous_end = section.getCurrentAddr();
	}
	if (sections.empty()) {
		printError("MachXO5-NX Flash image is empty");
		return false;
	}
	if (readStatusReg() & (UINT64_C(1) << 10)) {
		printError("MachXO5-NX internal Flash write access is protected");
		return false;
	}

	if (!open_machxo5_flash())
		return false;
	bool reload = false;
	try {
		struct Block {
			std::array<uint8_t, xo5_block> data;
			bool changed = false;
		};
		std::map<uint32_t, Block> blocks;
		wait_machxo5_flash();
		for (const auto &section : sections) {
			uint32_t address = section.getStartAddr();
			for (size_t cursor = 0; cursor < section.getLength();) {
				const uint32_t base = address & ~(xo5_block - 1);
				const size_t within = address - base;
				const size_t count = std::min(xo5_block - within, section.getLength() - cursor);
				auto [it, inserted] = blocks.try_emplace(base);
				auto &block = it->second;
				if (inserted)
					read_machxo5_flash(base, block.data.data(), xo5_block);
				auto source = section.getRecord().begin() + cursor;
				auto dest = block.data.begin() + within;
				if (!std::equal(source, source + count, dest)) {
					std::copy_n(source, count, dest);
					block.changed = true;
				}
				cursor += count;
				address += count;
			}
		}
		const auto write_enable = [this]() {
			spi_put(0x06, nullptr, nullptr, 0);
			uint8_t status = 0;
			spi_put(0x05, nullptr, &status, 1);
			if ((status & 0x1f) != 0x02)
				throw std::runtime_error("MachXO5-NX internal Flash did not enable an unprotected write");
		};
		auto program_block = [&](uint32_t base, const Block &block) {
			if (!block.changed)
				return;
			const auto addr = xo5_flash_address(base);
			write_enable();
			spi_put(0xd8, addr.data(), nullptr, addr.size());
			wait_machxo5_flash();
			for (uint32_t off = 0; off < xo5_block; off += xo5_page) {
				const auto page = block.data.begin() + off;
				if (std::all_of(page, page + xo5_page, [](uint8_t v) { return v == 0xff; }))
					continue;
				uint8_t tx[xo5_page + 3];
				const auto addr = xo5_flash_address(base + off);
				std::copy(addr.begin(), addr.end(), tx);
				std::copy_n(page, xo5_page, tx + 3);
				write_enable();
				spi_put(0x02, tx, nullptr, sizeof(tx));
				wait_machxo5_flash();
			}
			std::array<uint8_t, xo5_block> verified;
			read_machxo5_flash(base, verified.data(), verified.size());
			const auto diff = std::mismatch(block.data.begin(), block.data.end(), verified.begin());
			if (diff.first != block.data.end())
				throw std::runtime_error("MachXO5-NX internal Flash verify failed at byte " +
					std::to_string(base + (diff.first - block.data.begin())));
			// The 25K layout puts the header, CFG and memory-init areas below user data.
			reload |= base < 0x2e0000 || base == 0x3f0000;
		};
		for (const auto &[base, block] : blocks)
			if (base)
				program_block(base, block);
		// Publish the primary boot jump table after verifying all referenced data.
		const auto header = blocks.find(0);
		if (header != blocks.end())
			program_block(0, header->second);
	} catch (const std::exception &error) {
		close_machxo5_flash();
		printError(error.what());
		return false;
	}
	close_machxo5_flash();
	printSuccess("MachXO5-NX internal Flash verified");
	if (!reload || _skip_reset)
		return true;
	const bool configured = loadConfiguration();
	_jtag->go_test_logic_reset();
	_jtag->flush();
	if (!configured)
		printError("MachXO5-NX REFRESH did not load the primary boot image");
	return configured;
}

bool Lattice::program_keyed_sysconfig_flash(uint32_t offset, bool unprotect)
{
	const bool is_avant = _jtag->get_target_device_id() == 0x710a4043;
	const uint32_t address_limit = is_avant ? avant_e70_flash_capacity : INT32_MAX;
	std::vector<FlashDataSection> sections;
	if (_file_extension == "mcs") {
		if (offset != 0) {
			printError("Lattice sysCONFIG .mcs uses absolute Flash addresses");
			return false;
		}
		McsParser image(_filename, false, _verbose);
		if (image.parse() != EXIT_SUCCESS)
			return false;
		sections = image.getRecords();
	} else if (_file_extension == "bin") {
		RawParser image(_filename, false);
		if (image.parse() != EXIT_SUCCESS || image.getLength() <= 0)
			return false;
		sections.emplace_back(offset);
		sections.back().append(image.getData(), image.getLength() / 8U);
	} else {
		printError("Lattice sysCONFIG Flash requires an addressed .mcs or raw Flash .bin image");
		return false;
	}
	if (sections.empty()) {
		printError("Lattice sysCONFIG Flash image is empty");
		return false;
	}
	std::sort(sections.begin(), sections.end(), [](const auto &a, const auto &b) {
		return a.getStartAddr() < b.getStartAddr();
	});
	uint32_t previous_end = 0;
	for (const auto &section : sections) {
		const uint32_t address = section.getStartAddr();
		if (!section.getLength() || address < previous_end || address >= address_limit ||
				section.getLength() > address_limit - address) {
			printError(is_avant ? "Avant-E70 image overlaps or exceeds the 64 MiB boot Flash" :
				"Certus-N2 Flash image sections overlap or exceed address space");
			return false;
		}
		previous_end = section.getCurrentAddr();
	}
	if (!prepare_flash_access())
		return false;

	bool ok = true;
	try {
		SPIFlash flash(this, unprotect, _spif_verbose);
		if (is_avant && flash.jedec_id() != 0xef4020 && flash.jedec_id() != 0xef7020)
			throw std::runtime_error("Avant-E70 expected a W25Q512JV boot Flash");
		if (previous_end > flash.capacity_bytes())
			throw std::runtime_error("Lattice sysCONFIG image exceeds detected Flash capacity");
		constexpr uint32_t sector_size = 4096;
		std::array<uint8_t, sector_size> edge;
		for (const auto &section : sections) {
			uint32_t address = section.getStartAddr();
			const auto *data = section.getRecord().data();
			uint32_t left = section.getLength();
			while (left) {
				const uint32_t tail = address % sector_size;
				const uint32_t aligned = tail ? 0 : left & ~(sector_size - 1);
				uint32_t consumed = aligned;
				uint32_t base = address;
				uint32_t length = aligned;
				const uint8_t *bytes = data;
				if (!aligned) {
					base = address - tail;
					length = sector_size;
					consumed = std::min(left, sector_size - tail);
					if (flash.read(base, edge.data(), sector_size) != 0)
						throw std::runtime_error("Lattice sysCONFIG could not read the adjacent Flash bytes");
					std::copy_n(data, consumed, edge.begin() + tail);
					bytes = edge.data();
				}
				if (flash.erase_and_prog(base, bytes, length) != 0 ||
						!flash.verify(base, bytes, length, _spif_rd_burst))
					throw std::runtime_error("Lattice sysCONFIG Flash program or verify failed");
				address += consumed;
				data += consumed;
				left -= consumed;
			}
		}
	} catch (const std::exception &error) {
		printError(error.what());
		ok = false;
	}
	return post_flash_access() && ok;
}

bool Lattice::program_flash(unsigned int offset, bool unprotect_flash)
{
	if (_fpga_family == KEYED_SYSCONFIG_FAMILY)
		return program_keyed_sysconfig_flash(offset, unprotect_flash);
	if (_fpga_family == MACHXO5_FAMILY)
		return program_machxo5_flash(offset, unprotect_flash);
	/* read ID Code 0xE0 */
	if (_verbose) {
		printf("IDCode : %x\n", idCode());
		displayReadReg(readStatusReg());
	}

	bool retval;
	if (_file_extension == "jed") {
		bool err;

		JedParser _jed(_filename, _verbose, _fpga_family == MACHXO3D_FAMILY);
		printInfo("Open file ", false);
		printSuccess("DONE");

		err = _jed.parse();
		printInfo("Parse file ", false);
		if (err == EXIT_FAILURE) {
			printError("FAIL");
			return false;
		} else {
			printSuccess("DONE");
		}
		if (_verbose)
			_jed.displayHeader();

		if (_fpga_family == MACHXO3D_FAMILY) {
			if (!program_intFlash_MachXO3D(_jed))
				return false;
			/* UFM-only writes leave the current boot selection alone. */
			if (_skip_reset || (_flash_sector != LATTICE_FLASH_CFG0 &&
					_flash_sector != LATTICE_FLASH_CFG1))
				return true;
			const bool loaded = loadConfiguration();
			if (!loaded)
				printError("MachXO3D REFRESH failed");
			_jtag->go_test_logic_reset();
			return loaded;
		}

		/* MachXO2 and MachXO3LF validate the layout before clearing SRAM. */
		if (_fpga_family != MACHXO2_FAMILY && _fpga_family != MACHXO3LF_FAMILY)
			clearSRAM();
		retval = program_intFlash(reinterpret_cast<ConfigBitstreamParser *>(&_jed));
		/* MachXO2 enters user mode after ISC_DISABLE. MachXO3LF offline
		 * programming requires a REFRESH after successful programming. */
		if (_fpga_family == MACHXO2_FAMILY)
			return retval;
		if (_fpga_family == MACHXO3LF_FAMILY) {
			if (!retval || _skip_reset)
				return retval;
			const bool loaded = loadConfiguration();
			if (!loaded)
				printError("MachXO3LF REFRESH failed");
			_jtag->go_test_logic_reset();
			return loaded;
		}

		return post_flash_access() && retval;
	} else if (_file_extension == "fea") {
		/* clear current SRAM content */
		clearSRAM();
		retval = program_fea_MachXO3D();
		return post_flash_access() && retval;
	} else if (_file_extension == "pub") {
		/* clear current SRAM content */
		clearSRAM();
		program_pubkey_MachXO3D();
	} else {
		//  machox2 + bit
		if (_file_extension == "bit" && _fpga_family == MACHXO2_FAMILY) {
			try {
				LatticeBitParser _bit(_filename, true, _verbose);
				_bit.parse();
				retval = program_intFlash(
						reinterpret_cast<ConfigBitstreamParser *>(&_bit));
			} catch (std::exception &e) {
				return false;
			}
			return post_flash_access() && retval;
		}
		/* !machXO and any file */
		return program_extFlash(offset, unprotect_flash);
	}

	return true;
}

void Lattice::program(unsigned int offset, bool unprotect_flash)
{
	bool retval = true;
	if (_mode == FLASH_MODE)
		retval = program_flash(offset, unprotect_flash);
	else if (_mode == MEM_MODE)
		retval = program_mem();
	if (!retval)
		throw std::exception();
}

/* flash mode :
 */
bool Lattice::EnableISC(uint8_t flash_mode)
{
	uint8_t cmd = ISC_ENABLE;

	if (_fpga_family == ECP3_FAMILY) {
		wr_rd(ECP3_ISC_ENABLE, NULL, 0, NULL, 0);
		_jtag->set_state(Jtag::RUN_TEST_IDLE);
		_jtag->toggleClk(5, 1);
		usleep_ecp3(20000); // 0.20s
		return true;
	}

	wr_rd(cmd, &flash_mode, 1, NULL, 0);

	_jtag->set_state(Jtag::RUN_TEST_IDLE);
	_jtag->toggleClk(1000);
	if (!pollBusyFlag())
		return false;
	if (!checkStatus(REG_STATUS_ISC_EN, REG_STATUS_ISC_EN))
		return false;
	return true;
}

bool Lattice::DisableISC()
{
	if (_fpga_family == ECP3_FAMILY) {
		/** Shift in ISC DISABLE instruction */
		_jtag->shiftIR(0x1E, 8, Jtag::RUN_TEST_IDLE);
		_jtag->toggleClk(5, 1);
		usleep_ecp3(200000);
		return true;
	}
	wr_rd(ISC_DISABLE, NULL, 0, NULL, 0);
	_jtag->set_state(Jtag::RUN_TEST_IDLE);
	if (_fpga_family == NEXUS_FAMILY || _fpga_family == MACHXO5_FAMILY) {
		_jtag->toggleClk(2);
		wr_rd(BYPASS, NULL, 0, NULL, 0);
		_jtag->set_state(Jtag::RUN_TEST_IDLE);
		_jtag->toggleClk(100);
	} else {
		_jtag->toggleClk(1000);
	}
	if (!pollBusyFlag())
		return false;
	if (!checkStatus(0, REG_STATUS_ISC_EN))
		return false;
	return true;
}

bool Lattice::EnableCfgIf()
{
	uint8_t tx_buf = 0x08;
	wr_rd(0x74, &tx_buf, 1, NULL, 0);
	_jtag->set_state(Jtag::RUN_TEST_IDLE);
	_jtag->toggleClk(1000);
	return pollBusyFlag();
}

bool Lattice::DisableCfg()
{
	uint8_t tx_buf = 0, rx_buf;
	wr_rd(0x26, &tx_buf, 1, &rx_buf, 1);
	_jtag->set_state(Jtag::RUN_TEST_IDLE);
	_jtag->toggleClk(1000);
	return true;
}

uint32_t Lattice::idCode()
{
	uint8_t device_id[4];
	const uint8_t idcode = (_fpga_family == ECP3_FAMILY) ? ECP3_IDCODE : READ_DEVICE_ID_CODE;
	wr_rd(idcode, NULL, 0, device_id, 4);
	return device_id[3] << 24 |
					device_id[2] << 16 |
					device_id[1] << 8  |
					device_id[0];
}

int Lattice::userCode()
{
	uint8_t usercode[4];
	wr_rd((_fpga_family == ECP3_FAMILY) ? ECP3_READ_USERCODE : 0xC0,
		NULL, 0, usercode, 4);
	return static_cast<uint32_t>(usercode[3]) << 24 |
					usercode[2] << 16 |
					usercode[1] << 8  |
					usercode[0];
}

bool Lattice::write_userCode(uint32_t usercode)
{
	// ! Shift in ISC PROGRAM USERCODE(0x1A) instruction
	// SIR 8   TDI  (1A);
	// SDR 32  TDI  (FFFFFFFF);
	// RUNTEST IDLE    5 TCK   2,00E-03 SEC;
	// ! Shift in READ USERCODE(0x17) instruction
	// SIR 8   TDI  (17);
	// SDR 32  TDI  (FFFFFFFF)
	//         TDO  (FFFFFFFF);
	wr_rd(ECP3_ISC_PROGRAM_USERCODE, (uint8_t *)&usercode, 4, NULL, 0);
	_jtag->set_state(Jtag::RUN_TEST_IDLE);
	_jtag->toggleClk(5, 1);
	usleep_ecp3(2000); // 2ms

	uint32_t rd_usercode = userCode();
	if (rd_usercode != usercode) {
		char message[256];
		snprintf(message, 256, "failed: 0x%08x instead of 0x%08x",
			rd_usercode, usercode);
		printError(message);
		return false;
	}
	return true;
}

bool Lattice::checkID()
{
	printf("\n");
	printf("check ID\n");
	uint8_t tx[4] = { 0 };
	wr_rd(0xE2, tx, 4, NULL, 0);
	_jtag->set_state(Jtag::RUN_TEST_IDLE);
	_jtag->toggleClk(1000);

	uint32_t reg = readStatusReg();
	displayReadReg(reg);

	tx[3] = 0x61;
	tx[2] = 0x2b;
	tx[1] = 0xd0;
	tx[0] = 0x43;
	wr_rd(0xE2, tx, 4, NULL, 0);
	_jtag->set_state(Jtag::RUN_TEST_IDLE);
	_jtag->toggleClk(1000);
	reg = readStatusReg();
	displayReadReg(reg);
	printf("%08x\n", reg);
	printf("\n");
	return true;
}

/* returns the number of bits of the Device Status Register
 * accordingly to _fpga_family
 */
int Lattice::get_statusreg_size(){
	if (_fpga_family == NEXUS_FAMILY || _fpga_family == MACHXO5_FAMILY || _fpga_family == KEYED_SYSCONFIG_FAMILY) {
		return 64;
	} else{
		return 32;
	}
}

/* feabits is MSB first
 * maybe this register too
 * or not
 */
uint64_t Lattice::readStatusReg()
{
	uint64_t reg = 0;
	uint8_t rx[8], tx[8];

	const int reg_len = get_statusreg_size() / 8;
	const uint8_t regcode = (_fpga_family == ECP3_FAMILY) ? ECP3_READ_STATUS_REGISTER : READ_STATUS_REGISTER;

	/* valgrind warn */
	memset(tx, 0, 8);
	memset(rx, 0, 8);
	wr_rd(regcode, tx, reg_len, rx, reg_len);
	_jtag->set_state(Jtag::RUN_TEST_IDLE);
	_jtag->toggleClk(1000);
	for (int i = 0; i < reg_len; ++i)
		reg |= static_cast<uint64_t>(rx[i]) << (8 * i);
	return reg;
}

bool Lattice::wr_rd(uint8_t cmd,
					uint8_t *tx, int tx_len,
					uint8_t *rx, int rx_len,
					bool verbose)
{
	int kXferLen = rx_len;
	if (tx_len > rx_len)
		kXferLen = tx_len;

	uint8_t xfer_tx[kXferLen];
	uint8_t xfer_rx[kXferLen];
	memset(xfer_tx, 0, kXferLen);
	int i;
	if (tx != NULL && tx_len > 0) {
		for (i = 0; i < tx_len; i++)
			xfer_tx[i] = tx[i];
	}

	_jtag->shiftIR(&cmd, NULL, 8, Jtag::PAUSE_IR);
	if (rx || tx) {
		_jtag->shiftDR(xfer_tx, (rx) ? xfer_rx : NULL, 8 * kXferLen,
			Jtag::PAUSE_DR);
	}
	if (rx) {
		if (verbose) {
			for (i=kXferLen-1; i >= 0; i--)
				printf("%02x ", xfer_rx[i]);
			printf("\n");
		}
		for (i = 0; i < rx_len; i++)
			rx[i] = (xfer_rx[i]);
	}
	return true;
}

#define REG_ENTRY(_description, _offset, _size, ...) \
	{_description, _offset, _size, {__VA_ARGS__}}

const std::map<int, std::map<std::string, std::list<Lattice::reg_struct_t>>> Lattice::reg_content = {
	{ECP3_FAMILY, {
		{"StatusRegister", std::list<reg_struct_t>{
			REG_ENTRY("CRC Error",            0, 1, {0, "OK"}, {1, "KO"}),
			REG_ENTRY("ID Verify failed",     1, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("Invalid Command",      2, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("SPIm Mode Error",      3, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("Device locked",        4, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("Key Fire",             5, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("Alignement Preamble",  6, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("Encryption Preamble",  7, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("Std Preamble",         8, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("HFC",                  9, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("Memory Cleared",      15, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("Device Secured",      16, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("Device Configured",   17, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("Non-JTAG Mode",       18, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("ReadBack Mode",       19, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("Bypass Mode",         20, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("Flow Trough",         21, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("Configuration Mode",  22, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("Transparent Mode",    23, 1, {0, "No"}, {1, "Yes"}),
		}},
	}},
	{NEXUS_FAMILY, {
		{"StatusRegister", std::list<reg_struct_t>{
			REG_ENTRY("Transparent Mode",        0, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("Cfg Target Select",       1, 3,
				{0, "SRAM array"},
				{1, "EFUSE Normal"},
				{2, "EFUSE Pseudo;"},
				{3, "EFUSE Safe"}),
			REG_ENTRY("JTAG Active",             4, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("PWD Protection",          5, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("OTP",                     6, 1, {0, "No"}, {1, "Yes"}),
			/* [7] Reserved */
			REG_ENTRY("DONE",                    8, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("ISC Enable",              9, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("Write Enable",           10, 1,
				{0, "Not Writable"}, {1, "Writable"}),
			REG_ENTRY("Read Enable",            11, 1,
				{0, "Not Readable"}, {1, "Readable"}),
			REG_ENTRY("Busy Flag",              12, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("Fail Flag",              13, 1, {0, "No"}, {1, "Yes"}),
			/* [14] Reserved */
			REG_ENTRY("Decrypt Only",           15, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("PWD Enable",             16, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("PWD All",                17, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("CID EN",                 18, 1, {0, "No"}, {1, "Yes"}),
			/* [19] Unused */
			/* [20] Reserved */
			REG_ENTRY("Encrypt Preamble",       21, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("STD Preamble",           22, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("SPIm Fail 1",            23, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("BSE Error Code",         24, 4,
				{ 0, "No error"},
				{ 1, "ID error"},
				{ 2, "CMD error - illegal command detected"},
				{ 3, "CRC error"},
				{ 4, "PRMB error - preamble error.         "},
				{ 5, "ABRT error - configuration is aborted"},
				{ 6, "OVFL error - data overflow error.     "},
				{ 7, "SDM error - bitstream pass the size of the SRAM array"},
				{ 8, "Authentication Error1"},
				{ 9, "Authentication Setup Error1"},
				{10, "Bitstream Engine Timeout Error"}),
			REG_ENTRY("Execution Error",        28, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("ID Error",               29, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("Invalid Command",        30, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("WDT Busy",               31, 1, {0, "No"}, {1, "Yes"}),
			/* [32] Reserved */
			REG_ENTRY("Dry Run DONE",           33, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("BSE Error 1 Code",       34, 4,
				{ 0, "No error"},
				{ 1, "ID error"},
				{ 2, "CMD error - illegal command detected"},
				{ 3, "CRC error"},
				{ 4, "PRMB error - preamble error"},
				{ 5, "ABRT error - configuration is aborted"},
				{ 6, "OVFL error - data overflow error"},
				{ 7, "SDM error - bitstream pass the size of the SRAM array"},
				{ 8, "Authentication Error1"},
				{ 9, "Authentication Setup Error1"},
				{10, "Bitstream Engine Timeout Error"}),
			REG_ENTRY("Bypass Mode",            38, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("Flow Through Mode",      39, 1, {0, "No"}, {1, "Yes"}),
			/* [40-41] Reserved */
			REG_ENTRY("SFDP Timeout",           42, 1, {0, "No"},  {1, "Yes"}),
			REG_ENTRY("Key Destroy Pass",       43, 1, {0, "No"},  {1, "Yes"}),
			REG_ENTRY("INITN",                  44, 1, {0, "Low"}, {1, "High"}),
			REG_ENTRY("I3C Parity Error 2",     45, 1, {0, "No"},  {1, "Yes"}),
			REG_ENTRY("INIT Bus ID Error",      46, 1, {0, "No"},  {1, "Yes"}),
			REG_ENTRY("I3C Parity Error 1",     47, 1, {0, "No"},  {1, "Yes"}),

			REG_ENTRY("Authentication Mode",    48, 2,
				{0, "No Auth"},
				{1, "ECDSA"},
				{2, "HMAC"},
				{3, "No Auth"}),
			REG_ENTRY("Authentication Done",    50, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("Dry Run Auth Done",      51, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("JTAG Locked",            52, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("SSPI Locked",            53, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("I2C/I3C Locked",         54, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("PUB Read Lock",          55, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("PUB Write Lock",         56, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("FEA Read Lock",          57, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("FEA Write Lock",         58, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("AES Read Lock",          59, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("AES Write Lock",         60, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("PWD Read Lock",          61, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("PWD Write Lock",         62, 1, {0, "No"}, {1, "Yes"}),
			REG_ENTRY("Global Lock",            63, 1, {0, "No"}, {1, "Yes"}),
		}},
	}},
};

void Lattice::displayReadReg(uint64_t dev)
{
	if (_fpga_family == MACHXO5_FAMILY) {
		printf("MachXO5-NX status: 0x%016" PRIx64 " DONE=%u BUSY=%u FAIL=%u BSE=%u\n",
			dev, unsigned((dev >> 8) & 1), unsigned((dev >> 12) & 1),
			unsigned((dev >> 13) & 1), unsigned((dev >> 24) & 0xf));
		return;
	}
	if (_fpga_family == ECP3_FAMILY || _fpga_family == NEXUS_FAMILY) {
		auto rc = reg_content.find(_fpga_family);
		if (rc == reg_content.end()) {
			printError("Unknown family");
			return;
		}
		auto reg = rc->second.find("StatusRegister");
		if (reg == rc->second.end()) {
			printError("Unknown register StatusRegister");
			return;
		}

		std::stringstream raw_val;
		raw_val << "0x" << std::hex << dev;
		printSuccess("Register raw value: " + raw_val.str());

		const std::list<reg_struct_t> &regs = reg->second;
		for (reg_struct_t r: regs) {
			uint8_t offset = r.offset;
			uint8_t size = r.size;
			uint32_t mask = (1 << size) - 1;
			uint32_t val = (dev >> offset) & mask;
			std::stringstream ss, desc;
			desc << r.description;
			ss << std::setw(20) << std::left << r.description;
			if (r.reg_cnt.size() != 0) {
				ss << r.reg_cnt[val];
			} else {
				std::stringstream hex_val;
				hex_val << "0x" << std::hex << val;
				ss << hex_val.str();
			}

			printInfo(ss.str());
		}
		return;
	}

	uint8_t err;
	printf("displayReadReg\n");
	if (dev & 1<<0) printf("\tTRAN Mode\n");
	printf("\tConfig Target Selection : %" PRIx64 "\n", (dev >> 1) & 0x07);
	if (dev & 1<<4) printf("\tJTAG Active\n");
	if (dev & 1<<5) printf("\tPWD Protect\n");
	if (dev & 1<<6) printf("\tOTP\n");
	if (dev & 1<<7) printf("\tDecrypt Enable\n");
	if (dev & REG_STATUS_DONE) printf("\tDone Flag\n");
	if (dev & REG_STATUS_ISC_EN) printf("\tISC Enable\n");
	if (dev & 1 << 10) printf("\tWrite Enable\n");
	if (dev & 1 << 11) printf("\tRead Enable\n");
	if (dev & REG_STATUS_BUSY) printf("\tBusy Flag\n");
	if (dev & REG_STATUS_FAIL) printf("\tFail Flag\n");
	if (dev & 1 << 14) printf("\tFFEA OTP\n");
	if (dev & 1 << 15) printf("\tDecrypt Only\n");
	if (dev & 1 << 16) printf("\tPWD Enable\n");
	if (dev & 1 << 17) printf("\tUFM OTP\n");
	if (dev & 1 << 18) printf("\tASSP\n");
	if (dev & 1 << 19) printf("\tSDM Enable\n");
	if (dev & 1 << 20) printf("\tEncryption PreAmble\n");
	if (dev & 1 << 21) printf("\tStd PreAmble\n");
	if (dev & 1 << 22) printf("\tSPIm Fail1\n");
	err = (dev >> 23)&0x07;

	printf("\tBSE Error Code\n");
	printf("\t\t");
	switch (err) {
		case 0:
			printf("No err\n");
			break;
		case 1:
			printf("ID ERR\n");
			break;
		case 2:
			printf("CMD ERR\n");
			break;
		case 3:
			printf("CRC ERR\n");
			break;
		case 4:
			printf("Preamble ERR\n");
			break;
		case 5:
			printf("Abort ERR\n");
			break;
		case 6:
			printf("Overflow ERR\n");
			break;
		case 7:
			printf("SDM EOF\n");
			break;
		case 8:
			printf("Authentication ERR\n");
			break;
		case 9:
			printf("Authentication Setup ERR\n");
			break;
		case 10:
			printf("Bitstream Engine Timeout ERR\n");
			break;
		default:
			printf("unknown error: %x\n", err);
	}

	if (dev & REG_STATUS_EXEC_ERR) printf("\tEXEC Error\n");
	if ((dev >> 27) & 0x01) printf("\tDevice failed to verify\n");
	if ((dev >> 28) & 0x01) printf("\tInvalid Command\n");
	if ((dev >> 29) & 0x01) printf("\tSED Error\n");
	if ((dev >> 30) & 0x01) printf("\tBypass Mode\n");
	if ((dev >> 31) & 0x01) printf("\tFT Mode\n");
}

bool Lattice::pollBusyFlag(bool verbose)
{
	if (_fpga_family == MACHXO5_FAMILY) {
		const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
		do {
			uint8_t busy = 0;
			_jtag->shiftIR(READ_BUSY_FLAG, 8, Jtag::RUN_TEST_IDLE);
			_jtag->shiftDR(nullptr, &busy, 1, Jtag::RUN_TEST_IDLE);
			if (!(busy & 1))
				return true;
			std::this_thread::sleep_for(std::chrono::microseconds(100));
		} while (std::chrono::steady_clock::now() < deadline);
		printError("MachXO5-NX configuration busy timeout");
		return false;
	}
	uint8_t rx;
	int timeout = 0;
	do {
		wr_rd(READ_BUSY_FLAG, NULL, 0, &rx, 1);
		_jtag->set_state(Jtag::RUN_TEST_IDLE);
		_jtag->toggleClk(1000);
		if (verbose)
			printf("pollBusyFlag :%02x\n", rx);
		if (timeout == 100000000){
			std::cerr << "timeout" << std::endl;
			return false;
		} else {
			timeout++;
		}
	} while (rx != 0);

	return true;
}

bool Lattice::flashEraseAll()
{
	return flashErase(0xf);
}

bool Lattice::flashErase(uint32_t  mask)
{
	if (_fpga_family == MACHXO3D_FAMILY) {
		uint8_t tx[2] = {
			(uint8_t)((mask >> 8) & 0xff),
			(uint8_t)((mask >> 16) & 0xff)
		};
		wr_rd(FLASH_ERASE, tx, 2, NULL, 0);
	} else if (_fpga_family == NEXUS_FAMILY || _fpga_family == MACHXO5_FAMILY) {
		// Both Nexus ISC_ERASE registers are 16 bits (FPGA-TN-02099/02271).
		uint8_t tx[2] = {static_cast<uint8_t>(mask), static_cast<uint8_t>(mask >> 8)};
		wr_rd(FLASH_ERASE, tx, 2, NULL, 0);
	} else if (_fpga_family == ECP3_FAMILY) {
		wr_rd(ECP3_ISC_ERASE, NULL, 0, NULL, 0);
		_jtag->set_state(Jtag::RUN_TEST_IDLE);
		_jtag->toggleClk(5, 1);
		usleep_ecp3(2000000);  // 2s
		return true;
	} else {
		uint8_t tx[1] = {(uint8_t)(mask & 0xff)};
		wr_rd(FLASH_ERASE, tx, 1, NULL, 0);
	}
	_jtag->set_state(Jtag::RUN_TEST_IDLE);
	if (_fpga_family == NEXUS_FAMILY) {
		_jtag->toggleClk(100);
		usleep_ecp3(1000000);
	} else if (_fpga_family == MACHXO5_FAMILY) {
		_jtag->toggleClk(1);
		_jtag->flush();
		// FPGA-TN-02271, Table 6.5: LFMXO5-25 SRAM erase is 1.92 ms.
		std::this_thread::sleep_for(std::chrono::milliseconds(2));
	} else {
		_jtag->toggleClk(1000);
	}

	if (!pollBusyFlag())
		return false;

	if (!checkStatus(0, REG_STATUS_FAIL))
		return false;

	return true;
}

bool Lattice::flashProg(uint32_t start_addr, const std::string &name, std::vector<std::string> data)
{
	(void)start_addr;
	ProgressBar progress("Writing " + name, data.size(), 50, _quiet);
	for (uint32_t line = 0; line < data.size(); line++) {
		wr_rd(PROG_CFG_FLASH, (uint8_t *)data[line].c_str(),
				16, NULL, 0);
		_jtag->set_state(Jtag::RUN_TEST_IDLE);
		_jtag->toggleClk(1000);
		progress.display(line);
		if (pollBusyFlag() == false)
			return false;
	}
	progress.done();
	return true;
}

bool Lattice::Verify(std::vector<std::string> data, bool unlock)
{
	if (unlock)
		EnableISC(0x08);

	wr_rd(RESET_CFG_ADDR, NULL, 0, NULL, 0);

	_jtag->set_state(Jtag::RUN_TEST_IDLE);
	_jtag->toggleClk(1000);

	const bool verified = verifyFlashPages(data, REG_CFG_FLASH);
	if (unlock)
		DisableISC();
	return verified;
}

bool Lattice::verifyFlashPages(const std::vector<std::string> &data, uint8_t command)
{
	uint8_t tx_buf[16] = {}, rx_buf[16];
	_jtag->shiftIR(&command, NULL, 8, Jtag::PAUSE_IR);

	const auto idle = (_fpga_family == MACHXO2_FAMILY || _fpga_family == MACHXO3LF_FAMILY ||
			_fpga_family == MACHXO3D_FAMILY) ?
		std::max(2U, (_jtag->getClkFreq() + 999999U) / 1000000U) : 2U;
	bool failure = false;
	ProgressBar progress("Verifying", data.size(), 50, _quiet);
	for (size_t line = 0;  line< data.size(); line++) {
		_jtag->set_state(Jtag::RUN_TEST_IDLE);
		_jtag->toggleClk(idle);
		_jtag->shiftDR(tx_buf, rx_buf, 16*8, Jtag::PAUSE_DR);
		for (size_t i = 0; i < data[line].size(); i++) {
			if (rx_buf[i] != (unsigned char)data[line][i]) {
				printf("%3zu %3zu %02x -> %02x\n", line, i,
						rx_buf[i], (unsigned char)data[line][i]);
				failure = true;
			}
		}
		if (failure) {
			printf("Verify Failure\n");
			break;
		}
		progress.display(line);
	}
	if (failure)
		progress.fail();
	else
		progress.done();

	return !failure;
}

uint64_t Lattice::readFeaturesRow()
{
	uint8_t tx_buf[8];
	uint8_t rx_buf[8];
	uint64_t reg = 0;
	memset(tx_buf, 0, 8);
	wr_rd(READ_FEATURE_ROW, tx_buf, 8, rx_buf, 8);
	for (int i = 0; i < 8; i++)
		reg |= ((uint64_t)rx_buf[i] << (i*8));
	return reg;
}

uint16_t Lattice::readFeabits()
{
	uint8_t rx_buf[2];
	wr_rd(READ_FEABITS, NULL, 0, rx_buf, 2);
	_jtag->set_state(Jtag::RUN_TEST_IDLE);
	_jtag->toggleClk(1000);

	return rx_buf[0] | (((uint16_t)rx_buf[1]) << 8);
}

bool Lattice::writeFeaturesRow(uint64_t features, bool verify)
{
	uint8_t tx_buf[8];
	for (int i=0; i < 8; i++)
		tx_buf[i] = ((features >> (i*8)) & 0x00ff);
	wr_rd(PROG_FEATURE_ROW, tx_buf, 8, NULL, 0);
	_jtag->set_state(Jtag::RUN_TEST_IDLE);
	_jtag->toggleClk(1000);
	if (!pollBusyFlag())
		return false;
	if (verify)
		return (features == readFeaturesRow()) ? true : false;
	return true;
}

bool Lattice::writeFeabits(uint16_t feabits, bool verify)
{
	uint8_t tx_buf[2] = {(uint8_t)(feabits&0x00ff),
							(uint8_t)(0x00ff & (feabits>>8))};

	wr_rd(PROG_FEABITS, tx_buf, 2, NULL, 0);
	_jtag->set_state(Jtag::RUN_TEST_IDLE);
	_jtag->toggleClk(1000);
	if (!pollBusyFlag())
		return false;
	if (verify)
		return (feabits == readFeabits()) ? true : false;
	return true;
}

bool Lattice::writeProgramDone()
{
	wr_rd(PROG_DONE, NULL, 0, NULL, 0);
	_jtag->set_state(Jtag::RUN_TEST_IDLE);
	_jtag->toggleClk(1000);
	if (!pollBusyFlag())
		return false;
	if (!checkStatus(REG_STATUS_DONE, REG_STATUS_DONE))
		return false;
	return true;
}

bool Lattice::loadConfiguration()
{
	wr_rd(REFRESH, NULL, 0, NULL, 0);
	_jtag->set_state(Jtag::RUN_TEST_IDLE);
	_jtag->toggleClk(1000);
	if (!pollBusyFlag())
		return false;
	uint64_t mask = REG_STATUS_DONE;
	if (_fpga_family == MACHXO3LF_FAMILY)
		mask |= REG_STATUS_FAIL | REG_STATUS_CNF_CHK_MASK;
	else if (_fpga_family == MACHXO3D_FAMILY)
		mask |= REG_STATUS_FAIL | REG_STATUS_MACHXO3D_CNF_CHK_MASK;
	else if (_fpga_family == NEXUS_FAMILY)
		mask |= REG_STATUS_FAIL | REG_STATUS_BUSY | REG_NEXUS_STATUS_BSE_ERR_MASK;
	else if (_fpga_family == MACHXO5_FAMILY)
		mask |= REG_STATUS_FAIL | REG_STATUS_BUSY | REG_NEXUS_STATUS_BSE_ERR_MASK
			| (UINT64_C(7) << 28) | (UINT64_C(1) << 23);
	if (!checkStatus(REG_STATUS_DONE, mask))
		return false;
	return true;
}

uint16_t Lattice::getUFMStartPageFromJEDEC(JedParser *_jed, int id)
{
	/* In general, Lattice tools try to fill UFM from the highest
	page to lowest. JEDEC files will give a starting bit offset. */
	uint32_t bit_offset = _jed->offset_for_section(id);
	/* Convert to starting page, relative to Configuration Flash's page 0.
	For 7000 parts only, first UFM page starts 16 bytes (1 page) after
		the last Configuration Flash page, based on looking at
		Diamond-generated JEDECs.

		For all other parts, the first UFM page immediately follows the last
		Configuration Flash page. */
	uint16_t raw_page_offset = bit_offset / 128;

	/* Raw page offsets won't overlap- see Lattice TN-02155, page 49. So we
	can uniquely determine which part type we're targeting from the UFM start
	addres.
	TODO: In any case, JEDEC files don't carry part information. Verify against
	IDCODE read previously? */

	if(raw_page_offset > 9211) {
		return raw_page_offset - 9211 - 1; // 7000
	} else if(raw_page_offset > 5758) {
		return raw_page_offset - 5758; // 4000, 2000U
	} else if(raw_page_offset > 3198) {
		return raw_page_offset - 3198; // 2000, 1200U
	} else if(raw_page_offset > 2175) {
		return raw_page_offset - 2175; // 1200, 640U
	} else if(raw_page_offset > 1151) {
		return raw_page_offset - 1151; // 640
	} else {
		// 256- We should bail if we get here! No UFM!
		return 0xffff;
	}
}

/* ------------------ */
/* SPI implementation */
/* ------------------ */

int Lattice::spi_put(uint8_t cmd, const uint8_t *tx, uint8_t *rx, uint32_t len)
{
	const bool delayed_rx = rx && _fpga_family == ECP3_FAMILY;
	const uint32_t xfer_len = len + 1 + (delayed_rx ? 1 : 0);
	resize_spi_buffers(xfer_len);
	const uint32_t xfer_bit_len = (len + 1) * 8 + (delayed_rx ? 1 : 0);

	uint8_t *jtx = _spi_tx_buf.data();
	uint8_t *jrx = _spi_rx_buf.data();

	memset(jrx, 0, xfer_len);
	memset(jtx, 0, xfer_len);

	jtx[0] = LatticeBitParser::reverseByte(cmd);

	if (tx) {
		for (uint32_t i=0; i < len; i++)
			jtx[i+1] = LatticeBitParser::reverseByte(tx[i]);
	}

	/* send first already stored cmd,
	 * in the same time store each byte
	 * to next
	 */
	_jtag->shiftDR(jtx, (rx)? jrx : NULL, xfer_bit_len);

	if (rx) {
		if (_fpga_family == ECP3_FAMILY) {
			for (uint32_t i = 0; i < len; ++i) {
				const uint8_t tmp = LatticeBitParser::reverseByte((jrx[i+1] >> 1) & 0x7f);
				rx[i] = tmp | (jrx[i + 2] & 0x01);
			}
		} else {
			for (uint32_t i = 0; i < len; i++)
				rx[i] = LatticeBitParser::reverseByte(jrx[i+1]);
		}
	}
	return 0;
}

int Lattice::spi_wait(uint8_t cmd, uint8_t mask, uint8_t cond,
		uint32_t timeout, bool verbose)
{
	uint8_t rx[2];
	uint8_t dummy[2] = {0xff};
	uint8_t tmp;
	uint8_t tx = LatticeBitParser::reverseByte(cmd);
	uint32_t count = 0;
	uint32_t nb_byte = (_fpga_family == ECP3_FAMILY) ? 2 : 1;

	/* CS is low until state goes to EXIT1_IR
	 * so manually move to state machine to stay is this
	 * state as long as needed
	 */
	_jtag->shiftDR(&tx, NULL, 8, Jtag::SHIFT_DR);

	do {
		_jtag->shiftDR(dummy, rx, 8 * nb_byte, Jtag::SHIFT_DR);
		if (_fpga_family == ECP3_FAMILY)
			tmp = LatticeBitParser::reverseByte(rx[0] >> 1) | (rx[1] & 0x01);
		else
			tmp = (LatticeBitParser::reverseByte(rx[0]));
		count++;
		if (count == timeout){
			printf("timeout: %x %x %u\n", tmp, rx[0], count);
			break;
		}

		if (verbose) {
			printf("%x %x %x %u\n", tmp, mask, cond, count);
		}
	} while ((tmp & mask) != cond);
	_jtag->shiftDR(dummy, rx, 8, Jtag::RUN_TEST_IDLE);
	if (count == timeout) {
		printf("%x\n", tmp);
		std::cout << "wait: Error" << std::endl;
		return -ETIME;
	}
	return 0;
}

/*************************** MODS FOR ECP3 ************************************/

void Lattice::usleep_ecp3(uint64_t us_time)
{
	const uint32_t clk_period = 1e9/static_cast<float>(_jtag->getClkFreq());
	const uint32_t clk_len = (us_time * 1000) / clk_period;
	_jtag->toggleClk(clk_len, 0); // 0.5s
}

/*************************** MODS FOR MacXO3D *********************************/

bool Lattice::programFeatureRow_MachXO3D(uint8_t* feature_row)
{
	uint8_t tx[16] = { 0 };
	uint8_t rx[15] = { 0 };

	for (int i = 0; i < 12; i++)
		tx[i] = feature_row[i];

	if (_verbose) {
		printf("\tProgramming feature row: [0x");
		for (int i = 11; i >= 0; i--) {
			printf("%02x", feature_row[i]);
		}
		printf("]\n");
	}

	wr_rd(PROG_FEATURE_ROW, tx, 16, NULL, 0);
	_jtag->set_state(Jtag::RUN_TEST_IDLE);
	_jtag->toggleClk(2);

	wr_rd(0xff, NULL, 0, NULL, 0);
	if (!pollBusyFlag())
		return false;

	if (_verbose || _verify) {
		wr_rd(READ_FEATURE_ROW, NULL, 0, rx, 15);
		_jtag->set_state(Jtag::RUN_TEST_IDLE);
		_jtag->toggleClk(2);
	}

	if (_verbose) {
		printf("\tReadback Feature Row: [0x");
		for(int i = 11; i >= 0; i--) {
			printf("%02x", rx[i]);
		}
		printf("]\n");
	}

	if (_verify) {
		for(int i = 0; i < 15; i++) {
			if (feature_row[i] != rx[i]) {
				printf("\tVerify Failed...\n");
				return false;
			}
		}
	}

	return true;
}

bool Lattice::programFeabits_MachXO3D(uint32_t feabits)
{
	uint8_t tx[4] = { 0 };
	uint8_t rx[5] = { 0 };

	memset(tx, 0, sizeof(tx));
	for (int i = 0; i < 4; i++) {
		tx[i] = (feabits >> (8*i)) & 0xff;
	}

	if (_verbose) {
		printf("\tProgramming FEAbits: [0x");
		for (int i = 3; i >= 0; i--) {
			printf("%02x", tx[i]);
		}
		printf("]\n");
	}

	wr_rd(PROG_FEABITS, tx, 4, NULL, 0);
	_jtag->set_state(Jtag::RUN_TEST_IDLE);
	_jtag->toggleClk(2);

	wr_rd(0xff, NULL, 0, NULL, 0);
	if (!pollBusyFlag())
		return false;

	if (_verbose || _verify) {
		wr_rd(READ_FEABITS, NULL, 0, rx, 5);
		_jtag->set_state(Jtag::RUN_TEST_IDLE);
		_jtag->toggleClk(2);
	}

	if (_verbose) {
		printf("\tReadback Feabits: [0x");
		for(int i = 4; i >= 0; i--) {
			printf("%02x", rx[i]);
		}
		printf("]\n");
	}

	if (_verify) {
		for(int i = 0; i < 4; i++) {
			if (((feabits >> (8*i)) & 0xff) != rx[i]) {
				printf("\tVerify Failed...\n");
				return false;
			}
		}
	}

	return true;
}

bool Lattice::programPubKey_MachXO3D(uint8_t* pubkey)
{
	uint8_t rxkey[PUBKEY_LENGTH_BYTES] = { 0 };
	uint8_t tx[16];
	int i;

	if (_verbose) {
		printf("\tProgramming ECDSA PubKey: [");
		for (i = 0; i < PUBKEY_LENGTH_BYTES; i++) {
			printf("%02x", pubkey[i]);
		}
		printf("]\n");
	}

	for(i = 0; i < 16; i++) {
		tx[i] = pubkey[63 - i];
	}
	wr_rd(PROG_ECDSA_PUBKEY0, tx, 16, NULL, 0);
	_jtag->set_state(Jtag::RUN_TEST_IDLE);
	_jtag->toggleClk(2);

	wr_rd(0xff, NULL, 0, NULL, 0);
	if (!pollBusyFlag())
		return false;

	for(i = 0; i < 16; i++) {
		tx[i] = pubkey[47 - i];
	}
	wr_rd(PROG_ECDSA_PUBKEY1, tx, 16, NULL, 0);
	_jtag->set_state(Jtag::RUN_TEST_IDLE);
	_jtag->toggleClk(2);

	wr_rd(0xff, NULL, 0, NULL, 0);
	if (!pollBusyFlag())
		return false;

	for(i = 0; i < 16; i++) {
		tx[i] = pubkey[31 - i];
	}
	wr_rd(PROG_ECDSA_PUBKEY2, tx, 16, NULL, 0);
	_jtag->set_state(Jtag::RUN_TEST_IDLE);
	_jtag->toggleClk(2);

	wr_rd(0xff, NULL, 0, NULL, 0);
	if (!pollBusyFlag())
		return false;

	for(i = 0; i < 16; i++) {
		tx[i] = pubkey[15 - i];
	}
	wr_rd(PROG_ECDSA_PUBKEY3, tx, 16, NULL, 0);
	_jtag->set_state(Jtag::RUN_TEST_IDLE);
	_jtag->toggleClk(2);

	wr_rd(0xff, NULL, 0, NULL, 0);
	if (!pollBusyFlag())
		return false;

	if (_verbose || _verify) {
		/* read the current feature row */
		wr_rd(READ_ECDSA_PUBKEY0, NULL, 0, rxkey, 16);
		_jtag->set_state(Jtag::RUN_TEST_IDLE);
		_jtag->toggleClk(2);

		wr_rd(READ_ECDSA_PUBKEY1, NULL, 0, rxkey + 16, 16);
		_jtag->set_state(Jtag::RUN_TEST_IDLE);
		_jtag->toggleClk(2);

		wr_rd(READ_ECDSA_PUBKEY2, NULL, 0, rxkey + 32, 16);
		_jtag->set_state(Jtag::RUN_TEST_IDLE);
		_jtag->toggleClk(2);

		wr_rd(READ_ECDSA_PUBKEY3, NULL, 0, rxkey + 48, 16);
		_jtag->set_state(Jtag::RUN_TEST_IDLE);
		_jtag->toggleClk(2);
	}

	if (_verbose) {
		printf("Readback PubKey: [");
		for (i=PUBKEY_LENGTH_BYTES-1; i >= 0; i--) {
			printf("%02x", rxkey[i]);
			if (i && (i%16 == 0)) printf(" ");
		}
		printf("]\n");
	}

	if (_verify) {
		for (int i = 0; i < PUBKEY_LENGTH_BYTES; i++) {
			if (pubkey[i] != rxkey[PUBKEY_LENGTH_BYTES - i - 1]) {
				printf("\tVerify Failed...\n");
				return false;
			}
		}
	}

	return true;
}

bool Lattice::program_fea_MachXO3D()
{
	bool err;
	uint8_t rx[15] = { 0 };
	uint8_t tx[16] = { 0 };
	bool same = true;

	FeaParser _fea(_filename, _verbose);
	printInfo("Open file: ", false);
	printSuccess("DONE");

	err = _fea.parse();
	printInfo("Parse file: ", false);
	if (err == EXIT_FAILURE) {
		printError("FAIL");
		return false;
	} else {
		printSuccess("DONE");
	}
	if (_verbose)
		_fea.displayHeader();

	/* bypass */
	wr_rd(ISC_NOOP, NULL, 0, NULL, 0);
	/* ISC Enable 0xC6 with operand of 0x08 (Enable Offline mode) */
	printInfo("Enable configuration: ", false);
	if (!EnableISC(0x08)) {
		printError("FAIL");
		displayReadReg(readStatusReg());
		return false;
	} else {
		printSuccess("DONE");
	}

	/* read the current feature row */
	wr_rd(READ_FEATURE_ROW, NULL, 0, rx, 12);
	_jtag->set_state(Jtag::RUN_TEST_IDLE);
	_jtag->toggleClk(2);

	if (_verbose) {
		printf("Read Feature Row: [0x");
		for(int i = 11; i >= 0; i--) {
			printf("%02x", rx[i]);
		}
		printf("]\n");
	}

	uint8_t* feature_row = (uint8_t*)_fea.featuresRow();
	for (int i = 0; i < 12; i++) {
		if (feature_row[i] != rx[i])
			same = false;
	}

	/* read the current FEAbits */
	uint32_t feabits = _fea.feabits();
	wr_rd(READ_FEABITS, NULL, 0, rx, 6);
	_jtag->set_state(Jtag::RUN_TEST_IDLE);
	_jtag->toggleClk(2);

	if (_verbose) {
		printf("Read Feabits: [0x");
		for(int i = 4; i >= 0; i--) {
			printf("%02x", rx[i]);
		}
		printf("]\n");
	}

	for (int i = 0; i < 4; i++) {
		if ((feabits >> (i * 8) & 0xff) != rx[i])
			same = false;
	}

	printf("Feature Row / Feabits Compare: %s\n", same ? "Same" : "Different");
	if (same == false) {
		/* LSC_INIT_ADDRESS */
		tx[0] = (uint8_t)((FLASH_SEC_FEA >> 8) & 0xff);
		tx[1] = (uint8_t)((FLASH_SEC_FEA >> 16) & 0xff);
		if (_verbose)
			printf("Selected address (I): 0x%x 0x%x\n", tx[0], tx[1]);
		wr_rd(RESET_CFG_ADDR, tx, 2, NULL, 0);

		/* ISC ERASE */
		printInfo("Flash erase: ", false);
		if (flashErase(FLASH_SEC_FEA) == false) {
			printError("FAIL");
			return false;
		} else {
			printSuccess("DONE");
		}

		/* FEATURE Row */
		printInfo("Program Feature Row: ", true);
		if (!programFeatureRow_MachXO3D(feature_row)) {
			printError("FAIL");
			return false;
		} else {
			printSuccess("DONE");
		}

		/* FEAbits */
		printInfo("Program FEAbits: ", true);
		if (!programFeabits_MachXO3D(feabits)) {
			printError("FAIL");
			return false;
		} else {
			printSuccess("DONE");
		}
	}

	/* ISC program done 0x5E */
	printInfo("Write program Done: ", false);
	if (writeProgramDone() == false) {
		printError("FAIL");
		return false;
	} else {
		printSuccess("DONE");
	}

	/* bypass */
	wr_rd(ISC_NOOP, NULL, 0, NULL, 0);

	/* disable configuration mode */
	printInfo("Disable configuration: ", false);
	if (!DisableISC()) {
		printError("FAIL");
		return false;
	} else {
		printSuccess("DONE");
	}

	return true;
}

bool Lattice::program_intFlash_MachXO3D(JedParser &jed)
{
	struct Sector {
		unsigned address_id;
		uint32_t mask;
		size_t pages;
	};
	struct Section {
		unsigned sector;
		size_t page;
		std::vector<std::string> data;
	};
	const bool small = _jtag->get_target_device_id() == 0x012e2043;
	const size_t cfg_pages = small ? 5758 : 12541;
	const size_t ufm_pages = small ? 767 : 3582;
	/* Diamond's 9400 files include one extra CFG row before UFM. */
	const size_t ufm_base = small ? cfg_pages : cfg_pages + 1;
	const Sector sectors[] = {
		{FLASH_SET_ADDR_CFG0, FLASH_SEC_CFG0, cfg_pages},
		{FLASH_SET_ADDR_CFG1, FLASH_SEC_CFG1, cfg_pages},
		{FLASH_SET_ADDR_UFM0, FLASH_SEC_UFM0, ufm_pages},
		{FLASH_SET_ADDR_UFM1, FLASH_SEC_UFM1, ufm_pages},
		{FLASH_SET_ADDR_UFM2, FLASH_SEC_UFM2, 1150},
		{FLASH_SET_ADDR_UFM3, FLASH_SEC_UFM3, 191}
	};
	const auto invalid = []() {
		printError("Invalid MachXO3D JEDEC page layout for the selected sector");
		return false;
	};
	if (_flash_sector < LATTICE_FLASH_CFG0 || _flash_sector > LATTICE_FLASH_UFM3 ||
			jed.get_fuse_count() <= 0)
		return invalid();

	const unsigned selected = _flash_sector - LATTICE_FLASH_CFG0;
	const bool is_cfg = selected < 2;
	const unsigned user_sector = is_cfg ? selected + 2 : selected;
	std::vector<Section> sections;
	size_t bank_base = 0;
	bool have_cfg = false;
	uint32_t erase_mask = 0;

	for (size_t i = 0; i < jed.nb_section(); ++i) {
		const auto note = jed.noteForSection(i);
		const auto offset = jed.offset_for_section(i);
		auto data = jed.data_for_section(i);
		if (note == "SED_CRC" && jed.len_for_section(i) == 32)
			continue;

		if (offset % 128 || data.empty() ||
				static_cast<size_t>(jed.len_for_section(i)) != data.size() * 128 ||
				std::any_of(data.begin(), data.end(), [](const std::string &row) {
					return row.size() != 16;
				}))
			return invalid();

		const bool user_data = note.compare(0, 16, "USER MEMORY DATA") == 0;
		const bool padding = note == "END CONFIG DATA";
		const bool ebr = note == "EBR_INIT DATA";
		const size_t raw_page = offset / 128;
		if (is_cfg && !have_cfg) {
			if (user_data || padding || ebr)
				return invalid();
			/* CFG1 can use a local image or a Diamond image whose addresses
			 * start at the second bank's fuse-count boundary. */
			if (raw_page != 0 && (selected != 1 || raw_page != static_cast<size_t>(jed.get_fuse_count()) / 128
					|| raw_page < ufm_base))
				return invalid();
			bank_base = raw_page;
			have_cfg = true;
		}
		if (raw_page < bank_base)
			return invalid();
		size_t page = raw_page - bank_base;
		unsigned dest = selected;
		if (user_data || (ebr && page >= ufm_base)) {
			dest = user_sector;
			if (user_data) {
				const auto source = note.substr(16);
				if (!source.empty() && source != " UFM0" &&
						source != " UFM" + std::to_string(dest - 2))
					return invalid();
			}
			if (page >= ufm_base)
				page -= ufm_base;
			else if (is_cfg)
				return invalid();
		} else if (!is_cfg) {
			return invalid();
		}

		const size_t limit = sectors[dest].pages;
		if (padding && dest < 2 && ufm_base == limit + 1 &&
				page <= limit && data.size() == limit - page + 1 &&
				std::all_of(data.back().begin(), data.back().end(), [](char byte) {
					return byte == 0;
				}))
			data.pop_back();
		if (data.empty())
			continue;
		if (page >= limit || data.size() > limit - page)
			return invalid();

		sections.push_back({dest, page, std::move(data)});
		erase_mask |= sectors[dest].mask;
	}

	if (sections.empty() || (is_cfg && !have_cfg))
		return invalid();
	std::sort(sections.begin(), sections.end(), [](const Section &a, const Section &b) {
		if (a.sector != b.sector)
			return a.sector < b.sector;
		return a.page < b.page;
	});
	for (size_t i = 1; i < sections.size(); ++i) {
		const auto &prev = sections[i - 1];
		const auto &next = sections[i];
		if (prev.sector == next.sector && prev.page + prev.data.size() > next.page)
			return invalid();
	}

	const auto fail = [this]() {
		DisableISC();
		_jtag->go_test_logic_reset();
		return false;
	};
	if (is_cfg && !clearSRAM())
		return fail();
	if (!EnableISC(ISC_ENABLE_FLASH_MODE) || !flashErase(erase_mask))
		return fail();

	const auto set_address = [this](const Sector &sector, size_t page) {
		if (page == 0) {
			uint8_t tx[] = {uint8_t(sector.mask >> 8), uint8_t(sector.mask >> 16)};
			wr_rd(RESET_CFG_ADDR, tx, sizeof(tx), NULL, 0);
		} else {
			const unsigned addr = (sector.address_id << 14) | page;
			uint8_t tx[] = {uint8_t(addr), uint8_t(addr >> 8), uint8_t(addr >> 16)};
			wr_rd(LSC_WRITE_ADDRESS, tx, sizeof(tx), NULL, 0);
		}
		_jtag->set_state(Jtag::RUN_TEST_IDLE);
		_jtag->toggleClk(1000);
	};

	for (const auto &section : sections) {
		const auto &sector = sectors[section.sector];
		const bool cfg = section.sector < 2;
		set_address(sector, section.page);
		if (!flashProg(0, cfg ? "CFG" : "UFM", section.data))
			return fail();
		if (_verify) {
			set_address(sector, section.page);
			if (!verifyFlashPages(section.data, cfg ? REG_CFG_FLASH : REG_UFM_FLASH))
				return fail();
		}
	}
	if (!checkStatus(0, REG_STATUS_BUSY | REG_STATUS_FAIL))
		return fail();
	if (is_cfg) {
		set_address(sectors[selected], 0);
		if (jed.hasUserCode()) {
			const uint32_t code = jed.userCode();
			uint8_t tx[] = {uint8_t(code), uint8_t(code >> 8),
				uint8_t(code >> 16), uint8_t(code >> 24)};
			wr_rd(0xc2, tx, sizeof(tx), NULL, 0); // ISC_PROGRAM_USERCODE
			if (!pollBusyFlag() || !checkStatus(0, REG_STATUS_FAIL) ||
					(_verify && static_cast<uint32_t>(userCode()) != code)) {
				printError("MachXO3D USERCODE write or verify failed");
				return fail();
			}
		}
		if (!writeProgramDone())
			return fail();
	}
	const bool disabled = DisableISC();
	wr_rd(BYPASS, NULL, 0, NULL, 0);
	_jtag->go_test_logic_reset();
	return disabled;
}

bool Lattice::program_pubkey_MachXO3D()
{
	bool err, same = true;
	int len, i, j;
	uint8_t pubkey[PUBKEY_LENGTH_BYTES];
	uint8_t rxkey[PUBKEY_LENGTH_BYTES];

	RawParser _pk(_filename, false);
	printInfo("Open file: ", false);
	printSuccess("DONE");

	err = _pk.parse();
	printInfo("Parse file: ", false);
	if (err == EXIT_FAILURE) {
		printError("FAIL");
		return false;
	} else {
		printSuccess("DONE");
	}

	const uint8_t* data = _pk.getData();
	len =  _pk.getLength()/8;

	if (data[0] == 0x0f && data[1] == 0xf0) {
		for (i = 2; i < len; i++) {
			if (data[i] == 0xf0 && data[i+1] == 0x0f) {
				if (_verbose) printf("Header: [%.*s]\n", i-2, ((char *)data)+2);
				i+=2;
				break;
			}
		}

		memcpy(pubkey, data+i, PUBKEY_LENGTH_BYTES);
		i += PUBKEY_LENGTH_BYTES;
/*
		As read from file:
		...
		7dbc273a6e614a0f5289070524a1a59d
		3a5d518b5cff00bc521f1ef62c4227ce
		dd7987ecb63768e3310864f4b44daf90
		ebf86ce8a9b17842821551a85b2235cc
		...

		As Sent by diamond programmer:
		0x59: cc35225ba85115824278b1a9e86cf8eb
		0x5B: 90af4db4f4640831e36837b6ec8779dd
		0x61: ce27422cf61e1f52bc00ff5c8b515d3a
		0x63: 9da5a124050789520f4a616e3a27bc7d
*/
		if (_verbose) {
			printf("PubKey: [");
			for (j=0; j < PUBKEY_LENGTH_BYTES; j++) {
				if (j && (j%16 == 0)) printf(" ");
				printf("%02x", pubkey[j]);
			}
			printf("]\n");
			printf("Trailing bytes: [");
			for (; i < len; i++) {
				printf("%02x ", data[i]);
			}
			printf("\b]\n");
		}
	}
	else {
		printError("Failed to find header in public key file");
		return false;
	}


	/* bypass */
	wr_rd(ISC_NOOP, NULL, 0, NULL, 0);
	/* ISC Enable 0xC6 with operand of 0x08 (Enable Offline mode) */
	printInfo("Enable configuration: ", false);
	if (!EnableISC(0x08)) {
		printError("FAIL");
		displayReadReg(readStatusReg());
		return false;
	} else {
		printSuccess("DONE");
	}

	/* read the current feature row */
	wr_rd(READ_ECDSA_PUBKEY0, NULL, 0, rxkey, 16);
	_jtag->set_state(Jtag::RUN_TEST_IDLE);
	_jtag->toggleClk(2);

	wr_rd(READ_ECDSA_PUBKEY1, NULL, 0, rxkey + 16, 16);
	_jtag->set_state(Jtag::RUN_TEST_IDLE);
	_jtag->toggleClk(2);

	wr_rd(READ_ECDSA_PUBKEY2, NULL, 0, rxkey + 32, 16);
	_jtag->set_state(Jtag::RUN_TEST_IDLE);
	_jtag->toggleClk(2);

	wr_rd(READ_ECDSA_PUBKEY3, NULL, 0, rxkey + 48, 16);
	_jtag->set_state(Jtag::RUN_TEST_IDLE);
	_jtag->toggleClk(2);

	if (_verbose) {
		printf("Read PubKey: [");
		for (j=PUBKEY_LENGTH_BYTES-1; j >= 0; j--) {
			printf("%02x", rxkey[j]);
			if (j && (j%16 == 0)) printf(" ");
		}
		printf("]\n");
	}

	for (int i = 0; i < PUBKEY_LENGTH_BYTES; i++) {
		if (pubkey[i] != rxkey[PUBKEY_LENGTH_BYTES - i - 1])
			same = false;
	}

	printf("PubKey Compare: %s\n", same ? "Same" : "Different");
	if (same == false) {
		uint8_t tx[2];
		/* LSC_INIT_ADDRESS */
		tx[0] = (uint8_t)((FLASH_SEC_PKEY >> 8) & 0xff);
		tx[1] = (uint8_t)((FLASH_SEC_PKEY >> 16) & 0xff);
		if (_verbose)
			printf("Selected address (I): 0x%x 0x%x\n", tx[0], tx[1]);
		wr_rd(RESET_CFG_ADDR, tx, 2, NULL, 0);

		/* ISC ERASE */
		printInfo("Flash erase: ", false);
		if (flashErase(FLASH_SEC_PKEY) == false) {
			printError("FAIL");
			return false;
		}
		else {
			printSuccess("DONE");
		}

		/* Public Key */
		printInfo("Program Public Key: ", true);
		if (!programPubKey_MachXO3D(pubkey)) {
			printError("FAIL");
			return false;
		}
		else {
			printSuccess("DONE");
		}
	}

	/* Programming and Verify the AUTH_EN2 and AUTH_EN1 Fuses..."
	 * -- This is undocumented (extracted from USB capture) */
	uint8_t tx_byte = 0x03;
	wr_rd(0xc4, &tx_byte, 1, NULL, 0);
	_jtag->set_state(Jtag::RUN_TEST_IDLE);
	_jtag->toggleClk(2);

	wr_rd(ISC_NOOP, NULL, 0, NULL, 0);

	/* lattice diamond sends this twice... ? */
	wr_rd(0xc4, &tx_byte, 1, NULL, 0);
	_jtag->set_state(Jtag::RUN_TEST_IDLE);
	_jtag->toggleClk(2);

	wr_rd(ISC_NOOP, NULL, 0, NULL, 0);

	if (_verbose) {
		wr_rd(READ_STATUS_REGISTER_1, NULL, 0, rxkey, 4);
		_jtag->set_state(Jtag::RUN_TEST_IDLE);
		_jtag->toggleClk(2);

		printf("Auth Mode: [%s] (0x%x)\n", (rxkey[1] & 0x03 ? "ECDSA Signature Verification" : rxkey[1] & 0x01 ? "HMAC Authentication" : "No Authentication"), rxkey[1] & 0x03);
	}

	/* ISC program done 0x5E */
	printInfo("Write program Done: ", false);
	if (writeProgramDone() == false) {
		printError("FAIL");
		return false;
	} else {
		printSuccess("DONE");
	}

	/* bypass */
	wr_rd(ISC_NOOP, NULL, 0, NULL, 0);

	/* disable configuration mode */
	printInfo("Disable configuration: ", false);
	if (!DisableISC()) {
		printError("FAIL");
		return false;
	} else {
		printSuccess("DONE");
	}

	return true;
}
