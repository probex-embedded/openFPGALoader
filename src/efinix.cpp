// SPDX-License-Identifier: Apache-2.0
/*
 * Copyright (C) 2020 Gwenhael Goavec-Merou <gwenhael.goavec-merou@trabucayre.com>
 */

#include "efinix.hpp"

#include <string.h>
#include <unistd.h>

#include <algorithm>
#include <memory>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "common.hpp"
#include "device.hpp"
#include "display.hpp"
#include "efinixHexParser.hpp"
#ifdef USE_LIBFTDI
#include "ftdiJtagMPSSE.hpp"
#include "ftdispi.hpp"
#endif
#include "jtag.hpp"
#include "part.hpp"
#include "progressBar.hpp"
#include "rawParser.hpp"
#if defined (_WIN64) || defined (_WIN32)
#include "pathHelper.hpp"
#endif
#include "spiFlash.hpp"

#ifdef USE_LIBFTDI
Efinix::Efinix(FtdiSpi* spi, const std::string &filename,
			const std::string &file_type,
			uint16_t rst_pin, uint16_t done_pin,
			uint16_t oe_pin,
			bool verify, int8_t verbose):
	Device(NULL, filename, file_type, verify, verbose),
		_rst_pin(rst_pin), _done_pin(done_pin), _cs_pin(0), _oe_pin(oe_pin),
		_fpga_family(UNKNOWN_FAMILY), _irlen(0), _device_package(""),
		_spiOverJtagPath("")
{
	_spi = spi;
	init_common(Device::WR_FLASH);
}

#endif

Efinix::Efinix(Jtag* jtag, const std::string &filename,
			const std::string &file_type, Device::prog_type_t prg_type,
			const std::string &board_name, const std::string &device_package,
			const std::string &spiOverJtagPath, bool verify, int8_t verbose):
	Device(jtag, filename, file_type, verify, verbose),
	FlashInterface(filename, verbose, 256, verify, false, false),
	_spi(NULL), _rst_pin(0), _done_pin(0), _cs_pin(0),
	_oe_pin(0), _fpga_family(UNKNOWN_FAMILY), _irlen(0),
	_device_package(device_package), _spiOverJtagPath(spiOverJtagPath)
{
	/* detect FPGA type (Trion or Titanium) */

	const uint32_t idcode = _jtag->get_target_device_id();
	if (board_name == "titanium_ti375_c529_jtag") {
		if ((idcode & 0x0fffffff) != 0x006a0a79 || _jtag->get_chain_len() != 1)
			throw std::runtime_error("Ti375C529 profile requires a single Ti375 TAP");
		if (_jtag->getClkFreq() > 6000000)
			throw std::runtime_error("Ti375C529 JTAG supports up to 6 MHz");
		if (prg_type == Device::WR_FLASH)
			throw std::runtime_error("Ti375C529 profile supports JTAG SRAM loading");
	}
	if (board_name == "titanium_ti180_j484_jtag" && (idcode & 0x0fffffff) != 0x00690a79)
		throw std::runtime_error("Ti180J484 profile requires a Ti180 TAP");
	if (isCheckedTrion()) {
		const uint32_t expected_id = isTrionT20() ? 0x00210a79 : 0x00220a79;
		if ((idcode & 0x0fffffff) != expected_id)
			throw std::runtime_error("Trion profile requires its documented TAP IDCODE");
		if (prg_type == Device::WR_SRAM && _file_extension != "bit")
			throw std::runtime_error("Trion JTAG SRAM requires an Efinity .bit");
	}
	const std::string family = fpga_list[idcode].family;
	if (family == "Topaz") {
		if (_jtag->getClkFreq() > 10000000)
			throw std::runtime_error("Topaz Tz170 JTAG supports up to 10 MHz at 3.3 V");
		if (prg_type == Device::WR_SRAM && _file_extension != "bit")
			throw std::runtime_error("Topaz Tz170 SRAM requires an Efinity JTAG .bit");
		_fpga_family = TOPAZ_FAMILY;
	} else if (family == "Titanium") {
		if (_file_extension == "hex" && prg_type == Device::WR_SRAM) {
			throw std::runtime_error("Error: loading (RAM) hex file is not "
							   "allowed for Titanium devices");
		} else if (_file_extension == "bit" && prg_type == Device::WR_FLASH) {
			throw std::runtime_error("Error: writing bit (FLASH) file is not "
							   "allowed for Titanium devices");
		}
		_fpga_family = TITANIUM_FAMILY;
	} else if (family == "Trion") {
		_fpga_family = TRION_FAMILY;
	} else {
		throw std::runtime_error("Error: unknown family " + family);
	}
	/* get irlen value from model */
	_irlen = fpga_list[idcode].irlength;

#ifdef USE_LIBFTDI
	// The auxiliary SPI/GPIO interface is available on the board's FTDI cable.
	auto *ftdi_jtag = dynamic_cast<FtdiJtagMPSSE *>(jtag->get_ll_class());
	if (ftdi_jtag) {
		std::string spi_board_name;
		if (board_name == "xyloni_jtag")
			spi_board_name = "xyloni_spi";
		else if (board_name == "trion_t20_bga256_jtag")
			spi_board_name = "trion_t20_bga256";
		else if (board_name == "trion_t120_bga576_jtag")
			spi_board_name = "trion_t120_bga576";
		else if (board_name == "titanium_ti60_f225_jtag")
			spi_board_name = "titanium_ti60_f225";

		if (!spi_board_name.empty()) {
			const auto &board = board_list.at(spi_board_name);
			auto cable = cable_list.at(board.cable_name);
			cable.bus_addr = ftdi_jtag->bus_addr();
			cable.device_addr = ftdi_jtag->device_addr();
			_cs_pin = board.spi_pins_config.cs_pin;
			_rst_pin = board.reset_pin;
			_oe_pin = board.oe_pin;
			_done_pin = board.done_pin;
			_spi = new FtdiSpi(cable, board.spi_pins_config, jtag->getClkFreq(), verbose);
		}
	}
#else
	(void)board_name;
#endif
	init_common(prg_type);
}

void Efinix::init_common(const Device::prog_type_t &prg_type)
{
#ifdef USE_LIBFTDI
	if (_spi) {
		_spi->gpio_set_input(_done_pin);
		_spi->gpio_set_output(_rst_pin | _oe_pin);
	}
#endif

	switch (prg_type) {
		case Device::WR_FLASH:
			_mode = (_jtag) ? Device::FLASH_MODE : Device::SPI_MODE;
			break;
		case Device::WR_SRAM:
			if (!_jtag) {
				throw std::runtime_error("Efinix: SRAM load requires jtag");
			}
			_mode = MEM_MODE;
			break;
		default:
			_mode = NONE_MODE;
	}
}

Efinix::~Efinix()
{
#ifdef USE_LIBFTDI
	if (_jtag)
		delete _spi;
#endif
}

void Efinix::reset()
{
#ifdef USE_LIBFTDI
	if (!_spi) {
		printError("jtag: reset not supported");
		return;
	}
	uint32_t timeout = 1000;
	_spi->gpio_clear(_rst_pin | _oe_pin);
	usleep(1000);
	_spi->gpio_set(_rst_pin | _oe_pin);

	printInfo("Reset ", false);
	do {
		timeout--;
		usleep(12000);
	} while (((_spi->gpio_get(true) & _done_pin) == 0) && timeout > 0);
	if (timeout == 0)
		printError("FAIL");
	else
		printSuccess("DONE");
#else
	printError("jtag: reset not supported");
#endif
}

void Efinix::program(unsigned int offset, bool unprotect_flash)
{
	bool ret;
	if (_file_extension.empty())
		return;
	if (_mode == Device::NONE_MODE)
		return;

	std::unique_ptr<ConfigBitstreamParser> bit;
	try {
		if (_file_extension == "hex" || _file_extension == "bit") {
			bit = std::make_unique<EfinixHexParser>(_filename, _mode == MEM_MODE);
		} else {
			if (offset == 0 && _spi) {
				printError("Error: can't write raw data at the beginning of the flash");
				throw std::exception();
			}
			bit = std::make_unique<RawParser>(_filename, false);
		}
	} catch (std::exception &e) {
		printError("FAIL: " + std::string(e.what()));
		throw std::runtime_error(e.what());
	}

	printInfo("Parse file ", false);
	if (bit->parse() == EXIT_SUCCESS) {
		printSuccess("DONE");
	} else {
		printError("FAIL");
		throw std::runtime_error("Efinix: Failed to parse file: " + _filename);
	}

	const uint8_t *data = bit->getData();
	const int length = bit->getLength() / 8;

	if (_verbose)
		bit->displayHeader();

	if ((_fpga_family == TOPAZ_FAMILY || isCheckedTrion()) && _mode == MEM_MODE) {
		const auto hdr = bit->getHeader();
		const std::string expected = isCheckedTrion() ? _device_package : "tz170j484";
		const auto device = hdr.find("device");
		if (device != hdr.end()) {
			auto target = device->second;
			std::transform(target.begin(), target.end(), target.begin(),
				[](unsigned char c) { return std::tolower(c); });
			if (target != expected)
				throw std::runtime_error("Efinix bitstream device mismatch for " + expected);
		} else if (isCheckedTrion()) {
			throw std::runtime_error("Trion bitstream is missing the device header");
		}
	}

	if (_mode == FLASH_MODE) {
		const bool ti180 = _device_package == "ti180j484";
		const bool application = ti180 && _file_extension != "hex" && offset != 0;
		if (ti180 && !application &&
		    (_file_extension != "hex" || bit->getHeaderVal("mode") != "active" ||
		     bit->getHeaderVal("width") != "1"))
			throw std::runtime_error("Ti180J484 JTAG-SPI requires a SPI Active x1 image");
		try {
			if (!_device_package.empty() && !application) {
				std::string device = bit->getHeaderVal("device");
				std::transform(device.begin(), device.end(), device.begin(), ::tolower);
				std::string target = _device_package;
				std::transform(target.begin(), target.end(), target.begin(), ::tolower);
				if (!device.empty() && device != target) {
					throw std::runtime_error("device mismatch: " + device + " != " + target);
				}
			}
			std::map<std::string, std::string> hdr = bit->getHeader();
			if(hdr.find("mode") != hdr.end()) {
				std::string mode = bit->getHeaderVal("mode");
				if (mode.find("passive") != std::string::npos) {
					throw std::runtime_error("passive mode not supported for flash");
				}
			}
		} catch (std::runtime_error& e) {
			throw;
		} catch (...) {
		}
	}

	switch (_mode) {
		case MEM_MODE:
			if (!programJTAG(data, length)) {
				throw std::runtime_error("Efinix: Failed to load bitstream");
			}
			break;
		case FLASH_MODE:
			if (_jtag)
				ret = FlashInterface::write(offset, data, length, unprotect_flash, true);
			else {
#ifdef USE_LIBFTDI
				ret = programSPI(offset, data, length, unprotect_flash);
#else
				ret = false;
#endif
			}
			if (!ret) {
				throw std::runtime_error("Efinix: Failed to write bitstream in flash");
			}
			break;
		default:
			return;
	}

}

bool Efinix::detect_flash()
{
	if (_jtag) {
		return FlashInterface::detect_flash();
	}

#if 0
	/* Untested logic in SPI path -- if you test this, and it works,
	 * uncomment it and submit a PR!  */
	_spi->gpio_clear(_rst_pin);

	bool rv = reinterpret_cast<FlashInterface *>(_spi)->detect_flash();

	reset();

	return rv;
#else
	printError("detect flash not supported");
	return false;
#endif
}

bool Efinix::dumpFlash(uint32_t base_addr, uint32_t len)
{
	if (_jtag) {
		FlashInterface::set_filename(_filename);
		return FlashInterface::dump(base_addr, len);
	}

#ifdef USE_LIBFTDI
	uint32_t timeout = 1000;
	_spi->gpio_clear(_rst_pin);

	/* prepare SPI access */
	printInfo("Read Flash ", false);
	try {
		SPIFlash flash(reinterpret_cast<FlashInterface *>(_spi), false, _verbose);
		flash.reset();
		flash.power_up();
		flash.dump(_filename, base_addr, len);
	} catch (std::exception &e) {
		printError("Fail");
		printError(std::string(e.what()));
		return false;
	}

	/* release SPI access.  XXX later: refactor to use reset() and make sure the behavior is the same */
	_spi->gpio_set(_rst_pin | _oe_pin);
	usleep(12000);

	printInfo("Wait for CDONE ", false);
	do {
		timeout--;
		usleep(12000);
	} while (((_spi->gpio_get(true) & _done_pin) == 0) && timeout > 0);
	if (timeout == 0)
		printError("FAIL");
	else
		printSuccess("DONE");
#endif
	return false;
}

#ifdef USE_LIBFTDI
bool Efinix::programSPI(unsigned int offset, const uint8_t *data,
		const int length, const bool unprotect_flash)
{
	bool ret = true;
	_spi->gpio_clear(_rst_pin | _oe_pin);

	SPIFlash flash(reinterpret_cast<FlashInterface *>(_spi), unprotect_flash,
			_verbose);
	flash.reset();
	flash.power_up();

	printf("%02x\n", flash.read_status_reg());
	flash.read_id();
	if (0 != flash.erase_and_prog(offset, const_cast<uint8_t *>(data), length))
		ret = false;

	/* verify write if required */
	if (_verify)
		ret = flash.verify(offset, data, length);

	reset();
	return ret;
}

#endif

#define SAMPLE_PRELOAD 0x02
#define EXTEST         0x00
#define BYPASS         0x0f
#define IDCODE         0x03
#define PROGRAM        0x04
#define ENTERUSER      0x07
#define USER1          0x08

bool Efinix::isTrionT120() const
{
	return _device_package == "t120f324" || _device_package == "t120f576";
}

bool Efinix::programCheckedJTAG(const uint8_t *data, int length, uint32_t idcode,
		const char *device, unsigned flush_clocks)
{
	if (length <= 0)
		return false;
	const auto check_id = [&]() {
		uint8_t id[4] = {};
		_jtag->shiftIR(IDCODE, _irlen);
		_jtag->shiftDR(nullptr, id, 32);
		const uint32_t found = id[0] | (uint32_t(id[1]) << 8) |
			(uint32_t(id[2]) << 16) | (uint32_t(id[3] & 0x0f) << 24);
		return found == idcode;
	};
	_jtag->go_test_logic_reset();
	if (!check_id()) {
		printError(std::string(device) + " JTAG IDCODE check failed");
		return false;
	}
	// AN038: Clock the image and its zero flush in one Shift-DR scan.
	_jtag->shiftIR(PROGRAM, _irlen, Jtag::EXIT1_IR);
	const int burst = _jtag->preferred_xfer_bits(512 * 8) / 8;
	const int flush_bytes = flush_clocks / 8;
	const std::vector<uint8_t> zeros(flush_bytes, 0);
	std::vector<uint8_t> echo(std::max(burst, flush_bytes));
	uint8_t carry = 0;
	bool first = true;
	const auto shift = [&](const uint8_t *input, int size, Jtag::tapState_t end) {
		_jtag->shiftDR(input, echo.data(), size * 8, end);
		for (int i = 0; i < size; ++i) {
			const uint8_t expected = uint8_t((input[i] << 1) | carry);
			if ((echo[i] ^ expected) & (first ? 0xfe : 0xff))
				return false;
			carry = input[i] >> 7;
			first = false;
		}
		return true;
	};

	for (int offset = 0; offset < length;) {
		const int count = std::min(burst, length - offset);
		if (!shift(data + offset, count, Jtag::SHIFT_DR)) {
			_jtag->go_test_logic_reset();
			_jtag->flush();
			printError(std::string(device) + " configuration TDO echo mismatch");
			return false;
		}
		offset += count;
	}
	if (!shift(zeros.data(), flush_bytes, Jtag::EXIT1_DR)) {
		_jtag->go_test_logic_reset();
		_jtag->flush();
		printError(std::string(device) + " configuration TDO echo mismatch in zero flush");
		return false;
	}
	_jtag->shiftIR(ENTERUSER, _irlen, Jtag::RUN_TEST_IDLE);
	_jtag->toggleClk(100);
	_jtag->flush();
	usleep(25); // tUSER minimum.
	if (!check_id()) {
		printError(std::string(device) + " JTAG IDCODE check failed after ENTERUSER");
		return false;
	}
	printSuccess(std::string(device) + " JTAG transport verified");
	return true;
}

bool Efinix::programJTAG(const uint8_t *data, const int length)
{
	if (_fpga_family == TOPAZ_FAMILY)
		return programCheckedJTAG(data, length, 0x00699a79, "Topaz Tz170", 3000);
	if (isCheckedTrion() && !_spi) {
		if (_jtag->get_chain_len() != 1) {
			printError("Trion checked JTAG requires a single TAP");
			return false;
		}
		if (isTrionT20())
			return programCheckedJTAG(data, length, 0x00210a79, "Trion T20 F256", 4000);
		return programCheckedJTAG(data, length, 0x00220a79, "Trion T120", 3000);
	}
	int xfer_len = _jtag->preferred_xfer_bits(512 * 8) / 8;
	Jtag::tapState_t tx_end;

	if (_fpga_family == TITANIUM_FAMILY)
		_jtag->set_state(Jtag::RUN_TEST_IDLE);

#ifdef USE_LIBFTDI
	if (_spi) {
		/* trion has to be reseted with cs low */
		_spi->gpio_clear(_oe_pin | _cs_pin | _rst_pin);
		usleep(30000);
		_spi->gpio_set(_rst_pin);  // assert RST
		usleep(50000);
		_spi->gpio_set(_oe_pin | _rst_pin);  // release OE
		usleep(50000);
	}
#endif

	if (_fpga_family == TITANIUM_FAMILY)
		_jtag->set_state(Jtag::TEST_LOGIC_RESET);
	/* force run_test_idle state */
	_jtag->set_state(Jtag::RUN_TEST_IDLE);
	usleep(100000);

	/* send PROGRAM state and stay in SHIFT_DR until
	 * full configuration data has been sent
	 */
	_jtag->shiftIR(PROGRAM, _irlen, Jtag::EXIT1_IR);
	_jtag->shiftIR(PROGRAM, _irlen, Jtag::EXIT1_IR);  // T20 fix

	ProgressBar progress("Load SRAM", length, 50, _quiet);

	for (int i = 0; i < length; i+=xfer_len) {
		if (i + xfer_len >= length) {  // last packet
			xfer_len = (length - i);
			tx_end = Jtag::EXIT1_DR;
		} else {
			tx_end = Jtag::SHIFT_DR;
		}

		_jtag->shiftDR(&data[i], NULL, xfer_len*8, tx_end);
		progress.display(i);
	}

	progress.done();

	usleep(10000);

	_jtag->shiftIR(ENTERUSER, _irlen, Jtag::EXIT1_IR);

	uint8_t tx[100];
	memset(tx, 0, 100);
	_jtag->shiftDR(tx, NULL, 100);
	_jtag->shiftIR(IDCODE, _irlen);
	uint8_t idc[4];
	_jtag->shiftDR(NULL, idc, 32);
	if (_device_package == "ti375c529") {
		const uint32_t returned_id = uint32_t(idc[0]) | (uint32_t(idc[1]) << 8) |
			(uint32_t(idc[2]) << 16) | (uint32_t(idc[3]) << 24);
		if ((returned_id & 0x0fffffff) != 0x006a0a79) {
			printError("Ti375 JTAG IDCODE check failed after ENTERUSER");
			return false;
		}
		printSuccess("Ti375 JTAG transport verified");
	}
	printf("%02x%02x%02x%02x\n",
			idc[0], idc[1], idc[2], idc[3]);
	return true;
}

bool Efinix::post_flash_access()
{
	if (_skip_reset)
		printInfo("Skip resetting device");
	else if (_spi)
		reset();
	else
		printInfo("JTAG-only session leaves the Flash bridge loaded");
	return true;
}

bool Efinix::prepare_flash_access()
{
	if (_fpga_family == TOPAZ_FAMILY) {
		printError("Use the Efinity Topaz Flash bridge and its exported SVF with ProbeX Raw JTAG");
		return false;
	}
	if (_skip_load_bridge) {
		printInfo("Skip loading bridge for spiOverjtag");
		return true;
	}

	std::string bitname;
	if (!_spiOverJtagPath.empty()) {
		bitname = _spiOverJtagPath;
	} else {
		if (_device_package.empty()) {
			printError("Can't program SPI flash: missing device-package information");
			return false;
		}

		bitname = get_shell_env_var("OPENFPGALOADER_SOJ_DIR",
			DATA_DIR "/openFPGALoader");
		bitname += "/spiOverJtag_efinix_" + _device_package + ".bit.gz";
	}

#if defined (_WIN64) || defined (_WIN32)
	/* Convert relative path embedded at compile time to an absolute path */
	bitname = PathHelper::absolutePath(bitname);
#endif

	std::cout << "use: " << bitname << std::endl;

	/* first: load spi over jtag */
	try {
		EfinixHexParser bridge(bitname, true);
		if (bridge.parse() != EXIT_SUCCESS || bridge.getLength() == 0)
			return false;
		if (isCheckedTrion()) {
			auto device = bridge.getHeaderVal("device");
			std::transform(device.begin(), device.end(), device.begin(),
				[](unsigned char c) { return std::tolower(c); });
			if (device != _device_package)
				throw std::runtime_error("Trion Flash bridge device mismatch");
		}
		const uint8_t *data = bridge.getData();
		const int length = bridge.getLength() / 8;
		if (!programJTAG(data, length))
			return false;
	} catch (std::exception &e) {
		printError(e.what());
		return false;
	}

	return true;
}

/*               */
/* SPI interface */
/*               */

/*
 * jtag : jtag interface
 * cmd  : opcode for SPI flash
 * tx   : buffer to send
 * rx   : buffer to fill
 * len  : number of byte to send/receive (cmd not comprise)
 *        so to send only a cmd set len to 0 (or omit this param)
 */
int Efinix::spi_put(uint8_t cmd,
			const uint8_t *tx, uint8_t *rx, uint32_t len)
{
	const uint32_t kXferLen = len + 1 + (rx ? 1 : 0);
	resize_spi_buffers(kXferLen);
	uint8_t *jtx = _spi_tx_buf.data();
	uint8_t *jrx = _spi_rx_buf.data();
	jtx[0] = EfinixHexParser::reverseByte(cmd);
	if (tx != NULL) {
		for (uint32_t i=0; i < len; i++)
			jtx[i+1] = EfinixHexParser::reverseByte(tx[i]);
	}
	/* addr BSCAN user1 */
	_jtag->shiftIR(USER1, _irlen);
	/* send first already stored cmd,
	 * in the same time store each byte
	 * to next
	 */
	_jtag->shiftDR(jtx, (rx == NULL)? NULL: jrx, 8*kXferLen);

	if (rx != NULL) {
		for (uint32_t i=0; i < len; i++)
			rx[i] = EfinixHexParser::reverseByte(jrx[i+1] >> 1) | (jrx[i+2] & 0x01);
	}
	return 0;
}

int Efinix::spi_wait(uint8_t cmd, uint8_t mask, uint8_t cond,
			uint32_t timeout, bool verbose)
{
	uint8_t rx[2], dummy[2], tmp;
	memset(dummy, 0xff, sizeof(dummy));
	uint8_t tx = EfinixHexParser::reverseByte(cmd);
	uint32_t count = 0;

	_jtag->shiftIR(USER1, _irlen, Jtag::UPDATE_IR);
	_jtag->shiftDR(&tx, NULL, 8, Jtag::SHIFT_DR);

	do {
		_jtag->shiftDR(dummy, rx, 8*2, Jtag::SHIFT_DR);
		tmp = (EfinixHexParser::reverseByte(rx[0] >> 1)) | (0x01 & rx[1]);
		count++;
		if (count == timeout){
			printf("timeout: %x %x %x\n", tmp, rx[0], rx[1]);
			break;
		}
		if (verbose) {
			printf("%x %x %x %u\n", tmp, mask, cond, count);
		}
	} while ((tmp & mask) != cond);
	_jtag->shiftDR(dummy, rx, 8*2, Jtag::EXIT1_DR);
	_jtag->go_test_logic_reset();

	if (count == timeout) {
		printf("%x\n", tmp);
		std::cout << "wait: Error" << std::endl;
		return -ETIME;
	}
	return 0;
}
