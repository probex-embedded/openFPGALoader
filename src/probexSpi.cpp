// SPDX-License-Identifier: Apache-2.0
#include "probexSpi.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <stdexcept>
#include <thread>

namespace {
constexpr uint8_t spi = 0x11;
constexpr uint8_t get_caps = 0x01;
constexpr uint8_t open_config = 0x02;
constexpr uint8_t close_spi = 0x03;
constexpr uint8_t shift_bytes = 0x10;
constexpr uint8_t config_io = 0x11;
constexpr uint8_t begin = 0x01;
constexpr uint8_t end = 0x02;
constexpr uint8_t unselected = 0x04;
constexpr uint8_t duplex = 0x08;
constexpr unsigned transfer_header = 4; // V2 body prefix, excluding opcode.
}

ProbeXSpi::ProbeXSpi(uint32_t hz, int8_t verbose, const cable_t &cable, const std::string &serial,
		     Use use)
	: ProbeXUsb(verbose, cable, serial), _probe_epcs(use == Use::Epcs64)
{
	const auto hello = command(0, {1, 2, 2, 0, 0xf4, 0x1f}, 15);
	if (hello[2] != 2)
		throw std::runtime_error("ProbeX: USB protocol V2 required");
	const unsigned request_limit = std::min(max_payload, probexLoad16(&hello[5]));

	send(0, {2}); // ENUM_TUNNELS
	const auto tunnels = receive(0, 2);
	if (tunnels[1] || tunnels.size() < 3 || tunnels.size() != 3U + 3U * tunnels[2])
		throw std::runtime_error("ProbeX: invalid tunnel enumeration");
	bool available = false;
	for (size_t i = 3; i < tunnels.size(); i += 3)
		available |= tunnels[i] == spi && tunnels[i + 1] == 1;
	if (!available)
		throw std::runtime_error("ProbeX: firmware does not advertise V2 SPI (0x11)");

	const auto caps = command(spi, {get_caps}, 18);
	const unsigned min_hz = probexLoad32(&caps[6]);
	const unsigned max_hz = probexLoad32(&caps[10]);
	const bool ice40 = use == Use::Ice40;
	const uint8_t mode = ice40 || use == Use::EfinixTrion25 || use == Use::EfinixT120 ||
		use == Use::EfinixTi60 ? 3 : 0;
	if (use != Use::Nor && use != Use::Epcs64 && !(caps[4] & 0x08))
		throw std::runtime_error("ProbeX: SPI configuration GPIO is unavailable");
	if (request_limit <= transfer_header || caps[2] == 0 || !(caps[3] & (1U << mode)) ||
	    (caps[4] & 0x07) != 0x07 || !min_hz || max_hz < min_hz)
		throw std::runtime_error("ProbeX: invalid SPI capabilities");
	_max_tx = std::min(request_limit - transfer_header, probexLoad16(&caps[14]));
	_max_rx = std::min(max_payload, probexLoad16(&caps[16]));
	if (_max_tx < 2 || _max_rx < 2)
		throw std::runtime_error("ProbeX: SPI frame limits are too small");

	hz = std::min(hz ? hz : 1000000U, max_hz);
	if (ice40 && (hz < 1000000U || hz > 25000000U))
		throw std::runtime_error("ProbeX: iCE40 configuration requires 1 to 25 MHz");
	if (use == Use::EfinixTrion25 && hz > 25000000U)
		throw std::runtime_error("ProbeX: Trion SPI Passive x1 supports up to 25 MHz");
	if (use == Use::EfinixT120 && hz > 12500000U)
		throw std::runtime_error("ProbeX: Trion T120 SPI Passive x1 supports up to 12.5 MHz");
	if (use == Use::Slg47910 && hz > 16000000U)
		throw std::runtime_error("ProbeX: SLG47910 SPI Target configuration supports up to 16 MHz");
	if (hz < min_hz)
		throw std::runtime_error("ProbeX: requested SPI clock below the supported minimum");
	const auto opened = command(spi, {open_config, uint8_t(hz), uint8_t(hz >> 8),
					uint8_t(hz >> 16), uint8_t(hz >> 24), mode}, 6);
	const uint32_t actual_hz = probexLoad32(&opened[2]);
	if (!actual_hz || actual_hz > hz || (ice40 && actual_hz < 1000000U)) {
		command(spi, {close_spi}, 2);
		throw std::runtime_error("ProbeX: invalid SPI clock response");
	}
	_clock_hz = actual_hz;
	_open = true;
}

ProbeXSpi::~ProbeXSpi()
{
	if (_open && healthy()) {
		try {
			command(spi, {close_spi}, 2);
		} catch (...) {
			// Preserve the original failure while unwinding.
		}
	}
}

void ProbeXSpi::transfer(const uint8_t *command_byte, const uint8_t *tx, uint8_t *rx, uint32_t len,
			 bool hold_selected)
{
	if (!_open)
		throw std::runtime_error("ProbeX: SPI session closed");
	if (!command_byte && len == 0)
		return;

	struct OnWire {
		uint32_t offset;
		unsigned count;
		unsigned discard;
	};
	std::deque<OnWire> outstanding;
	uint32_t sent = 0;
	bool first = true;
	bool failed = false;
	unsigned failure_status = 0;
	const bool write_data = tx != nullptr || rx == nullptr;
	const bool full_duplex = tx != nullptr && rx != nullptr && len != 0;

	const auto enqueue = [&]() {
		const unsigned prefix = first && command_byte ? 1 : 0;
		const unsigned tx_room = write_data ? _max_tx - prefix : len;
		const unsigned prefix_rx = full_duplex ? prefix : 0;
		const unsigned rx_room = rx ? _max_rx - prefix_rx : len;
		const unsigned count = std::min({len - sent, tx_room, rx_room});
		const unsigned rx_count = rx ? count + prefix_rx : 0;
		const uint8_t edges = hold_selected ? 0 :
			(first ? begin : 0) | (sent + count == len ? end : 0);
		const uint8_t flags = edges | (full_duplex ? duplex : 0);
		Bytes payload{shift_bytes, flags, 0, uint8_t(rx_count), uint8_t(rx_count >> 8)};
		if (prefix)
			payload.push_back(*command_byte);
		if (tx)
			payload.insert(payload.end(), tx + sent, tx + sent + count);
		else if (write_data)
			payload.insert(payload.end(), count, 0xff);
		send(spi, payload);
		outstanding.push_back({sent, rx ? count : 0, prefix_rx});
		sent += count;
		first = false;
	};

	while (!outstanding.empty() || (!failed && (first || sent < len))) {
		while (!failed && outstanding.size() < request_depth && (first || sent < len))
			enqueue();
		const auto chunk = outstanding.front();
		const auto reply = receive(spi, shift_bytes);
		outstanding.pop_front();
		if (reply[1] || reply.size() != 2U + chunk.count + chunk.discard) {
			if (!failed)
				failure_status = reply[1];
			failed = true;
		} else if (!failed && chunk.count) {
			std::memcpy(rx + chunk.offset, reply.data() + 2U + chunk.discard, chunk.count);
		}
	}
	if (failed) {
		// Drain the other queued reply before releasing the shared pads.
		_open = false;
		try {
			command(spi, {close_spi}, 2);
		} catch (...) {
			// Keep the first transfer error.
		}
		if (failure_status)
			throw std::runtime_error("ProbeX: SPI transfer failed with status " + std::to_string(failure_status));
		throw std::runtime_error("ProbeX: invalid SPI transfer response length");
	}
}

void ProbeXSpi::configureIce40(const uint8_t *data, uint32_t length)
{
	using namespace std::chrono_literals;

	// Lattice FPGA-TN-02001, Appendix A. Sample SPI_SS low at reset release.
	command(spi, {shift_bytes, begin, 0, 0, 0}, 2);
	command(spi, {config_io, 0}, 3);
	std::this_thread::sleep_for(100us);
	command(spi, {config_io, 1}, 3);
	std::this_thread::sleep_for(2ms);
	command(spi, {shift_bytes, end, 0, 0, 0}, 2);
	command(spi, {shift_bytes, unselected, 0, 0, 0, 0xff}, 2);

	command(spi, {shift_bytes, begin, 0, 0, 0}, 2);
	transfer(nullptr, data, nullptr, length, true);
	// This byte-oriented transport rounds 100 and 49 clocks up to 104 and 56.
	transfer(nullptr, nullptr, nullptr, 13, true);
	if (command(spi, {config_io}, 3)[2] != 1)
		throw std::runtime_error("ProbeX: iCE40 CDONE stayed low after 104 clocks");

	transfer(nullptr, nullptr, nullptr, 7, true);
	command(spi, {shift_bytes, end, 0, 0, 0}, 2);
}

void ProbeXSpi::configureGateMate(const uint8_t *data, uint32_t length)
{
	using namespace std::chrono_literals;

	// Keep CS# inactive while the FPGA enters SPI slave mode.
	command(spi, {config_io, 0}, 3);
	std::this_thread::sleep_for(500us);
	if (command(spi, {config_io}, 3)[2] != 0)
		throw std::runtime_error("ProbeX: GateMate configuration status stayed high in reset");
	command(spi, {config_io, 1}, 3);
	std::this_thread::sleep_for(500us);
	transfer(nullptr, data, nullptr, length);

	// The fixture supplies CFG_DONE && CFG_FAILED_N on the status input.
	const auto deadline = std::chrono::steady_clock::now() + 500ms;
	do {
		if (command(spi, {config_io}, 3)[2] == 1)
			return;
		std::this_thread::sleep_for(500us);
	} while (std::chrono::steady_clock::now() < deadline);
	throw std::runtime_error("ProbeX: GateMate configuration did not report success");
}

void ProbeXSpi::configureEfinix(const uint8_t *data, uint32_t length)
{
	using namespace std::chrono_literals;

	// Trion AN006 and Titanium AN033. Keep slave select low from reset through the tail clocks.
	command(spi, {shift_bytes, begin, 0, 0, 0}, 2);
	command(spi, {config_io, 0}, 3);
	std::this_thread::sleep_for(100us);
	if (command(spi, {config_io}, 3)[2] != 0)
		throw std::runtime_error("ProbeX: Efinix CDONE stayed high in reset");
	command(spi, {config_io, 1}, 3);
	std::this_thread::sleep_for(100us); // Covers Ti60's 32 us and T8's 1.2 us tDMIN.
	transfer(nullptr, data, nullptr, length, true);
	transfer(nullptr, nullptr, nullptr, 13, true); // 104 clocks after the last data byte.
	std::this_thread::sleep_for(1us);
	if (command(spi, {config_io}, 3)[2] != 1)
		throw std::runtime_error("ProbeX: Efinix CDONE stayed low after 104 clocks");
	command(spi, {shift_bytes, end, 0, 0, 0}, 2);
}

void ProbeXSpi::configureEf3Serial(const uint8_t *data, uint32_t length)
{
	using namespace std::chrono_literals;

	// DS600 Table 2-9-2: PROGRAMN low >= 1 us and INITN low <= 35 ms.
	// The fixture exposes INITN && DONE on the single status input.
	command(spi, {config_io, 0}, 3);
	std::this_thread::sleep_for(100us);
	if (command(spi, {config_io}, 3)[2] != 0)
		throw std::runtime_error("ProbeX: EF3 configuration status stayed high in reset");
	command(spi, {config_io, 1}, 3);
	std::this_thread::sleep_for(36ms);
	if (command(spi, {config_io}, 3)[2] != 0)
		throw std::runtime_error("ProbeX: EF3 configuration status rose before the transfer");
	transfer(nullptr, data, nullptr, length);

	const auto deadline = std::chrono::steady_clock::now() + 100ms;
	do {
		if (command(spi, {config_io}, 3)[2] == 1) {
			// DS600 2.9.4: continue SCLK for 6 us plus 10 periods after DONE.
			const uint32_t tail_clocks = (6 * _clock_hz + 999999) / 1000000 + 10;
			transfer(nullptr, nullptr, nullptr, (tail_clocks + 7) / 8);
			if (command(spi, {config_io}, 3)[2] == 1)
				return;
			throw std::runtime_error("ProbeX: EF3 INITN/DONE fell during wakeup");
		}
		std::this_thread::sleep_for(1ms);
	} while (std::chrono::steady_clock::now() < deadline);
	throw std::runtime_error("ProbeX: EF3 INITN/DONE did not report success");
}

void ProbeXSpi::configurePangoSerial(const uint8_t *data, uint32_t length)
{
	using namespace std::chrono_literals;
	// DS02001 Table 4-15 and UG040005 Figure 2-15 require 200 us
	// after INIT rises. Wait for the slower device family (TPL <= 11 ms).
	command(spi, {config_io, 0}, 3);
	std::this_thread::sleep_for(100us);
	if (command(spi, {config_io}, 3)[2] != 0)
		throw std::runtime_error("ProbeX: Pango Slave Serial configuration status stayed high in reset");
	command(spi, {config_io, 1}, 3);
	std::this_thread::sleep_for(12ms);
	transfer(nullptr, data, nullptr, length);

	// Keep clocking Type 1 NOPs while waiting for DONE (optional PLL lock).
	std::array<uint8_t, 128> nops{};
	for (unsigned i = 0; i < nops.size(); i += 4)
		nops[i] = 0xa0;
	const auto deadline = std::chrono::steady_clock::now() + 500ms;
	do {
		if (command(spi, {config_io}, 3)[2] == 1) {
			// At least 100 additional clocks after CFG_DONE is high.
			transfer(nullptr, nops.data(), nullptr, 16);
			if (command(spi, {config_io}, 3)[2] == 1)
				return;
			throw std::runtime_error("ProbeX: Pango Slave Serial INIT/DONE fell during wakeup");
		}
		transfer(nullptr, nops.data(), nullptr, nops.size());
	} while (std::chrono::steady_clock::now() < deadline);
	throw std::runtime_error("ProbeX: Pango Slave Serial INIT/DONE did not report success");
}

void ProbeXSpi::configurePgl22g(const uint8_t *data, uint32_t length)
{
	using namespace std::chrono_literals;
	const auto idle = [&] {
		// UG020005 Figure 2-33 requires at least one clock with CS high.
		command(spi, {shift_bytes, unselected, 0, 0, 0, 0xff}, 2);
	};

	// Strap MODE[2:0] to 101. The auxiliary input combines INIT_FLAG_N and CFG_DONE.
	command(spi, {config_io, 0}, 3);
	std::this_thread::sleep_for(1ms);
	if (command(spi, {config_io}, 3)[2] != 0)
		throw std::runtime_error("ProbeX: PGL22G configuration status stayed high in reset");
	command(spi, {config_io, 1}, 3);
	std::this_thread::sleep_for(100ms);

	// RDID: 8 opcode clocks, 24 dummy clocks and 32 reply clocks.
	const uint8_t rdid = 0xa1;
	std::array<uint8_t, 7> response{};
	transfer(&rdid, nullptr, response.data(), response.size());
	uint32_t id = 0;
	for (auto value = response.begin() + 3; value != response.end(); ++value)
		id = (id << 8) | *value;
	if ((id & 0x0fffffffU) != 0x00303899U)
		throw std::runtime_error("ProbeX: PGL22G Slave SPI IDCODE mismatch");

	idle();
	const uint8_t wren = 0x51;
	transfer(&wren, nullptr, nullptr, 0);
	idle();

	// PROGRAM: retain CS across the header and all pipelined DMA transfers.
	const std::array<uint8_t, 4> program{0x50, 0xff, 0xff, 0xff};
	command(spi, {shift_bytes, begin, 0, 0, 0}, 2);
	transfer(nullptr, program.data(), nullptr, program.size(), true);
	transfer(nullptr, data, nullptr, length, true);
	command(spi, {shift_bytes, end, 0, 0, 0}, 2);
	idle();

	const auto deadline = std::chrono::steady_clock::now() + 500ms;
	do {
		if (command(spi, {config_io}, 3)[2] == 1)
			return;
		std::this_thread::sleep_for(1ms);
	} while (std::chrono::steady_clock::now() < deadline);
	throw std::runtime_error("ProbeX: PGL22G INIT/DONE did not report success");
}

void ProbeXSpi::configureSlg47910(const uint8_t *data, uint32_t length)
{
	using namespace std::chrono_literals;

	// R19US0005EU0251 Figure 26. nSLEEP stays high on the board.
	command(spi, {config_io, 0}, 3);
	command(spi, {shift_bytes, begin, 0, 0, 0}, 2);
	std::this_thread::sleep_for(500us);
	command(spi, {config_io, 1}, 3);
	std::this_thread::sleep_for(3ms);
	if (command(spi, {config_io}, 3)[2] != 0)
		throw std::runtime_error("ProbeX: SLG47910 CONFIG stayed high before download");

	command(spi, {shift_bytes, end, 0, 0, 0}, 2);
	std::this_thread::sleep_for(3us);
	command(spi, {shift_bytes, begin, 0, 0, 0}, 2);
	transfer(nullptr, data, nullptr, length, true);

	const auto deadline = std::chrono::steady_clock::now() + 100ms;
	do {
		if (command(spi, {config_io}, 3)[2] == 1) {
			// Firmware raises CS and releases the bus in the same command.
			command(spi, {close_spi}, 2);
			_open = false;
			return;
		}
		std::this_thread::sleep_for(500us);
	} while (std::chrono::steady_clock::now() < deadline);
	throw std::runtime_error("ProbeX: SLG47910 CONFIG stayed low after download");
}

void ProbeXSpi::configureLatticeTarget(uint32_t idcode, const uint8_t *data, uint32_t length)
{
	using namespace std::chrono_literals;
	const auto set_selected = [&](bool selected) {
		command(spi, {shift_bytes, selected ? begin : end, 0, 0, 0}, 2);
	};
	const auto write_command = [&](const std::array<uint8_t, 4> &bytes, bool selected = false) {
		transfer(nullptr, bytes.data(), nullptr, bytes.size(), selected);
	};
	const auto read_word = [&](const std::array<uint8_t, 4> &bytes) {
		set_selected(true);
		write_command(bytes, true);
		// The target returns at least one FF, a zero start byte, then four MSB-first bytes.
		const auto deadline = std::chrono::steady_clock::now() + 100ms;
		bool padding_seen = false;
		bool data_started = false;
		unsigned received = 0;
		uint32_t word = 0;
		std::array<uint8_t, 16> sample{};
		do {
			transfer(nullptr, nullptr, sample.data(), sample.size(), true);
			for (uint8_t value : sample) {
				if (data_started) {
					word = (word << 8) | value;
					if (++received == 4) {
						set_selected(false);
						return word;
					}
				} else if (value == 0xff) {
					padding_seen = true;
				} else if (value == 0 && padding_seen) {
					data_started = true;
				} else {
					set_selected(false);
					throw std::runtime_error("ProbeX: Lattice Target SPI reply has an invalid start byte");
				}
			}
		} while (std::chrono::steady_clock::now() < deadline);
		set_selected(false);
		throw std::runtime_error("ProbeX: Lattice Target SPI reply timeout");
	};

	// CFGMODE is strapped low on the fixture. PROGRAMN and DONE use config GPIO.
	command(spi, {config_io, 0}, 3);
	std::this_thread::sleep_for(100us);
	if (command(spi, {config_io}, 3)[2] != 0)
		throw std::runtime_error("ProbeX: Lattice DONE stayed high during PROGRAMN reset");
	command(spi, {config_io, 1}, 3);
	std::this_thread::sleep_for(50ms);
	if (read_word({0x01, 0x01, 0, 0}) != idcode)
		throw std::runtime_error("ProbeX: Lattice Target SPI IDCODE mismatch");

	write_command({0x80, 0, 0x0c, 1}); // PROG_ENABLE, CRAM and INIT only.
	set_selected(true);
	write_command({0x05, 0, 0, 0}, true);
	transfer(nullptr, data, nullptr, length, true);
	set_selected(false);

	const auto deadline = std::chrono::steady_clock::now() + 1s;
	while (read_word({0x7b, 0, 0, 0}) & 0x0e) {
		if (std::chrono::steady_clock::now() >= deadline)
			throw std::runtime_error("ProbeX: Lattice Target SPI did not return to command mode");
		std::this_thread::sleep_for(1ms);
	}
	// Internal DONE and INITN high, configuration errors and BUSY clear.
	const uint32_t status = read_word({0x01, 0x07, 0, 0});
	if ((status & 0xffe01c8e) != 0x480)
		throw std::runtime_error("ProbeX: Lattice Target SPI configuration status failed: " + std::to_string(status));
	write_command({0x80, 0, 0x0e, 0});
	const auto wakeup_deadline = std::chrono::steady_clock::now() + 1s;
	do {
		if (command(spi, {config_io}, 3)[2] == 1)
			return;
		std::this_thread::sleep_for(1ms);
	} while (std::chrono::steady_clock::now() < wakeup_deadline);
	throw std::runtime_error("ProbeX: Lattice DONE stayed low after PROG_DISABLE");
}

int ProbeXSpi::spi_put(uint8_t cmd, const uint8_t *tx, uint8_t *rx, uint32_t len)
{
	transfer(&cmd, tx, rx, len);
	if (cmd == 0xab && len == 0) // Release deep power-down before probing the flash.
		std::this_thread::sleep_for(std::chrono::microseconds(200));
	return 0;
}

int ProbeXSpi::spi_put(const uint8_t *tx, uint8_t *rx, uint32_t len)
{
	transfer(nullptr, tx, rx, len);
	return 0;
}

int ProbeXSpi::spi_wait(uint8_t cmd, uint8_t mask, uint8_t cond, uint32_t timeout, bool)
{
	for (uint32_t count = 0; count < timeout; ++count) {
		uint8_t status;
		spi_put(cmd, nullptr, &status, 1);
		if ((status & mask) == cond)
			return 0;
	}
	return -ETIME;
}
