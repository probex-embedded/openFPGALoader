# ProbeX with openFPGALoader

[简体中文](#probex-zh-cn)

Use `-c probex-probe` with ProbeX USB V2 firmware. The older `-c probex` spelling still works. The build below enables ProbeX, SVF and the Xilinx Virtual Cable (XVC) server. It leaves other cable drivers disabled.

## Build on Debian or Ubuntu

```sh
sudo apt install git build-essential cmake pkg-config libusb-1.0-0-dev libudev-dev zlib1g-dev
git clone --branch probex-probe https://github.com/probex-embedded/openFPGALoader.git
cd openFPGALoader
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DENABLE_CABLE_ALL=OFF -DENABLE_PROBEX=ON -DENABLE_XILINX_VIRTUAL_CABLE_SERVER=ON -DENABLE_SVF_JTAG=ON
cmake --build build --parallel 8
./build/openFPGALoader --list-cables
./build/openFPGALoader --list-boards
```

The cable list shows compiled drivers. Look for `probex-probe` and `0x34b7:8003`. For Linux USB permissions, see [the udev rules](99-openfpgaloader.rules). With multiple probes, add `--usb-serial-num SERIAL` or `--busdev-num BUS:DEVICE`.

## Detect a JTAG chain and load SRAM

Check the target I/O voltage and connect GND, TCK, TMS, TDI and TDO. Connect VTref if required by your probe. Start at 1 MHz. After confirming the FPGA ID, replace `design.bit` with a matching Xilinx bitstream. The second command replaces the running design in volatile SRAM.

```sh
./build/openFPGALoader -c probex-probe --freq 1000000 --detect
./build/openFPGALoader -c probex-probe --freq 1000000 --write-sram design.bit
```

## Detect and program SPI NOR directly

Use firmware with SPI tunnel `0x11`. Connect SCLK, MOSI, MISO, CS# and GND, and ensure no other device drives the bus. Check the flash ID and capacity first. **The second command erases and writes flash starting at offset zero.** Back up the existing image and use a raw binary prepared for this board.

```sh
./build/openFPGALoader -c probex-probe --spi --freq 1000000 --detect
./build/openFPGALoader -c probex-probe --spi --freq 1000000 --write-flash --verify image.bin
```

## Share JTAG with Vivado over XVC

The server listens on all IPv4 interfaces. Restrict access to trusted hosts. For Vivado on the same machine, connect to `localhost:2542` in Hardware Manager.

```sh
./build/openFPGALoader -c probex-probe --freq 1000000 --xvc --port 2542
```

<a id="probex-zh-cn"></a>

# 使用 ProbeX 和 openFPGALoader 配置 FPGA

[English](#probex-with-openfpgaloader)

使用 ProbeX USB V2 固件时，用 `-c probex-probe` 选择探针。旧脚本中的 `-c probex` 仍可使用。以下构建启用 ProbeX、SVF 和 Xilinx Virtual Cable（XVC）服务端，关闭其他下载器驱动。

## 在 Debian 或 Ubuntu 上编译

```sh
sudo apt install git build-essential cmake pkg-config libusb-1.0-0-dev libudev-dev zlib1g-dev
git clone --branch probex-probe https://github.com/probex-embedded/openFPGALoader.git
cd openFPGALoader
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DENABLE_CABLE_ALL=OFF -DENABLE_PROBEX=ON -DENABLE_XILINX_VIRTUAL_CABLE_SERVER=ON -DENABLE_SVF_JTAG=ON
cmake --build build --parallel 8
./build/openFPGALoader --list-cables
./build/openFPGALoader --list-boards
```

下载器列表显示编译进程序的驱动。请确认列表中有 `probex-probe` 和 `0x34b7:8003`。Linux USB 访问权限可参考 [udev 规则](99-openfpgaloader.rules)。连接多支探针时，可用 `--usb-serial-num SERIAL` 或 `--busdev-num BUS:DEVICE` 指定设备。

## 检测 JTAG 链并加载到 SRAM

先核对目标板的 I/O 电压，连接 GND、TCK、TMS、TDI、TDO，按探针要求连接 VTref。建议从 1 MHz 开始。确认 FPGA ID 后，将 `design.bit` 换成匹配的 Xilinx 位流文件。第二条命令会替换 SRAM 中正在运行的设计，掉电后失效。

```sh
./build/openFPGALoader -c probex-probe --freq 1000000 --detect
./build/openFPGALoader -c probex-probe --freq 1000000 --write-sram design.bit
```

## 直接检测和烧写 SPI NOR

固件需支持 SPI 隧道 `0x11`。连接 SCLK、MOSI、MISO、CS# 和 GND，确保其他器件不驱动总线。先确认 Flash ID 和容量。**第二条命令会从地址零开始擦写 Flash 并校验。** 请先备份原有内容，使用为该板卡准备的原始二进制镜像。

```sh
./build/openFPGALoader -c probex-probe --spi --freq 1000000 --detect
./build/openFPGALoader -c probex-probe --spi --freq 1000000 --write-flash --verify image.bin
```

## 通过 XVC 连接 Vivado

服务端监听所有 IPv4 网络接口，请仅允许可信主机访问。在同一台电脑上使用 Vivado 时，在 Hardware Manager 中连接 `localhost:2542`。

```sh
./build/openFPGALoader -c probex-probe --freq 1000000 --xvc --port 2542
```

---

# openFPGALoader

<p align="right">
  <a title="Documentation" href="https://trabucayre.github.io/openFPGALoader"><img src="https://img.shields.io/website.svg?label=trabucayre.github.io%2FopenFPGALoader&longCache=true&style=flat-square&url=http%3A%2F%2Ftrabucayre.github.io%2FopenFPGALoader%2Findex.html&logo=GitHub"></a><!--
  -->
  <a title="'Test' workflow Status" href="https://github.com/trabucayre/openFPGALoader/actions/workflows/Test.yml"><img alt="'Test' workflow Status" src="https://img.shields.io/github/actions/workflow/status/trabucayre/openFPGALoader/Test.yml?branch=master&longCache=true&style=flat-square&label=Test&logo=github%20actions&logoColor=fff"></a><!--
  -->
  <a title="Releases" href="https://github.com/trabucayre/openFPGALoader/releases"><img src="https://img.shields.io/github/commits-since/trabucayre/openFPGALoader/latest.svg?longCache=true&style=flat-square&logo=git&logoColor=fff"></a>
</p>

<p align="center">
  <strong><a href="https://trabucayre.github.io/openFPGALoader/guide/first-steps.html">First steps</a> • <a href="https://trabucayre.github.io/openFPGALoader/guide/install.html">Install</a> • <a href="https://trabucayre.github.io/openFPGALoader/guide/troubleshooting.html">Troubleshooting</a></strong> • <a href="https://trabucayre.github.io/openFPGALoader/guide/advanced.html">Advanced usage</a>
</p>

Universal utility for programming FPGAs. Compatible with many boards, cables and FPGA from major manufacturers (Xilinx, Altera/Intel, Lattice, Gowin, Efinix, Anlogic, Cologne Chip). openFPGALoader works on Linux, Windows, macOS and OpenBSD.

Not sure if your hardware is supported? Check the hardware compatibility lists:

 * [FPGA compatibility list](https://trabucayre.github.io/openFPGALoader/compatibility/fpga.html)
 * [Board compatibility list](https://trabucayre.github.io/openFPGALoader/compatibility/board.html)
 * [Cable compatibility list](https://trabucayre.github.io/openFPGALoader/compatibility/cable.html)

Also checkout the vendor-specific documentation:
[Anlogic](https://trabucayre.github.io/openFPGALoader/vendors/anlogic.html),
[Cologne Chip](https://trabucayre.github.io/openFPGALoader/vendors/colognechip.html),
[Efinix](https://trabucayre.github.io/openFPGALoader/vendors/efinix.html),
[Gowin](https://trabucayre.github.io/openFPGALoader/vendors/gowin.html),
[Intel/Altera](https://trabucayre.github.io/openFPGALoader/vendors/intel.html),
[Lattice](https://trabucayre.github.io/openFPGALoader/vendors/lattice.html),
[Xilinx](https://trabucayre.github.io/openFPGALoader/vendors/xilinx.html).

OpenFPGALoader has a dedicated channel: [#openFPGALoader at libera.chat](https://web.libera.chat/#openFPGALoader).

## Quick Usage

`arty` in the example below is one of the many FPGA board configurations listed [here](https://trabucayre.github.io/openFPGALoader/compatibility/board.html).

```bash
openFPGALoader -b arty arty_bitstream.bit # Loading in SRAM
openFPGALoader -b arty -f arty_bitstream.bit # Writing in flash
```

You can also specify a JTAG cable model (complete list [here](https://trabucayre.github.io/openFPGALoader/compatibility/cable.html)) instead of the board model:

```bash
openFPGALoader -c cmsisdap fpga_bitstream.bit
```

## Usage

```
Usage: ./openFPGALoader [OPTION...] BIT_FILE
openFPGALoader -- a program to flash FPGA

      --altsetting arg          DFU interface altsetting (only for DFU mode)
      --bitstream arg           bitstream
      --secondary-bitstream arg
                                secondary bitstream (some Xilinx UltraScale
                                boards)
  -b, --board arg               board name, may be used instead of cable
  -B, --bridge arg              disable spiOverJtag model detection by
                                providing bitstream(intel/xilinx)
  -c, --cable arg               jtag interface
      --status-pin arg          JTAG mode / FTDI: GPIO pin number to use as a
                                status indicator (active low)
      --invert-read-edge        JTAG mode / FTDI: read on negative edge
                                instead of positive
      --vid arg                 probe Vendor ID
      --pid arg                 probe Product ID
      --cable-index arg         probe index (FTDI and cmsisDAP)
      --busdev-num arg          select a probe by it bus and device number
                                (bus_num:device_addr)
      --usb-serial-num arg      USB iSerial (FTDI chip or DirtyJTAG serial
                                number, or ESP32 iSerialNumber substring)
      --ftdi-serial arg         FTDI chip serial number (Deprecated)
      --ftdi-channel arg        FTDI chip channel number (channels 0-3 map to
                                A-D)
  -d, --device arg              device to use (/dev/ttyUSBx)
      --detect                  detect FPGA, add -f to show connected flash
      --dfu                     DFU mode
      --passive-serial          USB-Blaster passive serial mode      
      --dump-flash              Dump flash mode
      --bulk-erase              Bulk erase flash
      --enable-quad             Enable quad mode for SPI Flash
      --disable-quad            Disable quad mode for SPI Flash
      --target-flash arg        for boards with multiple flash chips (some
                                Xilinx UltraScale boards), select the target
                                flash: primary (default), secondary or both
      --external-flash          select ext flash for device with internal and
                                external storage
      --file-size arg           provides size in Byte to dump, must be used
                                with dump-flash
      --file-type arg           provides file type instead of let's deduced
                                by using extension
      --flash-sector arg        flash sector (Lattice and Altera MAX10 parts
                                only)
      --fpga-part arg           fpga model flavor + package
      --freq arg                jtag frequency (Hz)
  -f, --write-flash             write bitstream in flash (default: false)
      --index-chain arg         device index in JTAG-chain
      --misc-device arg         add JTAG non-FPGA devices <idcode,irlen,name>
      --ip arg                  IP address (XVC and remote bitbang client)
      --list-boards             list all supported boards
      --list-cables             list all supported cables
      --list-fpga               list all supported FPGA
  -m, --write-sram              write bitstream in SRAM (default: true)
  -o, --offset arg              Start address (in bytes) for read/write into
                                non volatile memory (default: 0)
      --pins arg                pin config TDI:TDO:TCK:TMS or
                                MOSI:MISO:SCK:CS[:HOLDN:WPN]
      --probe-firmware arg      firmware for JTAG probe
                                (usbBlasterII/xilinxPlatformCableUsb)
      --protect-flash arg       protect SPI flash area
      --quiet                   Produce quiet output (no progress bar)
  -r, --reset                   reset FPGA after operations
      --scan-usb                scan USB to display connected probes
      --skip-load-bridge        skip writing bridge to SRAM when in
                                write-flash mode
      --skip-reset              skip resetting the device when in write-flash
                                mode
      --spi                     SPI mode (only for FTDI in serial mode)
      --unprotect-flash         Unprotect flash blocks
  -v, --verbose                 Produce verbose output
      --verbose-level arg       verbose level -1: quiet, 0: normal,
                                1:verbose, 2:debug
      --force-terminal-mode     force progress bar output as if connected to
                                a terminal
  -h, --help                    Give this help list
      --verify                  Verify write operation (SPI Flash only)
      --xvc                     Xilinx Virtual Cable Functions
      --port arg                Xilinx Virtual Cable and remote bitbang Port
                                (default 3721)
      --mcufw arg               Microcontroller firmware
      --conmcu                  Connect JTAG to MCU
  -D, --read-dna                Read DNA (Xilinx FPGA only)
  -X, --read-xadc               Read XADC (Xilinx FPGA only)
      --read-register arg       Read Status Register(Xilinx FPGA only)
      --user-flash arg          User flash file (Gowin LittleBee FPGA only)
  -V, --version                 Print program version
      --Version                 Print program version (Deprecated)

Mandatory or optional arguments to long options are also mandatory or optional
for any corresponding short options.

Report bugs to <gwenhael.goavec-merou@trabucayre.com>.
```

By default **spiOverJtag** are search into `${CMAKE_INSTALL_FULL_DATAROOTDIR}`
(*/usr/local/share/* by default). It's possible to change this behaviour by
using an environment variable:

```bash
export OPENFPGALOADER_SOJ_DIR=/somewhere
openFPGALoader xxxx
```

or

```
OPENFPGALOADER_SOJ_DIR=/somewhere openFPGALoader xxxx
```

`OPENFPGALOADER_SOJ_DIR` must point to directory containing **spiOverJtag**
bitstreams.

## Sponsors/Partners

![Sponsors](https://github.com/user-attachments/assets/cb4efce1-ed0c-461c-bd05-9caeb440870d)
