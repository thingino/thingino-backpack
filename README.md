# thingino backpack

Firmware for an ESP32-S3 (or an ESP32-S2, an ESP32-C5 or -C6 without USB, or, untested so
far, an ESP32-P4) strapped to one
thingino camera, which makes that camera flashable and debuggable over the network with
nothing else attached:

- **Flashing.** The thingino-dfu daemon (`dfu-remote`) runs on the unit, with the camera's
  USB port on the ESP32-S3's USB host. `thingino-dfu --host` and the web flasher's remote
  mode talk to it as they would to a Linux host: detect, bootstrap, read, write, verify.
- **Serial consoles.** The camera's UART over TCP, raw and as RFC 2217, and up to two more
  for the camera's other chips: a battery or motor MCU, a Wi-Fi chip.
- **Network for the camera.** Set in Settings, the camera's USB port is an ASIX USB Ethernet
  adapter instead, bridged onto the unit's Wi-Fi: the camera's U-Boot and Linux get an
  address from your network (see [USB network adapter](#usb-network-adapter)).
- **Power and boot pin.** The unit switches the camera's power and holds its boot pin, so it
  can put the camera into the bootrom on request and power-cycle one that stopped
  answering on USB.
- **Flash chip.** With a SOIC-8 clip on the camera's flash, the unit is a flash programmer
  for flashrom, for a camera that no longer boots far enough to be flashed over USB.
- **Findable like a camera.** A thingino-style Wi-Fi setup portal on first boot, then mDNS
  `_thingino._tcp` and a status page, which the
  [thingino app](https://github.com/thingino/thingino-app) lists and opens.
- **Status page.** The camera's controls, a terminal on its consoles, the clip's and the
  board's wiring, and every setting: see [Status page](#status-page).
- **Part of a bench.** The [hardware-development-lab](https://github.com/gtxaspec/hardware-development-lab)
  relay panel finds units on its network and drives them next to its relay boards: see
  [On a bench panel](#on-a-bench-panel).

Nothing is stored on the unit: the client sends the loader pair with each bootstrap, and
images stream through it, so a unit without PSRAM does as well.

![The status page's Camera tab while the dfu-remote daemon writes the camera's flash](docs/status-camera.png)

## Chips

| Chip     | Build                                   | Network  | Camera USB | Status           |
|----------|-----------------------------------------|----------|------------|------------------|
| ESP32-S3 | `./image.sh`, or `./image.sh octal`     | Wi-Fi    | full speed | in use           |
| ESP32-S2 | `./image.sh s2`                         | Wi-Fi    | full speed | S2 Mini, in use  |
| ESP32-P4 | `./image.sh p4`                         | Ethernet | high speed | builds, untested |
| ESP32-C6 | `./image.sh c6`                         | Wi-Fi    | none       | XIAO ESP32C6     |
| ESP32-C5 | `./image.sh c5`                         | Wi-Fi    | none       | ESP32-C5-Zero    |

- **ESP32-S3:** the build runs on every S3 module, and uses quad PSRAM (R2) where there is
  any, for longer boot logs. Octal (R8: N8R8, N16R8) takes a build of its own, `esp32s3-octal`
  in the releases. Either runs on the other's boards, only without their PSRAM. The page's
  header shows what the chip has.
- **ESP32-S2:** one core and 320 KB of SRAM, which does not hold a bootstrap next to Wi-Fi,
  so the build is for modules with PSRAM (quad, like the 2 MB of an S2FN4R2), and puts all
  it can there: the heap, Wi-Fi's buffers and the daemon's stack. On boards whose only USB
  port is the native one, that port is the camera's. The S2's Wi-Fi draws more than a weak
  supply holds up: at full TX power one unit browned out at boot and reset silently under
  load, stable from 15 dBm down (Settings > Wi-Fi > TX power), or on a stiffer 5 V. A
  camera on the same supply shows it as a camera that drops off USB part way through a long
  transfer, while the radio sends the data: on one bench, reads failed at 15 and 20 dBm and
  went through at 8.
- **ESP32-P4:** no radio, so the unit is on Ethernet: the chip's EMAC with an IP101 PHY on
  ESP-IDF's P4 default pins, which are those of Espressif's P4 Function EV board
  (`src/eth.rs`). Addresses come by DHCPv4 and SLAAC, there is no setup portal, and the
  hostname is `thingino-backpack-xxxx` from the Ethernet MAC. The camera's USB goes to the
  high-speed port. The camera's power, boot pin and UART are on GPIO20 to 23, picked
  without a particular board in mind. ESP-IDF 5.5 builds for P4 silicon 3.1 and later;
  `sdkconfig.esp32p4` says what earlier chips need.
- **ESP32-C6:** no USB host, so no camera USB and no dfu-remote daemon: the build leaves out
  the `usb` feature. Everything else works: power, boot pin, the consoles, the boot log, the
  flash programmer (flashrom, and scriba's backpack mode) and updates. Enter bootrom holds
  the boot pin through the power cycle for two seconds, since the bootrom cannot be seen.
  The pins are those of the Seeed XIAO ESP32C6, on the built-in antenna unless the Antenna
  setting picks its u.FL; its USB-C port powers it and carries the unit's own log, which
  leaves UART0 for a second console. Reflashing it over that port: `esptool --chip esp32c6
  write-flash 0x0 full.bin`.

  | XIAO pin | GPIO   | Use                        | XIAO pin | GPIO   | Use                      |
  |----------|--------|----------------------------|----------|--------|--------------------------|
  | D0       | GPIO0  | camera power               | D6       | GPIO16 | free (the ROM's boot log)|
  | D1       | GPIO1  | BOOTSEL                    | D7       | GPIO17 | flash HOLD               |
  | D2       | GPIO2  | flash CS                   | D8       | GPIO19 | flash CLK                |
  | D3       | GPIO21 | flash VCC                  | D9       | GPIO20 | flash DO                 |
  | D4       | GPIO22 | UART TX, to the camera's RX| D10      | GPIO18 | boot pin, flash DI       |
  | D5       | GPIO23 | UART RX, from its TX       |          |        |                          |
- **ESP32-C5:** no USB host either, so the same as the C6: no camera USB and no dfu-remote
  daemon, everything else. Wi-Fi on 2.4 and 5 GHz. The pins are those of the Waveshare
  ESP32-C5-Zero (an ESP32-C5HF4: 4 MB flash, no PSRAM), whose edge brings out GPIO1 to 10:
  the S2's and S3's numbers fit, clear of the C5's strapping pins (GPIO2, 3, 7 and 25 to
  28), with the clip's HOLD on GPIO10. The board's antenna switch (GPIO26) is set by the
  Antenna setting (onboard by default: GPIO26 low). Its USB-C port powers it and carries the
  unit's own log, which leaves UART0 for a second console. Reflashing it over that port:
  `esptool --chip esp32c5 write-flash 0x0 full.bin`.

  | C5-Zero pin | Use                        | C5-Zero pin | Use                          |
  |-------------|----------------------------|-------------|------------------------------|
  | GP1         | UART TX, to the camera's RX| GP6         | BOOTSEL                      |
  | GP2         | UART RX, from its TX       | GP7         | flash CLK                    |
  | GP3         | flash VCC                  | GP8         | flash DO                     |
  | GP4         | camera power               | GP9         | boot pin, flash DI           |
  | GP5         | flash CS                   | GP10        | flash HOLD                   |

## Wiring

![The Wiring tab: an ESP32-S3-DevKitC-1 with each pin the backpack uses marked](docs/status-wiring.png)

The status page's Wiring tab draws the unit's board with these marked:

| ESP32-S3, -S2   | ESP32-P4                  | Camera                                                                   |
|-----------------|---------------------------|--------------------------------------------------------------------------|
| GPIO4           | GPIO20                    | Power switch (a MOSFET module or similar): high = camera on              |
| GPIO9           | GPIO21                    | Flash DI, pin 5 of an SOIC-8 NOR flash (open-drain: low = boot from USB) |
| GPIO6           | GPIO48                    | SoC BOOTSEL, on boards that bring it out (see below)                     |
| GPIO1 (TX)      | GPIO22 (TX)               | UART RX                                                                  |
| GPIO2 (RX)      | GPIO23 (RX)               | UART TX                                                                  |
| GPIO19, GPIO20  | the high-speed port's own | USB D-, D+                                                               |
| GND             | GND                       | GND                                                                      |

- The S2 and S3 share every pin but the flash's HOLD, and GPIO1 to 9 are on the edge pins of
  the common boards:
  DevKitC-style boards, every XIAO ESP32S3 (GPIO1 to 6 are D0 to D5, GPIO7 to 9 are D8 to
  D10), and the S3 Super Mini, Waveshare ESP32-S3-Zero and S2 Mini, which label their pins
  with GPIO numbers.
- GPIO19 and GPIO20 are the only pins the S2's and S3's USB PHY reaches. On a XIAO, a Super
  Mini, an S3-Zero or an S2 Mini they go only to the USB-C port, which is then the camera's:
  the board runs from its 5V pin (VBUS on the S2 Mini), and reflashing it means holding BOOT
  while plugging it into the computer. The P4's high-speed port has D- and D+ pins of its
  own, which are not GPIOs.
- Some DevKitC-style boards have a solder jumper on the back labeled USB-OTG, which
  connects the native USB port's VBUS to the board's 5 V. Whether it needs closing depends
  on the board and on how the camera is hooked up: a camera on that port that gets no VBUS
  may not enumerate.
- On a XIAO ESP32S3 Sense, GPIO7 to 9 are shared with the expansion board's SD card slot,
  which has to stay empty.
- The P4's power, boot and UART pins were picked without a particular board in mind: move
  them in `src/main.rs` if the board needs those GPIOs, and keep off its strapping pins,
  GPIO34 to 38.
- The UART is 3.3 V on both sides. The ESP32's TX only drives the camera's RX while the
  camera has power: a driven RX back-powers an unpowered SoC, and some then fail to cold
  boot.
- The boot pin only ever pulls low or lets go, so it never feeds an unpowered camera.
  Pulled low through a power-on, it keeps the bootrom from reading the SPL, and the bootrom
  falls back to USB boot. Its level is set before it becomes an output, so it cannot glitch
  the flash of a running camera when the ESP32 boots.
- BOOTSEL is for boards that bring out the SoC's boot select, rather than relying on the
  flash's DI: it moves with the boot pin, so whichever of the two is wired does the job. It
  is pulled low by default, open-drain as the boot pin; it can be set to driven high on the
  status page, or with `curl -X POST 'http://<host>.local/api/camera?bootsel=high'`. Driven
  high, it is only driven while the unit has the camera's power switched on, since a pin
  driven into an unpowered SoC feeds it; a camera powered from elsewhere counts as on.
- The power switch should switch the supply's + side. The camera's ground also reaches the
  ESP32 through the USB cable and the UART ground, so a switch on the ground side can be
  bypassed. A P-channel MOSFET does it, with an N-channel one driving its gate from the GPIO,
  as on the dual-MOSFET (Si4599 and the like) modules:

  | Module pin | To |
  |---|---|
  | PS2 (P source) | supply +, and a 10 kΩ resistor to PG2 |
  | PG2 (P gate)   | ND1, and the 10 kΩ resistor |
  | PD2 (P drain)  | the camera's + |
  | NG1 (N gate)   | the power GPIO, and 100 kΩ to ground |
  | NS1 (N source) | ground, shared by the supply, the camera and the backpack |

  The 10 kΩ pull-up is not optional: without it the P-channel gate floats and the camera
  stays half on. The 100 kΩ keeps the camera off while the backpack boots and its pin
  floats, and turns it off if the GPIO wire comes loose; without it the gate holds its
  charge and the camera can stay on. A GPIO that reads well under 3.3 V when on is wired
  into a short (the GPIO wire on NS1, or a bridge between NG1 and NS1).
- The ESP32's own log is on UART0 at 115200 8N1: GPIO43 TX and GPIO44 RX on the S2 and S3
  (D6 and D7 on a XIAO), GPIO37 TX and GPIO38 RX on the P4. On the S3, GPIO44 is the flash's
  HOLD instead, and the log is output only. Boards with a USB-UART bridge bring it out
  there; the S2 Mini has neither the bridge nor the pins. The camera's USB port is never a
  console. The log goes quiet while UART0 serves a camera's chip: UART 3 on the S3, UART 2
  on the S2 ([Extra UARTs](#extra-uarts)).
- UART 2 and 3 take the flash clip's pins. On the S2 and S3, UART 2 has TX on GPIO5 and RX
  on GPIO8 (the clip's CS and DO), UART 3 TX on GPIO7 and RX on GPIO3 (CLK and VCC); on the
  P4, GPIO45 and 47, and GPIO46 and 32. Their TX, like UART 1's, only drives while the
  camera has power.
- The pins are set in `src/main.rs`, per chip. The status page draws them on the board,
  for the DevKitC-1 (and its CH343 copies, whose two USB ports are swapped), the S3 Super
  Mini, the XIAO ESP32S3 and the S2 Mini, and lists them for any other. The flash
  programmer's clip has pins of its own, in [Flash chip](#flash-chip).

## Flashing a release

Each [release](https://github.com/thingino/thingino-backpack/releases) has three images per
chip (`esp32s3`, `esp32s2`, `esp32p4`, `esp32c6`, `esp32c5`) and a `SHA256SUMS`:

- `thingino-backpack-<chip>.bin` is a first install: the bootloader, the partition table
  and the app in one image, written at 0x0. It erases the saved Wi-Fi, so the unit starts
  in its setup portal.
- `thingino-backpack-<chip>-app.bin` is an update, which keeps the Wi-Fi settings: upload it
  in the status page's Firmware section (see [Firmware updates](#firmware-updates)), or
  write it at 0x20000 over USB after erasing the OTA state at 0xf000.
- `thingino-backpack-<chip>-bootloader.bin` updates the bootloader of an installed unit, in
  the same Firmware section (see [Firmware updates](#firmware-updates)). It is what
  [bootrom at startup](#bootrom-at-startup) needs on a camera that shares the backpack's
  supply.

```sh
esptool.py --chip esp32s3 write_flash 0x0 thingino-backpack-esp32s3.bin
esptool.py --chip esp32s3 erase_region 0xf000 0x2000
esptool.py --chip esp32s3 write_flash 0x20000 thingino-backpack-esp32s3-app.bin
```

Units on 0.1.x have a single firmware slot and no OTA state: they take the first-install
image once, and then update over the network. Its Wi-Fi settings are kept by writing a
local build's `bootloader.bin` at 0x0, `partition-table.bin` at 0x8000 and `app.bin` at
0x20000 instead, after the same `erase_region`.

The images are built for 4 MB of flash and boot on 4, 8 and 16 MB modules. CI builds all
five on every push and publishes them when a `v*` tag is pushed.

## Building

Requirements:

- The Rust toolchain from [espup](https://github.com/esp-rs/espup) (`channel = "esp"`),
  which has the Xtensa targets of the S2 and S3, the P4's `riscv32imafc-esp-espidf` and the
  C5's and C6's `riscv32imac-esp-espidf`,
  plus `ldproxy` and `espflash` (`cargo install ldproxy espflash`).
- ESP-IDF v5.5.5, at `~/esp/esp-idf-v5.5.5` by default (`env.sh` sets `IDF_PATH`).

Cargo fetches the daemon, the DFU core and the ESP-IDF USB host backend from
[thingino-dfu-rs](https://github.com/thingino/thingino-dfu-rs) at commit e88f5c4 (dfu protocol 2).

```sh
./image.sh          # ESP32-S3, images/: bootloader.bin, partition-table.bin, app.bin, full.bin
./image.sh octal    # ESP32-S3 with octal PSRAM, images/octal/
./image.sh s2       # ESP32-S2, images/s2/
./image.sh p4       # ESP32-P4, images/p4/
./image.sh c6       # ESP32-C6 (XIAO ESP32C6), no USB, images/c6/
./image.sh c5       # ESP32-C5 (ESP32-C5-Zero), no USB, images/c5/
```

The first build of each compiles ESP-IDF and takes a while; each builds in a target
directory of its own. Release builds use link-time optimization, which makes linking take
a few minutes and the app about a tenth smaller.

`full.bin` is the other three in one image, the one a release calls
`thingino-backpack-<chip>.bin`. Flash it once, with the chip and the directory that match:

```sh
esptool.py --chip esp32s3 write_flash 0x0 images/full.bin
```

After that, updates go over the network ([Firmware updates](#firmware-updates)), or over
USB with `erase_region 0xf000 0x2000` and `write_flash 0x20000 images/app.bin`; both keep
the saved Wi-Fi settings. The build fails when the app outgrows its 1.9 MB OTA slot.

## Tutorials

Short tutorials that play in the browser are at https://thingino.github.io/tutorials/backpack/:
installing the firmware, the hookup, flashing with a clip, and a tour of the status page.
Their source is [thingino/tutorials](https://github.com/thingino/tutorials).

## First boot

On the P4 there is nothing to set up: it takes its addresses on Ethernet. The S2 and S3,
with no saved network, open an access point named `THINGINO-BACKPACK-xxxx` (the
last four hex digits of its MAC) at 172.16.0.1, and answer the thingino cameras' setup
API. Either:

- use the [thingino app](https://github.com/thingino/thingino-app), which finds it by the
  `THINGINO-` prefix and derives the Wi-Fi key on the phone, or
- join the access point and open http://172.16.0.1/ (most phones open it by themselves).

Enter the network, its passphrase, and a hostname (default `thingino-backpack-xxxx`). The
unit restarts and joins. It keeps rejoining after any outage, takes IPv6 addresses by
SLAAC as well as DHCPv4, and announces itself over mDNS.

To set it up again, press **Reset Wi-Fi** on the status page (or `curl -X POST
http://<host>.local/api/wifi-reset`): it forgets the network, the hostname and the TX power
and restarts into the setup portal. Erasing the NVS partition (`esptool.py erase_region
0x9000 0x6000`) does the same without a network.

## Using it

| Port     | Service                                                                         |
|----------|---------------------------------------------------------------------------------|
| 80       | Status page, its API (`/api/...`) and its terminal's WebSocket                  |
| 2217     | Camera console, RFC 2217                                                        |
| 3000     | Camera console, raw                                                             |
| 3001     | UART 2, raw, when it is on                                                      |
| 3002     | UART 3, raw, when it is on                                                      |
| 5050     | thingino-dfu daemon (`dfu-remote`)                                              |
| 8888     | Flash programmer, flashrom's serprog (IPv4 only, for now)                       |
| 5353/udp | mDNS: the hostname, and `_thingino._tcp` for the thingino app                   |

`<host>` below is the hostname, as `<host>.local`, or an address.

### Status page

`http://<host>.local/` has five tabs:

- **Camera**: power, boot pin, USB devices and who has the flash chip, the power and
  bootrom buttons, and the dfu-remote and console commands, with copy buttons.
- **Terminal**: the consoles in the browser ([Terminal](#terminal)).
- **Boot log**: the camera's console from its last power-on, as it comes in
  ([Boot log](#boot-log)).
- **Flash chip**: the flashrom command, VCC and HOLD, and the clip's wiring.
- **Wiring**: the board with the pins in use marked, for the DevKitC-1 and its CH343
  copies, the S3 Super Mini, the XIAO ESP32S3, the S2 Mini, the XIAO ESP32C6 and the
  ESP32-C5-Zero, and a table of them for any
  board. The unit guesses its board from the chip (an S3 with flash in its package is a
  Super Mini); a board picked here is kept on the unit, for every browser, and
  `curl -X POST 'http://<host>.local/api/board?board=xiao'` does the same.
- **Settings**: the UARTs, the camera at startup, BOOTSEL, the USB port and the USB network
  adapter, the terminal's colors and where it sits, the Wi-Fi link and TX power, firmware
  updates and a restart of the backpack.

The header shows the unit's Wi-Fi signal, the chip's temperature and its uptime (hover it
for why it last started). While the dfu-remote daemon works on the camera, a pill beside
them says what it is doing (bootstrapping, erasing, writing, verifying, reading) and for how
long, and the camera's power and boot buttons are greyed out until it is done.

The page is built into the firmware and gets everything about the unit from the API:
`/api/info` has its name, chip, version, uptime (`uptime_s`), ports, addresses and pins,
the PSRAM in the chip (`psram`: `chip_mb`, and whether the build has it in use, `used`),
and the chip's temperature (`temp_c`), which the page's header shows. That is the die's, from the chip's
own sensor, and reads in whole degrees: a guide, not a thermometer.
`/api/log` has the unit's own recent log, the last 8 KB of it, for a board whose log UART is
not wired or serves a camera's chip. After a crash, `/api/info` has its reason as `panic`: a
Rust panic's message, or for a crash in ESP-IDF its kind and the address it happened at,
which `addr2line` against the build's ELF turns into a line. The log repeats it at every
start until the power goes, and notes the last allocation that failed.

### Flashing

```sh
thingino-dfu --host <host>.local:5050 -l          # list what is on the USB port
thingino-dfu --host <host>.local:5050 -b          # bootstrap a camera in the bootrom
thingino-dfu --host <host>.local:5050 -r dump.bin
thingino-dfu --host <host>.local:5050 -w image.bin --verify
```

The unit holds no loaders, so the client sends the pair with each bootstrap: that takes
thingino-dfu 2.1.0 or later, and the web flasher at webflash.thingino.com does it too.
IPv6 addresses go in brackets and quoted: `--host '[2001:db8::1]:5050'`. In the web
flasher, choose remote mode and enter `<host>.local:5050`.

#### Booting from RAM

A whole system can run on the camera with nothing written to its flash. The bootstrap's
U-Boot takes the kernel and an initrd into RAM over DFU, and boots them from its prompt on
the console. Done some fifty times on a T23N with 64 MB; the addresses and `mem=` are its:

1. Open the console, then bootstrap a camera in its bootrom: `thingino-dfu --host <host>.local:5050 --cpu t23n -b`.
2. About 3 s after U-Boot's banner send one Ctrl-C, which ends its DFU gadget. At the prompt,
   a line at a time:

   ```
   setenv dfu_alt_info 'k ram 0x82000000 0x800000;i ram 0x81800000 0x800000'
   dfu 0 ram 0
   ```
3. From the computer, `--alt k -w uImage.lzma`, then `--alt i -w initrd.xz` (2 MB takes 13 s).
4. One Ctrl-C for the prompt again, then, with the size of `initrd.xz` in hex:

   ```
   setenv bootargs mem=42M@0x0 rmem=22M@0x2a00000 console=ttyS1,115200n8 panic=0
   setenv bootargs ${bootargs} mtdparts=spi0.0:-(flash)ro rdinit=/init rd_start=0x81800000 rd_size=<size>
   bootm 0x82000000
   ```

The kernel needs `BLK_DEV_INITRD` and `RD_XZ`, and the camera's own device tree; `ro` in
`mtdparts` keeps it from writing the flash. A U-Boot banner before the bootstrap or after
`bootm` means the camera has started, or is about to start, from its flash.

### Console

Up to four clients share each UART, across its raw and RFC 2217 ports and the status
page's terminal: the page, socat and an agent can watch the camera together. Each gets
all of the output, and what any of them types goes to the camera. A fifth takes the place of
the oldest, which is told who took it, so a client that vanished never locks the console.
RFC 2217 sets the UART and drives the camera's lines, so there is one RFC 2217 client at a
time, beside the others; a new one takes over from the last. A client that takes no output
for 2 s is dropped, so it cannot hold up the rest. Output while nobody is connected is
dropped.

```sh
socat -,rawer,escape=0x1d tcp:<host>.local:3000     # Ctrl-] leaves
python3 -m serial.tools.miniterm rfc2217://<host>.local:2217 115200
```

RFC 2217 clients can set the baud rate, data bits, parity and stop bits, send a break, and
drive the camera through the modem lines the way esptool's auto-reset circuit drives an
ESP32's EN and IO0:

| DTR | RTS | Camera                   |
|-----|-----|--------------------------|
| on  | off | boot pin held            |
| off | on  | power cut                |
| on  | on  | unchanged                |
| off | off | unchanged                |

Terminals assert both lines when they open, which leaves the camera alone. The lines act
once they have been stable for 100 ms, so a client that sets them one at a time never
pulses the boot pin, and whatever they asserted is undone when the client disconnects.
The UART goes back to its own baud rate and 8N1 then too.

#### Terminal

The status page's Terminal tab is a console in the browser, over a WebSocket at
`/api/console` (UART 1), `/api/console/1` or `/api/console/2`. It is a client like socat,
sharing the UART with the others, and its badge says how many are connected. It shows colors and
busybox's line editing, and sends every key, Ctrl and the arrow keys included; Ctrl-C over a
selection copies it instead. Plain text, on the Settings tab, drops the colors and bold a
console sends, for this browser. A terminal whose connection drops reconnects by itself; one
taken over by another client says so and stays closed. Each UART keeps its own scrollback.
Full-screen programs (vi, top) need a terminal on the TCP port.

Hex, on the terminal's bar, shows bytes instead, for a chip that speaks a binary protocol: 16 a
row, with the time and what is printable, and a new row after a pause of 0.1 s. Keys are not sent
then; the box under the terminal sends bytes, such as `a5 5a 03`.

The terminal can also be docked to an edge of every tab, bottom, top, left or right, and
stays connected as you move between tabs. Dock, on the terminal's bar, docks it; the arrows
there move it to another edge, To tab puts it back on its own tab, and ▾ folds it to its
bar. Drag its inner edge to resize it. Settings > Terminal > Where does the same, and the
choice is kept in the browser. On a phone, left and right dock at the bottom.

The terminal's bar also has the camera's own buttons (power off or on, power cycle, enter
bootrom, hold or release the boot pin), so a docked terminal is a whole bench: watch the
console and drive the camera from it.

![The terminal docked at the bottom of the Camera tab, showing a camera's boot](docs/status-docked.png)

#### Boot log

The unit records UART 1 from each camera power-on, whether or not a terminal is open: when
the backpack itself powers up, which is when a camera on its supply boots, and when it
switches the camera on. The Boot log tab shows it as it comes in, with Copy, Download and
Power-cycle and record (which needs the power switch). Each recording replaces the last,
and is kept in memory until the next, or a restart of the backpack. With PSRAM the last
eight are kept, in 512 KB altogether, and the tab has a list of them; the oldest makes room.

- It runs for 5 s to 2 min, set on the tab (`POST /api/camera?bootlog_s=30`, kept across
  restarts), and stops at 32 KB whatever the setting, or 512 KB with PSRAM. The tab says why
  it stopped: its time was up, the limit, or memory running out, which ends the recording and nothing else.
- A camera behind the power switch is recorded whole. One on the backpack's supply starts
  before the backpack's firmware has the UART, so its first moments are missing; the log
  says how many milliseconds after power-on the recording began. UART 1 is set up before
  anything else, and the bootloader (v3) leaves out its own log and, on a power-on, the
  check of the whole app, to make that as early as it can be.
- `GET /api/bootlog` is the text, after a line on how it was made; `?download` as a file.
  `GET /api/camera` reports it as `bootlog`, with the earlier ones as `past`, and
  `?boot=<id>` has one of those.

#### Extra UARTs

A camera with more than one chip worth watching, a battery or motor MCU, a Wi-Fi chip, can
have two more consoles: UART 2, raw on port 3001, and UART 3 on 3002. They take the flash
clip's pins ([Wiring](#wiring)), so the flash programmer is off while either is on. On the
S3, UART 3 is UART0, so the unit's own log goes quiet while it is on; a crash would still
print there. The S2 has room for UART 2 alone, which is its UART0.

Each UART has a name and a baud rate, both kept across restarts, and a new baud rate takes
effect at once. Turning UART 2 or 3 on or off restarts the unit. On the Settings tab, or:

```sh
curl http://<host>.local/api/uarts
curl -X POST 'http://<host>.local/api/uarts?uart=1&on=1'      # UART 2 on, and restart
curl -X POST 'http://<host>.local/api/uarts?uart=1&name=Battery%20MCU'
curl -X POST 'http://<host>.local/api/uarts?uart=1&baud=57600'
curl -X POST 'http://<host>.local/api/uarts?uart=1&pull=up'
curl -X POST 'http://<host>.local/api/uarts?uart=1&tx_always=1'
```

`uart` counts from 0, the camera SoC's, which is always on.

`pull` is what the ESP32 holds the UART's RX at while nothing drives it, kept across restarts
and set at once:

- `down`, the default, keeps the line of a chip without power quiet.
- `up` is for a chip whose TX is open drain, which only pulls low. It is weak, about 45k; on
  long wires or near a power supply add a 4.7k or 10k resistor from RX to 3.3 V.
- `off` leaves RX to the wiring.

TX drives the line only while the camera's power is on, as driving a chip without power can
stop it from booting. `tx_always=1` keeps it driving with the camera off, for a chip with a
supply of its own. Set at once and kept too.

### Camera power and boot pin

The status page has buttons for all of these, and the same actions are an HTTP API:

```sh
curl http://<host>.local/api/camera
curl -X POST 'http://<host>.local/api/camera?action=bootrom'
```

| Action         | What it does                                                            |
|----------------|-------------------------------------------------------------------------|
| `power-on`     | Switch the camera on                                                    |
| `power-off`    | Switch the camera off                                                   |
| `power-cycle`  | Off for a second, then on                                               |
| `bootrom`      | Hold the boot pin, power-cycle, release the pin as soon as the bootrom enumerates |
| `boot-hold`    | Hold the boot pin                                                       |
| `boot-release` | Release the boot pin                                                    |

`bootrom` releases the pin as soon as the bootrom shows up, because U-Boot needs the flash
afterwards. It reports failure, and releases the pin, when nothing enumerates within 10
s, or when the camera was still on the USB bus after its power was cut: then the power
switch is not doing its job. A `bootrom` followed by `thingino-dfu -b` puts a camera into
the DFU gadget without anyone touching it.

Answers are JSON: `{"ok":true,"message":...}` or `{"ok":false,"error":...}`. `GET
/api/camera` reports the power, the boot pin, the USB devices enumerated and their VID:PID,
how long a USB transfer has gone unanswered, the power cycles done for recovery, BOOTSEL's
sense, whether the USB port is connected, and what the dfu-remote daemon is doing to the
camera (`dfu`: `idle`, `bootstrapping`, `erasing`, `writing`, `verifying` or `reading`) and
for how many seconds (`dfu_s`). `POST /api/camera?bootsel=low` or `high` sets
BOOTSEL's sense, saved across restarts.

#### Bootrom at startup

`POST /api/camera?startup=bootrom`, or Enter bootrom under Boot at backpack power-up on the
Settings tab, saved across restarts, puts the camera into its bootrom every time the
backpack powers up; `startup=normal` turns it off. A restart of the backpack, as after an
update, does not put the camera into its bootrom, since it may be running.

A camera on the backpack's own supply reads its boot pin within milliseconds of power-up,
long before the firmware runs. The backpack's bootloader holds the boot pin, and BOOTSEL as
its setting has it, at that moment, from a record the firmware keeps in a sector no
partition uses (0x1f000). The firmware keeps the pin held until the bootrom enumerates, then
releases it. If nothing enumerates within 10 s, it does what `bootrom` does, for a camera
behind the power switch. `GET /api/camera` reports the setting (`startup`) and whether the
unit's bootloader can hold the pin (`early_hold`): an older one cannot, until it is
updated (see [Firmware updates](#firmware-updates)).

Leave the power off for 10 s before switching on. After 4 s the camera now and then missed
the held pin and started from its flash; after 10 s, in 49 power-ups, it never did.

#### USB port

A camera whose SoC hosts a USB Wi-Fi module on the same lines as the backpack's USB cannot
have a second host on them. `POST /api/camera?usb_port=off`, or USB disconnected on the
status page, saved across restarts, takes the backpack off the lines: its root port powers
down, so it stops resetting and enumerating, and on the S2 and S3 its PHY lets go too, its
pull resistors off and its pads disconnected. `usb_port=on` takes them back, and a device on
the port enumerates. `bootrom` is refused while the port is off, as the bootrom only shows
up on USB.

Left on with such a camera, the backpack notices for itself: the module comes and goes under
a new address every half second, and four fresh devices within 6 s, more than a bootrom and a
DFU gadget make, let go of the lines until the camera's power goes. Ingenic devices (`a108`,
the bootrom and thingino's gadget) never count, and the lines are never let go of while one
is on the bus; the DFU daemon itself only takes Ingenic devices (`usb_fought` in
`/api/camera`, and on the page). Switching the camera off, a power cycle, or Enter bootrom
takes them back.

- Off is not unwired. At its own restart the backpack's port comes up for a moment before
  the setting applies, and at USB high speed, which many Wi-Fi modules use, the stub of
  wire alone can upset the camera's link: keep D+ and D- short, or switch them with a USB
  switch IC.
- On the P4, only the port powers down: its high-speed PHY stays on the lines.

#### USB network adapter

On the S2 and S3 the camera's USB port can be a network adapter for the camera instead of
its USB host: Settings > Camera > USB network adapter, or

```sh
curl -X POST 'http://<host>.local/api/camera?usb_adapter=on'    # off for DFU again
```

The setting is saved and applied by a restart of the backpack that keeps the camera
powered. With it on, the backpack is an ASIX AX88772 USB Ethernet adapter, the chip whose
drivers U-Boot (`asix`, in thingino's builds) and Linux (`asix`) already have, so the camera
needs nothing new:

```
=> usb start
Bus usb@b3500000: 2 USB Device(s) found
=> dhcp
DHCP client bound to address 192.168.1.50 (3331 ms)
```

- The camera is on your network as a client of its own: its frames are bridged onto the
  backpack's Wi-Fi, and your network's DHCP server gives it an address, so `tftp`, `nfs`
  and `ping` work from U-Boot, and SSH to it from the LAN.
- A Wi-Fi client sends from its own MAC only, so the camera's frames leave under the
  backpack's: in the Ethernet header, ARP and the DHCP request, which also carries a client
  identifier of the camera's own, so the server leases it an address apart from the
  backpack's. The access point sees one station with two addresses; most allow it.
- IPv4 only: the camera's IPv6 is dropped, as two stacks behind one MAC would clash.
- Full-speed USB: about 6 Mbit/s each way on an S3, 3 to 4 on an S2.
- The camera's USB must be a host, as its U-Boot and Linux make it for a USB Ethernet
  adapter. There is no DFU while the adapter is on: the dfu-remote daemon does not run,
  the DFU section leaves the status page, and `bootrom` and the USB port setting are
  refused until it is switched off.
- `/api/camera` reports the setting as `usb_adapter`.

### Flash chip

The unit speaks flashrom's serprog protocol on port 8888 and drives a SOIC-8 clip on the
camera's flash chip, so flashrom 1.4.0 or later on any computer that reaches the unit reads
and writes the chip over the network. The camera is either off, with the unit powering the
chip, or parked in its bootrom on its own supply: see [VCC and HOLD](#vcc-and-hold). It is
off while UART 2 or 3 is on, as they take its pins ([Extra UARTs](#extra-uarts)).

| ESP32-S3, -S2        | ESP32-P4             | Flash chip                                          |
|----------------------|----------------------|-----------------------------------------------------|
| GPIO5                | GPIO45               | CS, pin 1                                           |
| GPIO8                | GPIO47               | DO, pin 2                                           |
| GPIO7                | GPIO46               | CLK, pin 6                                          |
| GPIO9, the boot pin  | GPIO21, the boot pin | DI, pin 5, wired already as the boot pin            |
| GPIO3                | GPIO32               | VCC, pin 8 (or the unit's 3V3, on a bare chip)      |
| GPIO44 (S2: GPIO40)  | GPIO53               | HOLD, pin 7                                         |
| none                 | none                 | WP, pin 3: unconnected                              |
| GND                  | GND                  | GND, pin 4                                          |

![SOIC-8 flash, top view, with the backpack pin for each clip pin](docs/clip-wiring.svg)

- Pin 1 is the chip's dot, and the clip's red wire goes on it. A clip on backwards puts the
  unit's 3.3 V on the chip's ground pin, a short: the unit drops off Wi-Fi and browns out.
- 3.3 V chips only. A 1.8 V chip (W25Q...W, GD25LQ, MX25U, XM25QU) needs a level shifter
  and a 1.8 V supply.
- VCC and HOLD, when set to be driven, are only driven while flashrom has the pins
  enabled: VCC powers the chip first, then HOLD goes high so that nothing can pause the
  chip; afterwards both are let go. That suits a backpack soldered to the camera's flash
  for good. On the camera's board, VCC is its 3.3 V rail and HOLD one of the SoC's quad
  data lines, so outside a session they are the camera's, and it boots as if the backpack
  were not there.
- WP stays unconnected: a chip heeds it only to keep its status register locked, and only
  with quad mode off, so reading, writing and erasing work without it. A chip locked that
  way (SRWD set, quad mode off) needs WP tied to VCC before flashrom can clear its block
  protection.
- A GPIO gives about 40 mA. If powering the chip through pin 8 also feeds more of the
  camera's 3.3 V rail than that, the voltage sags; drive a high-side switch from the VCC
  GPIO instead.
- A clip on a bare chip can take VCC from the unit's 3V3 instead, with WP and HOLD tied to
  it.
- GPIO44 is an edge pin on every S3 board: D7 on a XIAO, RX on the Super Mini and the
  S3-Zero. It is UART0's RX too: on DevKitC-style boards the USB-UART bridge drives it high.
  That is HOLD's level in a session anyway, but outside one the bridge still drives it,
  into an unpowered chip through its HOLD pin or into a running camera's quad data line, so
  a backpack soldered to a camera's flash wants a board without a bridge there. The S2
  Mini has no GPIO44; on the S2, HOLD is GPIO40, an edge pin there.

#### VCC and HOLD

Each is a setting, driven (the default) or left alone, and VCC can be off too, on the status
page or with `curl -X POST 'http://<host>.local/api/flash?vcc=off&hold=driven'`; `GET /api/flash` reports them.
They apply from the next flashrom run on, and are saved across restarts.

- VCC driven: the unit powers the chip through pin 8, and the camera has to be off. This
  suits a bare chip, and boards whose 3.3 V rail feeds little besides the flash.
- VCC left alone: the chip runs on the camera's own supply. This is for boards where the
  flash shares the SoC's 3.3 V rail, as on Ingenic cameras: powering that rail through the
  clip boots the SoC, its bootrom takes over the flash's pins, and reads come back as 0xFF
  or 0x00 after the first few milliseconds. Each flashrom run parks the camera first
  instead: its power cut for a second, then back on with the boot pin (and BOOTSEL) held for
  two, so the bootrom finds no SPL and leaves the flash alone. Where the SoC drives DI
  harder than the boot pin pulls it, as on a T23 board, only BOOTSEL parks it: wire the
  board's boot select there. The camera stays on, its power actions refused, until flashrom
  is done, and then goes off. Parking needs the unit's power switch to cut the camera's
  supply: a camera still on the USB bus, or still driving its UART TX, after the cut is
  refused, the boot pin untouched. A camera powered from elsewhere is parked by hand: hold
  the boot pin, power the camera on, then run flashrom, which takes the held pin for the
  camera parked and lets it go.
- VCC off: nothing feeds pin 8, and the camera stays off. With HOLD driven, the chip runs on
  what comes in through its HOLD pin, too little on some boards to wake the SoC, which then
  stays out of the way. For reading only: erasing and writing take far more power, and a chip
  that browns out partway is left corrupt. Read twice and compare.
- HOLD driven: high through the session, so nothing pauses the chip. A chip with quad mode
  off needs it, on a board that leaves HOLD floating.
- HOLD left alone: for chips in quad mode, which take HOLD for a data line and ignore it,
  and boards that pull it up. On DevKitC-style boards, the USB-UART bridge drives GPIO44
  whatever the setting, so unplug HOLD there for a board the bridge should not feed.

Then run flashrom from any computer that reaches the unit. Until flashrom's serprog client
gains IPv6 (1.8.0 has none), this is IPv4 only, though the unit listens on IPv6 too: where
`<host>.local` does not resolve to an IPv4 address, give it the one the status page lists.

Besides serprog's own commands, the unit offers one more in its command map, `O_PROGRAM`
(0x30), for clients that know it: page programming with the write enable and the status
polling done on the unit, which makes a write one round trip per run of pages instead of
several per page. Its parameters are the address width (3 or 4 bytes), the address (4
bytes), the length (3) and the page size (2), little-endian, then the data; it answers ACK
once every page is programmed, or NAK. flashrom only uses the commands it knows, so nothing
changes for it.

#### Pin drive strength

How hard the unit drives each pin is a setting, from 0 (weakest, about 5 mA) to 3 (strongest,
about 40 mA), on the Settings tab or:

```sh
curl http://<host>.local/api/drive
curl -X POST 'http://<host>.local/api/drive?clk=3&mosi=3'
curl -X POST 'http://<host>.local/api/drive?clk=default&mosi=default'
```

The lines are the clip's `cs`, `clk`, `mosi`, `vcc` and `hold`, the UARTs' `tx1` to `tx3`, and
the camera's `power`, `boot` and `bootsel`. Each takes effect at once and is saved across
restarts. `boot`, `cs` and `vcc` are at 3 unless set otherwise, the rest at 2. The clip's MOSI is the
boot pin: it has the strength of `mosi` while flashrom runs and of `boot` otherwise.

In circuit, try VCC off first ([VCC and HOLD](#vcc-and-hold)), then VCC from the unit's 3V3
pin. A camera's SoC can drive the flash's CS against the unit, and the chip then stops
answering partway, which is why `cs` is at 3. That is no cure for a board that draws more than the VCC
GPIO gives: power the chip from the unit's 3V3 pin there, or through a switch on it that the VCC
GPIO turns on. On the 3V3 pin the chip has power whenever the unit does, so unplug the unit
before moving the clip.

#### From a browser

A browser cannot open a TCP socket, so `POST /api/spi` on the status page's port carries the
same commands: `O_SPIOP`, `O_PROGRAM` and `NOP`, one after another in the request body,
their answers streamed back in the response. It is a client of the serprog port like any
other, so flashrom, another client and a browser take turns: one that finds it busy gets a
`409` after two seconds. The chip stays lent between requests, and goes back five seconds
after the last one, or at once with `?release=1`.

A page needs Chrome's Local Network Access to reach it from HTTPS (`fetch` with
`targetAddressSpace: 'local'`), and the unit serves only pages it trusts: scriba's web
version (`https://scriba.thingino.com`), a page on the computer's own loopback, and its own
status page. Requests without an `Origin`, from anything but a browser, are served too.

```sh
curl -X POST 'http://<host>.local/api/camera?action=power-off'   # when VCC is driven
flashrom -p serprog:ip=<host>.local:8888                         # probe: names the chip
flashrom -p serprog:ip=<host>.local:8888 -r dump.bin
flashrom -p serprog:ip=<host>.local:8888 -r check.bin && cmp dump.bin check.bin
flashrom -p serprog:ip=<host>.local:8888 -w image.bin            # erases, writes, verifies
```

- With VCC driven, the camera has to be off: its power off, nothing on its USB port, and
  its UART TX low, as an unpowered camera leaves it. The unit starts with the camera on, so
  after it restarts, switch the camera off again. `Error: could not enable output buffers`
  is the unit refusing to drive the clip for one of those reasons.
- The unit drives the clip only while flashrom has the pins enabled. Until flashrom is
  done, every camera action but `power-off` is refused, and that one too while the camera
  is parked; a client that leaves, or one quiet for 30 s, gets the pins back to high-Z.
- When several chip definitions match, flashrom asks for one: add `-c` with the name that
  matches the chip's marking, as `-c "MX25L12835F/MX25L12873F"`.
- Two reads that match are the check that the clip grips every leg; a write verifies
  itself.
- The SPI clock is 8 MHz unless flashrom asks for another (`spispeed=2M`), up to 20 MHz.
- A whole-chip read takes about 25 s for 16 MB. Every SPI command is a network round trip,
  so writing a page takes about 13 ms: about 55 s for each megabyte that changes, and
  flashrom skips the blocks that already match. Before writing, flashrom reads the whole
  chip, and it verifies the whole chip afterwards, about 25 s each. With a layout and `-i`,
  `-N` (`--noverify-all`) keeps both to the included regions, which leaves damage to the
  rest of the chip unchecked:

```sh
flashrom -p serprog:ip=<host>.local:8888 -l layout.txt -i uboot -N -w image.bin
```

### On a bench panel

The [hardware-development-lab](https://github.com/gtxaspec/hardware-development-lab) panel
looks for `thingino-backpack-*` hosts among `_thingino._tcp` once a minute and adds each one
it finds, so a unit on the panel's network shows up there by itself; one elsewhere is added
by address. Each gets a card with the camera's power and boot pin, Enter bootrom, power
cycle, the USB devices on the port and the console, and the panel's MCP servers and skills
drive the unit the same way, flashing straight through its port 5050. The panel holds the
console for all of its viewers at once, as one of the UART's clients.

### Firmware updates

The status page's Firmware section takes a release's `thingino-backpack-<chip>-app.bin`,
and the unit restarts into it; an HTTP POST does the same:

```sh
curl -X POST --data-binary @thingino-backpack-esp32s3-app.bin http://<host>.local/api/ota
curl http://<host>.local/api/ota         # {"version":...,"slot":"ota_1","state":"valid"}
```

- The image goes into the OTA slot that is not running, and nothing switches until it is
  checked: an image for another chip, a first-install image, or one that does not verify
  is refused, and the running firmware stays.
- A new firmware is on probation until the unit has an address on its network. If it
  resets before that, or has none within five minutes, the bootloader goes back to the
  firmware it replaced. Until then, further updates are refused.
- An update takes about 15 s, the restart included. Better not while a camera is being
  flashed: writing the unit's own flash pauses it for moments at a time.
- During an update's restart the power pin is not driven for about a second, so a camera
  behind a power switch with a pull-down goes off and back on.

Restart, under Firmware on the Settings tab, or `curl -X POST http://<host>.local/api/restart`,
restarts the backpack without an update. It latches the power pin first, so the camera keeps
its power through the restart.

The same section takes a release's `thingino-backpack-<chip>-bootloader.bin`, and the page
asks before sending it:

```sh
curl -X POST --data-binary @thingino-backpack-esp32s3-bootloader.bin \
  'http://<host>.local/api/ota?part=bootloader'
```

The image is written to unused flash first (0x12000) and checked there: an app image, one
for another chip, or one that does not verify is refused, and the bootloader on the unit
stays. Only then is it copied over the bootloader, which takes about a quarter of a second,
and runs from the next start; `GET /api/ota` reports its version (`bootloader`). A power cut
during that copy leaves a unit that starts only after a flash over USB, so keep the power
on.

### Recovery

A camera that stops serving USB without leaving the bus leaves a control transfer
unanswered for good, and the ESP-IDF USB host has no transfer timeout. When that lasts 10
s, or when three port power cycles in a row fail to get the camera enumerated, the unit
power-cycles the camera. It backs off from 30 s to 10 min while that keeps happening, and
leaves a camera alone while its power is meant to be off or a bootrom entry is running.

### Wi-Fi link and TX power

The status page's header shows the signal of the network the unit is on, and its Settings
tab the network's name and channel too.

On the S2 and S3, the radio transmits at up to 20 dBm. The status page's Wi-Fi section
turns that down, to anywhere from 2 dBm, for a supply that browns out when the radio
transmits or a flash clip whose reads come back wrong. The setting is kept across restarts
and forgotten by Reset Wi-Fi, and the same is an HTTP API:

```sh
curl http://<host>.local/api/wifi     # {"tx_dbm":20,"brownout":false,"rssi":-52,"ssid":"home","channel":6}
curl -X POST 'http://<host>.local/api/wifi?tx_dbm=13'
```

After a brownout reset the radio stays at 13 dBm or less until a reset for any other
reason, whatever the setting, and `brownout` is `true`.

The XIAO ESP32C6 and the ESP32-C5-Zero have an RF switch between an onboard antenna and a
u.FL (IPEX) connector. The Wi-Fi section's Antenna setting picks one, at once and on every
boot after, onboard by default:

```sh
curl -X POST 'http://<host>.local/api/wifi?antenna=external'   # or onboard
```

`GET /api/wifi` reports it as `antenna` (null on a board without a switch).

## Memory

Nothing but the length of the boot logs depends on PSRAM, and the stack sizes and the
streaming are shaped for a unit without. The log prints the internal heap every 10 s (free, lowest ever, largest block)
and every task's unused stack every minute. On a T31X with a console client attached, the
lowest free heap is about 100 KB, reached during a bootstrap, and about 120 KB during reads
and writes.

## Security

Nothing on the unit asks for credentials: anyone who can reach it can flash the camera,
type into its console, cut its power, and replace the unit's own firmware. Keep it on a
network you trust.

## Troubleshooting

- **No address for the camera through the USB network adapter**: the access point refuses
  a second address on a station's MAC (some enterprise ones do), or the camera's USB is not
  a host. The backpack's log shows `bridge: host MAC` once the camera sends, and `bridge:
  host has` with its address once the DHCP server acknowledges it.

- **Brownouts at Wi-Fi start-up** (`BOD` in the log, reset loops): the radio's calibration
  is the current peak. After a brownout reset the radio comes up at 13 dBm instead of 20,
  until a reset for any other reason; a camera and the ESP32 on one weak USB port need a
  powered hub. Brownouts while the unit runs: lower the TX power on the status page.
- **An update that is gone after a restart**: a reset before the new firmware has confirmed
  itself puts the old one back. A camera booting on the same supply can cause it, by a
  brownout. Keep it in its bootrom for the update ([Bootrom at startup](#bootrom-at-startup)).
- **flashrom reads that differ between runs**: the clip's leads pick up the radio, or the
  chip's supply sags when it transmits. Shorten the leads, put 100 nF across the chip's VCC
  and GND, lower `spispeed=`, or lower the TX power on the status page. A test chip on long
  leads read wrong at 20 dBm and right at 13 dBm until it was rewired.
- **flashrom aborts with `buffer overflow detected`**: the hostname did not resolve, and
  flashrom (1.4.0 to 1.8.0, at least) crashes instead of saying so. Give it the unit's
  IPv4 address.
- **RFC 2217 or the raw console stalls over IPv4 while IPv6 works**: some access points'
  hardware receive offload turns the Ethernet padding of tiny frames (1 to 5 bytes of TCP
  payload, as keystrokes are) into payload, and the connection desyncs. OpenWrt's airoha
  hardware GRO does this; turning it off (`ethtool -K <if> rx-gro-hw off`) fixes it.

## License

GPL-2.0-or-later, the same as thingino-dfu-rs, which the firmware is built on. See
[`LICENSE`](LICENSE).

The status page's typeface, Montserrat (`src/fonts/`), is under the SIL Open Font License
1.1; see [`src/fonts/OFL.txt`](src/fonts/OFL.txt).
