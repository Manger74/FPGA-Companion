# Networking

The FPGA Companion supports various ways of networking. What options are
available mainly depends on the MCU being used as the Companion.

### BL616

The BL616 comes with Wifi support built-in. Unfortunately many boards don't
include the antenna needed. Stand-alone BL616 boards like the Sipeed
M0S Dock include the antenna, most BL616 integrated directly onto Tang
FPGA boards don't.

The BL616 additionally supports USB Ethernet dongles based on the
Asix AX88772 and the Realtek RTL8152. These can be used to connect
to a wired network.

The integrated BL616 of the Tang Nano 20k, Primer 25k and Mega 138k Pro is
built without its own Wifi. These builds support an
[ESP-Wifi](https://github.com/MiSTle-Dev/esp_wifi) dongle on USB instead
(`src/bl616/esp_wifi.c`), preferably an ESP32-C3 or ESP32-S3 whose USB port is
connected directly to the chip (see below). `txpower` and `stats` in the
`[esp]` section work as described there, `esp_baud` and `burst` are not needed.
They also include the bridge for the NanoMig network card (nanoport), which
works with the ESP-Wifi dongle and the USB Ethernet dongles.

### ESP32

The ESP32 comes with Wifi integrated. It does not support any USB
Ethernet dongles.

### Pi-Pico RP2040 & RP2350

The Pi Pico family of devices also comes in ```-W``` variants
that have integrated WiFi support.

Furthermore they support wired ethernet through adapters based on
the Asix AX88772 chipset like the D-Link DUB-E100.

The RP2xxx also supports a
[ESP-Wifi](https://github.com/MiSTle-Dev/esp_wifi) to use a small
ESP32 dongle to bridge between USB and Wifi.

The fastest dongles are boards with an ESP32-C3 or ESP32-S3 whose USB port
is connected directly to the chip, e.g. the ESP32-C3 Super Mini or the
LILYGO T-Dongle-S3, running esp_wifi 0.3 or later. They have no serial
connection which limits the speed.

RP2350 builds move as many USB packets per millisecond as fit on the bus.
For this the USB host runs on the second core (`src/rp2040/usb_core1.c`).
If a USB device has trouble with that, `burst=0` limits it to one packet
per millisecond. The transmit power of the dongle can be set with
`txpower` (2 to 21 dBm). Many ESP32-C3 Super Mini boards don't connect at
full power, their firmware uses 8.5 dBm if nothing is set here. If there is no
connection after 20 seconds, the Companion tries 13 and 17 dBm as well. With a
fixed value it always uses that one:

```
[usb]
burst=0

[esp]
txpower=8
```

RP2040 builds fetch one USB packet per millisecond from the dongle.
Dongles whose USB-serial chip has 32 byte bulk packets (e.g. the CH343,
1a86:55d3) can't keep up with the default 921600 baud: frames from the
ESP32 arrive with CRC errors and connections hang. Lower the rate in
`config.ini` for these:

```
[esp]
esp_baud=460800
```

`stats=1` in the same section prints the counters of the link (frames,
CRC/SLIP errors, drops on both sides) every 5 seconds on the debug
console, which is also mirrored to telnet.

## Use cases

Currently the following use cases are implemented:

  - Serial AT modem emulation giving the core basic networking
    support to a simple AT command interface similar to classic
    telephone modems
  - NTP time synchronization allows the Companion to provide
    real time clock information to the core for RTC implementation
  - FTP allows to access the Companion from a PC via FTP to up- and
    download files from and to the SD card inside the device
  - Telnet allows to read log and debug info from the companion
  - Network card bridge for the NanoMig core (nanoport, SANA-II driver
    nanoport.device), see below

## Setup

In some cases no configuration is needed at all. Once a supported
ethernet USB adapter is connected, the Companion will configure
networking automatically through DHCP and display the IP address
briefly through the cores OSD. In the likely case that a valid
NTP server address is available through DHCP, the Companion will
synchronize the time and potentially forward this to the core.

The use of WiFi requires valid WiFi credentials. These need to
be configured though a file named ```config.ini``` stored in the
root of the SD-card. An examples file looks like this:

```
; network settings
[NETWORK]
MODE=manual          ; manual or dhcp
IP=192.168.0.12
MASK=255.255.255.0
GW=192.168.0.1
DNS=192.168.0.1      ; name server, only with MODE=manual

[NTP]
IP=192.53.103.108,192.53.103.104,192.53.103.103
TIMEZONE=+2          ; UTC+2

[WIFI]
SSID=MYSSID
PASS=MYPASSPHRASE
```

## AT WiFi Interface

Some cores support the AT Wifi Interface. These are currently the
Atari ST, the Macintosh and the C64 cores. The AT Command interface
provides a simple set of AT commands. Information about these
are also available through the AT command interface itself:

```
Supported commands:
  atscan                     - scan for WiFi networks
  atd <server>:<port>        - connect to <server> via TCP <port>
  ato                        - re-enter online mode
  ath                        - hang-up / disconnect from server
  <1sec>+++<1sec>            - escape to offline mode
  atpetscii                  - petscii input
  atascii                    - ascii input
```

This is meant to be used to dial into classic BBS accessible through internet
like the [Darkforce BBS](ttps://www.telnetbbsguide.com/bbs/dark-force-bbs/). This
would be accessed using the following command:

```
atd darkforce-bbs.dyndns.org:1040  
atd bbs.retro32.com:1337
```

## Network speed

The root of the FTP server shows one directory per storage device: `SD-Card`
and, while a USB drive is plugged in, `USB-Drive`. Both can be read and written.
Files that are in use as a disk or ROM image are protected.

The FTP server prints the speed of each transfer on the debug console and how
long it waited for the network and for the SD card. The file `/speedtest`
measures the network alone, without using the card:

```
curl -o test.bin ftp://192.168.0.2/speedtest
curl -T test.bin ftp://192.168.0.2/speedtest
```

On RP2040/RP2350 boards the FTP command `SITE SPI [kHz [mA]]` shows how many bit
slips were seen on the SPI connection to the FPGA. It can also change the SPI
clock and the drive strength of the pins until the next reset:

```
curl -Q "SITE SPI" -v ftp://192.168.0.2/
curl -Q "SITE SPI 10000 2" -v ftp://192.168.0.2/
```

A sector of the SD card that was hit by a bit slip is transferred again.

## NanoMig network card (nanoport)

Pico builds (RP2040/RP2350) bridge the nanoport network card of the
NanoMig core (SPI target 5, `src/nanoport.c`) into the active network
interface, WiFi or USB ethernet. Nothing needs to be configured on the
Companion: the bridge starts as soon as a core with the card is
detected and the network is up. The Amiga uses a virtual MAC address
(the Companion's MAC with the locally administered bit set) and gets its
own IP address in the local network, static or via DHCP. Only IPv4 and
ARP are bridged.

Details and the Amiga setup are described in `doc/NANOPORT.md` of the
NanoMig core.
