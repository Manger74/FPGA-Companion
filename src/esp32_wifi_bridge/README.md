# ESP32 WiFi bridge

Firmware that turns a plain ESP32 USB stick into a WiFi network card for
the FPGA Companion. It was written for the
[ESP32-KEY](https://github.com/wuxx/esp32-key) (classic ESP32 behind a
CH343P USB UART), but any ESP32 board with a USB UART works.

```
WiFi AP <~~~> ESP32 (WiFi STA, no IP stack) <-- UART 3 Mbaud --> USB UART <-- USB --> Companion (lwIP netif "w0")
```

Unlike the older PPP dongle approach, the ESP32 does not run an IP
stack and no PPP is involved. It just forwards raw Ethernet frames
between WiFi and the serial line. The Companion runs DHCP, ARP, TCP etc.
on a normal Ethernet interface, exactly like with an ASIX USB LAN adapter.

## Protocol

Every packet is SLIP framed: `0xC0 | type | payload | CRC32 (LE) | 0xC0`.

| type | direction | payload |
|------|-----------|---------|
| 0x01 | both | one Ethernet II frame (no FCS) |
| 0x02 | ESP -> host | status: MAC, link state, RSSI, channel, last disconnect reason, SSID |
| 0x03 | host -> ESP | `ssid\0password\0`, stored in the ESP's flash |
| 0x04 | host -> ESP | request status |
| 0x05 | ESP -> host | log text |

Packets with a wrong CRC are dropped, so boot ROM output on the line is
harmless. See [main/proto.h](main/proto.h), which is shared with the
Companion firmware.

A WiFi station may only send frames with its own MAC address. The host
therefore uses the MAC the ESP reports in its status, and the firmware
also rewrites the source MAC of every frame.

## Building and flashing (ESP-IDF 5.1 or later)

```bash
cd src/esp32_wifi_bridge
idf.py set-target esp32
idf.py menuconfig    # optional: "esp32-wifi-tap" -> baud rate, default SSID/password
idf.py -p /dev/ttyACM0 flash
```

UART0 carries the binary protocol, so the firmware prints no console
log. The baud rate (default 3000000) must match
`CFG_TUH_CDC_LINE_CODING_ON_ENUM` in `src/rp2040/tusb_config.h`.

## Use with the Companion

Currently enabled for the RP2040/RP2350 Dev25K build (`-DBOARD=DEV25K`),
which supports one USB CDC ACM device. The old PPP dongle can still be
selected with `-DUSE_ESP32_PPP=ON`.

The WiFi credentials come from the `[WIFI]` section of `config.ini`
(see [NETWORKING.md](../../NETWORKING.md)). The Companion sends them to
the stick when the stick reports a different SSID; the stick keeps them
in flash. The AT command `atssid <ssid>,<passphrase>` works as well.
`atscan` is not supported.

The Companion's PIO USB host moves at most one 64 byte packet per
endpoint and 1 ms frame, i.e. about 64 KB/s. There is no flow control
between the ESP32 and the USB UART, so a faster UART overruns the USB
UART's buffer, frames get lost and TCP falls back to retransmission
timeouts (about 10 KB/s). The firmware therefore paces its output to
`CONFIG_LINK_TX_BYTES_PER_MS` (default 48, about 48 KB/s). It also drops
multicast and IPv6 frames (`CONFIG_LINK_DROP_MULTICAST`,
`CONFIG_LINK_DROP_IPV6`), which the Companion does not use. For
`esp-tap` on a PC set the pacing to 0 and disable both filters.

## Testing on a Linux PC

`host/esp-tap.c` turns the stick into a Linux TAP interface, useful to
test the stick without a Companion:

```bash
cd host && make
sudo ./esp-tap -d /dev/ttyACM0 -s MYSSID -p MYPASSPHRASE   # credentials only needed once
sudo dhclient esptap0
```
