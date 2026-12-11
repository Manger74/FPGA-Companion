/*
 * Serial link protocol between the ESP32 and the host (shared by firmware and host tool).
 *
 * Each packet is SLIP-framed (RFC 1055: END=0xC0, ESC=0xDB, ESC_END=0xDC, ESC_ESC=0xDD):
 *
 *     END | type(1) | payload(n) | crc32(4, little endian) | END
 *
 * crc32 is the standard zlib/Ethernet CRC-32 over type+payload.
 * Packets with a bad CRC or unknown type are silently dropped, so boot-ROM
 * garbage on the line is harmless.
 */
#pragma once
#include <stdint.h>
#include <stddef.h>

#define SLIP_END     0xC0
#define SLIP_ESC     0xDB
#define SLIP_ESC_END 0xDC
#define SLIP_ESC_ESC 0xDD

enum {
    PKT_ETH        = 0x01, /* both ways: one raw Ethernet II frame (dst,src,type,payload; no FCS) */
    PKT_STATUS     = 0x02, /* ESP->host: struct pkt_status, followed by SSID bytes (not 0-terminated) */
    PKT_SET_WIFI   = 0x03, /* host->ESP: "ssid\0password\0" (stored in flash by the WiFi driver) */
    PKT_GET_STATUS = 0x04, /* host->ESP: no payload, ESP answers with PKT_STATUS */
    PKT_LOG        = 0x05, /* ESP->host: plain text log line */
};

enum {
    LINK_IDLE       = 0, /* no credentials configured */
    LINK_CONNECTING = 1,
    LINK_UP         = 2,
};

typedef struct __attribute__((packed)) {
    uint8_t mac[6];   /* ESP STA MAC: the host interface must use this MAC */
    uint8_t link;     /* LINK_* */
    int8_t  rssi;     /* dBm, 0 if not connected */
    uint8_t channel;  /* 0 if not connected */
    uint8_t reason;   /* last disconnect reason (wifi_err_reason_t, truncated) */
} pkt_status_t;

#define ETH_MAX_FRAME 1514
#define PKT_MAX       (1 + ETH_MAX_FRAME + 4)

/* Standard CRC-32 (zlib/Ethernet), nibble table: small and fast enough for a few Mbit/s. */
static inline uint32_t crc32_update(uint32_t crc, const uint8_t *p, size_t n)
{
    static const uint32_t t[16] = {
    0x00000000u, 0x1DB71064u, 0x3B6E20C8u, 0x26D930ACu,
    0x76DC4190u, 0x6B6B51F4u, 0x4DB26158u, 0x5005713Cu,
    0xEDB88320u, 0xF00F9344u, 0xD6D6A3E8u, 0xCB61B38Cu,
    0x9B64C2B0u, 0x86D3D2D4u, 0xA00AE278u, 0xBDBDF21Cu
    };
    crc = ~crc;
    while (n--) {
        crc ^= *p++;
        crc = (crc >> 4) ^ t[crc & 15];
        crc = (crc >> 4) ^ t[crc & 15];
    }
    return ~crc;
}
