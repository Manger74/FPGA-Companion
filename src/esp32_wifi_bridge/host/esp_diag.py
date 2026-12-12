#!/usr/bin/env python3
"""Check an ESP32 WiFi bridge stick directly on a PC (Windows, Linux, macOS).

    py -m pip install pyserial
    py esp_diag.py COM11            (Linux: python3 esp_diag.py /dev/ttyACM0)
    py esp_diag.py COM11 -b 3000000 -s MYSSID -p MYPASS   (store credentials)

Prints the stick's status (MAC, WiFi state, SSID, RSSI), its log lines and,
once per second, how many frames and bytes arrive, split by kind.
Stop with Ctrl+C.
"""
import argparse, struct, sys, time, zlib
import serial

END, ESC, ESC_END, ESC_ESC = 0xC0, 0xDB, 0xDC, 0xDD
LINK = {0: "kein WLAN konfiguriert", 1: "verbinde ...", 2: "VERBUNDEN"}


def encode(t, payload=b""):
    body = bytes([t]) + payload
    body += struct.pack("<I", zlib.crc32(body))
    out = bytearray([END])
    for c in body:
        if c == END:
            out += bytes([ESC, ESC_END])
        elif c == ESC:
            out += bytes([ESC, ESC_ESC])
        else:
            out.append(c)
    out.append(END)
    return bytes(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port")
    ap.add_argument("-b", "--baud", type=int, default=3000000)
    ap.add_argument("-s", "--ssid")
    ap.add_argument("-p", "--password", default="")
    a = ap.parse_args()

    ser = serial.Serial()
    ser.port, ser.baudrate, ser.timeout = a.port, a.baud, 0.1
    try:
        ser.dtr = False   # both lines equal = ESP32 runs normally
        ser.rts = False
    except OSError:
        pass
    ser.open()
    if a.ssid:
        ser.write(encode(3, a.ssid.encode() + b"\0" + a.password.encode() + b"\0"))
        print("WLAN-Daten gesendet:", a.ssid)
    ser.write(encode(4))
    print(f"{a.port} @ {a.baud} Baud, warte auf Daten ... (Ctrl+C beendet)")

    buf, esc, pkt = bytearray(), False, bytearray()
    stats = dict(frames=0, bytes=0, bcast=0, mcast=0, ucast=0, ipv6=0, badcrc=0, raw=0)
    last_status, t_next = None, time.time() + 1
    try:
        while True:
            data = ser.read(4096)
            stats["raw"] += len(data)
            for c in data:
                if c == END:
                    if len(pkt) >= 5:
                        body, crc = bytes(pkt[:-4]), struct.unpack("<I", pkt[-4:])[0]
                        if zlib.crc32(body) != crc:
                            stats["badcrc"] += 1
                        else:
                            t, d = body[0], body[1:]
                            if t == 1 and len(d) >= 14:
                                stats["frames"] += 1
                                stats["bytes"] += len(d)
                                if d[:6] == b"\xff" * 6:
                                    stats["bcast"] += 1
                                elif d[0] & 1:
                                    stats["mcast"] += 1
                                else:
                                    stats["ucast"] += 1
                                if d[12:14] == b"\x86\xdd":
                                    stats["ipv6"] += 1
                            elif t == 2 and len(d) >= 10:
                                mac = ":".join(f"{x:02x}" for x in d[:6])
                                link, rssi, ch, reason = d[6], struct.unpack("b", d[7:8])[0], d[8], d[9]
                                s = (f"STATUS: MAC {mac}, {LINK.get(link, link)}, SSID '{d[10:].decode(errors='replace')}'"
                                     + (f", Kanal {ch}, {rssi} dBm" if link == 2 else "")
                                     + (f", letzter Trennungsgrund {reason}" if reason else ""))
                                if s != last_status:
                                    print(s)
                                    last_status = s
                            elif t == 5:
                                print("ESP:", d.decode(errors="replace"))
                    pkt.clear()
                    esc = False
                    continue
                if esc:
                    c = END if c == ESC_END else ESC if c == ESC_ESC else c
                    esc = False
                elif c == ESC:
                    esc = True
                    continue
                pkt.append(c)
            if time.time() >= t_next:
                t_next += 1
                print("pro Sekunde: {raw} Byte roh, {frames} Frames ({bytes} Byte): "
                      "{bcast} Broadcast, {mcast} Multicast, {ucast} Unicast, {ipv6} IPv6, "
                      "{badcrc} mit CRC-Fehler".format(**stats))
                for k in stats:
                    stats[k] = 0
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
