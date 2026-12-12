#!/usr/bin/env python3
"""PC side of the ESP32 WiFi speed test.  py speedtest.py <IP-des-Sticks> [Sekunden]"""
import socket, sys, time

ip = sys.argv[1]
secs = float(sys.argv[2]) if len(sys.argv) > 2 else 10


def upload():
    s = socket.create_connection((ip, 5001), timeout=60)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 64 * 1024)
    data, n, t0 = b"x" * 8192, 0, time.time()
    while time.time() - t0 < secs:
        s.sendall(data)
        n += len(data)
    s.shutdown(socket.SHUT_WR)
    s.recv(1)                     # wait until the ESP has everything
    s.close()
    return n, time.time() - t0


def download():
    s = socket.create_connection((ip, 5002), timeout=60)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
    n, t0 = 0, time.time()
    while time.time() - t0 < secs:
        d = s.recv(65536)
        if not d:
            break
        n += len(d)
    s.close()
    return n, time.time() - t0


for name, fn in (("Upload   PC -> Stick", upload), ("Download Stick -> PC", download)):
    n, t = fn()
    print(f"{name}: {n * 8 / t / 1e6:6.2f} Mbit/s  ({n / t / 1024:7.0f} KB/s)")
