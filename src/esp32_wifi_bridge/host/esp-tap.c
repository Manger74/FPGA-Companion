/*
 * esp-tap: turns the ESP32-KEY serial port into a Linux Ethernet (TAP) interface.
 *
 *   sudo ./esp-tap [-d /dev/ttyACM0] [-b 3000000] [-i esptap0] [-s SSID -p PASS] [-v]
 *
 * The TAP interface gets the ESP's WiFi STA MAC and follows the WiFi link
 * state (carrier). Then use it like any NIC: dhclient / NetworkManager / ip.
 */
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <getopt.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <asm/termbits.h>      /* struct termios2 / BOTHER for arbitrary baud rates */
#include <linux/if.h>
#include <linux/if_tun.h>
#include <net/if_arp.h>
#include "../main/proto.h"

#ifndef TUNSETCARRIER
#define TUNSETCARRIER _IOW('T', 226, int)
#endif

static const char *g_ifname = "esptap0";
static int g_verbose;
static volatile sig_atomic_t g_stop;

static void logmsg(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    fprintf(stderr, "esp-tap: ");
    vfprintf(stderr, fmt, ap);
    fputc('\n', stderr);
    va_end(ap);
}

static void die(const char *what)
{
    logmsg("%s: %s", what, strerror(errno));
    exit(1);
}

/* ---------- serial ---------- */

static int open_serial(const char *dev, int baud)
{
    int fd = open(dev, O_RDWR | O_NOCTTY);
    if (fd < 0) die(dev);

    struct termios2 t;
    if (ioctl(fd, TCGETS2, &t) < 0) die("TCGETS2");
    t.c_iflag = 0;
    t.c_oflag = 0;
    t.c_lflag = 0;
    t.c_cflag &= ~(CBAUD | CSIZE | PARENB | CSTOPB | CRTSCTS);
    t.c_cflag |= BOTHER | CS8 | CREAD | CLOCAL;
    t.c_ispeed = t.c_ospeed = baud;
    t.c_cc[VMIN] = 1;
    t.c_cc[VTIME] = 0;
    if (ioctl(fd, TCSETS2, &t) < 0) die("TCSETS2 (baud rate)");

    /* DTR and RTS drive EN/IO0 through the auto-reset circuit.
     * Both equal (here: both released) = normal run mode. */
    int bits = TIOCM_DTR | TIOCM_RTS;
    ioctl(fd, TIOCMBIC, &bits);
    ioctl(fd, TCFLSH, TCIOFLUSH);
    return fd;
}

static int write_all(int fd, const uint8_t *p, size_t n)
{
    while (n) {
        ssize_t w = write(fd, p, n);
        if (w < 0) {
            if (errno == EINTR) continue;
            return -1;
        }
        p += w;
        n -= w;
    }
    return 0;
}

static int send_pkt(int fd, uint8_t type, const uint8_t *data, size_t len)
{
    static uint8_t enc[2 * PKT_MAX + 2];
    uint8_t crc_le[4];
    uint32_t crc = crc32_update(crc32_update(0, &type, 1), data, len);
    for (int i = 0; i < 4; i++) crc_le[i] = crc >> (8 * i);

    size_t n = 0;
    enc[n++] = SLIP_END;
    const uint8_t *parts[3] = { &type, data, crc_le };
    const size_t lens[3] = { 1, len, 4 };
    for (int k = 0; k < 3; k++) {
        for (size_t i = 0; i < lens[k]; i++) {
            uint8_t c = parts[k][i];
            if (c == SLIP_END)      { enc[n++] = SLIP_ESC; enc[n++] = SLIP_ESC_END; }
            else if (c == SLIP_ESC) { enc[n++] = SLIP_ESC; enc[n++] = SLIP_ESC_ESC; }
            else                    { enc[n++] = c; }
        }
    }
    enc[n++] = SLIP_END;
    return write_all(fd, enc, n);
}

/* ---------- TAP ---------- */

static int ctl_sock(void)
{
    static int s = -1;
    if (s < 0 && (s = socket(AF_INET, SOCK_DGRAM, 0)) < 0) die("socket");
    return s;
}

static int open_tap(const char *name)
{
    int fd = open("/dev/net/tun", O_RDWR);
    if (fd < 0) die("/dev/net/tun");
    struct ifreq ifr = { 0 };
    ifr.ifr_flags = IFF_TAP | IFF_NO_PI;
    strncpy(ifr.ifr_name, name, IFNAMSIZ - 1);
    if (ioctl(fd, TUNSETIFF, &ifr) < 0) die("TUNSETIFF (run as root?)");
    int off = 0;
    ioctl(fd, TUNSETCARRIER, &off);   /* no carrier until WiFi is up */
    return fd;
}

static void set_if_up(bool up)
{
    struct ifreq ifr = { 0 };
    strncpy(ifr.ifr_name, g_ifname, IFNAMSIZ - 1);
    if (ioctl(ctl_sock(), SIOCGIFFLAGS, &ifr) < 0) die("SIOCGIFFLAGS");
    if (up) ifr.ifr_flags |= IFF_UP; else ifr.ifr_flags &= ~IFF_UP;
    if (ioctl(ctl_sock(), SIOCSIFFLAGS, &ifr) < 0) die("SIOCSIFFLAGS");
}

static void set_if_mac(const uint8_t mac[6])
{
    struct ifreq ifr = { 0 };
    strncpy(ifr.ifr_name, g_ifname, IFNAMSIZ - 1);
    if (ioctl(ctl_sock(), SIOCGIFHWADDR, &ifr) == 0 && memcmp(ifr.ifr_hwaddr.sa_data, mac, 6) == 0)
        return;
    set_if_up(false);
    ifr.ifr_hwaddr.sa_family = ARPHRD_ETHER;
    memcpy(ifr.ifr_hwaddr.sa_data, mac, 6);
    if (ioctl(ctl_sock(), SIOCSIFHWADDR, &ifr) < 0) die("SIOCSIFHWADDR");
    set_if_up(true);
    logmsg("%s MAC set to %02x:%02x:%02x:%02x:%02x:%02x", g_ifname,
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

/* ---------- packets from the ESP ---------- */

static int g_link = -1;
static bool g_mac_known;

static void handle_status(int tap, const uint8_t *d, size_t len)
{
    if (len < sizeof(pkt_status_t)) return;
    pkt_status_t st;
    memcpy(&st, d, sizeof(st));
    int sl = (int)(len - sizeof(st));
    const char *ssid = (const char *)d + sizeof(st);

    if (!g_mac_known) {
        set_if_mac(st.mac);
        g_mac_known = true;
    }
    if (st.link != g_link) {
        int on = st.link == LINK_UP;
        ioctl(tap, TUNSETCARRIER, &on);
        switch (st.link) {
        case LINK_UP:
            logmsg("WiFi connected to \"%.*s\" (channel %u, %d dBm)", sl, ssid, st.channel, st.rssi);
            break;
        case LINK_CONNECTING:
            if (st.reason)
                logmsg("WiFi connecting to \"%.*s\" (last disconnect reason %u)", sl, ssid, st.reason);
            else
                logmsg("WiFi connecting to \"%.*s\"", sl, ssid);
            break;
        default:
            logmsg("WiFi not configured: use -s SSID -p PASSWORD");
        }
        g_link = st.link;
    } else if (g_verbose && st.link == LINK_UP) {
        logmsg("status: %d dBm", st.rssi);
    }
}

static unsigned long g_bad;

static void handle_esp_packet(int tap, uint8_t *pkt, size_t n)
{
    if (n < 5) return;
    uint32_t want = pkt[n - 4] | pkt[n - 3] << 8 | pkt[n - 2] << 16 | (uint32_t)pkt[n - 1] << 24;
    n -= 4;
    if (crc32_update(0, pkt, n) != want) {
        g_bad++;
        if (g_verbose) logmsg("dropped packet with bad CRC (%lu total)", g_bad);
        return;
    }
    uint8_t *d = pkt + 1;
    size_t len = n - 1;
    switch (pkt[0]) {
    case PKT_ETH:
        if (g_mac_known && write(tap, d, len) < 0 && g_verbose)
            logmsg("tap write: %s", strerror(errno));
        break;
    case PKT_STATUS:
        handle_status(tap, d, len);
        break;
    case PKT_LOG:
        logmsg("[esp] %.*s", (int)len, (const char *)d);
        break;
    }
}

static void on_signal(int sig) { (void)sig; g_stop = 1; }

static void usage(void)
{
    fprintf(stderr,
        "usage: esp-tap [-d DEVICE] [-b BAUD] [-i IFNAME] [-s SSID [-p PASSWORD]] [-v]\n"
        "  -d  serial device       (default /dev/ttyACM0)\n"
        "  -b  baud rate           (default 3000000, must match firmware)\n"
        "  -i  TAP interface name  (default esptap0)\n"
        "  -s  store new WiFi SSID on the ESP (kept in its flash)\n"
        "  -p  WiFi password for -s\n"
        "  -v  verbose\n");
    exit(2);
}

int main(int argc, char **argv)
{
    const char *dev = "/dev/ttyACM0", *ssid = NULL, *pass = "";
    int baud = 3000000, c;
    while ((c = getopt(argc, argv, "d:b:i:s:p:vh")) != -1) {
        switch (c) {
        case 'd': dev = optarg; break;
        case 'b': baud = atoi(optarg); break;
        case 'i': g_ifname = optarg; break;
        case 's': ssid = optarg; break;
        case 'p': pass = optarg; break;
        case 'v': g_verbose = 1; break;
        default: usage();
        }
    }
    if (ssid && (strlen(ssid) > 32 || strlen(pass) > 64)) {
        logmsg("SSID max 32, password max 64 characters");
        return 2;
    }

    int ser = open_serial(dev, baud);
    int tap = open_tap(g_ifname);
    logmsg("%s @ %d baud <-> %s", dev, baud, g_ifname);

    struct sigaction sa = { .sa_handler = on_signal };
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    if (ssid) {
        uint8_t buf[100];
        size_t sl = strlen(ssid), pl = strlen(pass);
        memcpy(buf, ssid, sl + 1);
        memcpy(buf + sl + 1, pass, pl + 1);
        send_pkt(ser, PKT_SET_WIFI, buf, sl + pl + 2);
    }
    send_pkt(ser, PKT_GET_STATUS, NULL, 0);

    static uint8_t rbuf[4096], pkt[PKT_MAX], frame[2048];
    size_t pn = 0;
    bool esc = false, overflow = false;
    struct pollfd pfd[2] = { { .fd = ser, .events = POLLIN }, { .fd = tap, .events = POLLIN } };

    while (!g_stop) {
        if (poll(pfd, 2, 1000) < 0) {
            if (errno == EINTR) continue;
            die("poll");
        }
        if (pfd[0].revents & (POLLERR | POLLHUP)) {
            logmsg("serial device gone");
            break;
        }
        if (pfd[0].revents & POLLIN) {
            ssize_t r = read(ser, rbuf, sizeof(rbuf));
            if (r <= 0) {
                if (r < 0 && errno == EINTR) continue;
                logmsg("serial read failed");
                break;
            }
            for (ssize_t i = 0; i < r; i++) {
                uint8_t b = rbuf[i];
                if (b == SLIP_END) {
                    if (pn && !overflow) handle_esp_packet(tap, pkt, pn);
                    pn = 0; esc = false; overflow = false;
                    continue;
                }
                if (esc) {
                    b = (b == SLIP_ESC_END) ? SLIP_END : (b == SLIP_ESC_ESC) ? SLIP_ESC : b;
                    esc = false;
                } else if (b == SLIP_ESC) {
                    esc = true;
                    continue;
                }
                if (pn < sizeof(pkt)) pkt[pn++] = b; else overflow = true;
            }
        }
        if (pfd[1].revents & POLLIN) {
            ssize_t r = read(tap, frame, sizeof(frame));
            /* Only forward while WiFi is up; otherwise the ESP would drop it anyway. */
            if (r >= 14 && r <= ETH_MAX_FRAME && g_link == LINK_UP) {
                if (send_pkt(ser, PKT_ETH, frame, r) < 0) {
                    logmsg("serial write failed");
                    break;
                }
            }
        }
    }
    logmsg("exiting");
    return 0;
}
