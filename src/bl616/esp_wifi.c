/*
  esp_wifi.c - esp_wifi USB WiFi adapter on the BL616 (CherryUSB host)

  An ESP32 running the esp_wifi firmware passes raw Ethernet frames between
  its USB serial interface and its WiFi station interface. lwIP runs here and
  owns the IP address, DHCP, ARP etc. A small command channel on the same link
  handles scanning and connecting. The fastest adapters are the ESP32-C3 and S3
  whose USB port is connected directly to the chip (e.g. ESP32-C3 Super Mini).
  They show up as CDC-ACM device 303a:1001. Boards with a CP210x, CH34x, FTDI
  or PL2303 converter work as well.

  This is the counterpart of the esp_wifi part of rp2040/mcu_hw_network.c. The
  wire protocol and the handling of the adapter are the same, please keep them
  in sync. The transport differs:

  - The bulk endpoints are driven directly by the URB callbacks (interrupt
    context). Received data goes into rx_stream. If that is full, no further
    transfer is started and USB itself holds the ESP32 back.
  - esp_usb_task decodes the received SLIP frames and sends the queued data in
    transfers of up to ESP_XFER_SIZE bytes.
  - esp_wifi_task handles mount, unmount and the events of the ESP32.
  - Any other task may send commands (scan, connect) and waits for the answer.
*/

#ifdef ENABLE_ESP_WIFI

#include <stdio.h>
#include <string.h>

#include <FreeRTOS.h>
#include <task.h>
#include <queue.h>
#include <semphr.h>
#include <stream_buffer.h>

#include "usbh_core.h"
#include "usbh_serial.h"

#include <lwip/tcpip.h>
#include <lwip/netif.h>
#include <lwip/pbuf.h>
#include <lwip/etharp.h>

#include "../debug.h"
#include "../mcu_hw.h"
#include "../at_wifi.h"
#include "../inifile.h"
#ifdef ENABLE_NANOPORT
#include "../nanoport.h"
#endif
#include "esp_wifi.h"

// ---- wire protocol, keep in sync with esp_wifi/main/proto.h ----
#define ESP_PROTO_VERSION      1

#define ESP_SLIP_END           0xC0
#define ESP_SLIP_ESC           0xDB
#define ESP_SLIP_ESC_END       0xDC
#define ESP_SLIP_ESC_ESC       0xDD

#define ESP_ETH_MIN            14
#define ESP_ETH_MAX            1514
#define ESP_PAYLOAD_MAX        ESP_ETH_MAX
#define ESP_FRAME_MAX          (1 + ESP_PAYLOAD_MAX + 2)   // type, payload, crc

#define ESP_FT_ETH             0x00  // both directions: raw Ethernet II frame
#define ESP_FT_CMD             0x01  // host -> ESP: cmd(1) tag(1) args
#define ESP_FT_RSP             0x02  // ESP -> host: cmd(1) tag(1) status(1) data
#define ESP_FT_EVT             0x03  // ESP -> host: evt(1) data

#define ESP_CMD_GET_INFO       0x01
#define ESP_CMD_GET_STATUS     0x02
#define ESP_CMD_SCAN           0x03
#define ESP_CMD_CONNECT        0x04
#define ESP_CMD_DISCONNECT     0x05
#define ESP_CMD_GET_STATS      0x07
#define ESP_CMD_SET_TX_POWER   0x09   // esp_wifi 0.3+

#define ESP_ST_OK              0x00
#define ESP_ST_ERR_INVALID     0x01
#define ESP_ST_ERR_BUSY        0x02
#define ESP_ST_GONE            0xff  // local: the adapter was unplugged

#define ESP_EVT_BOOT           0x01  // proto_version(1) mac(6)
#define ESP_EVT_LINK_UP        0x02  // bssid(6) channel(1) ssid_len(1) ssid
#define ESP_EVT_LINK_DOWN      0x03  // reason(1)

#define ESP_STATE_CONNECTED    2

// ---- ESP32 boot ROM, see esptool ----
#define ESP_ROM_SYNC           0x08
#define ESP_ROM_WRITE_REG      0x09
#define ESP_ROM_READ_REG       0x0a
#define ESP_ROM_SECURITY_INFO  0x14
#define ESP_ROM_CHIP_C3        5
#define ESP_ROM_CHIP_S3        9

// both sides start with this rate. The USB interface of the C3 and S3 ignores it
#define ESP_BAUD_DEFAULT       921600

// ---- local setup ----
#define ESP_CMD_ARGS_MAX       (1 + 1 + 32 + 1 + 64)   // CONNECT: flags, ssid, pass
#define ESP_TX_STREAM_SIZE     16384  // SLIP encoded frames waiting for the USB task
#define ESP_RX_STREAM_SIZE     8192
#define ESP_XFER_SIZE          2048   // largest bulk out transfer
#define ESP_XFER_TIMEOUT_MS    1000   // the ESP32 didn't accept any data that long
// lwIP output waits this long for room before it drops a frame
#define ESP_TX_WAIT_MS         100
#define ESP_EVT_QUEUE_LEN      8

// just below the tcpip thread, far above the USB hub thread
#define ESP_USB_TASK_PRIO      (TCPIP_THREAD_PRIO - 1)
#define ESP_WIFI_TASK_PRIO     (configMAX_PRIORITIES - 10)

// requests to the esp_wifi task, besides the ESP_EVT_* events of the ESP32
#define ESP_EV_MOUNT           0x81
#define ESP_EV_UMOUNT          0x82

typedef struct {
  uint8_t type;
  uint8_t reason;     // ESP_EVT_LINK_DOWN
  uint8_t mac[6];     // ESP_EVT_BOOT
} esp_event_t;

static struct {
  volatile int8_t idx;           // 0 while an adapter is plugged in, otherwise -1
  volatile bool registered;      // netif is registered with lwip
  bool autoconnect;              // connect as set in config.ini
  bool attach_reset;             // a reset has been tried to wake the ESP32 up
  bool usb_jtag;                 // the USB interface built into the ESP32-C3 and S3
  volatile uint8_t rom_op;       // awaited response of the boot ROM, 0 if none
  volatile uint32_t link_ups;    // number of LINK_UP events

  // diagnostic counters of this side, printed every 5s (esp_stats_print)
  volatile uint32_t st_rx_eth, st_rx_crc, st_rx_slip, st_rx_nopbuf, st_rx_qfull, st_rx_usb_err;
  volatile uint32_t st_tx_eth, st_tx_drop, st_tx_wait, st_tx_usb_err;
  volatile TickType_t last_rx;   // last valid frame from the ESP32
  struct netif netif;
  uint8_t mac[6];

  // the USB side. lock protects serial against unplugging, so whoever uses the
  // device from a task holds it
  SemaphoreHandle_t lock;
  struct usbh_serial *serial;
  TaskHandle_t usb_task;
  volatile bool rx_active;       // a bulk in transfer is running
  volatile bool tx_busy;         // a bulk out transfer is running
  TickType_t tx_start;

  // SLIP decoder, USB task only
  StreamBufferHandle_t rx_stream;
  uint8_t rx_buf[ESP_FRAME_MAX];
  uint16_t rx_len;
  bool rx_esc, rx_bad;

  // TX: any task SLIP encodes complete frames into tx_stream, the USB task
  // sends them
  StreamBufferHandle_t tx_stream;
  SemaphoreHandle_t tx_mutex;

  // commands, one at a time
  SemaphoreHandle_t cmd_mutex;
  SemaphoreHandle_t rsp_sem;
  uint8_t tag;
  volatile int16_t rsp_tag;      // tag of the awaited response, -1 if none
  uint8_t rsp_status;
  uint8_t *rsp_buf;
  uint16_t rsp_max, rsp_len;

  QueueHandle_t evt_queue;
} esp = { .idx = -1, .rsp_tag = -1 };

// the USB controller reads and writes these directly
static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t esp_rx_xfer[512];
static USB_NOCACHE_RAM_SECTION USB_MEM_ALIGNX uint8_t esp_tx_xfer[ESP_XFER_SIZE];

bool esp_wifi_active(void) {
  return esp.registered;
}

// CRC-16/CCITT-FALSE, the crc of each frame, four bits at a time
static inline uint16_t esp_crc16(uint16_t crc, uint8_t b) {
  static const uint16_t tab[16] = {
    0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50a5, 0x60c6, 0x70e7,
    0x8108, 0x9129, 0xa14a, 0xb16b, 0xc18c, 0xd1ad, 0xe1ce, 0xf1ef };
  crc = (crc << 4) ^ tab[(crc >> 12) ^ (b >> 4)];
  return (crc << 4) ^ tab[(crc >> 12) ^ (b & 0x0f)];
}

/* ---------------------------- SLIP transmit ---------------------------- */

typedef struct {
  bool write;         // false: only count the encoded size
  uint32_t len;       // the encoded size when counting
  uint16_t crc;
  uint8_t fill;
  uint8_t buf[64];
} esp_slip_tx_t;

static void esp_tx_raw(esp_slip_tx_t *s, uint8_t b) {
  if(!s->write) { s->len++; return; }

  s->buf[s->fill++] = b;
  if(s->fill == sizeof(s->buf)) {
    xStreamBufferSend(esp.tx_stream, s->buf, s->fill, 0);
    s->fill = 0;
  }
}

static void esp_tx_data(esp_slip_tx_t *s, const uint8_t *data, uint16_t len, bool crc) {
  while(len--) {
    uint8_t b = *data++;
    if(crc && s->write) s->crc = esp_crc16(s->crc, b);

    if(b == ESP_SLIP_END)      { esp_tx_raw(s, ESP_SLIP_ESC); b = ESP_SLIP_ESC_END; }
    else if(b == ESP_SLIP_ESC) { esp_tx_raw(s, ESP_SLIP_ESC); b = ESP_SLIP_ESC_ESC; }
    esp_tx_raw(s, b);
  }
}

// a frame is: END type hdr pbuf-data crc16(big endian) END
static void esp_tx_frame(esp_slip_tx_t *s, uint8_t type, const uint8_t *hdr, uint16_t hlen, struct pbuf *p) {
  s->crc = 0xffff;
  esp_tx_raw(s, ESP_SLIP_END);     // the leading END flushes line noise
  esp_tx_data(s, &type, 1, true);
  if(hlen) esp_tx_data(s, hdr, hlen, true);
  for(struct pbuf *q = p; q; q = q->next) {
    esp_tx_data(s, q->payload, q->len, true);
    if(q->len == q->tot_len) break;  // last pbuf of this packet
  }

  if(s->write) {
    uint8_t crc[2] = { s->crc >> 8, s->crc & 0xff };
    esp_tx_data(s, crc, 2, false);
  } else
    s->len += 4;                     // the crc, both bytes may need escaping

  esp_tx_raw(s, ESP_SLIP_END);
  if(s->write && s->fill)
    xStreamBufferSend(esp.tx_stream, s->buf, s->fill, 0);
}

// Queues a frame for the USB task. Only complete frames are queued: if there
// is no room within the wait time the frame is dropped.
static bool esp_send(uint8_t type, const uint8_t *hdr, uint16_t hlen, struct pbuf *p, TickType_t wait) {
  if(esp.idx < 0 || !esp.tx_stream) return false;

  TickType_t start = xTaskGetTickCount();
  if(xSemaphoreTake(esp.tx_mutex, wait) != pdTRUE) return false;

  esp_slip_tx_t s = { .write = false };
  esp_tx_frame(&s, type, hdr, hlen, p);

  // tx_mutex keeps other writers out, and the USB task only makes room
  if(xStreamBufferSpacesAvailable(esp.tx_stream) < s.len) esp.st_tx_wait++;
  while(xStreamBufferSpacesAvailable(esp.tx_stream) < s.len) {
    if(esp.idx < 0 || xTaskGetTickCount() - start >= wait) {
      xSemaphoreGive(esp.tx_mutex);
      return false;
    }
    vTaskDelay(1);
  }

  s.write = true;
  esp_tx_frame(&s, type, hdr, hlen, p);
  xSemaphoreGive(esp.tx_mutex);
  xTaskNotifyGive(esp.usb_task);
  return true;
}

// lwip netif output, called with the tcpip core lock held
static err_t esp_netif_output(struct netif *netif, struct pbuf *p) {
  if(p->tot_len < ESP_ETH_MIN || p->tot_len > ESP_ETH_MAX)
    return ERR_IF;

  // the ESP32 drops everything while it's not connected anyway
  if(!netif_is_link_up(netif))
    return ERR_OK;

  // Wait a little for room: the USB task drains the stream without the core lock, so this only throttles the sender (lwIP or the
  // nanoport bridge) to the link speed. Dropping at once made every TCP
  // upload burst lose frames. Only if the link stays congested the frame
  // is dropped, like on any NIC, and TCP resends it.
  esp.st_tx_eth++;
  if(!esp_send(ESP_FT_ETH, NULL, 0, p, pdMS_TO_TICKS(ESP_TX_WAIT_MS)))
    esp.st_tx_drop++;
  return ERR_OK;
}

static err_t esp_netif_init(struct netif *netif) {
  netif->linkoutput = esp_netif_output;
  netif->output     = etharp_output;
  netif->mtu        = 1500;
  netif->flags      = NETIF_FLAG_BROADCAST | NETIF_FLAG_ETHARP | NETIF_FLAG_ETHERNET | NETIF_FLAG_IGMP | NETIF_FLAG_MLD6;

  // an 802.11 station can only send under its own MAC, so the netif uses
  // the one of the ESP32
  memcpy(netif->hwaddr, esp.mac, ETH_HWADDR_LEN);
  netif->hwaddr_len = ETH_HWADDR_LEN;

  return ERR_OK;
}

/* ------------------------------ receive -------------------------------- */

// Runs in the tcpip thread with the core lock held. The netif may have been
// removed since the frame was queued: esp_detach() clears esp.registered
// before it takes the lock to remove it.
static void esp_rx_input(void *ctx) {
  struct pbuf *pb = ctx;
  // netif.input may be hooked by the nanoport bridge (np_netif_input)
  if(!esp.registered || esp.netif.input(pb, &esp.netif) != ERR_OK)
    pbuf_free(pb);
}

// A response of the boot ROM: 1 op size(2) value(4) data status(2 or 4). The
// caller of esp_rom_command() gets everything from the value on.
static void esp_rom_frame(const uint8_t *f, uint16_t len) {
  bool done = false;
  taskENTER_CRITICAL();
  if(len >= 10 && f[0] == 0x01 && f[1] == esp.rom_op) {
    esp.rsp_len = (len - 4 < esp.rsp_max) ? len - 4 : esp.rsp_max;
    if(esp.rsp_len) memcpy(esp.rsp_buf, f + 4, esp.rsp_len);
    esp.rom_op = 0;
    done = true;
  }
  taskEXIT_CRITICAL();
  if(done) xSemaphoreGive(esp.rsp_sem);
}

static void esp_rx_frame(const uint8_t *f, uint16_t len) {
  uint16_t crc = 0xffff;
  for(int i=0;i<len-2;i++) crc = esp_crc16(crc, f[i]);
  if(crc != ((f[len-2] << 8) | f[len-1])) {
    if(esp.rom_op) esp_rom_frame(f, len);
    else           esp.st_rx_crc++;   // corrupted, or e.g. the ESP32 boot ROM text
    return;
  }
  esp.last_rx = xTaskGetTickCount();

  const uint8_t *p = f + 1;
  uint16_t plen = len - 3;

  switch(f[0]) {
  case ESP_FT_ETH:
    if(plen >= ESP_ETH_MIN && esp.registered) {
      struct pbuf *pb = pbuf_alloc(PBUF_RAW, plen, PBUF_RAM);
      if(pb) {
        pbuf_take(pb, p, plen);
        // Don't process the frame here. The nanoport task or lwIP may hold the
        // core lock while they wait for this task to send a frame. If the
        // queue is full, the frame is dropped like on any congested NIC.
        esp.st_rx_eth++;
        if(tcpip_try_callback(esp_rx_input, pb) != ERR_OK) {
          esp.st_rx_qfull++;
          pbuf_free(pb);
        }
      } else
        esp.st_rx_nopbuf++;
    }
    break;

  case ESP_FT_RSP:
    if(plen >= 3) {
      bool done = false;
      taskENTER_CRITICAL();
      if(esp.rsp_tag == p[1]) {
        esp.rsp_status = p[2];
        esp.rsp_len = (plen - 3 < esp.rsp_max) ? plen - 3 : esp.rsp_max;
        if(esp.rsp_len) memcpy(esp.rsp_buf, p + 3, esp.rsp_len);
        esp.rsp_tag = -1;
        done = true;
      }
      taskEXIT_CRITICAL();
      if(done) xSemaphoreGive(esp.rsp_sem);
    }
    break;

  case ESP_FT_EVT:
    if(plen >= 1) {
      esp_event_t ev = { .type = p[0] };
      if(ev.type == ESP_EVT_BOOT && plen >= 8)       memcpy(ev.mac, p + 2, 6);
      if(ev.type == ESP_EVT_LINK_DOWN && plen >= 2)  ev.reason = p[1];
      xQueueSend(esp.evt_queue, &ev, 0);
    }
    break;
  }
}

static void esp_rx_byte(uint8_t b) {
  if(b == ESP_SLIP_END) {
    if(!esp.rx_bad && esp.rx_len >= 3)
      esp_rx_frame(esp.rx_buf, esp.rx_len);
    esp.rx_len = 0;
    esp.rx_esc = esp.rx_bad = false;
    return;
  }
  if(esp.rx_bad) return;    // skip to the next END

  if(esp.rx_esc) {
    esp.rx_esc = false;
    if(b == ESP_SLIP_ESC_END)      b = ESP_SLIP_END;
    else if(b == ESP_SLIP_ESC_ESC) b = ESP_SLIP_ESC;
    else { esp.rx_bad = true; esp.st_rx_slip++; return; }
  } else if(b == ESP_SLIP_ESC) {
    esp.rx_esc = true;
    return;
  }

  if(esp.rx_len >= ESP_FRAME_MAX) { esp.rx_bad = true; esp.st_rx_slip++; return; }
  esp.rx_buf[esp.rx_len++] = b;
}

/* --------------------------- USB transfers ----------------------------- */

static void esp_wake_usb_task(void) {
  if(xPortIsInsideInterrupt()) {
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(esp.usb_task, &woken);
    portYIELD_FROM_ISR(woken);
  } else
    xTaskNotifyGive(esp.usb_task);
}

static int esp_submit(struct usbh_urb *urb, struct usb_endpoint_descriptor *ep,
                      uint8_t *buf, uint32_t len, usbh_complete_callback_t done) {
  usbh_bulk_urb_fill(urb, esp.serial->hport, ep, buf, len, 0, done, esp.serial);
  int ret = usbh_submit_urb(urb);
  // without a free queue head the driver leaves the urb marked as busy
  if(ret == -USB_ERR_NOMEM) urb->errorcode = 0;
  return ret;
}

// Interrupt context, or the task that cancels the transfer. usbh_serial_close()
// cancels it before the device goes away.
static void esp_rx_done(void *arg, int nbytes) {
  struct usbh_serial *serial = arg;

  if(nbytes < 0) {
    esp.rx_active = false;       // the USB task tries again, if still plugged in
    if(nbytes != -USB_ERR_SHUTDOWN) esp.st_rx_usb_err++;
    return;
  }

  // an FTDI chip starts every packet with two status bytes
  int skip = serial->driver->ignore_rx_header;
  if(nbytes > skip) {
    BaseType_t woken = pdFALSE;
    xStreamBufferSendFromISR(esp.rx_stream, esp_rx_xfer + skip, nbytes - skip, &woken);
    portYIELD_FROM_ISR(woken);
  }

  // Only go on if the next packet fits. Otherwise the USB task does once it
  // has made room, and the ESP32 has to wait until then
  uint16_t mps = USB_GET_MAXPACKETSIZE(serial->bulkin->wMaxPacketSize);
  if(xStreamBufferSpacesAvailable(esp.rx_stream) < mps ||
     esp_submit(&serial->bulkin_urb, serial->bulkin, esp_rx_xfer, mps, esp_rx_done) < 0)
    esp.rx_active = false;

  if(nbytes > skip || !esp.rx_active) esp_wake_usb_task();
}

static void esp_tx_done(__attribute__((unused)) void *arg, int nbytes) {
  esp.tx_busy = false;
  if(nbytes < 0) {
    if(nbytes != -USB_ERR_SHUTDOWN) esp.st_tx_usb_err++;
    return;
  }
  esp_wake_usb_task();
}

// with lock held
static void esp_rx_poll(void) {
  uint8_t buf[256];
  size_t n;
  while((n = xStreamBufferReceive(esp.rx_stream, buf, sizeof(buf), 0)) > 0)
    for(size_t i=0;i<n;i++) esp_rx_byte(buf[i]);

  if(!esp.rx_active) {
    struct usbh_serial *serial = esp.serial;
    esp.rx_active = true;
    if(esp_submit(&serial->bulkin_urb, serial->bulkin, esp_rx_xfer,
                  USB_GET_MAXPACKETSIZE(serial->bulkin->wMaxPacketSize), esp_rx_done) < 0)
      esp.rx_active = false;
  }
}

// with lock held
static void esp_tx_poll(void) {
  struct usbh_serial *serial = esp.serial;

  if(esp.tx_busy) {
    if(xTaskGetTickCount() - esp.tx_start < pdMS_TO_TICKS(ESP_XFER_TIMEOUT_MS)) return;
    // the ESP32 hangs. Drop the data, a command to it may help later
    esp.st_tx_usb_err++;
    usbh_kill_urb(&serial->bulkout_urb);
    esp.tx_busy = false;
  }

  size_t n = xStreamBufferReceive(esp.tx_stream, esp_tx_xfer, sizeof(esp_tx_xfer), 0);
  if(!n) return;
  esp.tx_start = xTaskGetTickCount();
  esp.tx_busy = true;
  if(esp_submit(&serial->bulkout_urb, serial->bulkout, esp_tx_xfer, n, esp_tx_done) < 0) {
    // the ESP32 drops the broken frame and TCP resends it
    esp.tx_busy = false;
    esp.st_tx_usb_err++;
  }
}

static void esp_usb_task(__attribute__((unused)) void *parms) {
  for(;;) {
    // the timeout restarts failed transfers
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));
    xSemaphoreTake(esp.lock, portMAX_DELAY);
    if(esp.serial) {
      esp_rx_poll();
      esp_tx_poll();
    }
    xSemaphoreGive(esp.lock);
  }
}

static bool esp_set_lines(bool dtr, bool rts) {
  int ret = -1;
  xSemaphoreTake(esp.lock, portMAX_DELAY);
  if(esp.serial) ret = esp.serial->driver->set_line_state(esp.serial, dtr, rts);
  xSemaphoreGive(esp.lock);
  return ret >= 0;
}

// Resets the ESP32 via the usual auto reset circuit of the ESP32 boards:
// RTS asserted alone pulls EN low, both asserted keep EN and GPIO0 high.
static void esp_reset(void) {
  esp_set_lines(false, true);
  vTaskDelay(pdMS_TO_TICKS(100));
  esp_set_lines(true, true);
}

// The USB interface of the ESP32-C3 and S3 has no such circuit but looks at
// the changes of both lines. This starts the boot ROM and makes it wait for
// commands, the same way as esptool does it.
static bool esp_reset_to_rom(void) {
  bool ok = esp_set_lines(false, false);
  vTaskDelay(pdMS_TO_TICKS(100));
  ok = esp_set_lines(true, false) && ok;
  vTaskDelay(pdMS_TO_TICKS(100));
  ok = esp_set_lines(true, true) && ok;
  ok = esp_set_lines(false, true) && ok;
  vTaskDelay(pdMS_TO_TICKS(100));
  return esp_set_lines(false, false) && ok;
}

/* ----------------------------- commands -------------------------------- */

// Sends a command and waits for the response. Returns the status of the
// response or -1 if there was none. Up to rsp_max bytes of the response data
// are copied to rsp and their number to *rsp_len. Never call this from the
// USB task, which delivers the response.
static int esp_command(uint8_t cmd, const uint8_t *args, uint16_t alen,
                       uint8_t *rsp, uint16_t rsp_max, uint16_t *rsp_len, uint32_t timeout_ms) {
  if(rsp_len) *rsp_len = 0;
  if(esp.idx < 0 || !esp.cmd_mutex || alen > ESP_CMD_ARGS_MAX) return -1;

  // a scan holds this for some seconds
  if(xSemaphoreTake(esp.cmd_mutex, pdMS_TO_TICKS(20000)) != pdTRUE) return -1;

  uint8_t hdr[2 + ESP_CMD_ARGS_MAX];
  hdr[0] = cmd;
  hdr[1] = ++esp.tag;
  if(alen) memcpy(hdr + 2, args, alen);

  xSemaphoreTake(esp.rsp_sem, 0);    // a late answer to an earlier command
  taskENTER_CRITICAL();
  esp.rsp_buf = rsp;
  esp.rsp_max = rsp ? rsp_max : 0;
  esp.rsp_len = 0;
  esp.rsp_tag = hdr[1];
  taskEXIT_CRITICAL();

  int ret = -1;
  if(esp_send(ESP_FT_CMD, hdr, alen + 2, NULL, pdMS_TO_TICKS(1000)) &&
     xSemaphoreTake(esp.rsp_sem, pdMS_TO_TICKS(timeout_ms)) == pdTRUE)
    ret = esp.rsp_status;

  taskENTER_CRITICAL();
  esp.rsp_tag = -1;                  // ignore an answer after the timeout
  taskEXIT_CRITICAL();

  if(rsp_len && ret >= 0) *rsp_len = esp.rsp_len;
  xSemaphoreGive(esp.cmd_mutex);
  return ret;
}

// Sends a command to the boot ROM of the ESP32. rsp gets the value (4 bytes) and
// the data of the response. Returns the length of both or -1 without a response.
static int esp_rom_command(uint8_t op, const uint8_t *data, uint16_t dlen,
                           uint8_t *rsp, uint16_t rsp_max, uint32_t timeout_ms) {
  if(esp.idx < 0 || xSemaphoreTake(esp.cmd_mutex, pdMS_TO_TICKS(20000)) != pdTRUE) return -1;

  xSemaphoreTake(esp.rsp_sem, 0);
  taskENTER_CRITICAL();
  esp.rsp_buf = rsp;
  esp.rsp_max = rsp_max;
  esp.rsp_len = 0;
  esp.rom_op = op;
  taskEXIT_CRITICAL();

  // 0 op size(2) checksum(4) data, the checksum is only used for flash and ram data
  uint8_t hdr[8] = { 0, op, dlen, dlen >> 8 };
  int ret = -1;
  if(xSemaphoreTake(esp.tx_mutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
    bool room = xStreamBufferSpacesAvailable(esp.tx_stream) >= 2 + 2 * (sizeof(hdr) + dlen);
    if(room) {
      esp_slip_tx_t s = { .write = true };
      esp_tx_raw(&s, ESP_SLIP_END);
      esp_tx_data(&s, hdr, sizeof(hdr), false);
      esp_tx_data(&s, data, dlen, false);
      esp_tx_raw(&s, ESP_SLIP_END);
      if(s.fill) xStreamBufferSend(esp.tx_stream, s.buf, s.fill, 0);
    }
    xSemaphoreGive(esp.tx_mutex);
    if(room) xTaskNotifyGive(esp.usb_task);
    if(room && xSemaphoreTake(esp.rsp_sem, pdMS_TO_TICKS(timeout_ms)) == pdTRUE)
      ret = esp.rsp_len;
  }

  taskENTER_CRITICAL();
  esp.rom_op = 0;                    // ignore a response after the timeout
  esp.rsp_max = 0;
  taskEXIT_CRITICAL();
  xSemaphoreGive(esp.cmd_mutex);
  return ret;
}

static bool esp_rom_write(uint32_t addr, uint32_t value, uint32_t mask) {
  const uint32_t a[4] = { addr, value, mask, 0 };
  uint8_t rsp[8];
  return esp_rom_command(ESP_ROM_WRITE_REG, (const uint8_t*)a, sizeof(a), rsp, sizeof(rsp), 300) >= 5 && !rsp[4];
}

// Restarts an ESP32-C3 or S3 that doesn't answer, even if a reset via USB has no
// effect. That one doesn't read the strapping pins again: if these had a wrong
// level while the power came up, the ESP32 never starts its firmware until it's
// unplugged. The reset by its RTC watchdog does. Only the boot ROM can be told to
// trigger it, so that is started first. Same as esptool's "watchdog-reset".
// Without may_reset only an ESP32 that is waiting in its boot ROM is restarted.
static bool esp_rom_restart(bool may_reset) {
  static const uint8_t sync[36] = { 0x07, 0x07, 0x12, 0x20, [4 ... 35] = 0x55 };
  uint8_t rsp[4 + 24];

  // it may be waiting for commands already
  bool found = false;
  for(int pass=0;pass<(may_reset?2:1) && !found && esp.idx >= 0;pass++) {
    if(pass) {
      if(!esp_reset_to_rom()) debugf("ESP: DTR/RTS can't be set");
      vTaskDelay(pdMS_TO_TICKS(100));
    }
    for(int i=0;i<4 && !found;i++)
      found = esp_rom_command(ESP_ROM_SYNC, sync, sizeof(sync), NULL, 0, 150) >= 0;
    if(found) debugf("ESP: boot ROM answers%s", pass ? " after reset" : ", firmware not started");
  }
  if(!found) {
    if(may_reset) debugf("ESP: boot ROM doesn't answer either");
    return false;
  }
  vTaskDelay(pdMS_TO_TICKS(50));     // it sends several responses to SYNC

  // value(4) flags(4) crypt_cnt(1) key_purposes(7) chip_id(4) api_version(4)
  uint8_t chip = 0;
  if(esp_rom_command(ESP_ROM_SECURITY_INFO, NULL, 0, rsp, sizeof(rsp), 300) >= 20) chip = rsp[16];
  if(chip != ESP_ROM_CHIP_C3 && chip != ESP_ROM_CHIP_S3) {
    debugf("ESP: unknown chip %d", chip);
    return false;
  }

  // GPIO_STRAP_REG: levels of the strapping pins when the power came up
  static const uint32_t strap_reg = 0x60004038;
  if(esp_rom_command(ESP_ROM_READ_REG, (const uint8_t*)&strap_reg, 4, rsp, sizeof(rsp), 300) >= 4)
    debugf("ESP: ESP32-%s, strapping %02x%02x", chip == ESP_ROM_CHIP_C3 ? "C3" : "S3", rsp[1], rsp[0]);

  // registers of the RTC watchdog
  const uint32_t cfg0 = (chip == ESP_ROM_CHIP_C3) ? 0x60008090 : 0x60008098;
  const uint32_t protect = (chip == ESP_ROM_CHIP_C3) ? 0x600080a8 : 0x600080b0;
  const uint32_t option1 = (chip == ESP_ROM_CHIP_C3) ? 0x600080f4 : 0x6000812c;
  bool ok = esp_rom_write(option1, 0, 1) &&              // don't force the boot ROM again
    esp_rom_write(protect, 0x50d83aa1, 0xffffffff) &&    // unlock
    esp_rom_write(cfg0 + 4, 2000, 0xffffffff);           // timeout
  if(ok) esp_rom_write(cfg0, (1u << 31) | (5 << 28) | (1 << 8) | 2, 0xffffffff);
  debugf("ESP: watchdog reset%s", ok ? "" : " failed");
  return ok;
}

// returns the link state of the ESP32 or -1, ssid (33 bytes) if connected.
// detail is the signal in dBm if connected, otherwise the reason (802.11 or
// 200 and up from esp-idf) why the last attempt failed, 0 if none did
static int esp_get_status(char *ssid, int *detail) {
  uint8_t s[48];
  uint16_t len;
  ssid[0] = '\0';

  if(esp_command(ESP_CMD_GET_STATUS, NULL, 0, s, sizeof(s), &len, 2000) != ESP_ST_OK || len < 1)
    return -1;

  // state(1) bssid(6) channel(1) rssi(1) authmode(1) ssid_len(1) ssid last_reason(1)
  if(s[0] == ESP_STATE_CONNECTED && len >= 11 && s[10] <= 32 && len >= 11 + s[10]) {
    memcpy(ssid, s + 11, s[10]);
    ssid[s[10]] = '\0';
    if(detail) *detail = (int8_t)s[8];
  } else if(detail)
    *detail = (len >= 12 && s[10] <= 32 && len >= 12 + s[10]) ? s[11 + s[10]] : 0;
  return s[0];
}

static int esp_connect_start(const char *ssid, const char *key) {
  size_t slen = strlen(ssid), klen = strlen(key);
  if(!slen || slen > 32 || klen > 64) return ESP_ST_ERR_INVALID;

  uint8_t args[ESP_CMD_ARGS_MAX];
  args[0] = 0;   // don't store in the ESP32's flash, config.ini is the setup
  args[1] = slen;
  memcpy(args + 2, ssid, slen);
  args[2 + slen] = klen;
  memcpy(args + 3 + slen, key, klen);

  return esp_command(ESP_CMD_CONNECT, args, 3 + slen + klen, NULL, 0, NULL, 2000);
}

static void esp_disconnect(void) {
  uint8_t flags = 0;   // keep credentials stored in the ESP32, if any
  esp_command(ESP_CMD_DISCONNECT, &flags, 1, NULL, 0, NULL, 2000);
}

static const char *esp_auth_str(uint8_t mode) {
  // esp-idf wifi_auth_mode_t
  static const char *names[] = {
    "OPEN", "WEP", "WPA PSK", "WPA2 PSK", "WPA WPA2 PSK", "ENTERPRISE",
    "WPA3 PSK", "WPA2 WPA3 PSK", "WAPI", "OWE" };
  return (mode < sizeof(names)/sizeof(names[0])) ? names[mode] : "<unknown>";
}

// Scans for networks and prints them to the AT interface
static bool esp_scan(void) {
  uint8_t *buf = pvPortMalloc(ESP_PAYLOAD_MAX);
  if(!buf) return false;

  uint16_t len;
  if(esp_command(ESP_CMD_SCAN, NULL, 0, buf, ESP_PAYLOAD_MAX, &len, 15000) != ESP_ST_OK || len < 1) {
    vPortFree(buf);
    return false;
  }

  // count(1), count * { bssid(6) channel(1) rssi(1) authmode(1) ssid_len(1) ssid }
  uint16_t n = 1;
  for(int i=0; i<buf[0] && n + 10 <= len; i++) {
    uint8_t slen = buf[n+9];
    if(slen > 32 || n + 10 + slen > len) break;

    char str[80];
    snprintf(str, sizeof(str), "SSID %.*s, RSSI %d, CH %d, %s\r\n",
             slen, (const char*)buf + n + 10, (int8_t)buf[n+7], buf[n+6], esp_auth_str(buf[n+8]));
    at_wifi_puts(str);
    n += 10 + slen;
  }

  vPortFree(buf);
  return true;
}

/* --------------------------- esp_wifi task ----------------------------- */

// see esp_watch_poll()
static struct {
  bool active;
  uint8_t checks, tries;
  TickType_t last;
} esp_watch;

static void esp_set_link(bool up) {
  if(esp.registered) mcu_hw_esp_net_link(&esp.netif, up);
}

static void esp_detach(void) {
  esp.autoconnect = false;
  esp_watch.active = false;
  if(!esp.registered) return;

  debugf("ESP: removing network interface");
  esp.registered = false;
  mcu_hw_esp_net_remove(&esp.netif);
}

static void esp_attach(void) {
  if(esp.idx < 0 || esp.registered) return;

  // GET_INFO: proto_version(1) mac(6) max_eth(2) fw_version(string)
  uint8_t info[48];
  uint16_t len = 0;
  int st = -1;
  for(int i=0;i<3 && st != ESP_ST_OK && esp.idx >= 0;i++)
    st = esp_command(ESP_CMD_GET_INFO, NULL, 0, info, sizeof(info)-1, &len, 1000);

  if(st != ESP_ST_OK || len < 9) {
    if(esp.idx >= 0 && !esp.attach_reset) {
      // e.g. it's still in the boot loader. Its BOOT event retries
      debugf("ESP: no answer, resetting it");
      esp.attach_reset = true;
      esp_reset();
    } else
      debugf("ESP: no answer, does it run the esp_wifi firmware?");
    return;
  }

  info[len] = '\0';
  if(info[0] != ESP_PROTO_VERSION) {
    debugf("ESP: unsupported protocol version %d", info[0]);
    return;
  }

  memcpy(esp.mac, info+1, 6);
  debugf("ESP: firmware '%s', MAC %02x:%02x:%02x:%02x:%02x:%02x", (char*)info+9,
         esp.mac[0], esp.mac[1], esp.mac[2], esp.mac[3], esp.mac[4], esp.mac[5]);

  if(!mcu_hw_esp_net_add(&esp.netif, esp_netif_init)) return;
  esp.registered = true;

  // the ESP32 keeps its connection while this side reboots
  char ssid[33];
  if(esp_get_status(ssid, NULL) == ESP_STATE_CONNECTED) {
    debugf("ESP: is connected to '%s'", ssid);
    esp_set_link(true);
  }

  esp.autoconnect = true;
}

// The ESP32 waits longer and longer between its attempts to connect, up to 15s,
// and doesn't report failed ones. So look after it: log what's wrong and start
// over every 20s. Unless it's set in config.ini, the transmit power is changed
// as well: many boards with a small antenna only connect at a low one, others
// are too far away for that.
#define ESP_CONNECT_CHECK_MS  5000
#define ESP_CONNECT_CHECKS    4       // until it starts over
static void esp_watch_start(void) {
  esp_watch.active = true;
  esp_watch.checks = esp_watch.tries = 0;
  esp_watch.last = xTaskGetTickCount();
}

static void esp_watch_poll(void) {
  if(!esp_watch.active || xTaskGetTickCount() - esp_watch.last < pdMS_TO_TICKS(ESP_CONNECT_CHECK_MS)) return;
  esp_watch.last = xTaskGetTickCount();

  char ssid[33];
  int detail = 0;
  int state = esp_get_status(ssid, &detail);
  if(state == ESP_STATE_CONNECTED) {
    debugf("ESP: WiFi signal %d dBm", detail);
    esp_watch.active = false;
    return;
  }
  debugf("ESP: WiFi not connected yet, state %d, reason %d", state, detail);
  if(state < 0 || ++esp_watch.checks < ESP_CONNECT_CHECKS) return;
  esp_watch.checks = 0;

  if(!inifile_config_get_int("esp", "txpower", 0)) {
    static const uint8_t power[] = { 34, 52, 68 };   // 0.25 dBm, starts at 8.5 dBm
    uint8_t p = power[++esp_watch.tries % sizeof(power)];
    if(esp_command(ESP_CMD_SET_TX_POWER, &p, 1, NULL, 0, NULL, 1000) == ESP_ST_OK)
      debugf("ESP: trying again at %d.%d dBm", p / 4, (p % 4) * 10 / 4);
  }
  esp_connect_start(inifile_config_get_str("wifi", "ssid"), inifile_config_get_str("wifi", "pass"));
}

// connect as set in config.ini, the ESP32 retries in the background
static void esp_autoconnect(void) {
  // [esp] txpower=2..21 (dBm), the ESP32's own default if not set
  int power = inifile_config_get_int("esp", "txpower", 0);
  if(power >= 2 && power <= 21) {
    uint8_t p = 4 * power;
    int st = esp_command(ESP_CMD_SET_TX_POWER, &p, 1, NULL, 0, NULL, 1000);
    debugf("ESP: WiFi power %d dBm%s", power, st == ESP_ST_OK ? "" : " failed, esp_wifi 0.3+ needed");
  }

  if(!inifile_config_has("wifi", "ssid") || !inifile_config_has("wifi", "pass")) {
    debugf("ESP: No WiFi setup");
    return;
  }

  char *ssid = inifile_config_get_str("wifi", "ssid");

  // CONNECT drops the link first, so don't reconnect needlessly
  char cur[33];
  if(esp_get_status(cur, NULL) == ESP_STATE_CONNECTED && !strcmp(cur, ssid)) {
    debugf("ESP: already connected to '%s'", ssid);
    return;
  }

  debugf("ESP: connecting to WiFi '%s'", ssid);
  if(esp_connect_start(ssid, inifile_config_get_str("wifi", "pass")) != ESP_ST_OK)
    debugf("ESP: connect failed");
  esp_watch_start();
}

// Diagnostics, every 5s on the debug console (also via telnet) if [esp]
// stats=1 is set in config.ini: the
// counters of this side, of the ESP32 (GET_STATS) and of the nanoport bridge
static void esp_stats_print(void) {
  uint8_t st[32];
  uint16_t len = 0;
  int r = esp_command(ESP_CMD_GET_STATS, NULL, 0, st, sizeof(st), &len, 1000);

  debugf("ESPSTAT host: rx_eth %lu crc %lu slip %lu nopbuf %lu qfull %lu | tx_eth %lu wait %lu drop %lu",
         (unsigned long)esp.st_rx_eth, (unsigned long)esp.st_rx_crc, (unsigned long)esp.st_rx_slip,
         (unsigned long)esp.st_rx_nopbuf, (unsigned long)esp.st_rx_qfull,
         (unsigned long)esp.st_tx_eth, (unsigned long)esp.st_tx_wait, (unsigned long)esp.st_tx_drop);
  if(r == ESP_ST_OK && len >= 28) {
    uint32_t v[7];
    for(int i=0;i<7;i++)
      v[i] = st[4*i] | (st[4*i+1] << 8) | (st[4*i+2] << 16) | ((uint32_t)st[4*i+3] << 24);
    debugf("ESPSTAT esp32: eth_to_wifi %lu wifi_to_eth %lu drop_to_wifi %lu drop_to_host %lu rx_crc %lu rx_slip %lu rx_uart_ovf %lu",
           (unsigned long)v[0], (unsigned long)v[1], (unsigned long)v[2], (unsigned long)v[3],
           (unsigned long)v[4], (unsigned long)v[5], (unsigned long)v[6]);
  } else
    debugf("ESPSTAT esp32: GET_STATS failed (%d)", r);
  debugf("ESPSTAT stream free %u, heap free %u, usb errors: rx %lu tx %lu",
         (unsigned)xStreamBufferSpacesAvailable(esp.tx_stream), (unsigned)xPortGetFreeHeapSize(),
         (unsigned long)esp.st_rx_usb_err, (unsigned long)esp.st_tx_usb_err);
#ifdef ENABLE_NANOPORT
  nanoport_print_stats();
#endif
}

static void esp_wifi_task(__attribute__((unused)) void *parms) {
  // the static network setup and the WiFi credentials come from config.ini
  while(!inifile_config_is_read()) vTaskDelay(pdMS_TO_TICKS(100));

  TickType_t last_stats = xTaskGetTickCount();
  TickType_t last_attach = xTaskGetTickCount();
  uint32_t attach_tries = 0;
  int rom_tries = 0;     // esp_rom_restart() without getting an answer
  esp_event_t ev;

  for(;;) {
    if(xQueueReceive(esp.evt_queue, &ev, pdMS_TO_TICKS(500)) == pdTRUE) {
      switch(ev.type) {
      case ESP_EV_MOUNT:
        esp_detach();          // the old one, if unplugged and replugged quickly
        attach_tries = 0;
        // The built-in USB interface often waits in the boot ROM after power up.
        // Check that at once, a normal reset doesn't help then
        esp.attach_reset = esp.usb_jtag;
        esp_attach();
        if(esp.usb_jtag && !esp.registered && esp.idx >= 0 && !esp_rom_restart(false))
          esp.attach_reset = false;
        last_attach = xTaskGetTickCount();
        break;

      case ESP_EV_UMOUNT:
        esp_detach();
        break;

      case ESP_EVT_BOOT:
        debugf("ESP: booted");
        if(!esp.registered)
          esp_attach();
        else {
          // it has been reset and is not connected anymore
          esp_set_link(false);
          esp.autoconnect = true;
        }
        break;

      case ESP_EVT_LINK_UP:
        debugf("ESP: link up");
        esp_set_link(true);
        esp.link_ups++;
        break;

      case ESP_EVT_LINK_DOWN:
        debugf("ESP: link down, reason %d", ev.reason);
        esp_set_link(false);
        break;
      }
    }

    // an UMOUNT event may have been lost if the queue was full
    if(esp.idx < 0 && esp.registered)
      esp_detach();

    // Plugged in while running, the ESP32 may still be booting (WiFi init,
    // autoconnect) when GET_INFO is sent. Its BOOT event is often sent before
    // the host has opened the port and is lost, and not every stick has the
    // DTR/RTS auto reset circuit. So keep trying while it's plugged in, every
    // 3s, with another reset every third try.
    if(esp.idx >= 0 && !esp.registered &&
       xTaskGetTickCount() - last_attach >= pdMS_TO_TICKS(3000)) {
      attach_tries++;
      debugf("ESP: not attached yet, retry %lu", (unsigned long)attach_tries);
      bool rom_restart = esp.usb_jtag && (rom_tries < 3 || attach_tries % 10 == 0);
      if(attach_tries % 3 == 0 && !rom_restart) esp.attach_reset = false;
      esp_attach();
      if(esp.idx >= 0 && !esp.registered && rom_restart) {
        rom_tries++;
        esp_rom_restart(true);
      }
      last_attach = xTaskGetTickCount();
    }

    if(esp.registered) {
      rom_tries = 0;
      esp_watch_poll();
    }

    // [esp] stats=1 in config.ini: diagnostic counters every 5s
    if(esp.registered && inifile_config_get_int("esp", "stats", 0) &&
       xTaskGetTickCount() - last_stats >= pdMS_TO_TICKS(5000)) {
      last_stats = xTaskGetTickCount();
      esp_stats_print();
    }

    // all pending events have been handled (e.g. a BOOT right after the
    // MOUNT): connect as configured
    if(esp.registered && esp.autoconnect && !uxQueueMessagesWaiting(esp.evt_queue)) {
      esp.autoconnect = false;
      esp_autoconnect();
    }
  }
}

/* ------------------------ plugged in / unplugged ----------------------- */

// Runs in the hub thread on the first mount. It's not undone if something is
// missing: that means that the heap is used up, and nothing else would work.
static bool esp_init(void) {
  static bool ok = false;
  if(ok) return true;
  if(esp.lock) return false;     // failed before

  esp.lock      = xSemaphoreCreateMutex();
  esp.rx_stream = xStreamBufferCreate(ESP_RX_STREAM_SIZE, 1);
  esp.tx_stream = xStreamBufferCreate(ESP_TX_STREAM_SIZE, 1);
  esp.tx_mutex  = xSemaphoreCreateMutex();
  esp.cmd_mutex = xSemaphoreCreateMutex();
  esp.rsp_sem   = xSemaphoreCreateBinary();
  esp.evt_queue = xQueueCreate(ESP_EVT_QUEUE_LEN, sizeof(esp_event_t));

  ok = esp.lock && esp.rx_stream && esp.tx_stream && esp.tx_mutex && esp.cmd_mutex &&
    esp.rsp_sem && esp.evt_queue &&
    xTaskCreate(esp_usb_task, "esp_usb", 1024, NULL, ESP_USB_TASK_PRIO, &esp.usb_task) == pdPASS &&
    xTaskCreate(esp_wifi_task, "esp_wifi", 1536, NULL, ESP_WIFI_TASK_PRIO, NULL) == pdPASS;
  if(!ok) debugf("ESP: out of memory");
  return ok;
}

// called by the CherryUSB hub thread for every serial device
void usbh_serial_run(struct usbh_serial *serial) {
  uint16_t vid = serial->hport->device_desc.idVendor;
  uint16_t pid = serial->hport->device_desc.idProduct;
  const char *name = serial->hport->config.intf[serial->intf].devname;
  usb_debugf("ESP: adapter %04x:%04x (%s)", vid, pid, serial->driver->driver_name);

  if(esp.idx >= 0) {
    usb_debugf("Ignoring additional serial device");
    return;
  }
  if(!esp_init()) return;

  // Opening it makes the driver cancel the transfers when it's unplugged. The
  // transfers themselves are done here, its own ones are limited to one packet
  if(!usbh_serial_open(name, USBH_SERIAL_O_RDWR | USBH_SERIAL_O_NONBLOCK)) {
    usb_debugf("ESP: can't open %s", name);
    return;
  }

  // 921600 8N1. DTR and RTS both asserted: no reset of the ESP32
  struct cdc_line_coding coding = { .dwDTERate = ESP_BAUD_DEFAULT, .bCharFormat = 0, .bParityType = 0, .bDataBits = 8 };
  if(serial->driver->set_line_coding(serial, &coding) < 0 ||
     serial->driver->set_line_state(serial, true, true) < 0)
    usb_debugf("ESP: setting up the serial interface failed");

  // tx_mutex keeps the writers out, lock the USB task
  xSemaphoreTake(esp.tx_mutex, portMAX_DELAY);
  xSemaphoreTake(esp.lock, portMAX_DELAY);
  xStreamBufferReset(esp.rx_stream);
  xStreamBufferReset(esp.tx_stream);
  esp.rx_len = 0;
  esp.rx_esc = esp.rx_bad = false;
  esp.rx_active = esp.tx_busy = false;
  esp.last_rx = xTaskGetTickCount();
  esp.usb_jtag = (vid == 0x303a && pid == 0x1001);
  esp.serial = serial;
  esp.idx = 0;
  xSemaphoreGive(esp.lock);
  xSemaphoreGive(esp.tx_mutex);
  xTaskNotifyGive(esp.usb_task);

  esp_event_t ev = { .type = ESP_EV_MOUNT };
  xQueueSend(esp.evt_queue, &ev, 0);
}

// called by the CherryUSB hub thread, the transfers have been cancelled
void usbh_serial_stop(struct usbh_serial *serial) {
  if(!esp.lock || serial != esp.serial) return;
  usb_debugf("ESP: adapter removed");

  esp.idx = -1;
  xSemaphoreTake(esp.lock, portMAX_DELAY);
  esp.serial = NULL;
  xSemaphoreGive(esp.lock);

  // release a task waiting for an answer
  bool waiting = false;
  taskENTER_CRITICAL();
  if(esp.rsp_tag >= 0) {
    esp.rsp_tag = -1;
    esp.rsp_status = ESP_ST_GONE;
    esp.rsp_len = 0;
    waiting = true;
  }
  taskEXIT_CRITICAL();
  if(waiting) xSemaphoreGive(esp.rsp_sem);

  esp_event_t ev = { .type = ESP_EV_UMOUNT };
  xQueueSend(esp.evt_queue, &ev, 0);
}

/* --------------- interface for the generic wifi functions -------------- */

void esp_wifi_scan(void) {
  debugf("ESP: Performing scan");
  at_wifi_puts("Scanning...\r\n");
  if(!esp_scan())
    at_wifi_puts("Scan failed\r\n");
}

bool esp_wifi_connect(char *ssid, char *key) {
  debugf("ESP: connect to %s", ssid);
  at_wifi_puts("Connecting...");

  esp_watch.active = false;   // the user takes over
  // the ESP32 drops an existing link first, so wait for a new LINK_UP
  uint32_t link_ups = esp.link_ups;
  bool ok = (esp_connect_start(ssid, key) == ESP_ST_OK);
  for(int i=0; ok && esp.link_ups == link_ups && i<300; i++) {
    if(esp.idx < 0) ok = false;
    else vTaskDelay(pdMS_TO_TICKS(100));
  }

  if(ok && esp.link_ups != link_ups) {
    at_wifi_puts("\r\nConnected\r\n");
    return true;
  }

  debugf("ESP: connect failed");
  // the ESP32 keeps trying in the background otherwise
  esp_disconnect();
  at_wifi_puts("\r\nConnection failed!\r\n");
  return false;
}

#endif // ENABLE_ESP_WIFI
