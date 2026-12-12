/*
 * ESP32 WiFi <-> UART Ethernet bridge ("WiFi stick as network adapter").
 *
 * The ESP32 runs as a WiFi station without its own IP stack. Every Ethernet
 * frame the WiFi driver receives is forwarded over UART0 (USB via the CH343P),
 * and every frame the host sends is injected into WiFi. The host turns the
 * serial port into a TAP interface (see ../host/esp-tap.c), so DHCP, ARP, IPv6
 * etc. all run on the PC.
 *
 * Limitation of WiFi station mode: the AP only accepts frames from the MAC it
 * associated with. The host interface therefore takes over the ESP's STA MAC;
 * the firmware also rewrites the source MAC of every outgoing frame.
 */
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_event.h"
#include "esp_wifi.h"
#include "esp_private/wifi.h"
#include "esp_mac.h"
#include "nvs_flash.h"
#include "driver/uart.h"
#include "proto.h"

#if CONFIG_LINK_TX_BYTES_PER_MS > 0 && CONFIG_FREERTOS_HZ != 1000
#error "TX pacing needs CONFIG_FREERTOS_HZ=1000"
#endif

#define LINK_UART      UART_NUM_0
#define UART_RX_BUF    (16 * 1024)
#define UART_TX_BUF    (16 * 1024)
#define TXQ_LEN        32

typedef struct {
    uint16_t len;
    uint8_t  type;
    uint8_t  data[];
} out_pkt_t;

static QueueHandle_t s_out_q;          /* packets waiting to go to the host */
static uint8_t s_mac[6];
static volatile uint8_t s_link = LINK_IDLE;
static volatile uint8_t s_reason;
static volatile bool s_have_creds;

/* ---------- host-bound packets ---------- */

/* link statistics, reported to the host as log text every 5 s while traffic flows */
static volatile uint32_t st_from_host, st_from_host_bytes, st_crc_err, st_overflow, st_wifi_tx_err;
static volatile uint32_t st_to_host, st_to_host_drop;

static bool queue_to_host(uint8_t type, const void *a, size_t alen, const void *b, size_t blen)
{
    out_pkt_t *p = malloc(sizeof(out_pkt_t) + alen + blen);
    if (!p) {
        return false;
    }
    p->type = type;
    p->len = alen + blen;
    if (alen) memcpy(p->data, a, alen);
    if (blen) memcpy(p->data + alen, b, blen);
    if (xQueueSend(s_out_q, &p, 0) != pdTRUE) {
        free(p);                       /* host link saturated: drop, TCP will retransmit */
        if (type == PKT_ETH) st_to_host_drop++;
        return false;
    }
    return true;
}

static void send_status(void)
{
    pkt_status_t st = { .link = s_link, .reason = s_reason };
    memcpy(st.mac, s_mac, 6);
    wifi_ap_record_t ap;
    const char *ssid = "";
    char ssid_buf[33];
    if (s_link == LINK_UP && esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
        st.rssi = ap.rssi;
        st.channel = ap.primary;
        ssid = (const char *)ap.ssid;
    } else {
        wifi_config_t cfg;
        if (esp_wifi_get_config(WIFI_IF_STA, &cfg) == ESP_OK) {
            memcpy(ssid_buf, cfg.sta.ssid, 32);
            ssid_buf[32] = 0;
            ssid = ssid_buf;
        }
    }
    queue_to_host(PKT_STATUS, &st, sizeof(st), ssid, strlen(ssid));
}

static void host_log(const char *msg)
{
    queue_to_host(PKT_LOG, msg, strlen(msg), NULL, 0);
}

/* Encodes into a local buffer and writes in one go (one UART call per packet). */
static void uart_tx_task(void *arg)
{
    static uint8_t enc[2 * PKT_MAX + 2];
    for (;;) {
        out_pkt_t *p;
        xQueueReceive(s_out_q, &p, portMAX_DELAY);

        uint8_t crc_le[4];
        uint32_t crc = crc32_update(0, &p->type, 1);
        crc = crc32_update(crc, p->data, p->len);
        for (int i = 0; i < 4; i++) crc_le[i] = crc >> (8 * i);

        size_t n = 0;
        enc[n++] = SLIP_END;
        const uint8_t *parts[3] = { &p->type, p->data, crc_le };
        const size_t lens[3] = { 1, p->len, 4 };
        for (int k = 0; k < 3; k++) {
            for (size_t i = 0; i < lens[k]; i++) {
                uint8_t c = parts[k][i];
                if (c == SLIP_END)      { enc[n++] = SLIP_ESC; enc[n++] = SLIP_ESC_END; }
                else if (c == SLIP_ESC) { enc[n++] = SLIP_ESC; enc[n++] = SLIP_ESC_ESC; }
                else                    { enc[n++] = c; }
            }
        }
        enc[n++] = SLIP_END;
        free(p);
#if CONFIG_LINK_TX_BYTES_PER_MS > 0
        /* No flow control towards the USB UART: if we send faster than the
         * USB host collects (Companion PIO USB: one 64 byte packet per ms),
         * the USB UART's buffer overruns and frames get lost. So hand the
         * UART at most LINK_TX_BYTES_PER_MS bytes per millisecond. */
        static TickType_t last;
        for (size_t off = 0; off < n; off += CONFIG_LINK_TX_BYTES_PER_MS) {
            size_t c = n - off;
            if (c > CONFIG_LINK_TX_BYTES_PER_MS) c = CONFIG_LINK_TX_BYTES_PER_MS;
            TickType_t now = xTaskGetTickCount();
            if ((TickType_t)(now - last) > 1) last = now - 1;   /* was idle: no catch-up burst */
            vTaskDelayUntil(&last, 1);
            uart_write_bytes(LINK_UART, enc + off, c);
        }
#else
        uart_write_bytes(LINK_UART, enc, n);
#endif
    }
}

/* ---------- WiFi side ---------- */

/* Called from the WiFi task for each received data frame: copy and return quickly. */
static esp_err_t wifi_rx_cb(void *buffer, uint16_t len, void *eb)
{
    const uint8_t *f = buffer;
    bool drop = len < 14 || len > ETH_MAX_FRAME;
#if CONFIG_LINK_DROP_MULTICAST
    /* multicast (not broadcast): the Companion uses neither IGMP nor mDNS,
     * and multicast floods (e.g. IPTV) would fill the slow serial link */
    static const uint8_t bcast[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
    if (!drop && (f[0] & 1) && memcmp(f, bcast, 6) != 0) drop = true;
#endif
#if CONFIG_LINK_DROP_IPV6
    if (!drop && f[12] == 0x86 && f[13] == 0xdd) drop = true;
#endif
    if (!drop && queue_to_host(PKT_ETH, buffer, len, NULL, 0)) {
        st_to_host++;
    }
    esp_wifi_internal_free_rx_buffer(eb);
    return ESP_OK;
}

static void wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    switch (id) {
    case WIFI_EVENT_STA_START:
        if (s_have_creds) {
            s_link = LINK_CONNECTING;
            esp_wifi_connect();
        }
        break;
    case WIFI_EVENT_STA_CONNECTED:
        esp_wifi_internal_reg_rxcb(WIFI_IF_STA, wifi_rx_cb);
        s_link = LINK_UP;
        s_reason = 0;
        send_status();
        break;
    case WIFI_EVENT_STA_DISCONNECTED: {
        wifi_event_sta_disconnected_t *d = data;
        esp_wifi_internal_reg_rxcb(WIFI_IF_STA, NULL);
        s_reason = d->reason;
        s_link = s_have_creds ? LINK_CONNECTING : LINK_IDLE;
        send_status();
        if (s_have_creds) {
            vTaskDelay(pdMS_TO_TICKS(1000));
            esp_wifi_connect();
        }
        break;
    }
    default:
        break;
    }
}

static void apply_credentials(const char *ssid, const char *pass)
{
    wifi_config_t cfg = { 0 };
    strlcpy((char *)cfg.sta.ssid, ssid, sizeof(cfg.sta.ssid));
    strlcpy((char *)cfg.sta.password, pass, sizeof(cfg.sta.password));
    cfg.sta.threshold.authmode = pass[0] ? WIFI_AUTH_WPA_PSK : WIFI_AUTH_OPEN;
    cfg.sta.pmf_cfg.capable = true;
    cfg.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;

    s_have_creds = false;              /* stop the auto-reconnect while switching */
    esp_wifi_disconnect();
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &cfg));  /* persisted in NVS */
    s_have_creds = ssid[0] != 0;
    s_link = s_have_creds ? LINK_CONNECTING : LINK_IDLE;
    if (s_have_creds) {
        esp_wifi_connect();
    }
    send_status();
}

/* ---------- host -> ESP ---------- */

static void handle_host_packet(uint8_t *pkt, size_t n)
{
    if (n < 5) return;
    uint32_t want = pkt[n - 4] | pkt[n - 3] << 8 | pkt[n - 2] << 16 | (uint32_t)pkt[n - 1] << 24;
    n -= 4;
    if (crc32_update(0, pkt, n) != want) { st_crc_err++; return; }

    uint8_t type = pkt[0];
    uint8_t *data = pkt + 1;
    size_t len = n - 1;

    switch (type) {
    case PKT_ETH:
        if (s_link != LINK_UP || len < 14) return;
        memcpy(data + 6, s_mac, 6);    /* force our own source MAC */
        st_from_host++;
        st_from_host_bytes += len;
        if (esp_wifi_internal_tx(WIFI_IF_STA, data, len) != ESP_OK)  /* ESP_ERR_NO_MEM -> dropped */
            st_wifi_tx_err++;
        break;
    case PKT_GET_STATUS:
        send_status();
        break;
    case PKT_SET_WIFI: {
        /* "ssid\0pass\0" */
        char ssid[33] = "", pass[65] = "";
        size_t sl = strnlen((char *)data, len);
        if (sl >= len || sl > 32) { host_log("SET_WIFI: bad ssid"); return; }
        memcpy(ssid, data, sl);
        size_t pl = strnlen((char *)data + sl + 1, len - sl - 1);
        if (pl > 64) { host_log("SET_WIFI: bad password"); return; }
        memcpy(pass, data + sl + 1, pl);
        host_log("new WiFi credentials stored, reconnecting");
        apply_credentials(ssid, pass);
        break;
    }
    default:
        break;
    }
}

static void uart_rx_task(void *arg)
{
    static uint8_t chunk[512];
    static uint8_t pkt[PKT_MAX];
    size_t n = 0;
    bool esc = false, overflow = false;

    for (;;) {
        /* Wait for the first byte, then take only what is already there:
         * asking for a full chunk would stall a frame's tail until the timeout. */
        int r = uart_read_bytes(LINK_UART, chunk, 1, portMAX_DELAY);
        if (r == 1) {
            size_t avail = 0;
            uart_get_buffered_data_len(LINK_UART, &avail);
            if (avail > sizeof(chunk) - 1) avail = sizeof(chunk) - 1;
            if (avail) r += uart_read_bytes(LINK_UART, chunk + 1, avail, 0);
        }
        for (int i = 0; i < r; i++) {
            uint8_t c = chunk[i];
            if (c == SLIP_END) {
                if (n && !overflow) handle_host_packet(pkt, n);
                n = 0; esc = false; overflow = false;
                continue;
            }
            if (esc) {
                c = (c == SLIP_ESC_END) ? SLIP_END : (c == SLIP_ESC_ESC) ? SLIP_ESC : c;
                esc = false;
            } else if (c == SLIP_ESC) {
                esc = true;
                continue;
            }
            if (n < sizeof(pkt)) pkt[n++] = c; else { if (!overflow) st_overflow++; overflow = true; }
        }
    }
}

static void status_task(void *arg)
{
    int n = 0;
    uint32_t last_in = 0, last_out = 0;
    for (;;) {                         /* periodic status lets a freshly started host learn the MAC */
        vTaskDelay(pdMS_TO_TICKS(1000));
        if (++n % 2 == 0) send_status();
        if (n % 5 == 0 && (st_from_host != last_in || st_to_host != last_out)) {
            char msg[160];
            snprintf(msg, sizeof(msg), "stats 5s: from host %lu frames %lu bytes, crc err %lu, overflow %lu, "
                     "wifi tx err %lu | to host %lu frames, dropped %lu",
                     (unsigned long)(st_from_host - last_in), (unsigned long)st_from_host_bytes,
                     (unsigned long)st_crc_err, (unsigned long)st_overflow, (unsigned long)st_wifi_tx_err,
                     (unsigned long)(st_to_host - last_out), (unsigned long)st_to_host_drop);
            st_from_host_bytes = 0;
            last_in = st_from_host;
            last_out = st_to_host;
            host_log(msg);
        }
    }
}

void app_main(void)
{
    /* UART0 carries the binary protocol: no log output may go there. */
    esp_log_level_set("*", ESP_LOG_NONE);

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    uart_config_t uc = {
        .baud_rate = CONFIG_LINK_BAUDRATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(LINK_UART, UART_RX_BUF, UART_TX_BUF, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(LINK_UART, &uc));
    ESP_ERROR_CHECK(uart_set_pin(LINK_UART, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    s_out_q = xQueueCreate(TXQ_LEN, sizeof(out_pkt_t *));
    xTaskCreatePinnedToCore(uart_tx_task, "uart_tx", 3072, NULL, 11, NULL, 1);
    xTaskCreatePinnedToCore(uart_rx_task, "uart_rx", 4096, NULL, 12, NULL, 1);

    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event, NULL));

    wifi_init_config_t wcfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&wcfg));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_read_mac(s_mac, ESP_MAC_WIFI_STA));

    /* Credentials: those stored in flash win; otherwise the menuconfig defaults. */
    wifi_config_t cfg;
    ESP_ERROR_CHECK(esp_wifi_get_config(WIFI_IF_STA, &cfg));
    if (cfg.sta.ssid[0] == 0 && CONFIG_LINK_WIFI_SSID[0] != 0) {
        strlcpy((char *)cfg.sta.ssid, CONFIG_LINK_WIFI_SSID, sizeof(cfg.sta.ssid));
        strlcpy((char *)cfg.sta.password, CONFIG_LINK_WIFI_PASSWORD, sizeof(cfg.sta.password));
        cfg.sta.threshold.authmode = CONFIG_LINK_WIFI_PASSWORD[0] ? WIFI_AUTH_WPA_PSK : WIFI_AUTH_OPEN;
        cfg.sta.pmf_cfg.capable = true;
        cfg.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &cfg));
    }
    s_have_creds = cfg.sta.ssid[0] != 0;

    ESP_ERROR_CHECK(esp_wifi_start());
    esp_wifi_set_ps(WIFI_PS_NONE);     /* latency over power: this is a NIC */

    xTaskCreate(status_task, "status", 3072, NULL, 5, NULL);
    host_log(s_have_creds ? "esp32-wifi-tap up, connecting" : "esp32-wifi-tap up, no WiFi configured");
    send_status();
}
