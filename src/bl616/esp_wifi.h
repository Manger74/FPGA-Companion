/*
  esp_wifi.h - esp_wifi USB WiFi adapter on the BL616
*/

#ifndef ESP_WIFI_H
#define ESP_WIFI_H

#include <stdbool.h>
#include <lwip/netif.h>

// esp_wifi.c
bool esp_wifi_active(void);      // the adapter is the network interface
void esp_wifi_scan(void);        // prints to the AT interface
bool esp_wifi_connect(char *ssid, char *key);

// mcu_hw.c, the network interface as seen by the rest of the Companion
bool mcu_hw_esp_net_add(struct netif *netif, netif_init_fn init);
void mcu_hw_esp_net_remove(struct netif *netif);
void mcu_hw_esp_net_link(struct netif *netif, bool up);

#endif // ESP_WIFI_H
