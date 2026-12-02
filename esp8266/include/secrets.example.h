#ifndef ESP8266_SECRETS_H
#define ESP8266_SECRETS_H

/* Copy this file to esp8266/include/secrets.h (gitignored) and set your real
 * Wi-Fi credentials, OTA password, and node_pump_controller MAC address. */
#define WIFI_SSID           "YOUR_WIFI_SSID"
#define WIFI_PASSWORD       "YOUR_WIFI_PASSWORD"
#define OTA_PASSWORD        "CHANGE_ME_STRONG_OTA_PASS"
#define ESPNOW_PEER_MAC     { 0x00, 0x00, 0x00, 0x00, 0x00, 0x00 }

#endif /* ESP8266_SECRETS_H */
