#ifndef MQTT_MGR_H
#define MQTT_MGR_H

#include "config.h"
#include "espnow_link.h"
#include "leo_uart.h"
#include "wifi_mgr.h"

typedef enum : uint8_t {
    MQTT_ST_IDLE       = 0,
    MQTT_ST_RESOLVING  = 1,
    MQTT_ST_CONNECTING = 2,
    MQTT_ST_CONNECTED  = 3,
    MQTT_ST_BACKOFF    = 4
} mqtt_state_t;

typedef struct {
    char     payload[MQTT_LEO_PAYLOAD_MAX];
    uint16_t len;
    uint8_t  retries;
} mqtt_leo_slot_t;

typedef struct {
    mqtt_leo_slot_t slots[MQTT_LEO_OUTBOX_SLOTS];
    uint8_t         head;
    uint8_t         tail;
    uint8_t         count;
    uint32_t        published;
    uint32_t        dropped;
    uint32_t        errors;
} mqtt_leo_outbox_t;

typedef struct {
    char     payload[MQTT_WATLVL_PAYLOAD_MAX];
    uint16_t len;
    uint8_t  retries;
} mqtt_watlvl_slot_t;

typedef struct {
    mqtt_watlvl_slot_t slots[MQTT_WATLVL_OUTBOX_SLOTS];
    uint8_t            head;
    uint8_t            tail;
    uint8_t            count;
    uint32_t           published;
    uint32_t           dropped;
    uint32_t           errors;
} mqtt_watlvl_outbox_t;

typedef struct {
    char     payload[MQTT_ESP_PAYLOAD_MAX];
    uint16_t len;
    uint8_t  retries;
} mqtt_esp_slot_t;

typedef struct {
    mqtt_esp_slot_t slots[MQTT_ESP_OUTBOX_SLOTS];
    uint8_t         head;
    uint8_t         tail;
    uint8_t         count;
    uint32_t        published;
    uint32_t        dropped;
    uint32_t        errors;
} mqtt_esp_outbox_t;

enum : uint8_t {
    MQTT_CFG_K25     = (1U << 0),
    MQTT_CFG_ALPHA   = (1U << 1),
    MQTT_CFG_R_LEAD  = (1U << 2),
    MQTT_CFG_WET_ON  = (1U << 3),
    MQTT_CFG_WET_OFF = (1U << 4),
    MQTT_CFG_U_EMPTY = (1U << 5),
    MQTT_CFG_U_FULL  = (1U << 6)
};

typedef struct {
    uint8_t  mask;
    uint32_t k25;
    uint16_t alpha_pct10;
    uint16_t r_lead_ohm;
    uint16_t wet_on_adc;
    uint16_t wet_off_adc;
    uint16_t ulvl_empty_mm;
    uint16_t ulvl_full_mm;
} mqtt_cfg_patch_t;

typedef struct {
    uint16_t ring[5];
    uint8_t  idx;
    uint8_t  cnt;
    uint16_t filtered;
    uint32_t last_sample_ms;
} esp_adc_filter_t;

typedef struct {
    mqtt_state_t         state;
    uint8_t              broker_idx;
    uint8_t              drain_rr;
    uint32_t             watlvl_seq;
    uint32_t             state_since_ms;
    uint32_t             backoff_ms;
    uint32_t             last_status_ms;
    uint32_t             last_pub_fail_ms;
    uint64_t             uptime_ms;
    uint32_t             connect_failures;
    uint32_t             dns_req_id;
    volatile uint32_t    resolved_ipv4;
    volatile bool        dns_done;
    volatile bool        dns_ok;
    bool                 sub_cmd_ok;
    bool                 sub_mac_ok;
    bool                 mac_pub_pending;
    bool                 status_sent_once;
    bool                 cmd_restart_pending;
    bool                 cmd_reboot_esp_pending;
    bool                 cmd_reboot_all_pending;
    bool                 cmd_tds_cal_pending;
    bool                 cmd_tds_cal_has_temp;
    bool                 cmd_tds_reset_pending;
    bool                 cmd_cfg_pending;
    bool                 cmd_wrom_pending;
    bool                 cmd_wrom_default;
    bool                 cmd_peer_mac_pending;
    uint16_t             cmd_tds_cal_ppm;
    int16_t              cmd_tds_cal_temp_c100;
    uint8_t              cmd_wrom[8];
    uint8_t              cmd_peer_mac[6];
    mqtt_cfg_patch_t     cmd_cfg_patch;
    mqtt_leo_outbox_t    leo_outbox;
    mqtt_watlvl_outbox_t watlvl_outbox;
    mqtt_esp_outbox_t    esp_outbox;
} mqtt_mgr_t;

uint32_t mqtt_next_backoff_ms(uint32_t current_ms);
uint8_t mqtt_next_broker_idx(uint8_t current_idx);
const char *mqtt_broker_host(uint8_t idx);
bool mqtt_parse_ipv4_literal(const char *str, uint32_t *ip_be_out);
bool mqtt_payload_has_reboot_cmd(const uint8_t *data, size_t len);
bool mqtt_payload_has_reboot_esp_cmd(const uint8_t *data, size_t len);
bool mqtt_payload_has_reboot_all_cmd(const uint8_t *data, size_t len);
bool mqtt_payload_has_tds_reset_cmd(const uint8_t *data, size_t len);
bool mqtt_parse_tds_cal_cmd(const uint8_t *data, size_t len, uint16_t *ppm_out,
                            bool *has_temp_out, int16_t *temp_c100_out);
bool mqtt_parse_cfg_cmd(const uint8_t *data, size_t len, mqtt_cfg_patch_t *patch_out);
bool mqtt_parse_wrom_cmd(const uint8_t *data, size_t len,
                         bool *use_default_out, uint8_t rom_out[8]);
bool mqtt_parse_mac_payload(const uint8_t *data, size_t len, uint8_t mac_out[6]);
size_t mqtt_format_watlvl_jsonl(char *out, size_t cap, const watlvl_sample_t *sample,
                                uint32_t seq, uint32_t epoch_s);
size_t mqtt_format_mac_jsonl(char *out, size_t cap, const uint8_t mac[6], uint32_t epoch_s);

typedef struct {
    uint8_t  ch;
    uint8_t  frag;
    uint8_t  rst;
    uint32_t leo_ok;
    uint32_t leo_bad;
} esp_tel_ext_t;

size_t mqtt_format_esp_telemetry_jsonl(char *out, size_t cap, uint32_t epoch_s,
                                       const uint8_t ip[4], int rssi, uint32_t uptime_s,
                                       uint32_t free_ram, unsigned el,
                                       const wifi_mgr_t *wifi, const espnow_tx_t *en,
                                       uint16_t adc_val = 0U,
                                       const esp_tel_ext_t *ext = nullptr);

void     esp_adc_filter_init(esp_adc_filter_t *f, uint32_t now_ms);
uint16_t esp_adc_filter_push(esp_adc_filter_t *f, uint16_t raw_adc);

bool mqtt_leo_outbox_push(mqtt_leo_outbox_t *box, const char *jsonl, uint16_t len);
mqtt_leo_slot_t *mqtt_leo_outbox_peek(mqtt_leo_outbox_t *box);
void mqtt_leo_outbox_pop(mqtt_leo_outbox_t *box);

bool mqtt_watlvl_outbox_push(mqtt_watlvl_outbox_t *box, const char *jsonl, uint16_t len);
mqtt_watlvl_slot_t *mqtt_watlvl_outbox_peek(mqtt_watlvl_outbox_t *box);
void mqtt_watlvl_outbox_pop(mqtt_watlvl_outbox_t *box);

bool mqtt_esp_outbox_push(mqtt_esp_outbox_t *box, const char *jsonl, uint16_t len);
mqtt_esp_slot_t *mqtt_esp_outbox_peek(mqtt_esp_outbox_t *box);
void mqtt_esp_outbox_pop(mqtt_esp_outbox_t *box);

void mqtt_mgr_init(mqtt_mgr_t *ctx);
bool mqtt_mgr_enqueue_leonardo(mqtt_mgr_t *ctx, const char *jsonl, uint16_t len);
uint32_t mqtt_mgr_enqueue_watlvl(mqtt_mgr_t *ctx, const watlvl_sample_t *sample,
                                 uint32_t epoch_s);
bool mqtt_mgr_enqueue_esp8266(mqtt_mgr_t *ctx, const char *jsonl, uint16_t len);
bool mqtt_mgr_is_connected(const mqtt_mgr_t *ctx);
bool mqtt_mgr_consume_reboot_cmd(mqtt_mgr_t *ctx);
bool mqtt_mgr_consume_reboot_esp_cmd(mqtt_mgr_t *ctx);
bool mqtt_mgr_consume_reboot_all_cmd(mqtt_mgr_t *ctx);
bool mqtt_mgr_consume_tds_cal_cmd(mqtt_mgr_t *ctx, uint16_t *ppm_out,
                                  bool *has_temp_out, int16_t *temp_c100_out);
bool mqtt_mgr_consume_tds_reset_cmd(mqtt_mgr_t *ctx);
bool mqtt_mgr_consume_cfg_cmd(mqtt_mgr_t *ctx, mqtt_cfg_patch_t *patch_out);
bool mqtt_mgr_consume_wrom_cmd(mqtt_mgr_t *ctx, bool *use_default_out,
                               uint8_t rom_out[8]);
bool mqtt_mgr_consume_peer_mac(mqtt_mgr_t *ctx, uint8_t mac_out[6]);

#ifndef UNIT_TEST_HOST
void mqtt_mgr_poll(mqtt_mgr_t *ctx, uint32_t now_ms, uint64_t uptime_ms,
                   bool wifi_connected, bool ota_busy,
                   const wifi_mgr_t *wifi, const espnow_tx_t *en, uint16_t adc_val = 0U,
                   const leo_uart_t *leo = nullptr);
void mqtt_mgr_shutdown(mqtt_mgr_t *ctx);
#endif

#endif /* MQTT_MGR_H */
