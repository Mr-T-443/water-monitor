#ifndef MQTT_MGR_H
#define MQTT_MGR_H

#include "config.h"
#include "espnow_rx.h"
#include "ina3221_mgr.h"
#include "input_mgr.h"
#include "pump_ctrl.h"
#include "wifi_mgr.h"

typedef enum : uint8_t {
    MQTT_ST_IDLE       = 0,
    MQTT_ST_RESOLVING  = 1,
    MQTT_ST_CONNECTING = 2,
    MQTT_ST_CONNECTED  = 3,
    MQTT_ST_BACKOFF    = 4
} mqtt_state_t;

typedef enum : uint8_t {
    PUMP_CMD_NONE         = 0,
    PUMP_CMD_REBOOT       = 1,
    PUMP_CMD_START        = 2,
    PUMP_CMD_STOP         = 3,
    PUMP_CMD_FILL_HISTORY = 4
} pump_cmd_t;

typedef struct {
    char     payload[MQTT_TEL_PAYLOAD_MAX];
    uint16_t len;
    uint8_t  retries;
} mqtt_tel_slot_t;

typedef struct {
    mqtt_tel_slot_t slots[MQTT_TEL_OUTBOX_SLOTS];
    uint8_t         head;
    uint8_t         tail;
    uint8_t         count;
    uint32_t        published;
    uint32_t        dropped;
    uint32_t        errors;
} mqtt_tel_outbox_t;

typedef struct {
    char     payload[MQTT_EVT_PAYLOAD_MAX];
    uint16_t len;
    uint8_t  retries;
} mqtt_evt_slot_t;

typedef struct {
    mqtt_evt_slot_t slots[MQTT_EVT_OUTBOX_SLOTS];
    uint8_t         head;
    uint8_t         tail;
    uint8_t         count;
    uint32_t        published;
    uint32_t        dropped;
    uint32_t        errors;
} mqtt_evt_outbox_t;

typedef struct {
    const pump_ctrl_t   *pump;
    const input_mgr_t   *input;
    const ina3221_mgr_t *ina;
    const espnow_rx_t   *espnow;
    const wifi_mgr_t    *wifi;
    uint32_t             now_ms;
    uint32_t             epoch_s;
    bool                 epoch_valid;
    uint32_t             uptime_s;
    uint32_t             free_heap;
    int32_t              rssi;
    uint8_t              ip[4];
    uint8_t              ch;
    uint8_t              frag;
    uint8_t              rst;
} pump_tel_snap_t;

typedef struct {
    mqtt_state_t      state;
    uint8_t           broker_idx;
    uint8_t           drain_rr;
    uint32_t          state_since_ms;
    uint32_t          backoff_ms;
    uint32_t          last_status_ms;
    uint32_t          last_pub_fail_ms;
    uint64_t          uptime_ms;
    uint32_t          connect_failures;
    uint32_t          dns_req_id;
    volatile uint32_t resolved_ipv4;
    volatile bool     dns_done;
    volatile bool     dns_ok;
    bool              sub_watlvl_ok;
    bool              sub_cmd_ok;
    bool              sub_mon_mac_ok;
    bool              status_sent_once;
    bool              mac_pub_pending;
    bool              fill_hist_pub_pending;
    bool              mon_mac_pending;
    uint8_t           mon_mac[6];
    pump_cmd_t        pending_cmd;
    mqtt_tel_outbox_t tel_outbox;
    mqtt_evt_outbox_t evt_outbox;
} mqtt_mgr_t;

uint32_t    mqtt_next_backoff_ms(uint32_t current_ms);
uint8_t     mqtt_next_broker_idx(uint8_t current_idx);
const char *mqtt_broker_host(uint8_t idx);
bool        mqtt_parse_ipv4_literal(const char *str, uint32_t *ip_be_out);
pump_cmd_t  mqtt_parse_cmd_payload(const uint8_t *data, size_t len);
bool        mqtt_parse_watlvl_payload(const uint8_t *data, size_t len,
                                      uint8_t *lvl_out, uint32_t *seq_out,
                                      uint32_t *ep_out);
bool        mqtt_parse_watlvl_frame(const uint8_t *data, size_t len, watlvl_rx_t *out);
bool        mqtt_parse_mac_payload(const uint8_t *data, size_t len, uint8_t mac_out[6]);

size_t      mqtt_format_telemetry_jsonl(char *buf, size_t cap,
                                        const mqtt_mgr_t *ctx,
                                        const pump_tel_snap_t *snap);
size_t      mqtt_format_event_jsonl(char *buf, size_t cap,
                                    const pump_ctrl_t *pump,
                                    pump_event_t evt,
                                    uint32_t epoch_s,
                                    uint32_t now_ms);
size_t      mqtt_format_mac_jsonl(char *buf, size_t cap,
                                  const uint8_t mac[6],
                                  uint32_t epoch_s);
size_t      mqtt_format_fill_history_jsonl(char *buf, size_t cap,
                                           const pump_ctrl_t *pump,
                                           bool epoch_valid,
                                           uint32_t epoch_s,
                                           uint32_t now_ms);

bool             mqtt_tel_outbox_push(mqtt_tel_outbox_t *box, const char *jsonl, uint16_t len);
mqtt_tel_slot_t *mqtt_tel_outbox_peek(mqtt_tel_outbox_t *box);
void             mqtt_tel_outbox_pop(mqtt_tel_outbox_t *box);

bool             mqtt_evt_outbox_push(mqtt_evt_outbox_t *box, const char *jsonl, uint16_t len);
mqtt_evt_slot_t *mqtt_evt_outbox_peek(mqtt_evt_outbox_t *box);
void             mqtt_evt_outbox_pop(mqtt_evt_outbox_t *box);

void       mqtt_mgr_init(mqtt_mgr_t *ctx);
bool       mqtt_mgr_enqueue_telemetry(mqtt_mgr_t *ctx, const char *jsonl, uint16_t len);
bool       mqtt_mgr_enqueue_event(mqtt_mgr_t *ctx, const pump_ctrl_t *pump,
                                  pump_event_t evt, uint32_t epoch_s, uint32_t now_ms);
void       mqtt_mgr_request_fill_history(mqtt_mgr_t *ctx);
bool       mqtt_mgr_is_connected(const mqtt_mgr_t *ctx);
pump_cmd_t mqtt_mgr_consume_cmd(mqtt_mgr_t *ctx);
bool       mqtt_mgr_consume_monitor_mac(mqtt_mgr_t *ctx, uint8_t mac_out[6]);

#ifndef UNIT_TEST_HOST
void mqtt_mgr_poll(mqtt_mgr_t *ctx, uint32_t now_ms, uint64_t uptime_ms,
                   bool wifi_connected, bool ota_busy, pump_ctrl_t *pump,
                   const input_mgr_t *input, const ina3221_mgr_t *ina,
                   const wifi_mgr_t *wifi, const espnow_rx_t *en);
void mqtt_mgr_shutdown(mqtt_mgr_t *ctx);
#endif

#endif /* MQTT_MGR_H */
