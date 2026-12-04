#ifndef LEO_UART_H
#define LEO_UART_H

#include "config.h"

typedef struct {
    char     rx_line[LEO_LINE_BUF_CAP];
    uint16_t rx_len;
    uint16_t last_frame_len;
    uint32_t last_rx_byte_ms;
    bool     rx_overflow;

    uint32_t frames_ok;
    uint32_t frames_bad;

    uint32_t last_ep_tx_ms;
    bool     ep_ever_sent;
    bool     restart_pending;
    bool     wrom_pending;
    bool     wrom_use_default;
    bool     rx_pulse_pending;
    bool     leo_live_seen;
    uint8_t  wrom_bytes[8];
    bool     probe_wet[PROBE_LEVEL_COUNT];
} leo_uart_t;

typedef struct {
    bool     has_wlvl;
    uint8_t  wlvl;
    bool     has_ulvl;
    uint8_t  ulvl;
    bool     has_mm;
    uint16_t mm;
} watlvl_sample_t;

typedef void (*leo_rx_frame_cb_t)(char *jsonl, uint16_t len, uint16_t cap, void *arg);

void leo_uart_state_init(leo_uart_t *ctx);
bool leo_uart_feed_byte(leo_uart_t *ctx, char c, uint32_t now_ms);
bool leo_uart_extract_watlvl(leo_uart_t *ctx, const char *jsonl, uint16_t len,
                             watlvl_sample_t *out,
                             uint16_t wet_on_adc = PROBE_WET_ON_ADC,
                             uint16_t wet_off_adc = PROBE_WET_OFF_ADC,
                             uint16_t ulvl_empty_mm = ESP_CFG_ULVL_EMPTY_MM,
                             uint16_t ulvl_full_mm = ESP_CFG_ULVL_FULL_MM);
size_t leo_uart_next_tx(leo_uart_t *ctx, uint32_t now_ms, bool epoch_valid,
                        uint32_t epoch_s, bool ota_busy, char *out_buf, size_t out_cap);
void leo_uart_request_reboot(leo_uart_t *ctx);
void leo_uart_request_wrom(leo_uart_t *ctx, bool use_default, const uint8_t rom[8]);
bool leo_uart_ds18b20_rom_valid(const uint8_t rom[8]);
bool leo_uart_parse_wrom_str(const char *s, bool *use_default_out, uint8_t rom_out[8]);
bool leo_uart_has_pending_tx(const leo_uart_t *ctx);
bool leo_uart_consume_rx_pulse(leo_uart_t *ctx);

/* Shared bounded JSON scan helpers reused by tds_mgr to minimize ESP-07 flash footprint */
const char *leo_find_subseq(const char *hay, size_t hay_len,
                            const char *needle, size_t n_len);
const char *leo_find_subseq_P(const char *hay, size_t hay_len,
                              const char *needle_p, size_t n_len);
bool        leo_find_object_bounds(const char *after_colon, const char *end,
                                   const char **obj_start, const char **obj_end);
bool        leo_parse_u16_bounded(const char **p, const char *end,
                                  uint16_t max_val, uint16_t *out);

#ifndef UNIT_TEST_HOST
void leo_uart_hw_init(leo_uart_t *ctx);
void leo_uart_poll(leo_uart_t *ctx, uint32_t now_ms, bool epoch_valid,
                   uint32_t epoch_s, bool ota_busy,
                   leo_rx_frame_cb_t on_frame, void *cb_arg);
#endif

#endif /* LEO_UART_H */
