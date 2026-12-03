#ifndef UART_H
#define UART_H

#include "bmp280.h"
#include "ds18b20.h"
#include "ina3221.h"
#include "probe.h"
#include "rain.h"
#include "sht40.h"
#include "ultrasonic.h"
#include <stddef.h>

typedef struct {
    const sht40_ctx_t      *sht;
    const bmp280_ctx_t     *bmp;
    const ds18b20_bus_t    *ds;
    const ina3221_ctx_t    *ina;
    const probe_ctx_t      *prb;
    const rain_ctx_t       *rain;
    const stat16_t         *usonic_st;
    uint16_t             usonic_live_mm;
    uint16_t             usonic_stat_cnt;
    bool                 usonic_valid;
    const stat16_t         *cpu_st;
    uint16_t             cpu_live_off;
    uint16_t             cpu_stat_cnt;
    bool                 cpu_valid;
    uint32_t             uptime_s;
    uint32_t             epoch_s;
    bool                 epoch_synced;
} telemetry_view_t;

typedef struct {
    bool    reboot_req;
    bool    rx_event;
    bool    wrom_set;
    bool    wrom_reset;
    uint8_t wrom[8];
} uart_cmd_out_t;

void uart_init(void);
bool uart_is_tx_active(void);
bool uart_is_tx_stage1(void);
void uart_poll_tx(void);
bool uart_has_link_fault(uint32_t now);
AVR_NOINLINE void uart_poll_commands(uint32_t now, uint32_t current_uptime_s,
                                     uint32_t *epoch_base, bool *epoch_synced,
                                     uart_cmd_out_t *cmd_out);
AVR_NOINLINE void uart_emit_telemetry(const telemetry_view_t *view, bool *tx_started_out);

#ifndef __AVR__
void   uart_test_feed_rx(const char *bytes, size_t len);
void   uart_test_feed_rx_err(uint8_t byte);
void   uart_test_preseed_tx(uint16_t count);
size_t uart_test_drain_tx(char *out, size_t cap);
#endif

#endif /* UART_H */
