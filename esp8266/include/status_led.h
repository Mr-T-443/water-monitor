#ifndef STATUS_LED_H
#define STATUS_LED_H

#include "config.h"

typedef struct {
    uint32_t last_toggle_ms;
    uint32_t pulse_start_ms;
    bool     led_on;
    bool     pulse_active;
} status_led_t;

bool status_led_eval(status_led_t *ctx, uint32_t now_ms, bool wifi_connected,
                     bool ota_busy, bool rx_pulse);

#ifndef UNIT_TEST_HOST
void status_led_init(status_led_t *ctx);
void status_led_poll(status_led_t *ctx, uint32_t now_ms, bool wifi_connected,
                     bool ota_busy, bool rx_pulse);
#endif

#endif /* STATUS_LED_H */
