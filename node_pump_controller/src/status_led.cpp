#include "status_led.h"
#include <string.h>

#ifndef UNIT_TEST_HOST
#include <Arduino.h>
#endif

static bool eval_blink(status_led_t *ctx, uint32_t now_ms, uint32_t half_period_ms) {
    if (elapsed_ms_safe(now_ms, ctx->last_toggle_ms) >= half_period_ms) {
        ctx->last_toggle_ms = now_ms;
        ctx->led_on = !ctx->led_on;
    }
    return ctx->led_on;
}

bool status_led_eval(status_led_t *ctx, uint32_t now_ms, bool wifi_connected,
                     bool ota_busy, bool rx_pulse) {
    if (ota_busy) {
        ctx->pulse_active = false;
        return eval_blink(ctx, now_ms, STATUS_LED_OTA_MS);
    }

    if (!wifi_connected) {
        ctx->pulse_active = false;
        return eval_blink(ctx, now_ms, STATUS_LED_WIFI_WAIT_MS);
    }

    if (rx_pulse) {
        ctx->pulse_active = true;
        ctx->pulse_start_ms = now_ms;
    }

    if (ctx->pulse_active) {
        if (elapsed_ms_safe(now_ms, ctx->pulse_start_ms) < STATUS_LED_RX_PULSE_MS) {
            ctx->led_on = true;
            return true;
        }
        ctx->pulse_active = false;
    }

    ctx->led_on = false;
    return false;
}

#ifndef UNIT_TEST_HOST
static void write_led_pin(bool on) {
#if STATUS_LED_ENABLED
    static int8_t last_lvl = -1;
    uint8_t lvl = on ? (STATUS_LED_ACTIVE_LOW ? LOW : HIGH)
                     : (STATUS_LED_ACTIVE_LOW ? HIGH : LOW);
    if ((int8_t)lvl == last_lvl) return;
    last_lvl = (int8_t)lvl;
    digitalWrite(STATUS_LED_PIN, lvl);
#else
    (void)on;
#endif
}

void status_led_init(status_led_t *ctx) {
    memset(ctx, 0, sizeof(*ctx));
#if STATUS_LED_ENABLED
    pinMode(STATUS_LED_PIN, OUTPUT);
    write_led_pin(false);
#endif
}

void status_led_poll(status_led_t *ctx, uint32_t now_ms, bool wifi_connected,
                     bool ota_busy, bool rx_pulse) {
    bool on = status_led_eval(ctx, now_ms, wifi_connected, ota_busy, rx_pulse);
    write_led_pin(on);
}
#endif
