#ifndef LED_STRIP_H
#define LED_STRIP_H

#include "config.h"
#include "input_mgr.h"

typedef struct {
    uint8_t r;
    uint8_t g;
    uint8_t b;
} led_rgb_t;

typedef struct {
    bool            lvl_valid;
    uint8_t         level;        // 0..5
    bool            pump_on;
    bool            fault_active;
    bool            ota_busy;
    op_mode_t       op_mode;
    btn_hold_kind_t hold_kind;
    uint8_t         hold_pct;     // 0..100
} led_view_t;

typedef struct {
    uint32_t  last_frame_ms;
    uint32_t  flash_start_ms;
    uint32_t  flash_dur_ms;
    bool      flash_active;
    led_rgb_t flash_color;
    uint16_t  disp_pct_x10;       // Smoothly slewed 0..1000 (0.0%..100.0%)
    bool      disp_primed;
    bool      hw_primed;
    led_rgb_t pixels[WS2812B_LED_COUNT];
    led_rgb_t last_pixels[WS2812B_LED_COUNT];
} led_strip_t;

led_rgb_t led_strip_level_color(uint16_t pct_x10);
void      led_strip_init(led_strip_t *ctx, uint32_t now_ms);
void      led_strip_flash(led_strip_t *ctx, led_rgb_t color, uint32_t dur_ms, uint32_t now_ms);
void      led_strip_render(led_strip_t *ctx, const led_view_t *view, uint32_t now_ms);

#ifndef UNIT_TEST_HOST
void led_strip_hw_init(led_strip_t *ctx, uint32_t now_ms);
void led_strip_poll(led_strip_t *ctx, const led_view_t *view, uint32_t now_ms);
#endif

#endif /* LED_STRIP_H */
