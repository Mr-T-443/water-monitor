#include "led_strip.h"
#include <string.h>

#ifndef UNIT_TEST_HOST
#include <Arduino.h>
#include <NeoPixelBus.h>
#endif

static led_rgb_t scale_rgb(led_rgb_t c, uint8_t scale) {
    if (scale == 0U) return { 0U, 0U, 0U };
    uint16_t m = static_cast<uint16_t>(scale) + 1U;
    return {
        static_cast<uint8_t>((static_cast<uint16_t>(c.r) * m) >> 8),
        static_cast<uint8_t>((static_cast<uint16_t>(c.g) * m) >> 8),
        static_cast<uint8_t>((static_cast<uint16_t>(c.b) * m) >> 8)
    };
}

static void fill_all(led_strip_t *ctx, led_rgb_t c) {
    for (uint8_t i = 0U; i < WS2812B_LED_COUNT; i++) ctx->pixels[i] = c;
}

// Smooth water-level color mapping:
//   <= 25% (<= 250) : Red    (255,   0, 0)
//   25%..50%        : Red -> Yellow linear blend
//   50%    (500)    : Yellow (255, 255, 0)
//   50%..100%       : Yellow -> Green linear blend
//   100%   (1000)   : Green  (  0, 255, 0)
led_rgb_t led_strip_level_color(uint16_t pct_x10) {
    if (pct_x10 <= 250U) return { 255U, 0U, 0U };
    if (pct_x10 <= 500U) {
        uint16_t g = static_cast<uint16_t>(((uint32_t)(pct_x10 - 250U) * 255UL + 125UL) / 250UL);
        return { 255U, static_cast<uint8_t>(g), 0U };
    }
    if (pct_x10 >= 1000U) return { 0U, 255U, 0U };
    uint16_t r = static_cast<uint16_t>(((uint32_t)(1000U - pct_x10) * 255UL + 250UL) / 500UL);
    return { static_cast<uint8_t>(r), 255U, 0U };
}

void led_strip_init(led_strip_t *ctx, uint32_t now_ms) {
    if (!ctx) return;
    memset(ctx, 0, sizeof(*ctx));
    ctx->last_frame_ms = now_ms;
}

void led_strip_flash(led_strip_t *ctx, led_rgb_t color, uint32_t dur_ms, uint32_t now_ms) {
    if (!ctx || dur_ms == 0UL) return;
    ctx->flash_color = color;
    ctx->flash_start_ms = now_ms;
    ctx->flash_dur_ms = dur_ms;
    ctx->flash_active = true;
}

static led_rgb_t hold_kind_color(btn_hold_kind_t kind) {
    if (kind == HOLD_START) return { 0U, 255U, 40U };
    if (kind == HOLD_STOP)  return { 255U, 50U, 0U };
    return { 0U, 200U, 255U }; // HOLD_BOTH (Fault ACK)
}

static void render_hold_feedback(led_strip_t *ctx, btn_hold_kind_t kind,
                                 uint8_t hold_pct, uint32_t now_ms) {
    led_rgb_t base = hold_kind_color(kind);
    bool blink_hi = ((now_ms / 150UL) & 1UL) == 0UL;
    uint8_t lit = static_cast<uint8_t>(1U + ((uint16_t)hold_pct * (WS2812B_LED_COUNT - 1U)) / 100U);
    if (lit > WS2812B_LED_COUNT) lit = WS2812B_LED_COUNT;

    led_rgb_t active_c = blink_hi ? base : scale_rgb(base, 45U);
    for (uint8_t i = 0U; i < WS2812B_LED_COUNT; i++) {
        ctx->pixels[i] = (i < lit) ? active_c : led_rgb_t{ 0U, 0U, 0U };
    }
}

static void render_fault_strobe(led_strip_t *ctx, uint32_t now_ms) {
    bool half = ((now_ms / 240UL) & 1UL) == 0UL;
    led_rgb_t red = { 255U, 0U, 0U };
    led_rgb_t off = { 0U, 0U, 0U };
    for (uint8_t i = 0U; i < WS2812B_LED_COUNT; i++) {
        bool on = half ? (i < 4U) : (i >= 4U);
        ctx->pixels[i] = on ? red : off;
    }
}

static void render_no_link(led_strip_t *ctx, uint32_t now_ms) {
    ctx->disp_primed = false;
    fill_all(ctx, { 0U, 0U, 0U });
    uint8_t phase = static_cast<uint8_t>((now_ms / 140UL) % 14UL);
    uint8_t idx = (phase < 8U) ? phase : static_cast<uint8_t>(14U - phase);
    ctx->pixels[idx] = { 180U, 90U, 0U };
}

static void slew_display_pct(led_strip_t *ctx, uint16_t target_x10) {
    if (!ctx->disp_primed) {
        ctx->disp_pct_x10 = target_x10;
        ctx->disp_primed = true;
        return;
    }
    const uint16_t step = 20U; // Smooth 2%/frame ramp (~400 ms per tank step)
    if (ctx->disp_pct_x10 + step < target_x10) ctx->disp_pct_x10 += step;
    else if (ctx->disp_pct_x10 > target_x10 + step) ctx->disp_pct_x10 -= step;
    else ctx->disp_pct_x10 = target_x10;
}

static void render_water_level(led_strip_t *ctx, const led_view_t *view, uint32_t now_ms) {
    uint16_t target = static_cast<uint16_t>((view->level <= 5U ? view->level : 5U) * 200U);
    slew_display_pct(ctx, target);

    led_rgb_t color = led_strip_level_color(ctx->disp_pct_x10);
    if (ctx->disp_pct_x10 == 0U) {
        fill_all(ctx, { 0U, 0U, 0U });
        uint8_t tri = static_cast<uint8_t>((now_ms / 16UL) % 64UL);
        uint8_t amp = (tri < 32U) ? tri : static_cast<uint8_t>(63U - tri);
        ctx->pixels[0] = scale_rgb(color, static_cast<uint8_t>(28U + amp * 5U));
        return;
    }

    // Map 0..1000 pct_x10 smoothly across 8 LEDs (0..2040 sub-units, 255 per LED)
    uint16_t fill_units = static_cast<uint16_t>(
        ((uint32_t)ctx->disp_pct_x10 * (WS2812B_LED_COUNT * 255UL) + 500UL) / 1000UL);
    uint8_t wave_idx = static_cast<uint8_t>((now_ms / 140UL) % WS2812B_LED_COUNT);

    for (uint8_t i = 0U; i < WS2812B_LED_COUNT; i++) {
        uint16_t lo = static_cast<uint16_t>(i * 255U);
        uint8_t scale = 0U;
        if (fill_units >= lo + 255U) scale = 255U;
        else if (fill_units > lo) scale = static_cast<uint8_t>(fill_units - lo);

        if (view->pump_on && i == wave_idx && scale > 0U) {
            ctx->pixels[i] = { 255U, 255U, 255U };
        } else {
            ctx->pixels[i] = scale_rgb(color, scale);
        }
    }
}

void led_strip_render(led_strip_t *ctx, const led_view_t *view, uint32_t now_ms) {
    if (!ctx || !view) return;
    if (view->hold_kind != HOLD_NONE) {
        render_hold_feedback(ctx, view->hold_kind, view->hold_pct, now_ms);
        return;
    }
    if (ctx->flash_active) {
        if (elapsed_ms_safe(now_ms, ctx->flash_start_ms) < ctx->flash_dur_ms) {
            fill_all(ctx, ctx->flash_color);
            return;
        }
        ctx->flash_active = false;
    }
    if (view->ota_busy) {
        bool pulse = ((now_ms / 120UL) & 1UL) == 0UL;
        fill_all(ctx, pulse ? led_rgb_t{ 0U, 90U, 255U } : led_rgb_t{ 0U, 15U, 50U });
        return;
    }
    if (view->fault_active) {
        render_fault_strobe(ctx, now_ms);
        return;
    }
    if (!view->lvl_valid) {
        render_no_link(ctx, now_ms);
        return;
    }
    render_water_level(ctx, view, now_ms);
}

#ifndef UNIT_TEST_HOST
static NeoPixelBus<NeoGrbFeature, NeoEsp8266Uart1Ws2812xMethod> g_strip(WS2812B_LED_COUNT);

void led_strip_hw_init(led_strip_t *ctx, uint32_t now_ms) {
    led_strip_init(ctx, now_ms);
#if WS2812B_ENABLED
    g_strip.Begin();
    g_strip.ClearTo(RgbColor(0U, 0U, 0U));
    g_strip.Show();
#endif
}

void led_strip_poll(led_strip_t *ctx, const led_view_t *view, uint32_t now_ms) {
#if WS2812B_ENABLED
    if (!ctx || !view) return;
    if (elapsed_ms_safe(now_ms, ctx->last_frame_ms) < WS2812B_FRAME_MS) return;
    ctx->last_frame_ms = now_ms;

    led_strip_render(ctx, view, now_ms);
    if (ctx->hw_primed && memcmp(ctx->pixels, ctx->last_pixels, sizeof(ctx->pixels)) == 0) {
        return; // Unchanged frame: skip redundant 800 kHz UART1 DMA burst
    }
    if (!g_strip.CanShow()) return;
    for (uint8_t i = 0U; i < WS2812B_LED_COUNT; i++) {
        led_rgb_t c = scale_rgb(ctx->pixels[i], WS2812B_BRIGHTNESS);
        g_strip.SetPixelColor(i, RgbColor(c.r, c.g, c.b));
    }
    g_strip.Show();
    memcpy(ctx->last_pixels, ctx->pixels, sizeof(ctx->pixels));
    ctx->hw_primed = true;
#else
    (void)ctx;
    (void)view;
    (void)now_ms;
#endif
}
#endif
