#include "ota_mgr.h"
#include <string.h>

#ifndef UNIT_TEST_HOST
#include <ArduinoOTA.h>
#endif

static ota_mgr_t *g_ota_ctx = nullptr;

void ota_mgr_init(ota_mgr_t *ctx) {
    if (!ctx) return;
    memset(ctx, 0, sizeof(*ctx));
    g_ota_ctx = ctx;
}

void ota_mgr_set_hooks(ota_mgr_t *ctx, ota_hook_cb_t on_start_safety,
                       ota_hook_cb_t on_progress_ui, void *arg) {
    if (!ctx) return;
    ctx->on_start_safety = on_start_safety;
    ctx->on_progress_ui = on_progress_ui;
    ctx->hook_arg = arg;
}

bool ota_mgr_is_busy(const ota_mgr_t *ctx) {
    return ctx && (ctx->state == OTA_ST_UPDATING);
}

#ifndef UNIT_TEST_HOST
static void ota_on_start(void) {
    if (!g_ota_ctx) return;
    g_ota_ctx->state = OTA_ST_UPDATING;
    g_ota_ctx->progress_pct = 0U;
    g_ota_ctx->last_error = 0U;
    if (g_ota_ctx->on_start_safety) {
        g_ota_ctx->on_start_safety(g_ota_ctx->hook_arg);
    }
}

static void ota_on_end(void) {
    if (!g_ota_ctx) return;
    g_ota_ctx->state = OTA_ST_READY;
    g_ota_ctx->progress_pct = 100U;
}

static void ota_on_progress(unsigned int done, unsigned int total) {
    if (!g_ota_ctx || total == 0U) return;
    g_ota_ctx->progress_pct = static_cast<uint8_t>((done * 100UL) / total);
    ESP.wdtFeed();
    if (g_ota_ctx->on_progress_ui) {
        g_ota_ctx->on_progress_ui(g_ota_ctx->hook_arg);
    }
}

static void ota_on_error(ota_error_t err) {
    if (!g_ota_ctx) return;
    g_ota_ctx->state = OTA_ST_ERROR;
    g_ota_ctx->last_error = (uint8_t)err;
}

static void ota_configure_and_begin(ota_mgr_t *ctx) {
    ArduinoOTA.setPort(OTA_PORT);
    ArduinoOTA.setHostname(DEVICE_HOSTNAME);
#if OTA_PASSWORD_IS_HASH
    ArduinoOTA.setPasswordHash(OTA_PASSWORD);
#else
    ArduinoOTA.setPassword(OTA_PASSWORD);
#endif
    ArduinoOTA.setRebootOnSuccess(true);

    ArduinoOTA.onStart(ota_on_start);
    ArduinoOTA.onEnd(ota_on_end);
    ArduinoOTA.onProgress(ota_on_progress);
    ArduinoOTA.onError(ota_on_error);

    ArduinoOTA.begin(false);
    ctx->initialized = true;
    ctx->state = OTA_ST_READY;
}

void ota_mgr_poll(ota_mgr_t *ctx, bool wifi_connected) {
    if (!wifi_connected) return;
    if (!ctx->initialized) {
        ota_configure_and_begin(ctx);
    }
    ArduinoOTA.handle();
}
#endif
