#ifndef OTA_MGR_H
#define OTA_MGR_H

#include "config.h"

typedef enum : uint8_t {
    OTA_ST_IDLE     = 0,
    OTA_ST_READY    = 1,
    OTA_ST_UPDATING = 2,
    OTA_ST_ERROR    = 3
} ota_mgr_state_t;

typedef void (*ota_hook_cb_t)(void *arg);

typedef struct {
    ota_mgr_state_t state;
    uint8_t         progress_pct;
    uint8_t         last_error;
    bool            initialized;
    ota_hook_cb_t   on_start_safety;
    ota_hook_cb_t   on_progress_ui;
    void           *hook_arg;
} ota_mgr_t;

void ota_mgr_init(ota_mgr_t *ctx);
void ota_mgr_set_hooks(ota_mgr_t *ctx, ota_hook_cb_t on_start_safety,
                       ota_hook_cb_t on_progress_ui, void *arg);
void ota_mgr_poll(ota_mgr_t *ctx, bool wifi_connected);
bool ota_mgr_is_busy(const ota_mgr_t *ctx);

#endif /* OTA_MGR_H */
