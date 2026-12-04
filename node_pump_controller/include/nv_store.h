#ifndef NV_STORE_H
#define NV_STORE_H

#include "config.h"

typedef struct __attribute__((packed)) {
    uint32_t last_done_day_id;   // Local day ID for done_slot_mask
    uint32_t run_day_id;         // Local day ID of an in-progress scheduled run
    uint32_t fault_until_epoch;  // UTC epoch when latched fault expires (0 if unsynced/none)
    uint8_t  run_in_progress;    // 1 if scheduled fill was active before power loss
    uint8_t  done_slot_mask;     // Bitmask of completed/skipped/faulted slots for last_done_day_id
    uint8_t  run_slot_mask;      // Bitmask of slot(s) for active/interrupted scheduled run
    uint8_t  fault_code;         // Persisted pump_fault_t code across brief power glitches
    uint8_t  has_peer_mac;       // 1 if monitor_mac is valid
    uint8_t  monitor_mac[6];     // ESP-07 STA MAC address
} pump_nv_state_t;

static_assert(sizeof(pump_nv_state_t) == 23U, "pump_nv_state_t must be 23 packed bytes");

typedef struct {
    pump_nv_state_t live;
    pump_nv_state_t committed;
    bool            loaded_from_flash;
    bool            has_committed;
    bool            dirty;
    uint8_t         active_slot;
    uint32_t        commit_count;
} nv_store_t;

void nv_store_init(nv_store_t *ctx);
bool nv_store_mark_sched_start(nv_store_t *ctx, uint32_t day_id, uint8_t slot_mask = 0x01U);
bool nv_store_mark_sched_done(nv_store_t *ctx, uint32_t day_id, uint8_t slot_mask = 0x01U);
bool nv_store_clear_run_in_progress(nv_store_t *ctx);
bool nv_store_set_fault(nv_store_t *ctx, uint8_t fault_code, uint32_t until_epoch);
bool nv_store_set_monitor_mac(nv_store_t *ctx, const uint8_t mac[6]);
bool nv_store_commit(nv_store_t *ctx);

#ifdef UNIT_TEST_HOST
void     nv_store_test_reset(void);
void     nv_store_test_corrupt(void);
void     nv_store_test_corrupt_slot(uint8_t slot);
uint32_t nv_store_test_flash_writes(void);
#endif

#endif /* NV_STORE_H */
