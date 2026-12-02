#include "nv_store.h"
#include <stddef.h>
#include <string.h>

#ifndef UNIT_TEST_HOST
#include <Arduino.h>
#include <EEPROM.h>
#endif

#define PUMP_NV_MAGIC    0x50434E31UL    // "PCN1"
#define PUMP_NV_EE_BYTES 64U

typedef struct {
    uint32_t        magic;
    uint32_t        seq;
    pump_nv_state_t state;
    uint16_t        crc16;
} pump_nv_rec_t;

static_assert(sizeof(pump_nv_rec_t) <= PUMP_NV_EE_BYTES, "pump_nv_rec_t exceeds EEPROM sector");

static uint16_t nv_crc16(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0U; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t b = 0U; b < 8U; b++) {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U)
                                  : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static uint16_t calc_rec_crc(const pump_nv_rec_t *rec) {
    return nv_crc16(reinterpret_cast<const uint8_t *>(rec),
                    offsetof(pump_nv_rec_t, crc16));
}

#ifdef UNIT_TEST_HOST
static pump_nv_rec_t g_sim_ee;
static uint32_t      g_sim_writes = 0UL;

void nv_store_test_reset(void) {
    memset(&g_sim_ee, 0xFF, sizeof(g_sim_ee));
    g_sim_writes = 0UL;
}

void nv_store_test_corrupt(void) {
    g_sim_ee.crc16 ^= 0xA5A5U;
}

uint32_t nv_store_test_flash_writes(void) {
    return g_sim_writes;
}

static void ee_read_rec(pump_nv_rec_t *out) { *out = g_sim_ee; }
static bool ee_write_rec(const pump_nv_rec_t *in) {
    g_sim_ee = *in;
    g_sim_writes++;
    return true;
}
#else
static bool g_ee_open = false;

static void ee_ensure(void) {
    if (!g_ee_open) {
        EEPROM.begin(PUMP_NV_EE_BYTES);
        g_ee_open = true;
    }
}

static void ee_read_rec(pump_nv_rec_t *out) {
    ee_ensure();
    EEPROM.get(0, *out);
}

static bool ee_write_rec(const pump_nv_rec_t *in) {
    ee_ensure();
    EEPROM.put(0, *in);
    return EEPROM.commit();
}
#endif

static bool mac_valid_unicast(const uint8_t mac[6]) {
    uint8_t or_acc = 0U;
    uint8_t and_acc = 0xFFU;
    for (uint8_t i = 0U; i < 6U; i++) {
        or_acc |= mac[i];
        and_acc &= mac[i];
    }
    return or_acc != 0U && and_acc != 0xFFU && ((mac[0] & 0x01U) == 0U);
}

static bool state_is_sane(const pump_nv_state_t *st) {
    if (st->run_in_progress > 1U || st->fault_code > 2U || st->has_peer_mac > 1U) {
        return false;
    }
    if (st->has_peer_mac && !mac_valid_unicast(st->monitor_mac)) return false;
    return true;
}

static void update_dirty_flag(nv_store_t *ctx) {
    ctx->dirty = (memcmp(&ctx->live, &ctx->committed, sizeof(ctx->live)) != 0);
}

void nv_store_init(nv_store_t *ctx) {
    if (!ctx) return;
    memset(ctx, 0, sizeof(*ctx));

    pump_nv_rec_t rec;
    ee_read_rec(&rec);
    if (rec.magic == PUMP_NV_MAGIC && rec.crc16 == calc_rec_crc(&rec) &&
        state_is_sane(&rec.state)) {
        ctx->live = rec.state;
        ctx->committed = rec.state;
        ctx->commit_count = rec.seq;
        ctx->loaded_from_flash = true;
    }
}

bool nv_store_mark_sched_start(nv_store_t *ctx, uint32_t day_id) {
    if (!ctx) return false;
    ctx->live.run_in_progress = 1U;
    ctx->live.run_day_id = day_id;
    update_dirty_flag(ctx);
    return ctx->dirty;
}

bool nv_store_mark_sched_done(nv_store_t *ctx, uint32_t day_id) {
    if (!ctx) return false;
    ctx->live.last_done_day_id = day_id;
    ctx->live.run_in_progress = 0U;
    ctx->live.run_day_id = 0UL;
    update_dirty_flag(ctx);
    return ctx->dirty;
}

bool nv_store_clear_run_in_progress(nv_store_t *ctx) {
    if (!ctx) return false;
    ctx->live.run_in_progress = 0U;
    ctx->live.run_day_id = 0UL;
    update_dirty_flag(ctx);
    return ctx->dirty;
}

bool nv_store_set_fault(nv_store_t *ctx, uint8_t fault_code, uint32_t until_epoch) {
    if (!ctx || fault_code > 2U) return false;
    ctx->live.fault_code = fault_code;
    ctx->live.fault_until_epoch = (fault_code == 0U) ? 0UL : until_epoch;
    update_dirty_flag(ctx);
    return ctx->dirty;
}

bool nv_store_set_monitor_mac(nv_store_t *ctx, const uint8_t mac[6]) {
    if (!ctx || !mac || !mac_valid_unicast(mac)) return false;
    ctx->live.has_peer_mac = 1U;
    memcpy(ctx->live.monitor_mac, mac, 6U);
    update_dirty_flag(ctx);
    return ctx->dirty;
}

bool nv_store_commit(nv_store_t *ctx) {
    if (!ctx) return false;
    update_dirty_flag(ctx);
    if (!ctx->dirty) return true; // RAM mirror matches flash: zero wear

    pump_nv_rec_t rec;
    memset(&rec, 0, sizeof(rec));
    rec.magic = PUMP_NV_MAGIC;
    rec.seq   = ctx->commit_count + 1UL;
    rec.state = ctx->live;
    rec.crc16 = calc_rec_crc(&rec);

    if (!ee_write_rec(&rec)) return false;
    ctx->committed = ctx->live;
    ctx->commit_count = rec.seq;
    ctx->dirty = false;
    return true;
}
