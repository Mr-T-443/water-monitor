#include "nv_store.h"
#include "espnow_rx.h"
#include <stddef.h>
#include <string.h>

#ifndef UNIT_TEST_HOST
#include <Arduino.h>
#include <flash_hal.h>
#endif

#define PUMP_NV_MAGIC    0x50434E33UL    // "PCN3" (packed dual-sector A/B store w/ 3-slot schedule)

typedef struct __attribute__((packed)) {
    uint32_t        magic;
    uint32_t        seq;
    pump_nv_state_t state;
    uint8_t         reserved[3];
    uint16_t        crc16;
} pump_nv_rec_t;

static_assert(sizeof(pump_nv_rec_t) == 36U && (sizeof(pump_nv_rec_t) % 4U) == 0U,
              "pump_nv_rec_t must be 36 bytes (4-byte aligned)");

static uint16_t calc_rec_crc(const pump_nv_rec_t *rec) {
    return espnow_crc16(reinterpret_cast<const uint8_t *>(rec),
                        offsetof(pump_nv_rec_t, crc16));
}

#ifdef UNIT_TEST_HOST
static pump_nv_rec_t g_sim_slots[2];
static uint32_t      g_sim_writes = 0UL;
static uint8_t       g_sim_last_slot = 0U;

void nv_store_test_reset(void) {
    memset(g_sim_slots, 0xFF, sizeof(g_sim_slots));
    g_sim_writes = 0UL;
    g_sim_last_slot = 0U;
}

void nv_store_test_corrupt_slot(uint8_t slot) {
    g_sim_slots[slot & 1U].magic = 0xBAD0BAD0UL;
    g_sim_slots[slot & 1U].crc16 = 0U;
}

void nv_store_test_corrupt(void) {
    nv_store_test_corrupt_slot(g_sim_last_slot);
}

uint32_t nv_store_test_flash_writes(void) {
    return g_sim_writes;
}

static bool ee_read_slot(uint8_t slot, pump_nv_rec_t *out) {
    *out = g_sim_slots[slot & 1U];
    return true;
}

static bool ee_write_slot(uint8_t slot, const pump_nv_rec_t *in) {
    g_sim_slots[slot & 1U] = *in;
    g_sim_last_slot = (slot & 1U);
    g_sim_writes++;
    return true;
}
#else
static uint32_t nv_slot_sector(uint8_t slot) {
    uint32_t sec_b = (EEPROM_start - 0x40200000UL) / SPI_FLASH_SEC_SIZE;
    if (FS_end <= FS_start) return sec_b;
    uint32_t sec_a = ((FS_end - 0x40200000UL) / SPI_FLASH_SEC_SIZE) - 1UL;
    return ((slot & 1U) || sec_a == sec_b) ? sec_b : sec_a;
}

static bool ee_read_slot(uint8_t slot, pump_nv_rec_t *out) {
    uint32_t aligned[sizeof(pump_nv_rec_t) / 4U];
    uint32_t addr = nv_slot_sector(slot) * SPI_FLASH_SEC_SIZE;
    if (!ESP.flashRead(addr, aligned, sizeof(aligned))) return false;
    memcpy(out, aligned, sizeof(*out));
    return true;
}

static bool ee_write_slot(uint8_t slot, const pump_nv_rec_t *in) {
    uint32_t sec = nv_slot_sector(slot);
    uint32_t aligned[sizeof(pump_nv_rec_t) / 4U];
    memcpy(aligned, in, sizeof(*in));
    ESP.wdtFeed();
    if (!ESP.flashEraseSector(sec)) return false;
    return ESP.flashWrite(sec * SPI_FLASH_SEC_SIZE, aligned, sizeof(aligned));
}
#endif

static bool slot_mask_valid(uint8_t mask) {
    return mask != 0U && (mask & static_cast<uint8_t>(~SCHEDULE_ALL_MASK)) == 0U;
}

static bool sched_nv_sane(const pump_nv_state_t *st) {
    const uint8_t inv_mask = static_cast<uint8_t>(~SCHEDULE_ALL_MASK);
    if ((st->done_slot_mask & inv_mask) != 0U || (st->run_slot_mask & inv_mask) != 0U) {
        return false;
    }
    if (st->done_slot_mask != 0U && st->last_done_day_id == 0UL) return false;
    return (st->run_in_progress == 0U) || (st->run_slot_mask != 0U && st->run_day_id != 0UL);
}

static bool state_is_sane(const pump_nv_state_t *st) {
    if (st->run_in_progress > 1U || st->fault_code > 2U || st->has_peer_mac > 1U) {
        return false;
    }
    if (!sched_nv_sane(st)) return false;
    return !st->has_peer_mac || espnow_mac_is_valid_unicast(st->monitor_mac);
}

static bool rec_is_valid(uint8_t slot, pump_nv_rec_t *out) {
    if (!ee_read_slot(slot, out)) return false;
    return out->magic == PUMP_NV_MAGIC && out->crc16 == calc_rec_crc(out) &&
           state_is_sane(&out->state);
}

static void update_dirty_flag(nv_store_t *ctx) {
    ctx->dirty = (memcmp(&ctx->live, &ctx->committed, sizeof(ctx->live)) != 0);
}

void nv_store_init(nv_store_t *ctx) {
    if (!ctx) return;
    memset(ctx, 0, sizeof(*ctx));

    pump_nv_rec_t rec_a{}, rec_b{};
    bool ok_a = rec_is_valid(0U, &rec_a);
    bool ok_b = rec_is_valid(1U, &rec_b);
    if (!ok_a && !ok_b) return;

    bool pick_b = ok_b && (!ok_a || (int32_t)(rec_b.seq - rec_a.seq) > 0);
    const pump_nv_rec_t &best = pick_b ? rec_b : rec_a;
    ctx->active_slot = pick_b ? 1U : 0U;
    ctx->live = best.state;
    ctx->committed = best.state;
    ctx->commit_count = best.seq;
    ctx->has_committed = true;
    ctx->loaded_from_flash = true;
}

bool nv_store_mark_sched_start(nv_store_t *ctx, uint32_t day_id, uint8_t slot_mask) {
    if (!ctx || day_id == 0UL || !slot_mask_valid(slot_mask)) return false;
    ctx->live.run_in_progress = 1U;
    ctx->live.run_day_id = day_id;
    ctx->live.run_slot_mask = slot_mask;
    update_dirty_flag(ctx);
    return ctx->dirty;
}

bool nv_store_mark_sched_done(nv_store_t *ctx, uint32_t day_id, uint8_t slot_mask) {
    if (!ctx || day_id == 0UL || !slot_mask_valid(slot_mask)) return false;
    if (day_id > ctx->live.last_done_day_id) {
        ctx->live.last_done_day_id = day_id;
        ctx->live.done_slot_mask = slot_mask;
    } else if (day_id == ctx->live.last_done_day_id) {
        ctx->live.done_slot_mask = static_cast<uint8_t>(ctx->live.done_slot_mask | slot_mask);
    }
    ctx->live.run_in_progress = 0U;
    ctx->live.run_day_id = 0UL;
    ctx->live.run_slot_mask = 0U;
    update_dirty_flag(ctx);
    return ctx->dirty;
}

bool nv_store_clear_run_in_progress(nv_store_t *ctx) {
    if (!ctx) return false;
    ctx->live.run_in_progress = 0U;
    ctx->live.run_day_id = 0UL;
    ctx->live.run_slot_mask = 0U;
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
    if (!ctx || !mac || !espnow_mac_is_valid_unicast(mac)) return false;
    ctx->live.has_peer_mac = 1U;
    memcpy(ctx->live.monitor_mac, mac, 6U);
    update_dirty_flag(ctx);
    return ctx->dirty;
}

bool nv_store_commit(nv_store_t *ctx) {
    if (!ctx) return false;
    update_dirty_flag(ctx);
    if (!ctx->dirty) return true; // RAM mirror matches flash: zero wear

    uint8_t next_slot = ctx->has_committed ? static_cast<uint8_t>(ctx->active_slot ^ 1U) : 0U;
    pump_nv_rec_t rec;
    memset(&rec, 0, sizeof(rec));
    rec.magic = PUMP_NV_MAGIC;
    rec.seq   = ctx->commit_count + 1UL;
    rec.state = ctx->live;
    rec.crc16 = calc_rec_crc(&rec);

    if (!ee_write_slot(next_slot, &rec)) return false;
    ctx->committed = ctx->live;
    ctx->active_slot = next_slot;
    ctx->has_committed = true;
    ctx->commit_count = rec.seq;
    ctx->dirty = false;
    return true;
}
