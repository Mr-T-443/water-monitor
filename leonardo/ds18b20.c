#include "ds18b20.h"
#include <stddef.h>
#include <string.h>

#define DS_NV_MAGIC         0x57524F4DUL  // "WROM"

typedef struct {
    uint32_t magic;
    uint8_t  rom[8];
    uint8_t  seq;
    uint8_t  crc8;
} ds_water_nv_t;

#define OW_CMD_SEARCH_ROM   0xF0U
#define OW_CMD_MATCH_ROM    0x55U
#define OW_CMD_SKIP_ROM     0xCCU
#define OW_CMD_CONVERT_T    0x44U
#define OW_CMD_WRITE_SCR    0x4EU
#define OW_CMD_READ_SCR     0xBEU

#define DS_MAX_SCAN_ROMS    (DS18B20_MAX_DEVS + 2U)

enum {
    DS_IDLE, DS_CFG_RESET, DS_CFG_SEND, DS_CONVERT_WAIT,
    DS_READ_START, DS_READ_TX, DS_READ_RX,
    DS_SCAN_RESET, DS_SCAN_CMD, DS_SCAN_BIT,
    DS_CONV_ROM, DS_CONV_CMD
};

#ifdef __AVR__
#include <avr/eeprom.h>
#include <avr/io.h>
#include <util/atomic.h>
#include <util/delay.h>

#ifndef EEMEM
#define EEMEM __attribute__((section(".eeprom")))
#endif

static ds_water_nv_t EEMEM ds_ee_store[3]; // [0] avoids AVR EEPROM addr 0x0000 errata; [1..2] A/B

static void ds_ee_read_slot(uint8_t slot, ds_water_nv_t *out) {
    eeprom_read_block(out, &ds_ee_store[1U + (slot & 1U)], sizeof(*out));
}

static void ds_ee_write_slot(uint8_t slot, const ds_water_nv_t *in) {
    eeprom_update_block(in, &ds_ee_store[1U + (slot & 1U)], sizeof(*in));
    eeprom_busy_wait();
}

/* ============================================================================
 * 1. 1-WIRE BIT-LEVEL HAL & BUS RECOVERY (AVR ATmega32U4)
 * ========================================================================== */
static inline void ow_drive_low(void) {
    OW_PORT &= (uint8_t)~(1 << OW_BIT);
    OW_DDR  |= (1 << OW_BIT);
}

static inline void ow_release(void) {
    OW_DDR  &= (uint8_t)~(1 << OW_BIT);
    OW_PORT |= (1 << OW_BIT);
}

static inline bool ow_is_idle_high(void) {
    ow_release();
    return (OW_PINR & (1 << OW_BIT)) != 0U;
}

static bool ow_reset_pulse(uint16_t low_us) {
    ow_release();
    _delay_us(10);
    if (!(OW_PINR & (1 << OW_BIT))) {
        _delay_us(500);
        if (!(OW_PINR & (1 << OW_BIT))) return false;
    }

    ow_drive_low();
    while (low_us >= 100U) {
        _delay_us(100);
        low_us -= 100U;
    }

    ow_release();
    _delay_us(15);
    bool present = false;
    uint8_t wait_us = 15U;
    for (uint8_t k = 0U; k < 10U; k++) {
        _delay_us(12);
        wait_us += 12U;
        if (!(OW_PINR & (1 << OW_BIT))) {
            present = true;
            break;
        }
    }
    if (!present) return false;
    while (wait_us < 75U) {
        _delay_us(12);
        wait_us += 12U;
    }
    _delay_us(410);
    return (OW_PINR & (1 << OW_BIT)) != 0U;
}

static bool ow_reset(void) {
    return ow_reset_pulse(500U);
}

static bool ow_bus_recover(void) {
    ow_release();
    _delay_us(100);
    return ow_reset_pulse(600U);
}

static void ow_write_bit(uint8_t bit) {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        ow_drive_low();
        if (bit) {
            _delay_us(5);
            ow_release();
        }
    }
    if (bit) {
        _delay_us(60);
    } else {
        _delay_us(62);
        ow_release();
        _delay_us(5);
    }
}

static uint8_t ow_read_bit(void) {
    uint8_t bit = 0;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        ow_drive_low();
        _delay_us(2);
        ow_release();
        _delay_us(9);
        bit = (OW_PINR & (1 << OW_BIT)) ? 1U : 0U;
    }
    _delay_us(55);
    return bit;
}

static void ow_write_byte(uint8_t v) {
    for (uint8_t i = 0; i < 8U; i++) {
        ow_write_bit(v & 1U);
        v >>= 1;
    }
}

static uint8_t ow_read_byte(void) {
    uint8_t v = 0;
    for (uint8_t i = 0; i < 8U; i++) {
        v >>= 1;
        if (ow_read_bit()) v |= 0x80U;
    }
    return v;
}
#else
/* ============================================================================
 * 1B. HOST 1-WIRE VIRTUAL BUS SIMULATOR (Unit & Adversarial Test Seam)
 * ========================================================================== */
#define SIM_MAX_DEVS 8U

enum {
    SIM_IDLE = 0, SIM_CMD, SIM_SEARCH, SIM_MATCH, SIM_ADDRESSED, SIM_WR_SCR, SIM_RD_SCR
};

typedef struct {
    uint8_t rom[8];
    int16_t raw_temp;
    uint8_t cfg;
    bool    bad_crc;
    bool    zero_scr;
    bool    immutable_cfg;
} sim_dev_t;

static struct {
    sim_dev_t devs[SIM_MAX_DEVS];
    uint8_t   cnt;
    bool      short_low;
    uint8_t   state;
    uint8_t   active_mask;
    uint8_t   bit_pos;
    uint8_t   search_phase;
    uint8_t   rx[8];
    uint8_t   rx_cnt;
    uint8_t   scr[9];
    uint8_t   scr_idx;
} sim;

void ds18b20_test_bus_clear(bool short_low) {
    memset(&sim, 0, sizeof(sim));
    sim.short_low = short_low;
}

void ds18b20_test_bus_set_short(bool short_low) {
    sim.short_low = short_low;
}

bool ds18b20_test_bus_add(const uint8_t rom[8], int16_t raw_temp, uint8_t cfg, bool bad_crc) {
    if (sim.cnt >= SIM_MAX_DEVS) return false;
    sim_dev_t *d = &sim.devs[sim.cnt++];
    memcpy(d->rom, rom, 8U);
    d->raw_temp = raw_temp;
    d->cfg = cfg;
    d->bad_crc = bad_crc;
    d->zero_scr = false;
    d->immutable_cfg = false;
    return true;
}

void ds18b20_test_set_flags(const uint8_t rom[8], bool zero_scr, bool immutable_cfg) {
    for (uint8_t i = 0U; i < sim.cnt; i++) {
        if (memcmp(sim.devs[i].rom, rom, 8U) == 0) {
            sim.devs[i].zero_scr = zero_scr;
            sim.devs[i].immutable_cfg = immutable_cfg;
        }
    }
}

static inline void ow_release(void) {}

static bool ow_is_idle_high(void) {
    return !sim.short_low;
}

static uint8_t sim_full_mask(void) {
    return (sim.cnt >= 8U) ? 0xFFU : (uint8_t)((1U << sim.cnt) - 1U);
}

static bool ow_reset(void) {
    sim.rx_cnt = 0U;
    sim.scr_idx = 0U;
    sim.active_mask = 0U;
    if (sim.short_low || sim.cnt == 0U) {
        sim.state = SIM_IDLE;
        return false;
    }
    sim.state = SIM_CMD;
    return true;
}

static bool ow_bus_recover(void) {
    return ow_reset();
}

static void sim_build_scratchpad(uint8_t idx) {
    const sim_dev_t *d = &sim.devs[idx];
    if (d->zero_scr) {
        memset(sim.scr, 0, sizeof(sim.scr));
        sim.scr_idx = 0U;
        return;
    }
    uint16_t raw = (uint16_t)d->raw_temp;
    sim.scr[0] = (uint8_t)(raw & 0xFFU);
    sim.scr[1] = (uint8_t)(raw >> 8);
    sim.scr[2] = 0x7FU;
    sim.scr[3] = 0x80U;
    sim.scr[4] = d->cfg;
    sim.scr[5] = 0xFFU;
    sim.scr[6] = 0x0CU;
    sim.scr[7] = 0x10U;
    sim.scr[8] = crc8_maxim(sim.scr, 8U) ^ (d->bad_crc ? 0x5AU : 0U);
    sim.scr_idx = 0U;
}

static uint8_t ow_read_bit(void) {
    if (sim.state != SIM_SEARCH || sim.bit_pos >= 64U) return 1U;
    uint8_t byte_i = (uint8_t)(sim.bit_pos >> 3);
    uint8_t mask = (uint8_t)(1U << (sim.bit_pos & 7U));
    uint8_t acc = 1U;
    for (uint8_t i = 0U; i < sim.cnt; i++) {
        if (!(sim.active_mask & (1U << i))) continue;
        uint8_t b = (sim.devs[i].rom[byte_i] & mask) ? 1U : 0U;
        if (sim.search_phase == 1U) b ^= 1U;
        acc &= b;
    }
    sim.search_phase ^= 1U;
    return acc;
}

static void ow_write_bit(uint8_t bit) {
    if (sim.state != SIM_SEARCH || sim.bit_pos >= 64U) return;
    uint8_t byte_i = (uint8_t)(sim.bit_pos >> 3);
    uint8_t mask = (uint8_t)(1U << (sim.bit_pos & 7U));
    for (uint8_t i = 0U; i < sim.cnt; i++) {
        if (!(sim.active_mask & (1U << i))) continue;
        uint8_t dev_bit = (sim.devs[i].rom[byte_i] & mask) ? 1U : 0U;
        if (dev_bit != (bit & 1U)) sim.active_mask &= (uint8_t)~(1U << i);
    }
    sim.bit_pos++;
    sim.search_phase = 0U;
}

static uint8_t sim_first_active_dev(void) {
    for (uint8_t i = 0U; i < sim.cnt; i++) {
        if (sim.active_mask & (1U << i)) return i;
    }
    return SIM_MAX_DEVS;
}

static void sim_match_rom(void) {
    sim.active_mask = 0U;
    for (uint8_t i = 0U; i < sim.cnt; i++) {
        if (memcmp(sim.devs[i].rom, sim.rx, 8U) == 0) sim.active_mask |= (uint8_t)(1U << i);
    }
    sim.state = sim.active_mask ? SIM_ADDRESSED : SIM_IDLE;
}

static void sim_handle_addressed(uint8_t v) {
    if (v == OW_CMD_CONVERT_T) { sim.state = SIM_IDLE; return; }
    if (v == OW_CMD_WRITE_SCR) { sim.rx_cnt = 0U; sim.state = SIM_WR_SCR; return; }
    if (v == OW_CMD_READ_SCR) {
        uint8_t dev = sim_first_active_dev();
        if (dev < SIM_MAX_DEVS) {
            sim_build_scratchpad(dev);
            sim.state = SIM_RD_SCR;
            return;
        }
    }
    sim.state = SIM_IDLE;
}

static void sim_handle_cmd(uint8_t v) {
    if (v == OW_CMD_SEARCH_ROM) {
        sim.active_mask = sim_full_mask();
        sim.bit_pos = 0U;
        sim.search_phase = 0U;
        sim.state = SIM_SEARCH;
        return;
    }
    if (v == OW_CMD_MATCH_ROM) {
        sim.rx_cnt = 0U;
        sim.state = SIM_MATCH;
        return;
    }
    if (v == OW_CMD_SKIP_ROM) {
        sim.active_mask = sim_full_mask();
        sim.state = SIM_ADDRESSED;
    }
}

static void ow_write_byte(uint8_t v) {
    if (sim.state == SIM_CMD) { sim_handle_cmd(v); return; }
    if (sim.state == SIM_MATCH) {
        sim.rx[sim.rx_cnt++] = v;
        if (sim.rx_cnt >= 8U) sim_match_rom();
        return;
    }
    if (sim.state == SIM_ADDRESSED) { sim_handle_addressed(v); return; }
    if (sim.state == SIM_WR_SCR && ++sim.rx_cnt >= 3U) {
        uint8_t dev = sim_first_active_dev();
        if (dev < SIM_MAX_DEVS && !sim.devs[dev].immutable_cfg) sim.devs[dev].cfg = v;
        sim.state = SIM_IDLE;
    }
}

static uint8_t ow_read_byte(void) {
    if (sim.state == SIM_RD_SCR && sim.scr_idx < 9U) return sim.scr[sim.scr_idx++];
    return 0xFFU;
}

static ds_water_nv_t sim_ds_ee[2];
static void ds_ee_read_slot(uint8_t slot, ds_water_nv_t *out) { *out = sim_ds_ee[slot & 1U]; }
static void ds_ee_write_slot(uint8_t slot, const ds_water_nv_t *in) { sim_ds_ee[slot & 1U] = *in; }
void ds18b20_test_reset_eeprom(void) { memset(sim_ds_ee, 0xFF, sizeof(sim_ds_ee)); }
void ds18b20_test_corrupt_eeprom(void) {
    sim_ds_ee[0].crc8 ^= 0x5AU;
    sim_ds_ee[1].crc8 ^= 0x5AU;
}
#endif

/* ============================================================================
 * 2. HYBRID HARDCODED + AUTO-SCALING SLOT MANAGEMENT
 * ========================================================================== */
static bool rom_is_valid_ds18b20(const uint8_t *rom) {
    return rom[0] == DS18B20_FAMILY && crc8_maxim(rom, 7U) == rom[7];
}

static void ds_reset_dev_slot(ds18b20_dev_t *d) {
    memset(d, 0, sizeof(*d));
    win16_meta_init(&d->win_meta, d->win_buf, DS18B20_WIN_CAP, DS18B20_MIN_VALID);
}

static uint8_t ds_nv_calc_crc(const ds_water_nv_t *nv) {
    return crc8_maxim((const uint8_t *)nv, (uint8_t)offsetof(ds_water_nv_t, crc8));
}

static bool ds_nv_slot_valid(const ds_water_nv_t *nv) {
    return nv->magic == DS_NV_MAGIC &&
           nv->crc8 == ds_nv_calc_crc(nv) &&
           rom_is_valid_ds18b20(nv->rom);
}

static bool ds_nv_pick_active(ds_water_nv_t *out, uint8_t *slot_out) {
    ds_water_nv_t a, b;
    ds_ee_read_slot(0U, &a);
    ds_ee_read_slot(1U, &b);
    bool va = ds_nv_slot_valid(&a);
    bool vb = ds_nv_slot_valid(&b);
    if (!va && !vb) return false;
    bool pick_b = vb && (!va || (int8_t)(b.seq - a.seq) > 0);
    *out = pick_b ? b : a;
    if (slot_out) *slot_out = pick_b ? 1U : 0U;
    return true;
}

#ifndef __AVR__
void ds18b20_test_corrupt_latest_eeprom(void) {
    ds_water_nv_t nv;
    uint8_t slot = 0U;
    if (ds_nv_pick_active(&nv, &slot)) {
        sim_ds_ee[slot & 1U].crc8 ^= 0x5AU;
    }
}
#endif

static bool ds_nv_load_water_rom(uint8_t rom_out[8]) {
    ds_water_nv_t nv;
    if (!ds_nv_pick_active(&nv, NULL)) return false;
    memcpy(rom_out, nv.rom, 8U);
    return true;
}

static void ds_nv_save_water_rom(const uint8_t rom[8]) {
    ds_water_nv_t cur;
    uint8_t cur_slot = 1U;
    uint8_t next_seq = 1U;
    if (ds_nv_pick_active(&cur, &cur_slot)) {
        if (memcmp(cur.rom, rom, 8U) == 0) return;
        next_seq = (uint8_t)(cur.seq + 1U);
    }
    ds_water_nv_t nv;
    memset(&nv, 0, sizeof(nv));
    nv.magic = DS_NV_MAGIC;
    memcpy(nv.rom, rom, 8U);
    nv.seq = next_seq;
    nv.crc8 = ds_nv_calc_crc(&nv);
    ds_ee_write_slot((uint8_t)(cur_slot ^ 1U), &nv);
}

AVR_NOINLINE void ds18b20_init(ds18b20_bus_t *b, uint32_t now) {
    ow_release();
    memset(b, 0, sizeof(*b));
    b->state = DS_IDLE;
    b->t_samp = now - DS18B20_SAMPLE_MS;
    b->stat_epoch_ms = now;
    b->scan.scan_due = 1U;

    for (uint8_t i = 0; i < DS18B20_MAX_DEVS; i++) {
        ds18b20_dev_t *d = &b->dev[i];
        ds_reset_dev_slot(d);
        if (i < DS18B20_STATIC_DEVS) {
            if (!ds_nv_load_water_rom(d->rom)) {
                config_get_ds18b20_rom(i, d->rom);
            }
            if (rom_is_valid_ds18b20(d->rom)) {
                d->enabled = 1U;
                d->present = 1U;
            }
        }
    }
}

static void ds_evict_matching_dynamic(ds18b20_bus_t *b, const uint8_t rom[8]) {
    for (uint8_t i = DS18B20_STATIC_DEVS; i < DS18B20_MAX_DEVS; i++) {
        if (b->dev[i].enabled && memcmp(b->dev[i].rom, rom, 8U) == 0) {
            ds_reset_dev_slot(&b->dev[i]);
        }
    }
}

bool ds18b20_set_water_rom(ds18b20_bus_t *b, const uint8_t rom[8], uint32_t now) {
    if (!b || !rom || !rom_is_valid_ds18b20(rom)) return false;
    ds_nv_save_water_rom(rom);

    ds18b20_dev_t *w = &b->dev[DS_SLOT_WATER];
    if (w->enabled && memcmp(w->rom, rom, 8U) == 0) return true;

    ds_evict_matching_dynamic(b, rom);
    ds_reset_dev_slot(w);
    memcpy(w->rom, rom, 8U);
    w->enabled = 1U;
    w->present = 1U;
    ow_release();
    b->state = DS_IDLE;
    b->scan.scan_due = 1U;
    b->t_samp = now - DS18B20_SAMPLE_MS;
    return true;
}

void ds18b20_reset_water_rom(ds18b20_bus_t *b, uint32_t now) {
    uint8_t def_rom[8];
    config_get_ds18b20_rom(DS_SLOT_WATER, def_rom);
    (void)ds18b20_set_water_rom(b, def_rom, now);
}

static void ds_dev_fail(ds18b20_dev_t *d) {
    d->fault = 1U;
    d->configured = 0U;
    if (++d->err_streak >= DS18B20_MAX_ERR) {
        d->err_streak = 0;
        d->present = 0U;
        win16_meta_reset(&d->win_meta, true);
    }
}

static bool ds_raw_temp_valid(const ds18b20_dev_t *d, int16_t raw) {
    if (raw < DS_RAW_MIN || raw > DS_RAW_MAX) return false;
    if (!d->win_meta.has_prev && raw == DS18B20_POR_RAW) return false;
    return true;
}

static void ds_update_cfg_state(ds18b20_dev_t *d, uint8_t cfg_byte) {
    if ((cfg_byte & DS18B20_CFG_RES_MASK) == DS18B20_CFG_RES_12) {
        d->configured = 1U;
        d->cfg_tries = 0U;
    } else if (d->cfg_tries < DS18B20_CFG_MAX_TRIES) {
        d->cfg_tries++;
        d->configured = 0U;
    } else {
        d->configured = 1U;
    }
}

enum {
    DS_DEC_OK = 0, DS_DEC_RETRY, DS_DEC_SPIKE_SKIP, DS_DEC_SPIKE_FAULT
};

static uint8_t ds_decode_scratchpad(ds18b20_bus_t *b, ds18b20_dev_t *d) {
    if ((b->frame.rx[4] | b->frame.rx[5] | b->frame.rx[6] | b->frame.rx[7]) == 0U) {
        return DS_DEC_RETRY;
    }
    if (crc8_maxim(b->frame.rx, 8U) != b->frame.rx[8]) return DS_DEC_RETRY;

    int16_t raw = (int16_t)(((uint16_t)b->frame.rx[1] << 8) | b->frame.rx[0]);
    if (!ds_raw_temp_valid(d, raw)) return DS_DEC_RETRY;

    uint16_t t_off = ds18b20_raw_to_off(raw);
    if (t_off > DS_T_MAX_OFF) return DS_DEC_RETRY;

    bool spike = false;
    if (!win16_meta_push(&d->win_meta, d->win_buf, t_off, MAX_JUMP_T, &spike)) {
        return spike ? DS_DEC_SPIKE_FAULT : DS_DEC_SPIKE_SKIP;
    }

    d->present = 1U;
    ds_update_cfg_state(d, b->frame.rx[4]);
    d->fault = 0U;
    d->err_streak = 0U;
    d->miss_scans = 0U;
    return DS_DEC_OK;
}

/* ============================================================================
 * 3. NON-BLOCKING HOT-SWAP 1-WIRE SEARCH ROM DISCOVERY
 * ========================================================================== */
static uint8_t ds_pick_search_dir(const ds_scan_t *s, uint8_t id_bit, uint8_t cmp_bit) {
    if (id_bit != cmp_bit) return id_bit;
    if (s->bit_idx < s->last_disc) {
        uint8_t byte_i = (uint8_t)((s->bit_idx - 1U) >> 3);
        uint8_t mask = (uint8_t)(1U << ((s->bit_idx - 1U) & 7U));
        return (s->rom[byte_i] & mask) ? 1U : 0U;
    }
    return (s->bit_idx == s->last_disc) ? 1U : 0U;
}

static int8_t ds_find_rom_slot(const ds18b20_bus_t *b, const uint8_t rom[8]) {
    for (uint8_t i = 0; i < DS18B20_MAX_DEVS; i++) {
        bool active_or_static = (i < DS18B20_STATIC_DEVS) || b->dev[i].enabled;
        if (active_or_static && memcmp(b->dev[i].rom, rom, 8U) == 0) {
            return (int8_t)i;
        }
    }
    return -1;
}

static int8_t ds_find_free_dynamic_slot(const ds18b20_bus_t *b) {
    for (uint8_t i = DS18B20_STATIC_DEVS; i < DS18B20_MAX_DEVS; i++) {
        if (!b->dev[i].enabled) return (int8_t)i;
    }
    return -1;
}

static void ds_commit_discovered_rom(ds18b20_bus_t *b) {
    if (!rom_is_valid_ds18b20(b->scan.rom)) return;

    int8_t slot = ds_find_rom_slot(b, b->scan.rom);
    if (slot >= 0) {
        ds18b20_dev_t *d = &b->dev[slot];
        if (!d->enabled && (uint8_t)slot >= DS18B20_STATIC_DEVS) {
            ds_reset_dev_slot(d);
            memcpy(d->rom, b->scan.rom, 8U);
        }
        d->enabled = 1U;
        d->present = 1U;
        d->miss_scans = 0U;
        b->scan.seen_mask |= (uint8_t)(1U << (uint8_t)slot);
        return;
    }

    int8_t free_slot = ds_find_free_dynamic_slot(b);
    if (free_slot < 0) return;

    ds18b20_dev_t *d = &b->dev[free_slot];
    ds_reset_dev_slot(d);
    memcpy(d->rom, b->scan.rom, 8U);
    d->enabled = 1U;
    d->present = 1U;
    b->scan.seen_mask |= (uint8_t)(1U << (uint8_t)free_slot);
}

static void ds_reconcile_extras(ds18b20_bus_t *b) {
    if (!b->scan.bus_seen) return;

    for (uint8_t i = DS18B20_STATIC_DEVS; i < DS18B20_MAX_DEVS; i++) {
        ds18b20_dev_t *d = &b->dev[i];
        if (!d->enabled) continue;
        if (b->scan.seen_mask & (uint8_t)(1U << i)) {
            d->miss_scans = 0U;
            continue;
        }
        if (++d->miss_scans >= DS18B20_UNPLUG_SCANS) {
            ds_reset_dev_slot(d);
        }
    }
}

static void ds_start_scan(ds18b20_bus_t *b) {
    memset(b->scan.rom, 0, 8U);
    b->scan.last_disc = 0U;
    b->scan.bit_idx = 0U;
    b->scan.last_zero = 0U;
    b->scan.seen_mask = 0U;
    b->scan.rom_steps = 0U;
    b->scan.scan_due = 0U;
    b->scan.last_device = 0U;
    b->scan.bus_seen = 0U;
    b->state = DS_SCAN_RESET;
}

static void ds_finish_scan(ds18b20_bus_t *b) {
    ds_reconcile_extras(b);
    b->state = DS_IDLE;
}

static void ds_step_scan_reset(ds18b20_bus_t *b) {
    if (b->scan.last_device || b->scan.rom_steps >= DS_MAX_SCAN_ROMS) {
        ds_finish_scan(b);
        return;
    }
    if (!ow_reset()) {
        if (!ow_is_idle_high()) {
            (void)ow_bus_recover();
            b->bus_fault = true;
            b->scan.bus_seen = 0U;
        } else {
            b->scan.bus_seen = 1U;
        }
        ds_finish_scan(b);
        return;
    }
    b->bus_fault = false;
    b->scan.bus_seen = 1U;
    b->state = DS_SCAN_CMD;
}

static void ds_step_scan_bit(ds18b20_bus_t *b) {
    uint8_t id_bit = ow_read_bit();
    uint8_t cmp_bit = ow_read_bit();
    if (id_bit && cmp_bit) {
        b->scan.bus_seen = 0U;
        ds_finish_scan(b);
        return;
    }

    uint8_t dir = ds_pick_search_dir(&b->scan, id_bit, cmp_bit);
    if (id_bit == 0U && cmp_bit == 0U && dir == 0U) {
        b->scan.last_zero = b->scan.bit_idx;
    }

    uint8_t byte_i = (uint8_t)((b->scan.bit_idx - 1U) >> 3);
    uint8_t mask = (uint8_t)(1U << ((b->scan.bit_idx - 1U) & 7U));
    if (dir) b->scan.rom[byte_i] |= mask;
    else b->scan.rom[byte_i] &= (uint8_t)~mask;
    ow_write_bit(dir);

    if (b->scan.bit_idx < 64U) {
        b->scan.bit_idx++;
        return;
    }

    b->scan.last_disc = b->scan.last_zero;
    if (b->scan.last_zero == 0U) b->scan.last_device = 1U;
    b->scan.rom_steps++;
    ds_commit_discovered_rom(b);
    b->state = DS_SCAN_RESET;
}

/* ============================================================================
 * 4. NON-BLOCKING ACQUISITION & EMI RECOVERY STATE MACHINE
 * ========================================================================== */
static bool ds_any_enabled(const ds18b20_bus_t *b) {
    for (uint8_t i = 0; i < DS18B20_MAX_DEVS; i++) {
        if (b->dev[i].enabled) return true;
    }
    return false;
}

static bool ds_start_next_config(ds18b20_bus_t *b) {
    for (uint8_t i = 0; i < DS18B20_MAX_DEVS; i++) {
        if (b->dev[i].enabled && b->dev[i].present && !b->dev[i].configured) {
            b->active_idx = i;
            b->state = DS_CFG_RESET;
            return true;
        }
    }
    return false;
}

static bool ds_start_next_read(ds18b20_bus_t *b, uint8_t start_idx) {
    for (uint8_t i = start_idx; i < DS18B20_MAX_DEVS; i++) {
        if (b->dev[i].enabled && b->dev[i].present) {
            b->active_idx = i;
            b->dev[i].retry_used = 0U;
            b->state = DS_READ_START;
            return true;
        }
    }
    return false;
}

static void ds_handle_bus_loss(ds18b20_bus_t *b) {
    b->bus_fault = ow_is_idle_high() ? true : !ow_bus_recover();
    for (uint8_t i = 0; i < DS18B20_MAX_DEVS; i++) {
        if (b->dev[i].enabled) ds_dev_fail(&b->dev[i]);
    }
}

static void ds_step_idle(ds18b20_bus_t *b, uint32_t now) {
    if (ds_start_next_config(b)) return;
    if (b->scan.scan_due) { ds_start_scan(b); return; }
    if ((now - b->t_samp) < DS18B20_SAMPLE_MS) return;

    b->t_samp = now;
    if (++b->scan.cycle_cnt >= DS18B20_SEARCH_EVERY) {
        b->scan.cycle_cnt = 0U;
        b->scan.scan_due = 1U;
    }
    if (!ds_any_enabled(b)) return;

    if (!ow_reset()) {
        ds_handle_bus_loss(b);
        return;
    }

    b->bus_fault = false;
    b->state = DS_CONV_ROM;
}

static void ds_step_cfg_reset(ds18b20_bus_t *b) {
    ds18b20_dev_t *d = &b->dev[b->active_idx];
    if (!ow_reset()) {
        if (!ow_is_idle_high()) (void)ow_bus_recover();
        ds_dev_fail(d);
        b->state = DS_IDLE;
        return;
    }
    b->frame.tx[0] = OW_CMD_MATCH_ROM;
    memcpy(&b->frame.tx[1], d->rom, 8U);
    b->frame.tx[9]  = OW_CMD_WRITE_SCR;
    b->frame.tx[10] = 0x7FU;
    b->frame.tx[11] = 0x80U;
    b->frame.tx[12] = DS18B20_CFG_12BIT;
    b->io_idx = 0;
    b->state = DS_CFG_SEND;
}

static void ds_step_read_start(ds18b20_bus_t *b) {
    ds18b20_dev_t *d = &b->dev[b->active_idx];
    if (!ow_reset()) {
        ds_dev_fail(d);
        if (!ds_start_next_read(b, (uint8_t)(b->active_idx + 1U))) b->state = DS_IDLE;
        return;
    }
    b->frame.tx[0] = OW_CMD_MATCH_ROM;
    memcpy(&b->frame.tx[1], d->rom, 8U);
    b->frame.tx[9] = OW_CMD_READ_SCR;
    b->io_idx = 0;
    b->state = DS_READ_TX;
}

static void ds_step_read_rx(ds18b20_bus_t *b) {
    b->frame.rx[b->io_idx++] = ow_read_byte();
    if (b->io_idx < 9U) return;

    ds18b20_dev_t *d = &b->dev[b->active_idx];
    uint8_t status = ds_decode_scratchpad(b, d);
    if (status == DS_DEC_RETRY) {
        if (!d->retry_used) {
            d->retry_used = 1U;
            b->state = DS_READ_START;
            return;
        }
        ds_dev_fail(d);
    } else if (status == DS_DEC_SPIKE_FAULT) {
        ds_dev_fail(d);
    }

    if (!ds_start_next_read(b, (uint8_t)(b->active_idx + 1U))) {
        b->state = DS_IDLE;
    }
}

static void ds_step_io(ds18b20_bus_t *b, uint32_t now) {
    if (b->state == DS_CONV_ROM) {
        ow_write_byte(OW_CMD_SKIP_ROM);
        b->state = DS_CONV_CMD;
    } else if (b->state == DS_CONV_CMD) {
        ow_write_byte(OW_CMD_CONVERT_T);
        b->t_conv = now;
        b->state = DS_CONVERT_WAIT;
    } else if (b->state == DS_CFG_SEND) {
        ow_write_byte(b->frame.tx[b->io_idx++]);
        if (b->io_idx >= 13U) {
            b->dev[b->active_idx].configured = 1U;
            b->dev[b->active_idx].present = 1U;
            b->state = DS_IDLE;
        }
    } else if (b->state == DS_READ_TX) {
        ow_write_byte(b->frame.tx[b->io_idx++]);
        if (b->io_idx >= 10U) {
            b->io_idx = 0;
            b->state = DS_READ_RX;
        }
    } else if (b->state == DS_READ_RX) {
        ds_step_read_rx(b);
    }
}

void ds18b20_poll(ds18b20_bus_t *b, uint32_t now) {
    if (b->state == DS_IDLE) { ds_step_idle(b, now); return; }
    if (b->state == DS_SCAN_RESET) { ds_step_scan_reset(b); return; }
    if (b->state == DS_SCAN_CMD) {
        ow_write_byte(OW_CMD_SEARCH_ROM);
        b->scan.bit_idx = 1U;
        b->scan.last_zero = 0U;
        b->state = DS_SCAN_BIT;
        return;
    }
    if (b->state == DS_SCAN_BIT) { ds_step_scan_bit(b); return; }
    if (b->state == DS_CFG_RESET) { ds_step_cfg_reset(b); return; }
    if (b->state == DS_READ_START) { ds_step_read_start(b); return; }
    if (b->state == DS_CONVERT_WAIT) {
        if ((now - b->t_conv) >= DS18B20_CONV_MS && !ds_start_next_read(b, 0U)) {
            b->state = DS_IDLE;
        }
        return;
    }
    ds_step_io(b, now);
}

void ds18b20_finish_window(ds18b20_bus_t *b, uint32_t now) {
    bool day_roll = (now - b->stat_epoch_ms) >= DAY_MS;
    if (day_roll) b->stat_epoch_ms = now;
    for (uint8_t i = 0; i < DS18B20_MAX_DEVS; i++) {
        ds18b20_dev_t *d = &b->dev[i];
        if (day_roll) d->stat_cnt = 0;
        if (d->enabled && d->present && win16_meta_finish(&d->win_meta, d->win_buf, &d->live_t)) {
            if (d->stat_cnt == UINT16_MAX) d->stat_cnt = 0U;
            d->live_valid = 1U;
            stat16_push(&d->st_t, d->live_t, d->stat_cnt);
            d->stat_cnt++;
        } else {
            d->live_valid = 0U;
        }
    }
}

int16_t ds18b20_get_water_temp_c100(const ds18b20_bus_t *b, bool *valid_out) {
    const ds18b20_dev_t *w = &b->dev[DS_SLOT_WATER];
    *valid_out = (w->live_valid != 0U);
    if (!w->live_valid) return 0;
    return (int16_t)((int32_t)w->live_t - (int32_t)T_OFFSET_C100);
}
