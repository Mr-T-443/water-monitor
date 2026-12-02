#include "ds_scan.h"
#include <string.h>

#ifdef __AVR__
#include <avr/io.h>
#include <util/atomic.h>
#include <util/delay.h>
#endif

#define OW_PORT             PORTD
#define OW_DDR              DDRD
#define OW_PINR             PIND
#define OW_BIT              PD4         /* Arduino Leonardo D4 (same as production firmware) */

#define OW_CMD_SEARCH_ROM   0xF0U
#define OW_CMD_MATCH_ROM    0x55U
#define OW_CMD_SKIP_ROM     0xCCU
#define OW_CMD_CONVERT_T    0x44U
#define OW_CMD_WRITE_SCR    0x4EU
#define OW_CMD_READ_SCR     0xBEU

#define DS18B20_FAMILY      0x28U
#define DS18B20_CFG_12BIT   0x7FU
#define DS18B20_POR_RAW     0x0550

#define DS_SCAN_MAX_DEVS    8U
#define DS_CONV_WAIT_MS     760UL
#define DS_CYCLE_PAUSE_MS   250UL

typedef struct {
    uint8_t rom[8];
    int16_t temp_c100;
    bool    temp_valid;
    bool    is_por;
} ds_dev_t;

typedef struct {
    uint8_t rom[8];
    uint8_t last_discrepancy;
    bool    last_device;
} ow_search_t;

enum {
    SCAN_IDLE = 0,
    SCAN_CONV_WAIT = 1
};

static ds_dev_t cur_devs[DS_SCAN_MAX_DEVS];
static uint8_t  cur_cnt;
static uint8_t  scan_state;
static uint32_t state_ms;
static bool     prev_usb_open;

#ifdef __AVR__
static inline void ow_drive_low(void) {
    OW_PORT &= (uint8_t)~(1U << OW_BIT);
    OW_DDR  |= (uint8_t)(1U << OW_BIT);
}

static inline void ow_release(void) {
    OW_DDR  &= (uint8_t)~(1U << OW_BIT);
    OW_PORT |= (uint8_t)(1U << OW_BIT);
}

static bool ow_reset(void) {
    ow_release();
    if (!(OW_PINR & (1U << OW_BIT))) {
        _delay_us(500);
        if (!(OW_PINR & (1U << OW_BIT))) return false;
    }
    ow_drive_low();
    _delay_us(500);

    bool present = false;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        ow_release();
        _delay_us(70);
        present = !(OW_PINR & (1U << OW_BIT));
    }
    _delay_us(410);
    return present;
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
        _delay_us(55);
        ow_release();
        _delay_us(10);
    }
}

static uint8_t ow_read_bit(void) {
    uint8_t bit = 0U;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        ow_drive_low();
        _delay_us(4);
        ow_release();
        _delay_us(10);
        bit = (OW_PINR & (1U << OW_BIT)) ? 1U : 0U;
    }
    _delay_us(55);
    return bit;
}
#else
static inline void ow_release(void) {}
static bool ow_reset(void) { return false; }
static void ow_write_bit(uint8_t bit) { (void)bit; }
static uint8_t ow_read_bit(void) { return 0U; }
#endif

static void ow_write_byte(uint8_t v) {
    for (uint8_t i = 0U; i < 8U; i++) {
        ow_write_bit(v & 1U);
        v >>= 1;
    }
}

static uint8_t ow_read_byte(void) {
    uint8_t v = 0U;
    for (uint8_t i = 0U; i < 8U; i++) {
        v >>= 1;
        if (ow_read_bit()) v |= 0x80U;
    }
    return v;
}

static uint8_t ow_crc8(const uint8_t *d, uint8_t len) {
    uint8_t crc = 0x00U;
    for (uint8_t i = 0U; i < len; i++) {
        uint8_t in = d[i];
        for (uint8_t b = 0U; b < 8U; b++) {
            uint8_t mix = (crc ^ in) & 0x01U;
            crc >>= 1;
            if (mix) crc ^= 0x8CU;
            in >>= 1;
        }
    }
    return crc;
}

static uint8_t pick_search_dir(const ow_search_t *s, uint8_t bit_idx,
                               uint8_t id_bit, uint8_t cmp_bit) {
    if (id_bit != cmp_bit) return id_bit;
    if (bit_idx == s->last_discrepancy) return 1U;
    if (bit_idx > s->last_discrepancy) return 0U;
    uint8_t byte_i = (uint8_t)((bit_idx - 1U) >> 3);
    uint8_t mask = (uint8_t)(1U << ((bit_idx - 1U) & 7U));
    return (s->rom[byte_i] & mask) ? 1U : 0U;
}

static bool ow_search_step(ow_search_t *s, uint8_t bit_idx, uint8_t *last_zero) {
    uint8_t id_bit = ow_read_bit();
    uint8_t cmp_bit = ow_read_bit();
    if (id_bit && cmp_bit) return false;

    uint8_t dir = pick_search_dir(s, bit_idx, id_bit, cmp_bit);
    if (id_bit == 0U && cmp_bit == 0U && dir == 0U) *last_zero = bit_idx;

    uint8_t byte_i = (uint8_t)((bit_idx - 1U) >> 3);
    uint8_t mask = (uint8_t)(1U << ((bit_idx - 1U) & 7U));
    if (dir) s->rom[byte_i] |= mask;
    else s->rom[byte_i] &= (uint8_t)~mask;
    ow_write_bit(dir);
    return true;
}

static bool ow_search_next(ow_search_t *s) {
    if (s->last_device || !ow_reset()) return false;
    ow_write_byte(OW_CMD_SEARCH_ROM);

    uint8_t last_zero = 0U;
    for (uint8_t bit_idx = 1U; bit_idx <= 64U; bit_idx++) {
        if (!ow_search_step(s, bit_idx, &last_zero)) return false;
    }

    s->last_discrepancy = last_zero;
    if (last_zero == 0U) s->last_device = true;
    return ow_crc8(s->rom, 7U) == s->rom[7];
}

static void ds_select_rom(const uint8_t rom[8]) {
    ow_write_byte(OW_CMD_MATCH_ROM);
    for (uint8_t i = 0U; i < 8U; i++) ow_write_byte(rom[i]);
}

static bool ds_read_temp(const uint8_t rom[8], int16_t *c100_out, bool *por_out) {
    if (!ow_reset()) return false;
    ds_select_rom(rom);
    ow_write_byte(OW_CMD_READ_SCR);

    uint8_t scr[9];
    for (uint8_t i = 0U; i < 9U; i++) scr[i] = ow_read_byte();
    if (ow_crc8(scr, 8U) != scr[8]) return false;

    if (scr[4] != DS18B20_CFG_12BIT && ow_reset()) {
        ds_select_rom(rom);
        ow_write_byte(OW_CMD_WRITE_SCR);
        ow_write_byte(0x7FU);
        ow_write_byte(0x80U);
        ow_write_byte(DS18B20_CFG_12BIT);
    }

    int16_t raw = (int16_t)(((uint16_t)scr[1] << 8) | scr[0]);
    *por_out = (raw == DS18B20_POR_RAW);
    int32_t scaled = ((int32_t)raw * 25L + ((raw >= 0) ? 2L : -2L)) / 4L;
    *c100_out = (int16_t)scaled;
    return true;
}

static void fmt_hex_byte(char *dst, uint8_t b) {
    static const char hex[] = "0123456789ABCDEF";
    dst[0] = hex[b >> 4];
    dst[1] = hex[b & 0x0FU];
}

static void usb_print_c_rom(const uint8_t rom[8]) {
    char buf[52];
    char *p = buf;
    *p++ = '{'; *p++ = ' ';
    for (uint8_t i = 0U; i < 8U; i++) {
        *p++ = '0'; *p++ = 'x';
        fmt_hex_byte(p, rom[i]);
        p += 2;
        if (i < 7U) { *p++ = ','; *p++ = ' '; }
    }
    *p++ = ' '; *p++ = '}'; *p = '\0';
    usb_cdc_puts(buf);
}

static void usb_print_temp(int16_t c100, bool valid, bool is_por) {
    if (!valid) {
        usb_cdc_puts("--.-- C");
        return;
    }
    char buf[16];
    char *p = buf;
    uint16_t mag = (c100 < 0) ? (*p++ = '-', (uint16_t)(-c100)) : (uint16_t)c100;
    uint16_t whole = mag / 100U;
    uint8_t frac = (uint8_t)(mag % 100U);
    if (whole >= 100U) *p++ = (char)('0' + (whole / 100U) % 10U);
    if (whole >= 10U)  *p++ = (char)('0' + (whole / 10U) % 10U);
    *p++ = (char)('0' + (whole % 10U));
    *p++ = '.';
    *p++ = (char)('0' + (frac / 10U));
    *p++ = (char)('0' + (frac % 10U));
    *p++ = ' '; *p++ = 'C'; *p = '\0';
    usb_cdc_puts(buf);
    if (is_por) usb_cdc_puts(" (POR)");
}

static void usb_print_u8(uint8_t v) {
    char buf[4];
    uint8_t idx = 0U;
    if (v >= 10U) buf[idx++] = (char)('0' + (v / 10U));
    buf[idx++] = (char)('0' + (v % 10U));
    buf[idx] = '\0';
    usb_cdc_puts(buf);
}

static int8_t find_rom(const ds_dev_t *list, uint8_t cnt, const uint8_t rom[8]) {
    for (uint8_t i = 0U; i < cnt; i++) {
        if (memcmp(list[i].rom, rom, 8U) == 0) return (int8_t)i;
    }
    return -1;
}

static void print_bus_table(const ds_dev_t *list, uint8_t cnt) {
    usb_cdc_puts("\r\n=== DS18B20 1-Wire Bus (D4/PD4): ");
    usb_print_u8(cnt);
    usb_cdc_puts(" sensor(s) ===\r\n");
    if (cnt == 0U) {
        usb_cdc_puts("  (none detected - plug in a DS18B20 probe)\r\n");
        return;
    }
    for (uint8_t i = 0U; i < cnt; i++) {
        usb_cdc_puts("  [");
        usb_print_u8((uint8_t)(i + 1U));
        usb_cdc_puts("] ");
        usb_print_c_rom(list[i].rom);
        usb_cdc_puts("  Temp: ");
        usb_print_temp(list[i].temp_c100, list[i].temp_valid, list[i].is_por);
        usb_cdc_puts("\r\n");
    }
}

static bool report_hotswap_diff(const ds_dev_t *next, uint8_t next_cnt) {
    bool changed = false;
    for (uint8_t i = 0U; i < next_cnt; i++) {
        if (find_rom(cur_devs, cur_cnt, next[i].rom) < 0) {
            changed = true;
            usb_cdc_puts("\r\n[+ PLUGGED IN] ");
            usb_print_c_rom(next[i].rom);
            usb_cdc_puts(" | Temp: ");
            usb_print_temp(next[i].temp_c100, next[i].temp_valid, next[i].is_por);
            usb_cdc_puts("\r\n");
        }
    }
    for (uint8_t i = 0U; i < cur_cnt; i++) {
        if (find_rom(next, next_cnt, cur_devs[i].rom) < 0) {
            changed = true;
            usb_cdc_puts("\r\n[- UNPLUGGED]  ");
            usb_print_c_rom(cur_devs[i].rom);
            usb_cdc_puts("\r\n");
        }
    }
    return changed;
}

static void scan_bus_and_report(bool force_table) {
    ds_dev_t next[DS_SCAN_MAX_DEVS];
    uint8_t next_cnt = 0U;
    ow_search_t srch;
    memset(&srch, 0, sizeof(srch));

    while (next_cnt < DS_SCAN_MAX_DEVS && ow_search_next(&srch)) {
        if (srch.rom[0] != DS18B20_FAMILY) continue;
        memcpy(next[next_cnt].rom, srch.rom, 8U);
        next[next_cnt].temp_valid = ds_read_temp(
            next[next_cnt].rom, &next[next_cnt].temp_c100, &next[next_cnt].is_por);
        next_cnt++;
    }

    bool changed = report_hotswap_diff(next, next_cnt);
    if (changed || force_table || next_cnt > 0U) {
        print_bus_table(next, next_cnt);
    }
    memcpy(cur_devs, next, (size_t)next_cnt * sizeof(ds_dev_t));
    cur_cnt = next_cnt;
}

void ds_scan_init(void) {
    usb_cdc_init();
    ow_release();
    memset(cur_devs, 0, sizeof(cur_devs));
    cur_cnt = 0U;
    scan_state = SCAN_IDLE;
    state_ms = sys_millis() - DS_CYCLE_PAUSE_MS;
    prev_usb_open = false;
}

static bool poll_usb_trigger(void) {
    bool usb_open = usb_cdc_is_open();
    if (usb_open && !prev_usb_open) {
        usb_cdc_puts("\r\n[Leonardo avr-gcc DS18B20 Hot-Swap ROM Scanner on D4/PD4]\r\n");
        print_bus_table(cur_devs, cur_cnt);
    }
    prev_usb_open = usb_open;

    int ch = usb_cdc_getc();
    return ch == '\r' || ch == '\n' || ch == 's' || ch == 'S';
}

void ds_scan_poll(void) {
    sys_wdt_kick();
    uint32_t now = sys_millis();
    bool manual_scan = poll_usb_trigger();

    if (scan_state == SCAN_IDLE) {
        if (!manual_scan && (now - state_ms) < DS_CYCLE_PAUSE_MS) return;
        if (ow_reset()) {
            ow_write_byte(OW_CMD_SKIP_ROM);
            ow_write_byte(OW_CMD_CONVERT_T);
            state_ms = now;
            scan_state = SCAN_CONV_WAIT;
            return;
        }
        scan_bus_and_report(manual_scan);
        state_ms = now;
        return;
    }

    if ((now - state_ms) >= DS_CONV_WAIT_MS) {
        scan_bus_and_report(manual_scan);
        state_ms = now;
        scan_state = SCAN_IDLE;
    }
}
