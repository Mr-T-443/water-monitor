#include "uart.h"
#include <string.h>

#ifdef __AVR__
#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/pgmspace.h>
#include <util/atomic.h>

extern uint8_t __heap_start;
#else
#define PROGMEM
#define pgm_read_byte(addr) (*(const uint8_t *)(addr))
#define pgm_read_word(addr) (*(const uint16_t *)(addr))
#define ATOMIC_BLOCK(mode)
#endif

static volatile uint8_t  tx_buf[TX_BUF_SIZE];
static volatile uint16_t tx_head;
static volatile uint16_t tx_tail;
static uint8_t           tx_stage;
static telemetry_view_t  tx_view;

static volatile uint8_t  rx_buf[RX_BUF_SIZE];
static volatile uint8_t  rx_head;
static volatile uint8_t  rx_tail;
static volatile uint8_t  rx_line_start;
static volatile uint8_t  rx_lines;
static volatile bool     rx_overflow;

static bool     rx_ever_seen;
static bool     boot_rx_expired;
static bool     rx_stale_latched;
static uint32_t last_rx_ok_ms;

static void rx_push_byte(uint8_t c, bool hw_err) {
    if (rx_overflow) {
        if (c == '\n') {
            rx_overflow = false;
        }
        return;
    }
    if (hw_err) {
        rx_head = rx_line_start;
        if (c != '\n') rx_overflow = true;
        return;
    }
    uint8_t next = (uint8_t)((rx_head + 1U) & RX_BUF_MASK);
    if (next == (rx_tail & RX_BUF_MASK)) {
        rx_head = rx_line_start;
        if (c != '\n') {
            rx_overflow = true;
        }
        return;
    }
    rx_buf[rx_head & RX_BUF_MASK] = c;
    rx_head = next;
    if (c == '\n') {
        rx_line_start = next;
        rx_lines++;
    }
}

#ifdef __AVR__
ISR(USART1_UDRE_vect) {
    if (tx_head != tx_tail) {
        UDR1 = tx_buf[tx_tail & TX_BUF_MASK];
        tx_tail = (tx_tail + 1U) & TX_BUF_MASK;
    } else {
        UCSR1B &= (uint8_t)~(1 << UDRIE1);
    }
}

ISR(USART1_RX_vect) {
    uint8_t sr = UCSR1A;
    uint8_t c = UDR1;
    bool hw_err = (sr & ((1 << FE1) | (1 << DOR1) | (1 << UPE1))) != 0U;
    rx_push_byte(c, hw_err);
}

void uart_init(void) {
    PORTD |= (1 << PD2); // Pull-up prevents floating RX1 when ESP-07 is off
    UCSR1A = (1 << U2X1);
    UBRR1H = 0;
    UBRR1L = UART_UBRR;
    UCSR1B = (1 << TXEN1) | (1 << RXEN1) | (1 << RXCIE1);
    UCSR1C = (1 << UCSZ11) | (1 << UCSZ10);
}

bool uart_is_tx_active(void) {
    bool busy = false;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        busy = (tx_head != tx_tail) || ((UCSR1B & (1 << UDRIE1)) != 0U) || (tx_stage != 0U);
    }
    return busy;
}

bool uart_is_tx_stage1(void) {
    return tx_stage == 1U;
}

static inline void tx_flush(void) {
    UCSR1B |= (1 << UDRIE1);
}

static void uart_get_ram_stats(uint16_t *used_out, uint16_t *free_out) {
    uint16_t sp_val = 0U;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { sp_val = (uint16_t)SP; }
    uint16_t heap_val = (uint16_t)&__heap_start;
    uint16_t free_ram = (sp_val > heap_val) ? (uint16_t)(sp_val - heap_val) : 0U;
    uint16_t total_ram = (uint16_t)(RAMEND - RAMSTART + 1U);
    *free_out = free_ram;
    *used_out = (free_ram <= total_ram) ? (uint16_t)(total_ram - free_ram) : total_ram;
}
#else
void uart_init(void) {
    tx_head = 0U;
    tx_tail = 0U;
    tx_stage = 0U;
    rx_head = 0U;
    rx_tail = 0U;
    rx_line_start = 0U;
    rx_lines = 0U;
    rx_overflow = false;
    rx_ever_seen = false;
    boot_rx_expired = false;
    rx_stale_latched = false;
    last_rx_ok_ms = 0UL;
}

bool uart_is_tx_active(void) {
    return (tx_head != tx_tail) || (tx_stage != 0U);
}

bool uart_is_tx_stage1(void) {
    return tx_stage == 1U;
}

static inline void tx_flush(void) {}

static void uart_get_ram_stats(uint16_t *used_out, uint16_t *free_out) {
    *used_out = 1161U;
    *free_out = 1399U;
}

void uart_test_feed_rx(const char *bytes, size_t len) {
    for (size_t i = 0U; i < len; i++) {
        rx_push_byte((uint8_t)bytes[i], false);
    }
}

void uart_test_feed_rx_err(uint8_t byte) {
    rx_push_byte(byte, true);
}

void uart_test_preseed_tx(uint16_t count) {
    tx_head = 0U;
    tx_tail = 0U;
    tx_stage = 0U;
    for (uint16_t i = 0U; i < count && i < (TX_BUF_SIZE - 1U); i++) {
        tx_buf[tx_head & TX_BUF_MASK] = (uint8_t)' ';
        tx_head = (uint16_t)((tx_head + 1U) & TX_BUF_MASK);
    }
}

size_t uart_test_drain_tx(char *out, size_t cap) {
    size_t n = 0U;
    while (tx_head != tx_tail || tx_stage != 0U) {
        while (tx_head != tx_tail) {
            uint8_t c = tx_buf[tx_tail & TX_BUF_MASK];
            tx_tail = (uint16_t)((tx_tail + 1U) & TX_BUF_MASK);
            if (out && n + 1U < cap) {
                out[n] = (char)c;
            }
            n++;
        }
        uart_poll_tx();
    }
    if (out && cap > 0U) {
        size_t end = (n < cap) ? n : (cap - 1U);
        out[end] = '\0';
    }
    return n;
}
#endif

bool uart_has_link_fault(uint32_t now) {
    if (!rx_ever_seen) {
        if (now > UART_RX_STALE_MS) boot_rx_expired = true;
        return boot_rx_expired;
    }
    if (!rx_stale_latched && (uint32_t)(now - last_rx_ok_ms) > UART_RX_STALE_MS) {
        rx_stale_latched = true;
    }
    return rx_stale_latched;
}

static uint16_t tx_free(void) {
    uint16_t tail;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { tail = tx_tail; }
    return (uint16_t)((tail - tx_head - 1U) & TX_BUF_MASK);
}

static void tx_putc(char c) {
    uint16_t head = tx_head;
    uint16_t next = (uint16_t)((head + 1U) & TX_BUF_MASK);
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        if (next != tx_tail) {
            tx_buf[head & TX_BUF_MASK] = (uint8_t)c;
            tx_head = next;
        }
    }
}

static void tx_put_p(const char *pgm_s) {
    char c;
    while ((c = (char)pgm_read_byte(pgm_s++))) {
        tx_putc(c);
    }
}

/* ============================================================================
 * 1. INBOUND JSONL COMMAND PARSER ({"ep":...}\n and {"cmd":"reboot"}\n)
 * ========================================================================== */
static const char P_KEY_EP[]     PROGMEM = "\"ep\"";
static const char P_KEY_CMD[]    PROGMEM = "\"cmd\"";
static const char P_KEY_WROM[]   PROGMEM = "\"wrom\"";
static const char P_VAL_REBOOT[] PROGMEM = "\"reboot\"";
static const char P_VAL_DEF[]    PROGMEM = "\"default\"";

static const char *skip_ws(const char *p) {
    while (*p == ' ' || *p == '\t') p++;
    return p;
}

static const char *match_prefix_p(const char *s, const char *pgm_prefix) {
    char pc;
    while ((pc = (char)pgm_read_byte(pgm_prefix++)) != '\0') {
        if (*s++ != pc) return NULL;
    }
    return s;
}

static const char *find_json_val_p(const char *line, const char *pgm_key) {
    for (const char *p = line; *p; p++) {
        const char *after = match_prefix_p(p, pgm_key);
        if (!after) continue;
        const char *q = skip_ws(after);
        if (*q == ':') return skip_ws(q + 1);
        if (*q == '\0') return NULL;
    }
    return NULL;
}

static bool is_ep_delim(const char *p) {
    p = skip_ws(p);
    return *p == ',' || *p == '}';
}

static bool ep_accum_digit(uint32_t *acc, char ch) {
    uint8_t d = (uint8_t)(ch - '0');
    if (*acc > 429496729UL || (*acc == 429496729UL && d > 5U)) return false;
    *acc = *acc * 10UL + d;
    return true;
}

static bool parse_ep_value(const char *val, uint32_t *ep_out) {
    if (!val) return false;
    uint32_t acc = 0;
    uint8_t digits = 0;
    while (*val >= '0' && *val <= '9') {
        if (++digits > 10U || !ep_accum_digit(&acc, *val++)) return false;
    }
    if (digits != 10U || !is_ep_delim(val) || acc < MIN_VALID_EPOCH) return false;
    *ep_out = acc;
    return true;
}

static bool parse_reboot_value(const char *val) {
    if (!val) return false;
    const char *after = match_prefix_p(val, P_VAL_REBOOT);
    return after && is_ep_delim(after);
}

static bool parse_hex_nibble(char ch, uint8_t *out) {
    if (ch >= '0' && ch <= '9') { *out = (uint8_t)(ch - '0'); return true; }
    if (ch >= 'a' && ch <= 'f') { *out = (uint8_t)(10 + (ch - 'a')); return true; }
    if (ch >= 'A' && ch <= 'F') { *out = (uint8_t)(10 + (ch - 'A')); return true; }
    return false;
}

static bool parse_hex_byte(const char *p, uint8_t *out) {
    uint8_t hi = 0U, lo = 0U;
    if (!parse_hex_nibble(p[0], &hi) || !parse_hex_nibble(p[1], &lo)) return false;
    *out = (uint8_t)((hi << 4) | lo);
    return true;
}

static bool parse_hex_rom8(const char *s, uint8_t out[8]) {
    for (uint8_t i = 0U; i < 8U; i++) {
        if (!parse_hex_byte(s + (i * 2U), &out[i])) return false;
    }
    return out[0] == DS18B20_FAMILY && crc8_maxim(out, 7U) == out[7];
}

static bool parse_wrom_value(const char *val, uart_cmd_out_t *cmd) {
    if (!val) return false;
    const char *def_after = match_prefix_p(val, P_VAL_DEF);
    if (def_after && is_ep_delim(def_after)) {
        cmd->wrom_reset = true;
        cmd->wrom_set = false;
        return true;
    }
    if (*val++ != '"') return false;
    uint8_t tmp[8];
    if (!parse_hex_rom8(val, tmp)) return false;
    if (val[16] != '"' || !is_ep_delim(val + 17)) return false;
    memcpy(cmd->wrom, tmp, 8U);
    cmd->wrom_set = true;
    cmd->wrom_reset = false;
    return true;
}

static bool rx_has_pending_line(void) {
    bool has = false;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { has = (rx_lines > 0U); }
    return has;
}

static bool rx_pop_line(char *dst, uint8_t cap) {
    if (!rx_has_pending_line()) return false;
    uint8_t idx = 0;
    bool overflow = false;

    while (rx_head != rx_tail) {
        uint8_t tail = rx_tail;
        uint8_t c = rx_buf[tail];
        rx_tail = (uint8_t)((tail + 1U) & RX_BUF_MASK);
        if (c == '\n') {
            ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
                if (rx_lines > 0U) rx_lines--;
            }
            if (overflow || idx == 0U) return false;
            dst[idx] = '\0';
            return true;
        }
        if (c == '\r') continue;
        if (c == '\0') { overflow = true; continue; }
        if (idx + 1U < cap) dst[idx++] = (char)c;
        else overflow = true;
    }
    return false;
}

static bool rx_line_valid_braces(const char *p) {
    size_t n = strlen(p);
    while (n > 0U && (p[n - 1U] == ' ' || p[n - 1U] == '\t')) n--;
    return n >= 2U && p[0] == '{' && p[n - 1U] == '}';
}

static bool uart_process_rx_line(const char *line, uint32_t current_uptime_s,
                                 uint32_t *epoch_base, bool *epoch_synced,
                                 uart_cmd_out_t *cmd) {
    const char *p = skip_ws(line);
    if (!rx_line_valid_braces(p)) return false;

    bool matched = false;
    uint32_t ep_val = 0;
    if (parse_ep_value(find_json_val_p(p, P_KEY_EP), &ep_val)) {
        *epoch_base = ep_val - current_uptime_s;
        *epoch_synced = true;
        matched = true;
    }
    if (parse_reboot_value(find_json_val_p(p, P_KEY_CMD))) {
        cmd->reboot_req = true;
        matched = true;
    }
    if (parse_wrom_value(find_json_val_p(p, P_KEY_WROM), cmd)) {
        matched = true;
    }
    return matched;
}

AVR_NOINLINE void uart_poll_commands(uint32_t now, uint32_t current_uptime_s,
                                     uint32_t *epoch_base, bool *epoch_synced,
                                     uart_cmd_out_t *cmd_out) {
    if (!cmd_out) return;
    memset(cmd_out, 0, sizeof(*cmd_out));
    char line[RX_LINE_MAX];
    while (rx_has_pending_line()) {
        if (!rx_pop_line(line, sizeof(line))) continue;
        if (uart_process_rx_line(line, current_uptime_s, epoch_base, epoch_synced, cmd_out)) {
            rx_ever_seen = true;
            rx_stale_latched = false;
            last_rx_ok_ms = now;
            cmd_out->rx_event = true;
        }
    }
}

/* ============================================================================
 * 2. ZERO-COPY FIXED-POINT & JSONL TELEMETRY FORMATTERS
 * ========================================================================== */
static const uint16_t P10_U16[4] PROGMEM = { 10000U, 1000U, 100U, 10U };

static void tx_2d(uint8_t v) {
    uint8_t q = 0U;
    while (v >= 10U) {
        v = (uint8_t)(v - 10U);
        q++;
    }
    tx_putc((char)('0' + q));
    tx_putc((char)('0' + v));
}

static void tx_3d(uint16_t v) {
    uint8_t q = 0U;
    while (v >= 100U) {
        v = (uint16_t)(v - 100U);
        q++;
    }
    tx_putc((char)('0' + q));
    tx_2d((uint8_t)v);
}

static void tx_u32(uint32_t v) {
    char tmp[10];
    uint8_t i = 0;
    do {
        tmp[i++] = (char)('0' + (uint8_t)(v % 10UL));
        v /= 10UL;
    } while (v);
    while (i--) tx_putc(tmp[i]);
}

static void tx_u16(uint16_t v) {
    bool started = false;
    for (uint8_t i = 0U; i < 4U; i++) {
        uint16_t step = pgm_read_word(&P10_U16[i]);
        uint8_t d = 0U;
        while (v >= step) {
            v = (uint16_t)(v - step);
            d++;
        }
        if (d != 0U || started) {
            tx_putc((char)('0' + d));
            started = true;
        }
    }
    tx_putc((char)('0' + (uint8_t)v));
}

static void tx_temp_c100(uint16_t t_off) {
    uint16_t mag = (t_off < T_OFFSET_C100)
        ? (tx_putc('-'), (uint16_t)(T_OFFSET_C100 - t_off))
        : (uint16_t)(t_off - T_OFFSET_C100);
    tx_u16(mag / 100U);
    tx_putc('.');
    tx_2d((uint8_t)(mag % 100U));
}

static uint32_t tx_abs_s32(int32_t v) {
    if (v < 0L) {
        tx_putc('-');
        return 0UL - (uint32_t)v;
    }
    return (uint32_t)v;
}

static void tx_u32_c10(uint32_t v) {
    tx_u32(v / 10UL);
    tx_putc('.');
    tx_putc((char)('0' + (uint8_t)(v % 10UL)));
}

static void tx_u32_c100(uint32_t v) {
    tx_u32(v / 100UL);
    tx_putc('.');
    tx_2d((uint8_t)(v % 100UL));
}

static void tx_s32_c100(int32_t v) {
    tx_u32_c100(tx_abs_s32(v));
}

static void tx_s32_c10(int32_t v) {
    tx_u32_c10(tx_abs_s32(v));
}

static void tx_s32_c1000(int32_t v) {
    uint32_t mag = tx_abs_s32(v);
    tx_u32(mag / 1000UL);
    tx_putc('.');
    tx_3d((uint16_t)(mag % 1000UL));
}

static void tx_alt_dm(uint32_t alt_off) {
    uint32_t mag = (alt_off < ALT_OFFSET_DM)
        ? (tx_putc('-'), ALT_OFFSET_DM - alt_off)
        : (alt_off - ALT_OFFSET_DM);
    tx_u32_c10(mag);
}

static void tx_cpu_deg(uint16_t cpu_off) {
    uint16_t mag = (cpu_off < CPU_T_OFFSET)
        ? (tx_putc('-'), (uint16_t)(CPU_T_OFFSET - cpu_off))
        : (uint16_t)(cpu_off - CPU_T_OFFSET);
    tx_u16(mag);
}

enum { FMT16_TEMP, FMT16_C100, FMT16_CPU, FMT16_U16 };

static void tx_arr16(const stat16_t *s, uint16_t live, uint16_t cnt, uint8_t fmt) {
    tx_putc('[');
    for (uint8_t i = 0; i < 4U; i++) {
        uint16_t v = (i == 0U) ? live :
                     (i == 1U) ? udiv16_round(s->sum, cnt) :
                     (i == 2U) ? s->min : s->max;
        if (i) tx_putc(',');
        if (fmt == FMT16_TEMP) tx_temp_c100(v);
        else if (fmt == FMT16_C100) tx_u32_c100(v);
        else if (fmt == FMT16_CPU) tx_cpu_deg(v);
        else tx_u16(v);
    }
    tx_putc(']');
}

static void tx_arr32(const stat32_t *s, uint32_t live, uint16_t cnt, bool is_alt) {
    tx_putc('[');
    for (uint8_t i = 0; i < 4U; i++) {
        uint32_t v = (i == 0U) ? live :
                     (i == 1U) ? udiv32_round(s->sum, cnt) :
                     (i == 2U) ? s->min : s->max;
        if (i) tx_putc(',');
        if (is_alt) tx_alt_dm(v);
        else tx_u32_c100(v);
    }
    tx_putc(']');
}

static const char P_EP_HEAD[]   PROGMEM = "{\"ep\":";
static const char P_SHT_HEAD[]  PROGMEM = ",\"sht40\":{\"t\":";
static const char P_SHT_RH[]    PROGMEM = ",\"rh\":";
static const char P_SHT_NULL[]  PROGMEM = ",\"sht40\":{\"t\":null,\"rh\":null";
static const char P_BMP_HEAD[]  PROGMEM = "},\"bmp280\":{\"t\":";
static const char P_BMP_P[]     PROGMEM = ",\"p\":";
static const char P_BMP_ALT[]   PROGMEM = ",\"alt\":";
static const char P_BMP_NULL[]  PROGMEM = "},\"bmp280\":{\"t\":null,\"p\":null,\"alt\":null";
static const char P_DS_HEAD[]   PROGMEM = "},\"ds18b20\":{";
static const char P_DS_WATER[]  PROGMEM = "\"water\":";
static const char P_DS_T[]      PROGMEM = "{\"t\":";
static const char P_DS_NULL[]   PROGMEM = "{\"t\":null}";
static const char P_INA_HEAD[]  PROGMEM = "},\"ina3221\":{";
static const char P_INA_24V[]   PROGMEM = "\"24v\":";
static const char P_INA_5V[]    PROGMEM = ",\"5v\":";
static const char P_INA_33V[]   PROGMEM = ",\"3.3v\":";
static const char P_INA_V[]     PROGMEM = "{\"v\":";
static const char P_INA_I[]     PROGMEM = ",\"i\":";
static const char P_INA_W[]     PROGMEM = ",\"w\":";
static const char P_INA_SV[]    PROGMEM = ",\"sv\":";
static const char P_PRB_ADC[]   PROGMEM = "},\"probes\":{\"adc\":[";
static const char P_PRB_V[]     PROGMEM = "],\"v\":[";
static const char P_PRB_R[]     PROGMEM = "],\"r\":[";
static const char P_PRB_RA[]    PROGMEM = "],\"ra\":[";
static const char P_PRB_TDS[]   PROGMEM = "],\"tds\":null";
static const char P_RN_HEAD[]   PROGMEM = "},\"rain\":";
static const char P_RN_ADC[]    PROGMEM = "{\"adc\":";
static const char P_RN_V[]      PROGMEM = ",\"v\":";
static const char P_RN_NULL[]   PROGMEM = "{\"adc\":null,\"v\":null}";
static const char P_US_HEAD[]   PROGMEM = ",\"usonic\":{\"mm\":";
static const char P_US_NULL[]   PROGMEM = ",\"usonic\":{\"mm\":null}";
static const char P_CPU_HEAD[]  PROGMEM = ",\"cpu\":";
static const char P_NULL[]      PROGMEM = "null";
static const char P_UP[]        PROGMEM = ",\"up\":";
static const char P_RBT[]       PROGMEM = ",\"rbt\":";
static const char P_MEM[]       PROGMEM = ",\"mem\":[";
static const char P_END[]       PROGMEM = "]}\n";

static void tx_sht40_section(const sht40_ctx_t *sht) {
    if (!sht->live_valid || sht->stat_cnt == 0U) {
        tx_put_p(P_SHT_NULL);
        return;
    }
    tx_put_p(P_SHT_HEAD);
    tx_arr16(&sht->st_t, sht->live_t, sht->stat_cnt, FMT16_TEMP);
    tx_put_p(P_SHT_RH);
    tx_arr16(&sht->st_rh, sht->live_rh, sht->stat_cnt, FMT16_C100);
}

static void tx_bmp280_section(const bmp280_ctx_t *bmp) {
    if (!bmp->live_valid || bmp->stat_cnt == 0U) {
        tx_put_p(P_BMP_NULL);
        return;
    }
    tx_put_p(P_BMP_HEAD);
    tx_arr16(&bmp->st_t, bmp->live_t, bmp->stat_cnt, FMT16_TEMP);
    tx_put_p(P_BMP_P);
    tx_arr32(&bmp->st_p, bmp->live_p, bmp->stat_cnt, false);
    tx_put_p(P_BMP_ALT);
    tx_arr32(&bmp->st_alt, bmp->live_alt, bmp->stat_cnt, true);
}

static void tx_ds18b20_device(const ds18b20_dev_t *d) {
    if (!d->enabled || !d->present || !d->live_valid || d->stat_cnt == 0U) {
        tx_put_p(P_DS_NULL);
        return;
    }
    tx_put_p(P_DS_T);
    tx_arr16(&d->st_t, d->live_t, d->stat_cnt, FMT16_TEMP);
    tx_putc('}');
}

static void tx_hex_nib(uint8_t n) {
    tx_putc((char)((n < 10U) ? (uint8_t)('0' + n) : (uint8_t)('a' + (n - 10U))));
}

static void tx_ds18b20_hex_key(const uint8_t rom[8]) {
    tx_putc(',');
    tx_putc('"');
    for (uint8_t i = 0U; i < 8U; i++) {
        uint8_t b = rom[i];
        tx_hex_nib((uint8_t)(b >> 4));
        tx_hex_nib((uint8_t)(b & 0x0FU));
    }
    tx_putc('"');
    tx_putc(':');
}

static void tx_ds18b20_section(const ds18b20_bus_t *ds) {
    tx_put_p(P_DS_HEAD);
    tx_put_p(P_DS_WATER); tx_ds18b20_device(&ds->dev[DS_SLOT_WATER]);
    for (uint8_t i = DS18B20_STATIC_DEVS; i < DS18B20_MAX_DEVS; i++) {
        if (!ds->dev[i].enabled) continue;
        if (tx_free() < 58U) break;
        tx_ds18b20_hex_key(ds->dev[i].rom);
        tx_ds18b20_device(&ds->dev[i]);
    }
}

static void tx_ina3221_channel(const ina3221_ch_t *ch) {
    if (!ch->live_valid) {
        tx_put_p(P_NULL);
        return;
    }
    tx_put_p(P_INA_V);  tx_s32_c1000((int32_t)ch->live_v_mv);
    tx_put_p(P_INA_I);  tx_s32_c10(ch->live_i_0p1ma);
    tx_put_p(P_INA_W);  tx_s32_c1000(ch->live_w_mw);
    tx_put_p(P_INA_SV); tx_s32_c100((int32_t)ch->live_sv_10uv);
    tx_putc('}');
}

static void tx_ina3221_section(const ina3221_ctx_t *ina) {
    tx_put_p(P_INA_HEAD);
    for (uint8_t i = 0; i < INA3221_CHANNELS; i++) {
        const char *rail = (i == 0U) ? P_INA_24V : ((i == 1U) ? P_INA_5V : P_INA_33V);
        tx_put_p(rail);
        tx_ina3221_channel(&ina->ch[i]);
    }
}

enum { PRB_FMT_ADC, PRB_FMT_MV, PRB_FMT_R };

static void tx_probe_ch_array(const probe_ctx_t *prb, uint8_t kind) {
    for (uint8_t i = 0; i < PROBE_LEVEL_COUNT; i++) {
        if (i) tx_putc(',');
        const probe_ch_t *ch = &prb->ch[i];
        if (kind == PRB_FMT_R) {
            if (ch->r_valid) tx_u16(ch->live_r_ohm);
            else tx_put_p(P_NULL);
        } else if (!ch->live_valid) {
            tx_put_p(P_NULL);
        } else if (kind == PRB_FMT_ADC) {
            tx_u16(ch->live_adc);
        } else {
            tx_s32_c1000((int32_t)probe_adc_to_mv(ch->live_adc));
        }
    }
}

static void tx_probe_adj_array(const probe_ctx_t *prb) {
    for (uint8_t i = 0; i < PROBE_ADJ_COUNT; i++) {
        if (i) tx_putc(',');
        const probe_adj_t *adj = &prb->adj[i];
        if (adj->r_valid) tx_u16(adj->live_r_ohm);
        else tx_put_p(P_NULL);
    }
}

static void tx_probes_section(const probe_ctx_t *prb) {
    tx_put_p(P_PRB_ADC); tx_probe_ch_array(prb, PRB_FMT_ADC);
    tx_put_p(P_PRB_V);   tx_probe_ch_array(prb, PRB_FMT_MV);
    tx_put_p(P_PRB_R);   tx_probe_ch_array(prb, PRB_FMT_R);
    tx_put_p(P_PRB_RA);  tx_probe_adj_array(prb);
    tx_put_p(P_PRB_TDS);
}

static void tx_rain_section(const rain_ctx_t *r) {
    tx_put_p(P_RN_HEAD);
    if (!r->live_valid) {
        tx_put_p(P_RN_NULL);
        return;
    }
    tx_put_p(P_RN_ADC); tx_u16(r->live_adc);
    tx_put_p(P_RN_V);   tx_s32_c1000((int32_t)r->live_mv);
    tx_putc('}');
}

static void tx_usonic_section(const telemetry_view_t *v) {
    if (!v || !v->usonic_st || !v->usonic_valid || v->usonic_stat_cnt == 0U) {
        tx_put_p(P_US_NULL);
        return;
    }
    tx_put_p(P_US_HEAD);
    tx_arr16(v->usonic_st, v->usonic_live_mm, v->usonic_stat_cnt, FMT16_U16);
    tx_putc('}');
}

static void tx_emit_tail(const telemetry_view_t *v) {
    uint32_t rem_rbt = (v->uptime_s < REBOOT_UPTIME_S)
        ? (REBOOT_UPTIME_S - v->uptime_s) : 0UL;
    uint16_t used_ram = 0U;
    uint16_t free_ram = 0U;
    uart_get_ram_stats(&used_ram, &free_ram);

    tx_ina3221_section(v->ina);
    tx_probes_section(v->prb);
    tx_rain_section(v->rain);
    tx_usonic_section(v);
    tx_put_p(P_CPU_HEAD);
    if (v->cpu_valid && v->cpu_stat_cnt > 0U) {
        tx_arr16(v->cpu_st, v->cpu_live_off, v->cpu_stat_cnt, FMT16_CPU);
    } else {
        tx_put_p(P_NULL);
    }
    tx_put_p(P_UP);  tx_u32(v->uptime_s);
    tx_put_p(P_RBT); tx_u32(rem_rbt);
    tx_put_p(P_MEM); tx_u16(used_ram); tx_putc(','); tx_u16(free_ram);
    tx_put_p(P_END);
    tx_flush();
}

void uart_poll_tx(void) {
    if (tx_stage == 1U && tx_free() >= 340U) {
        tx_ds18b20_section(tx_view.ds);
        tx_flush();
        tx_stage = 2U;
    } else if (tx_stage == 2U && tx_free() >= 504U) {
        tx_emit_tail(&tx_view);
        tx_stage = 0U;
    }
}

AVR_NOINLINE void uart_emit_telemetry(const telemetry_view_t *v, bool *tx_started_out) {
    if (tx_started_out) *tx_started_out = false;
    if (tx_stage != 0U || tx_free() < TX_MIN_LINE_FREE) return;

    tx_view = *v;
    tx_put_p(P_EP_HEAD); tx_u32(v->epoch_synced ? v->epoch_s : 0UL);
    tx_sht40_section(v->sht);
    tx_bmp280_section(v->bmp);
    tx_flush();
    tx_stage = 1U;
    if (tx_started_out) *tx_started_out = true;
}
