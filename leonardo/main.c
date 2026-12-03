#include "main.h"
#include "adc_hal.h"
#include "led.h"
#include "rain.h"
#include "twi.h"
#include "uart.h"
#include "ultrasonic.h"

#include <avr/io.h>
#include <avr/eeprom.h>
#include <avr/interrupt.h>
#include <avr/wdt.h>
#include <util/atomic.h>
#include <string.h>

static uint8_t mcusr_early __attribute__((section(".noinit")));

void wdt_early_init(void) __attribute__((naked, used, section(".init3")));
void wdt_early_init(void) {
    mcusr_early = MCUSR;
    MCUSR = 0;
    wdt_disable();
}

/* ============================================================================
 * 1. SYSTEM CLOCK (1 ms Tick + Overflow-Free Uptime Seconds)
 * ========================================================================== */
static volatile uint32_t sys_ms;
static volatile uint32_t sys_s;
static uint16_t ms_div;

ISR(TIMER0_COMPA_vect) {
    sys_ms++;
    if (++ms_div >= 1000U) {
        ms_div = 0;
        sys_s++;
    }
}

static uint32_t millis(void) {
    uint32_t m;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { m = sys_ms; }
    return m;
}

static uint32_t uptime_s(void) {
    uint32_t s;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { s = sys_s; }
    return s;
}

/* ============================================================================
 * 2. INTERNAL ATMEGA32U4 DIE TEMPERATURE TASK (ADC8, 2-Phase AREF Settle)
 * ========================================================================== */
static void cpu_temp_init(cpu_temp_t *c, uint32_t now) {
    memset(c, 0, sizeof(*c));
    win16_meta_init(&c->win_meta, c->win_buf, CPU_TEMP_WIN_CAP, CPU_TEMP_MIN_VALID);
    c->t_samp = now - CPU_TEMP_SAMPLE_MS;
    c->stat_epoch_ms = now;
}

static bool cpu_temp_is_busy(const cpu_temp_t *c) {
    return c->phase != 0U;
}

static void cpu_temp_record_fault(cpu_temp_t *c) {
    if (++c->err_streak >= 4U) {
        c->err_streak = 0;
        c->fault = true;
        win16_meta_reset(&c->win_meta, true);
    }
}

static void cpu_temp_record_raw(cpu_temp_t *c, uint16_t raw) {
    int16_t deg_c = (int16_t)raw - ADC_CPU_OFFSET_K;
    int16_t off = deg_c + (int16_t)CPU_T_OFFSET;
    if (off < (int16_t)CPU_T_MIN_OFF || off > (int16_t)CPU_T_MAX_OFF) {
        cpu_temp_record_fault(c);
        return;
    }

    bool spike = false;
    if (!win16_meta_push(&c->win_meta, c->win_buf, (uint16_t)off, CPU_TEMP_MAX_JUMP, &spike)) {
        if (spike) cpu_temp_record_fault(c);
        return;
    }

    c->fault = false;
    c->err_streak = 0;
}

static void cpu_temp_step_start(cpu_temp_t *c, uint32_t now) {
    uint32_t el = now - c->t_samp;
    if (el < CPU_TEMP_SAMPLE_MS) return;
    c->t_samp = (el < (2UL * CPU_TEMP_SAMPLE_MS)) ? (c->t_samp + CPU_TEMP_SAMPLE_MS) : now;
    c->t_step = now;
    adc_hal_start_cpu_temp();
    c->phase = 1U;
}

static void cpu_temp_poll(cpu_temp_t *c, uint32_t now, bool adc_busy_external) {
    if (adc_busy_external) return;

    if (c->phase == 2U) {
        if ((now - c->t_step) >= CPU_TEMP_AVCC_SETTLE_MS) {
            adc_hal_discard_avcc();
            c->phase = 0U;
        }
        return;
    }

    if (c->phase == 0U) {
        cpu_temp_step_start(c, now);
        return;
    }

    if ((now - c->t_step) < CPU_TEMP_REF_SETTLE_MS) return;
    c->t_step = now;
    c->phase = 2U;

    uint16_t raw = 0U;
    if (!adc_hal_finish_cpu_temp(&raw)) {
        cpu_temp_record_fault(c);
        return;
    }
    cpu_temp_record_raw(c, raw);
}

static void cpu_temp_finish_window(cpu_temp_t *c, uint32_t now) {
    if ((now - c->stat_epoch_ms) >= DAY_MS) {
        c->stat_cnt = 0;
        c->stat_epoch_ms = now;
    }
    if (win16_meta_finish(&c->win_meta, c->win_buf, &c->live_off)) {
        if (c->stat_cnt == UINT16_MAX) c->stat_cnt = 0U;
        c->live_valid = true;
        stat16_push(&c->st_t, c->live_off, c->stat_cnt);
        c->stat_cnt++;
    } else {
        c->live_valid = false;
    }
}

/* ============================================================================
 * 3. HARDWARE INITIALIZATION & SUPERVISOR COORDINATION
 * ========================================================================== */
static void hw_init(uint8_t *mcusr_out) {
    *mcusr_out = mcusr_early;
    mcusr_early = 0U;
    MCUSR = 0;
    wdt_disable();

    // Shut down USB controller & PLL; gate unused SPI and Timer4 clocks (Timer3 used by ultrasonic)
    USBCON |= (1 << FRZCLK);
    USBCON &= (uint8_t)~(1 << USBE);
    PLLCSR = 0;

    PRR0 = (1 << PRSPI);
    PRR1 = (1 << PRUSB) | (1 << PRTIM4); // Timer3 un-gated cleanly when ultrasonic_init() runs

    // Pull up unused inputs (SPI header PB0..PB3, TXLED PD5; PE2/HWB has external 10k pull-down)
    PORTB |= (uint8_t)((1U << PB0) | (1U << PB1) | (1U << PB2) | (1U << PB3));
    PORTD |= (uint8_t)(1U << PD5);

    // Timer0: 1 ms system tick @ 16 MHz
    TCCR0A = (1 << WGM01);
    TCCR0B = (1 << CS01) | (1 << CS00);
    TCNT0  = 0U;
    OCR0A  = 249;
    TIFR0  = (1 << OCF0A);
    TIMSK0 = (1 << OCIE0A);

    adc_hal_init();
    uart_init();
    twi_init();
    wdt_enable(WDTO_2S);
    sei();
}

static void service_i2c_watchdog(sht40_ctx_t *sht_c, bmp280_ctx_t *bmp_c,
                                 ina3221_ctx_t *ina_c, uint32_t now) {
    uint8_t fault_owner = twi_check_timeout(now);
    if (fault_owner == TWI_OWNER_SHT40) sht40_on_bus_timeout(sht_c);
    else if (fault_owner == TWI_OWNER_BMP280) bmp280_on_bus_timeout(bmp_c);
    else if (fault_owner == TWI_OWNER_INA3221) ina3221_on_bus_timeout(ina_c);
}

static void check_reboot_trigger(uint32_t up, bool reboot_req) {
    if (!reboot_req && up < REBOOT_UPTIME_S) return;
    uint32_t t_wait = millis();
    while ((uart_is_tx_active() || twi_is_busy()) && (millis() - t_wait) < 400UL) {
        wdt_reset();
        led_heartbeat();
        uart_poll_tx();
        (void)twi_check_timeout(millis());
    }
    led_prepare_clean_reboot();
    eeprom_busy_wait();
    cli();
    wdt_enable(WDTO_15MS);
    while (1);
}

static void update_system_fault_led(uint32_t now, const sht40_ctx_t *sht_c,
                                    const bmp280_ctx_t *bmp_c, const ina3221_ctx_t *ina_c,
                                    const ds18b20_bus_t *ds_b, const probe_ctx_t *prb_c,
                                    const rain_ctx_t *rain_c, const ultrasonic_ctx_t *usonic_c) {
    bool link_down = uart_has_link_fault(now);
    bool all_ext_dead = sht_c->fault && bmp_c->fault && ina_c->fault && ds_b->bus_fault &&
                        prb_c->fault && rain_c->fault && usonic_c->fault;
    led_set_critical_fault(link_down || all_ext_dead);
}

static sht40_ctx_t      sht;
static bmp280_ctx_t     bmp;
static ina3221_ctx_t    ina;
static ds18b20_bus_t    ds;
static probe_ctx_t      prb;
static rain_ctx_t       rain;
static ultrasonic_ctx_t usonic;
static cpu_temp_t       cpu;

int main(void) __attribute__((OS_main));
static uint8_t wrom_pend_op;
static uint8_t wrom_pend_rom[8];

static void service_deferred_wrom(uint32_t now) {
    if (wrom_pend_op == 0U || uart_is_tx_active() || twi_is_busy()) return;
    uint8_t op = wrom_pend_op;
    wrom_pend_op = 0U;
    if (op == 2U) ds18b20_reset_water_rom(&ds, now);
    else          (void)ds18b20_set_water_rom(&ds, wrom_pend_rom, now);
}

static void service_supervisor_ops(uint32_t now, uint32_t up, bool reboot_req) {
    service_deferred_wrom(now);
    if (wrom_pend_op == 0U) check_reboot_trigger(up, reboot_req);
}

AVR_NOINLINE static void handle_uart_commands(uint32_t now, uint32_t up, uint32_t *epoch_base,
                                              bool *epoch_synced, bool *reboot_req) {
    uart_cmd_out_t cmd;
    uart_poll_commands(now, up, epoch_base, epoch_synced, &cmd);
    if (cmd.rx_event) led_notify_rx(now);
    if (cmd.reboot_req) *reboot_req = true;
    if (cmd.wrom_reset) {
        wrom_pend_op = 2U;
    } else if (cmd.wrom_set) {
        memcpy(wrom_pend_rom, cmd.wrom, 8U);
        wrom_pend_op = 1U;
    }
}

AVR_NOINLINE static void emit_window_telemetry(uint32_t now, uint32_t epoch_base,
                                               bool epoch_synced) {
    sht40_finish_window(&sht, now);
    bmp280_finish_window(&bmp, now);
    ina3221_finish_window(&ina);
    ds18b20_finish_window(&ds, now);
    probe_finish_window(&prb);
    rain_finish_window(&rain);
    ultrasonic_finish_window(&usonic, now);
    cpu_temp_finish_window(&cpu, now);

    uint32_t up_now = uptime_s();
    bool tx_started = false;
    telemetry_view_t view = {
        .sht             = &sht,
        .bmp             = &bmp,
        .ds              = &ds,
        .ina             = &ina,
        .prb             = &prb,
        .rain            = &rain,
        .usonic_st       = &usonic.st_mm,
        .usonic_live_mm  = usonic.live_mm,
        .usonic_stat_cnt = usonic.stat_cnt,
        .usonic_valid    = usonic.live_valid,
        .cpu_st          = &cpu.st_t,
        .cpu_live_off    = cpu.live_off,
        .cpu_stat_cnt    = cpu.stat_cnt,
        .cpu_valid       = cpu.live_valid,
        .uptime_s        = up_now,
        .epoch_s         = up_now + epoch_base,
        .epoch_synced    = epoch_synced
    };
    uart_emit_telemetry(&view, &tx_started);
    if (tx_started) led_notify_tx(now);
}

int main(void) {
    uint8_t mcusr_boot = 0;
    hw_init(&mcusr_boot);

    uint32_t now = millis();
    uint32_t t_out = now;
    uint32_t epoch_base = 0;
    bool epoch_synced = false;
    bool reboot_req = false;

    sht40_init(&sht, now);
    bmp280_init(&bmp, now);
    ina3221_init(&ina, now);
    ds18b20_init(&ds, now);
    probe_init(&prb, now);
    rain_init(&rain, now);
    ultrasonic_init(&usonic, now);
    cpu_temp_init(&cpu, now);
    led_init(mcusr_boot, now);

    while (1) {
        wdt_reset();
        led_heartbeat();
        now = millis();
        uint32_t up = uptime_s();
        handle_uart_commands(now, up, &epoch_base, &epoch_synced, &reboot_req);
        uart_poll_tx();
        service_i2c_watchdog(&sht, &bmp, &ina, now);
        service_supervisor_ops(now, up, reboot_req);

        sht40_poll(&sht, now);
        bmp280_poll(&bmp, now);
        ina3221_poll(&ina, now);
        if (!uart_is_tx_stage1()) ds18b20_poll(&ds, now);
        ultrasonic_poll(&usonic, now);

        bool cpu_busy = cpu_temp_is_busy(&cpu);
        if (!cpu_busy && probe_poll(&prb, now)) {
            led_notify_acq(now);
        }

        bool adc_busy = cpu_busy || probe_is_adc_busy(&prb);
        rain_poll(&rain, now, adc_busy);
        cpu_temp_poll(&cpu, now, probe_is_adc_busy(&prb));

        if ((now - t_out) >= OUTPUT_MS) {
            while ((now - t_out) >= OUTPUT_MS) t_out += OUTPUT_MS;
            emit_window_telemetry(now, epoch_base, epoch_synced);
        }

        update_system_fault_led(now, &sht, &bmp, &ina, &ds, &prb, &rain, &usonic);
        led_poll(now, uart_is_tx_active());
    }
}
