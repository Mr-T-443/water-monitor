#include "led.h"

#ifdef __AVR__
#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/atomic.h>

#define LED_CLEAN_REBOOT_SIG    0xA55AU
#define LED_RUNNING_SIG         0x5AA5U
#define TIMER1_OCR_250MS        3905U   // 16 MHz / 1024 = 15,625 Hz -> 3906 ticks = 250.0 ms

static uint16_t         reboot_sig __attribute__((section(".noinit")));
static volatile uint8_t hb_seq;
static uint8_t          hb_last;
static volatile uint8_t hb_missed;

static inline void builtin_led_write(bool on) {
    if (on) {
        BUILTIN_LED_PORT |= (uint8_t)(1U << BUILTIN_LED_BIT);
    } else {
        BUILTIN_LED_PORT &= (uint8_t)~(1U << BUILTIN_LED_BIT);
    }
}

ISR(TIMER1_COMPA_vect) {
    uint8_t cur = hb_seq;
    if (cur != hb_last) {
        hb_last = cur;
        hb_missed = 0;
    } else if (hb_missed < 255U) {
        hb_missed++;
    }

    if (hb_missed >= 2U) {
        // Direct write to PINx atomically toggles only PC7 without RMW on PC6 (P1)
        BUILTIN_LED_PINR = (uint8_t)(1U << BUILTIN_LED_BIT);
    }
}

static void led_hw_init(uint8_t mcusr_boot, bool *wdt_crash_out) {
    BUILTIN_LED_PORT &= (uint8_t)~(1U << BUILTIN_LED_BIT);
    BUILTIN_LED_DDR  |= (uint8_t)(1U << BUILTIN_LED_BIT);

    bool clean_sig = (reboot_sig == LED_CLEAN_REBOOT_SIG);
    bool was_running = (reboot_sig == LED_RUNNING_SIG);
    bool wdrf_set = (mcusr_boot & (1U << WDRF)) != 0U;
    bool cold_or_ext = (mcusr_boot & ((1U << PORF) | (1U << EXTRF) | (1U << BORF))) != 0U;
    reboot_sig = LED_RUNNING_SIG;

    // Detects unexpected WDT crash both via MCUSR (ISP) and SRAM sentinel (Caterina)
    *wdt_crash_out = !clean_sig && (wdrf_set || (was_running && !cold_or_ext));

    // Enable Timer1 clock (override PRTIM1) for independent 250 ms supervisor ISR
    PRR0 &= (uint8_t)~(1U << PRTIM1);
    TCCR1A = 0U;
    TCCR1B = (1U << WGM12) | (1U << CS12) | (1U << CS10);
    TCNT1  = 0U;
    OCR1A  = TIMER1_OCR_250MS;
    TIFR1  = (1U << OCF1A);
    TIMSK1 = (1U << OCIE1A);
}

void led_prepare_clean_reboot(void) {
    reboot_sig = LED_CLEAN_REBOOT_SIG;
}

void led_heartbeat(void) {
    hb_seq++;
}
#else
static inline void builtin_led_write(bool on) {
    (void)on;
}
static void led_hw_init(uint8_t mcusr_boot, bool *wdt_crash_out) {
    *wdt_crash_out = (mcusr_boot != 0U);
}
void led_prepare_clean_reboot(void) {}
void led_heartbeat(void) {}
#endif

/* ============================================================================
 * PURE BUILT-IN LED BLINK PATTERN EVALUATION
 *   1. Emergency / fault / WDT crash : Fast blink (150 ms on / 150 ms off)
 *   2. Active TX or 1 Hz acquisition : Crisp 80 ms flash
 *   3. Synced with ESP-07            : Double flash every 2.0 s
 *   4. Unsynced standalone           : Single heartbeat flash every 2.0 s
 * ========================================================================== */
bool led_eval_builtin(uint32_t now, bool emergency, bool pulse_on,
                      bool synced, uint32_t anchor_ms) {
    if (emergency) {
        return ((now / LED_FAULT_HALF_MS) & 1UL) == 0UL;
    }
    if (pulse_on) {
        return true;
    }
    uint32_t phase = (now - anchor_ms) % LED_HEARTBEAT_PERIOD_MS;
    if (phase < LED_PULSE_ON_MS) {
        return true;
    }
    if (synced && phase >= LED_DOUBLE_GAP_MS &&
        phase < (LED_DOUBLE_GAP_MS + LED_PULSE_ON_MS)) {
        return true;
    }
    return false;
}

/* ============================================================================
 * MODULE STATE & PUBLIC LIFECYCLE
 * ========================================================================== */
static uint32_t pulse_start_ms;
static uint32_t rx_anchor_ms;
static uint32_t wdt_start_ms;
static uint32_t last_led_ms;
static struct {
    uint8_t pulse_active : 1;
    uint8_t rx_synced    : 1;
    uint8_t wdt_latched  : 1;
    uint8_t app_fault    : 1;
    uint8_t polled_once  : 1;
} led_st;

void led_init(uint8_t mcusr_boot, uint32_t now) {
    pulse_start_ms = now;
    rx_anchor_ms = now;
    wdt_start_ms = now;
    led_st.pulse_active = 0U;
    led_st.rx_synced = 0U;
    led_st.app_fault = 0U;
    led_st.polled_once = 0U;

    bool wdt_crash = false;
    led_hw_init(mcusr_boot, &wdt_crash);
    led_st.wdt_latched = wdt_crash ? 1U : 0U;
}

static void led_trigger_pulse(uint32_t now) {
    pulse_start_ms = now;
    led_st.pulse_active = 1U;
    led_st.polled_once = 0U;
}

void led_notify_acq(uint32_t now) {
    led_trigger_pulse(now);
}

void led_notify_tx(uint32_t now) {
    led_trigger_pulse(now);
}

void led_notify_rx(uint32_t now) {
    led_st.rx_synced = 1U;
    rx_anchor_ms = now;
    led_st.polled_once = 0U;
}

void led_set_critical_fault(bool fault) {
    uint8_t f = fault ? 1U : 0U;
    if (led_st.app_fault != f) {
        led_st.app_fault = f;
        led_st.polled_once = 0U;
    }
}

static void led_service_timers(uint32_t now) {
    if (led_st.pulse_active && (now - pulse_start_ms) >= LED_PULSE_ON_MS) {
        led_st.pulse_active = 0U;
    }
    if (led_st.rx_synced && (now - rx_anchor_ms) > LED_RX_STALE_MS) {
        led_st.rx_synced = 0U;
    }
    if (led_st.wdt_latched && (now - wdt_start_ms) >= LED_WDT_LATCH_MS) {
        led_st.wdt_latched = 0U;
    }
}

static bool led_is_emergency(void) {
    if (led_st.app_fault || led_st.wdt_latched) return true;
#ifdef __AVR__
    return hb_missed >= 2U;
#else
    return false;
#endif
}

void led_poll(uint32_t now, bool tx_active) {
    bool was_pulsing = (led_st.pulse_active != 0U);
    if (tx_active) {
        pulse_start_ms = now;
        led_st.pulse_active = 1U;
    }
    if (led_st.polled_once && (uint32_t)(now - last_led_ms) < LED_POLL_INTERVAL_MS &&
        (!tx_active || was_pulsing)) {
        return;
    }
    last_led_ms = now;
    led_st.polled_once = 1U;
    led_service_timers(now);

    bool on = led_eval_builtin(now, led_is_emergency(), led_st.pulse_active != 0U,
                               led_st.rx_synced != 0U, rx_anchor_ms);
    builtin_led_write(on);
}
