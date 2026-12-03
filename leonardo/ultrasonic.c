#include "ultrasonic.h"
#include <string.h>

#ifdef __AVR__
#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/atomic.h>

/* 9600 bps @ 16 MHz, Timer3 CTC prescaler 1 (0.0625 us/tick):
 * - Full bit : 16,000,000 / 9600 = 1666.67 ticks -> OCR3A = 1666 (+0.02% err)
 * - Half bit : 833 ticks minus ~80 ticks PCINT0 entry/overhead -> ~50.6 us */
#define USONIC_T3_BIT_TICKS     ((uint16_t)(((F_CPU + 4800UL) / 9600UL) - 1UL))
#define USONIC_T3_HALF_TICKS    ((uint16_t)((F_CPU / 19200UL) - 80UL))

enum {
    USONIC_ISR_START = 0,
    USONIC_ISR_DATA  = 1
};

static volatile uint8_t rx_ring[USONIC_RX_RING_SIZE];
static volatile uint8_t rx_ring_head;
static volatile uint8_t rx_ring_tail;
static volatile bool    rx_isr_ferr;

static uint8_t rx_isr_state;
static uint8_t rx_isr_shift;
static uint8_t rx_isr_bit;

static inline void usonic_ring_push(uint8_t b) {
    uint8_t head = rx_ring_head;
    uint8_t next = (uint8_t)((head + 1U) & USONIC_RX_RING_MASK);
    if (next != rx_ring_tail) {
        rx_ring[head] = b;
        rx_ring_head = next;
    } else {
        rx_isr_ferr = true;
    }
}

static inline void usonic_isr_finish_byte(void) {
    TCCR3B = 0U;
    TIMSK3 = 0U;
    PCIFR  = (1U << PCIF0);
    PCMSK0 |= (1U << PCINT7);
}

ISR(PCINT0_vect) {
    if (USONIC_RX_PINR & (1U << USONIC_RX_BIT)) return;
    PCMSK0 &= (uint8_t)~(1U << PCINT7);
    rx_isr_state = USONIC_ISR_START;
    rx_isr_shift = 0U;
    rx_isr_bit   = 0U;
    TCNT3  = 0U;
    OCR3A  = USONIC_T3_HALF_TICKS;
    TIFR3  = (1U << OCF3A);
    TIMSK3 = (1U << OCIE3A);
    TCCR3B = (1U << WGM32) | (1U << CS30);
}

ISR(TIMER3_COMPA_vect) {
    bool high = (USONIC_RX_PINR & (1U << USONIC_RX_BIT)) != 0U;
    if (rx_isr_state == USONIC_ISR_START) {
        if (!high) {
            OCR3A = USONIC_T3_BIT_TICKS;
            rx_isr_state = USONIC_ISR_DATA;
            return;
        }
    } else if (rx_isr_bit < 8U) {
        rx_isr_shift >>= 1;
        if (high) rx_isr_shift |= 0x80U;
        rx_isr_bit++;
        return;
    } else if (high) {
        usonic_ring_push(rx_isr_shift);
    } else {
        rx_isr_ferr = true;
    }
    usonic_isr_finish_byte();
}

static void usonic_hw_init(void) {
    PCMSK0 &= (uint8_t)~(1U << PCINT7);
    PRR1   &= (uint8_t)~(1U << PRTIM3);
    TCCR3A  = 0U;
    TCCR3B  = 0U;
    TCNT3   = 0U;
    TIMSK3  = 0U;
    TIFR3   = (1U << OCF3A);

    rx_ring_head = 0U;
    rx_ring_tail = 0U;
    rx_isr_ferr  = false;

    USONIC_RX_DDR &= (uint8_t)~(1U << USONIC_RX_BIT);
#if USONIC_RX_PULLUP
    USONIC_RX_PORT |= (uint8_t)(1U << USONIC_RX_BIT);
#else
    USONIC_RX_PORT &= (uint8_t)~(1U << USONIC_RX_BIT);
#endif

    PCIFR  = (1U << PCIF0);
    PCMSK0 |= (1U << PCINT7);
    PCICR  |= (1U << PCIE0);
}

static bool usonic_hw_pop_byte(uint8_t *out, bool *ferr_out) {
    uint8_t tail = rx_ring_tail;
    if (tail != rx_ring_head) {
        *out = rx_ring[tail];
        rx_ring_tail = (uint8_t)((tail + 1U) & USONIC_RX_RING_MASK);
        return true;
    }

    bool ferr = false;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        ferr = rx_isr_ferr;
        rx_isr_ferr = false;
    }
    if (ferr) *ferr_out = true;
    return false;
}
#else
static void usonic_hw_init(void) {}
static bool usonic_hw_pop_byte(uint8_t *out, bool *ferr_out) {
    (void)out;
    (void)ferr_out;
    return false;
}
#endif

/* ============================================================================
 * 1. 4-BYTE A02YYUW / AJ-SR04M FRAME PARSER, RANGE GUARD & FAULT ISOLATION
 * ========================================================================== */
bool ultrasonic_parse_frame(const uint8_t frame[4], uint16_t *mm_out) {
    if (!frame || !mm_out || frame[0] != USONIC_HDR_BYTE) return false;
    uint8_t sum = (uint8_t)(frame[0] + frame[1] + frame[2]);
    if (sum != frame[3]) return false;
    uint16_t mm = (uint16_t)(((uint16_t)frame[1] << 8) | frame[2]);
    if (mm < USONIC_MIN_MM || mm > USONIC_MAX_MM) return false;
    *mm_out = mm;
    return true;
}

static void usonic_enter_fault(ultrasonic_ctx_t *u, uint32_t now) {
    u->fault = true;
    u->live_valid = false;
    u->err_streak = 0U;
    u->rx_pos = 0U;
    u->t_samp = now - USONIC_SAMPLE_MS;
    win16_reset(&u->win_mm, true);
}

static void usonic_record_err(ultrasonic_ctx_t *u, uint32_t now) {
    if (++u->err_streak >= USONIC_MAX_ERR) {
        usonic_enter_fault(u, now);
    }
}

static void usonic_resync(ultrasonic_ctx_t *u) {
    for (uint8_t k = 1U; k < 4U; k++) {
        if (u->rx_frame[k] == USONIC_HDR_BYTE) {
            uint8_t rem = (uint8_t)(4U - k);
            memmove(u->rx_frame, &u->rx_frame[k], rem);
            u->rx_pos = rem;
            return;
        }
    }
    u->rx_pos = 0U;
}

static void usonic_accept_mm(ultrasonic_ctx_t *u, uint16_t mm, uint32_t now) {
    if (u->fault) {
        u->t_samp = now - USONIC_SAMPLE_MS;
    }
    u->last_valid_ms = now;
    u->err_streak = 0U;
    u->fault = false;

    if ((now - u->t_samp) < USONIC_SAMPLE_MS) return;
    u->t_samp = now;
    bool spike = false;
    (void)win16_push(&u->win_mm, mm, USONIC_MAX_JUMP_MM, &spike);
}

bool ultrasonic_feed_byte(ultrasonic_ctx_t *u, uint8_t byte, uint32_t now) {
    if (u->rx_pos == 0U && byte != USONIC_HDR_BYTE) return false;
    u->rx_frame[u->rx_pos++] = byte;
    if (u->rx_pos < 4U) return false;

    uint8_t sum = (uint8_t)(u->rx_frame[0] + u->rx_frame[1] + u->rx_frame[2]);
    if (sum != u->rx_frame[3]) {
        usonic_resync(u);
        usonic_record_err(u, now);
        return false;
    }

    uint16_t mm = (uint16_t)(((uint16_t)u->rx_frame[1] << 8) | u->rx_frame[2]);
    u->rx_pos = 0U;
    if (mm < USONIC_MIN_MM || mm > USONIC_MAX_MM) {
        usonic_record_err(u, now);
        return false;
    }

    usonic_accept_mm(u, mm, now);
    return true;
}

/* ============================================================================
 * 2. PUBLIC LIFECYCLE & 4 S WINDOW REDUCTION
 * ========================================================================== */
void ultrasonic_init(ultrasonic_ctx_t *u, uint32_t now) {
    memset(u, 0, sizeof(*u));
    win16_init(&u->win_mm, USONIC_WIN_CAP, USONIC_MIN_VALID);
    u->last_valid_ms = now;
    u->t_samp = now - USONIC_SAMPLE_MS;
    u->stat_epoch_ms = now;
    usonic_hw_init();
}

void ultrasonic_poll(ultrasonic_ctx_t *u, uint32_t now) {
    uint8_t byte = 0U;
    bool ferr = false;
    while (usonic_hw_pop_byte(&byte, &ferr)) {
        if (ferr) {
            u->rx_pos = 0U;
            usonic_record_err(u, now);
            ferr = false;
        }
        (void)ultrasonic_feed_byte(u, byte, now);
    }
    if (ferr) {
        u->rx_pos = 0U;
        usonic_record_err(u, now);
    }
    if (!u->fault && (now - u->last_valid_ms) > USONIC_TIMEOUT_MS) {
        usonic_enter_fault(u, now);
    }
}

void ultrasonic_finish_window(ultrasonic_ctx_t *u, uint32_t now) {
    if ((now - u->stat_epoch_ms) >= DAY_MS) {
        u->stat_cnt = 0U;
        u->stat_epoch_ms = now;
    }
    if (!u->fault && win16_finish(&u->win_mm, &u->live_mm)) {
        u->live_valid = true;
        stat16_push(&u->st_mm, u->live_mm, u->stat_cnt);
        u->stat_cnt++;
    } else {
        u->live_valid = false;
    }
}

