#include "twi.h"
#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>

static uint8_t *volatile twi_buf;
static volatile uint8_t twi_sla;
static volatile uint8_t twi_len;
static volatile uint8_t twi_idx;
static volatile bool twi_busy;
static volatile bool twi_err;

static uint8_t  twi_owner;
static uint32_t twi_start_ms;

static uint8_t twi_on_tx_ack(uint8_t cr) {
    if (twi_idx < twi_len) {
        TWDR = twi_buf[twi_idx++];
        return cr | (1 << TWIE);
    }
    twi_busy = false;
    return cr | (1 << TWSTO);
}

static uint8_t twi_on_rx_ack(uint8_t cr, bool more) {
    uint8_t b = TWDR;
    if (twi_idx < twi_len) {
        twi_buf[twi_idx++] = b;
    }
    if (more) {
        return cr | (1 << TWIE) | (twi_idx + 1U < twi_len ? (1 << TWEA) : 0);
    }
    twi_busy = false;
    return cr | (1 << TWSTO);
}

static uint8_t twi_next_control(uint8_t status) {
    uint8_t cr = (1 << TWINT) | (1 << TWEN);
    switch (status) {
        case 0x08: case 0x10:
            TWDR = twi_sla;
            return cr | (1 << TWIE);
        case 0x18: case 0x28:
            return twi_on_tx_ack(cr);
        case 0x40:
            return cr | (1 << TWIE) | (twi_len > 1U ? (1 << TWEA) : 0);
        case 0x50:
            return twi_on_rx_ack(cr, true);
        case 0x58:
            return twi_on_rx_ack(cr, false);
        case 0x38:
            twi_err = true;
            twi_busy = false;
            return cr;
        default:
            twi_err = true;
            twi_busy = false;
            return cr | (1 << TWSTO);
    }
}

ISR(TWI_vect) {
    TWCR = twi_next_control(TWSR & 0xF8U);
}

void twi_reset_reinit(void) {
    TWCR = 0;
    twi_busy = false;
    twi_err = false;
    twi_idx = 0;
    twi_owner = TWI_OWNER_NONE;

    DDRD &= (uint8_t)~((1 << PD0) | (1 << PD1));
    PORTD = (uint8_t)((PORTD & ~(1 << PD0)) | (1 << PD1));

    for (uint8_t i = 0; i < 9U && !(PIND & (1 << PD1)); i++) {
        DDRD |= (1 << PD0);
        _delay_us(5);
        DDRD &= (uint8_t)~(1 << PD0);
        _delay_us(5);
    }

    DDRD |= (1 << PD0);
    _delay_us(5);
    PORTD &= (uint8_t)~(1 << PD1);
    DDRD |= (1 << PD1);
    _delay_us(5);
    DDRD &= (uint8_t)~(1 << PD0);
    for (uint8_t w = 0U; w < 10U && !(PIND & (1U << PD0)); w++) {
        _delay_us(5);
    }
    _delay_us(5);
    DDRD &= (uint8_t)~(1 << PD1);
    PORTD |= (1 << PD0) | (1 << PD1);
    _delay_us(5);

    TWSR = 0;
    TWBR = I2C_FAST ? 12 : 72;
    TWCR = (1 << TWINT) | (1 << TWEN);
}

void twi_init(void) {
    twi_reset_reinit();
}

AVR_NOCLONE bool twi_acquire(uint8_t owner, uint8_t addr, uint8_t *buf, uint8_t len,
                             bool is_read, uint32_t now) {
    if (twi_is_busy() || (twi_owner != TWI_OWNER_NONE && twi_owner != owner)) {
        return false;
    }
    twi_owner = owner;
    twi_start_ms = now;
    twi_sla = (uint8_t)((addr << 1) | (is_read ? 1U : 0U));
    twi_buf = buf;
    twi_len = len;
    twi_idx = 0;
    twi_err = false;
    twi_busy = true;
    TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN) | (1 << TWIE);
    return true;
}

void twi_release(uint8_t owner) {
    if (twi_owner == owner) {
        twi_owner = TWI_OWNER_NONE;
    }
}

bool twi_is_busy(void) {
#ifdef __AVR__
    return twi_busy || ((TWCR & (1 << TWSTO)) != 0U);
#else
    return twi_busy;
#endif
}

bool twi_has_error(void) {
    return twi_err;
}

uint8_t twi_check_timeout(uint32_t now) {
    if (!twi_is_busy() || (now - twi_start_ms) <= I2C_TIMEOUT_MS) {
        return TWI_OWNER_NONE;
    }
    uint8_t fault_owner = twi_owner;
    twi_reset_reinit();
    return fault_owner;
}
