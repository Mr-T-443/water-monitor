#include "adc_hal.h"

#ifdef __AVR__
#include <avr/io.h>

#define ADC_REF_AVCC    (1U << REFS0)
#define ADC_REF_INT256  ((1U << REFS1) | (1U << REFS0))

static bool adc_convert_once(uint16_t *adc_out) {
    ADCSRA |= (1U << ADSC);
    uint16_t guard = 2000U;
    while ((ADCSRA & (1U << ADSC)) && --guard > 0U) {
        /* Bounded wait (~104 us at 125 kHz ADC clock) */
    }
    if (ADCSRA & (1U << ADSC)) {
        ADCSRA &= (uint8_t)~(1U << ADEN);
        ADCSRA |= (1U << ADEN);
        return false;
    }
    *adc_out = ADC;
    return true;
}

static void adc_park_avcc(uint8_t mux5_bit, uint8_t mux_low) {
    if (mux5_bit) {
        ADCSRB |= (1U << MUX5);
    } else {
        ADCSRB &= (uint8_t)~(1U << MUX5);
    }
    ADMUX = (uint8_t)(ADC_REF_AVCC | (mux_low & 0x1FU));
}

void adc_hal_init(void) {
    // Prescaler 128 -> 125 kHz ADC clock @ 16 MHz; park reference on AVCC (5.0 V)
    adc_park_avcc(0U, 0U);
    ADCSRA = (1U << ADEN) | (1U << ADPS2) | (1U << ADPS1) | (1U << ADPS0);
    uint16_t dummy = 0U;
    (void)adc_convert_once(&dummy);
}

void adc_hal_select_avcc(uint8_t mux5_bit, uint8_t mux_low) {
    adc_park_avcc(mux5_bit, mux_low);
}

bool adc_hal_convert_avcc(uint16_t *adc_out) {
    return adc_convert_once(adc_out);
}

bool adc_hal_read_avcc(uint8_t mux5_bit, uint8_t mux_low, uint16_t *adc_out) {
    adc_park_avcc(mux5_bit, mux_low);
    return adc_convert_once(adc_out);
}

void adc_hal_discard_avcc(void) {
    adc_park_avcc(0U, 0U);
    uint16_t discard = 0U;
    (void)adc_convert_once(&discard);
}

void adc_hal_start_cpu_temp(void) {
    ADCSRB |= (1U << MUX5);
    ADMUX = (uint8_t)(ADC_REF_INT256 | ADC_CH_CPU_TEMP);
}

static bool adc_read_cpu_burst(uint16_t *adc_out) {
    uint16_t dummy = 0U;
    if (!adc_convert_once(&dummy)) return false;

    uint16_t sum = 0U;
    for (uint8_t i = 0U; i < CPU_TEMP_BURST_SAMPLES; i++) {
        uint16_t s = 0U;
        if (!adc_convert_once(&s)) return false;
        sum += s;
    }
    *adc_out = (uint16_t)((sum + (CPU_TEMP_BURST_SAMPLES >> 1)) / CPU_TEMP_BURST_SAMPLES);
    return true;
}

bool adc_hal_finish_cpu_temp(uint16_t *adc_out) {
    bool ok = adc_read_cpu_burst(adc_out);
    adc_park_avcc(0U, 0U);
    return ok;
}
#else
void adc_hal_init(void) {}
void adc_hal_select_avcc(uint8_t mux5_bit, uint8_t mux_low) {
    (void)mux5_bit;
    (void)mux_low;
}
bool adc_hal_convert_avcc(uint16_t *adc_out) {
    (void)adc_out;
    return false;
}
bool adc_hal_read_avcc(uint8_t mux5_bit, uint8_t mux_low, uint16_t *adc_out) {
    (void)mux5_bit;
    (void)mux_low;
    (void)adc_out;
    return false;
}
void adc_hal_discard_avcc(void) {}
void adc_hal_start_cpu_temp(void) {}
bool adc_hal_finish_cpu_temp(uint16_t *adc_out) {
    (void)adc_out;
    return false;
}
#endif
