#ifndef ADC_HAL_H
#define ADC_HAL_H

#include "config.h"

void adc_hal_init(void);
void adc_hal_select_avcc(uint8_t mux5_bit, uint8_t mux_low);
bool adc_hal_convert_avcc(uint16_t *adc_out);
bool adc_hal_read_avcc(uint8_t mux5_bit, uint8_t mux_low, uint16_t *adc_out);
void adc_hal_start_cpu_temp(void);
bool adc_hal_finish_cpu_temp(uint16_t *adc_out);
void adc_hal_discard_avcc(void);

#endif /* ADC_HAL_H */
