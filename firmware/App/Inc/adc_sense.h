#ifndef ADC_SENSE_H
#define ADC_SENSE_H

#include <stdbool.h>
#include <stdint.h>

float adc_to_vbus(uint16_t raw); // convert adc reading to bus voltage [V]

float adc_to_amps(uint16_t raw, float offset);

// returns false if NTC has an error
bool adc_to_temp(uint16_t raw, float *temp_c); // convert adc reading to temperature [C]

#endif // ADC_SENSE_H
