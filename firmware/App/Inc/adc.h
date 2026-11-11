#ifndef ADC_H
#define ADC_H

#include <stdint.h>

#include "status.h"

mod_status_t adc_init(void); // calibrate, initialize adc, wait for trigger from timer, return status

uint16_t adc_raw_vbus(void); // read raw adc value for bus voltage
uint16_t adc_raw_ntc(void); // read raw adc value for temperature sensor

uint32_t adc_sample_count(void); // number of samples taken since boot

#endif // ADC_H
