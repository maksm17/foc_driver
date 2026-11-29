#ifndef ADC_H
#define ADC_H

#include <stdbool.h>
#include <stdint.h>

#include "status.h"

mod_status_t adc_init(void); // calibrate, initialize adc, wait for trigger from timer, return status

uint16_t adc_raw_vbus(void); // read raw adc value for bus voltage
uint16_t adc_raw_ntc(void); // read raw adc value for temperature sensor

uint32_t adc_sample_count(void); // number of samples taken since boot

#define ADC_PHASES 3U // index 0 = A, 1 = B, 2 = C

// needs DRV awake (CSA works only with ENABLE = 1) and MOE = 0 (no current); blocks ~51 ms
mod_status_t adc_calibrate_offsets(void);
bool adc_offsets_calibrated(void); // false until the first successful calibration

void adc_currents(float amps[ADC_PHASES]); // latest phase currents [A]
void adc_raw_currents(uint16_t raw[ADC_PHASES]);
float adc_current_offset(uint32_t phase); // [LSB]

typedef struct {
    float mean;   // [LSB] average raw value
    float stddev; // [LSB] noise
    uint16_t min; // [LSB] raw
    uint16_t max; // [LSB] raw
} adc_noise_t;

// collect ADC_STAT_SAMPLES samples per phase (works with MOE = 0 or 1); blocks ~51 ms
mod_status_t adc_noise_stats(adc_noise_t out[ADC_PHASES]);

typedef void (*adc_callback_t)(void);
void adc_set_callback(adc_callback_t cb); // cb runs inside the ADC ISR after every sample: keep it short

#endif // ADC_H
