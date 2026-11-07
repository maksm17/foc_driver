#include "adc_sense.h"

#include <math.h>

#include "config.h"

#define KELVIN_AT_0C 273.15f

float adc_to_vbus(uint16_t raw) 
{
    float u_adc = (float)raw * (ADC_VREF / (float)ADC_MAX_COUNT);
    return u_adc * ((VBUS_R_TOP + VBUS_R_BOT) / VBUS_R_BOT);
}

bool adc_to_temp(uint16_t raw, float *temp_c)
{
    if (raw < NTC_RAW_MIN || raw > NTC_RAW_MAX) {
        return false;
    }

    // ratiometric: divider supply = ADC reference, so VREF cancels out
    float r_ntc = NTC_R_PULLUP * (float)raw / (float)(ADC_MAX_COUNT - raw);

    float inv_t = 1.0f / NTC_T25_K + logf(r_ntc / NTC_R25) / NTC_BETA;
    *temp_c = 1.0f / inv_t - KELVIN_AT_0C;
    return true;
}
