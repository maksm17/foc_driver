#include "adc_sense.h"
#include "config.h"

#include <math.h>

#define KELVIN_AT_0C 273.15f

/*
Functions to convert raw adc readings to physical values as a vbus or temperature.
Vbus is measured with a resistor divider.
Temperature is measured with a NTC thermistor in a voltage divider with a pullup resistor.
*/

float adc_to_vbus(uint16_t raw)
{
    float u_adc = (float)raw * (ADC_VREF / (float)ADC_MAX_COUNT);
    return u_adc * ((VBUS_R_TOP + VBUS_R_BOT) / VBUS_R_BOT); // undo the divider
}

float adc_to_amps(uint16_t raw, float offset)
{
    return ((float)raw - offset) * AMPS_PER_LSB; // no minus: CSA inverts, but + current flows up the shunt (measured 2026-11-15)
}

bool adc_to_temp(uint16_t raw, float *temp_c)
{
    if (raw < NTC_RAW_MIN || raw > NTC_RAW_MAX) {
        return false;
    }

    //divider supply = ADC reference, so VREF cancels out
    float r_ntc = NTC_R_PULLUP * (float)raw / (float)(ADC_MAX_COUNT - raw);

    // Beta formula: 1/T = 1/T25 + ln(R/R25) / B, T in kelvin
    float inv_t = 1.0f / NTC_T25_K + logf(r_ntc / NTC_R25) / NTC_BETA;
    *temp_c = 1.0f / inv_t - KELVIN_AT_0C;
    return true;
}
