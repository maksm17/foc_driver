#include "adc.h"

#include "main.h"

extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;

// ADC1 + ADC2 injected groups, started by TIM1 (TRGO2) once per PWM period.
// The ISR keeps the latest VBUS and NTC readings (later also the phase currents).

// written only by ISR; 16/32-bit reads are atomic on Cortex-M4
static volatile uint16_t vbus_raw;
static volatile uint16_t ntc_raw;
static volatile uint32_t sample_count; // ~20000 per second while TIM1 runs

mod_status_t adc_init(void)
{
    // calibration only works while ADC is disabled, i.e. before any start
    if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK ||
        HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED) != HAL_OK)
    {
        return MOD_FAIL;
    }

    // enable + arm injected group; conversions start only on TIM1 TRGO2
    if (HAL_ADCEx_InjectedStart(&hadc1) != HAL_OK ||
        HAL_ADCEx_InjectedStart(&hadc2) != HAL_OK)
    {
        return MOD_FAIL;
    }

    // one interrupt per sequence, from ADC2 (its sequence is the longer one);
    // not InjectedStart_IT: with EOC_SINGLE_CONV it would fire after every conversion
    ADC2->ISR = ADC_ISR_JEOS; // clear an old flag before enabling
    ADC2->IER |= ADC_IER_JEOSIE; // last step: from here the ISR can run
    return MOD_OK;
}

void ADC1_2_IRQHandler(void) // overrides weak symbol from startup file, name must match exactly
{
    if ((ADC2->ISR & ADC_ISR_JEOS) != 0U) // vector shared by ADC1 and ADC2
    {
        ADC2->ISR = ADC_ISR_JEOS; // write 1 to clear; '=' not '|=', which would clear all flags
        vbus_raw = (uint16_t)ADC2->JDR2;
        ntc_raw = (uint16_t)ADC2->JDR3;
        sample_count++;
    }
}

uint16_t adc_raw_vbus(void)
{
    return vbus_raw;
}

uint16_t adc_raw_ntc(void)
{
    return ntc_raw;
}

uint32_t adc_sample_count(void)
{
    return sample_count;
}

/* ---------------------------------------------------------------------------------------------
 * Register legend
 * Doc: RM0440 Rev 9, datasheets/rm0440-...pdf, p. = page in the footer (= PDF page)
 *
 * ADC2->ISR    21.7.1   p. 677   status flags; JEOS = injected sequence done (write 1 to clear)
 * ADC2->IER    21.7.2   p. 679   interrupt enables; JEOSIE = interrupt after the injected sequence
 * ADC2->JDRy   21.7.18  p. 701   result of injected conversion y (JDR2 = VBUS, JDR3 = NTC)
 *
 * Chapter 21 Analog-to-digital converters (ADC), p. 591.
 * --------------------------------------------------------------------------------------------- */
