#include "adc.h"

#include "main.h"

extern ADC_HandleTypeDef hadc1; 
extern ADC_HandleTypeDef hadc2;

// written only by ISR; 16/32-bit reads are atomic on Cortex-M4
static volatile uint16_t vbus_raw;
static volatile uint16_t ntc_raw;
static volatile uint32_t sample_count; // ~20000 per second if TIM1 triggers arrive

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
    ADC2->ISR = ADC_ISR_JEOS; // drop stale flag before enabling
    ADC2->IER |= ADC_IER_JEOSIE; // last step, like uart_init()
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
