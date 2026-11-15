#include "adc.h"
#include "adc_sense.h"
#include "config.h"
#include "main.h"

#include <math.h>
#include <stddef.h>

/*
Adc measure is trigerred by timer 20kHz.
Measurement is done always in the middle of the pwm period, because low side mosfets are used then.
When the measurement is done ADC2 (longer one) is calling the interrupt.
Results are stored in the injected registers, and are ready to read straight from them.
*/

extern ADC_HandleTypeDef hadc1; // measure I_A and I_B
extern ADC_HandleTypeDef hadc2; // measure I_C, VBUS, NTC

// written only by ISR; 16/32-bit reads are atomic on Cortex-M4
static volatile uint16_t vbus_raw;
static volatile uint16_t ntc_raw;
static volatile uint32_t sample_count; // ~20000 per second while TIM1 runs

static volatile uint16_t cur_raw[ADC_PHASES];
static volatile float cur_amps[ADC_PHASES];
static volatile float cur_offset[ADC_PHASES] = {
    ADC_CUR_OFFSET_NOMINAL, ADC_CUR_OFFSET_NOMINAL, ADC_CUR_OFFSET_NOMINAL
};

static volatile uint32_t cal_left; // > 0: ISR adds samples to cal_sum
static volatile uint32_t cal_sum[ADC_PHASES];
static bool calibrated;

#define STAT_REF ((int32_t)ADC_CUR_OFFSET_NOMINAL) // sums of (raw - ref): small numbers, no float precision loss

static volatile uint32_t stat_left; // > 0: ISR collects noise statistics
static volatile int32_t stat_sum[ADC_PHASES];
static volatile uint64_t stat_sum_sq[ADC_PHASES]; // 1024 * 4095^2 does not fit in 32 bits
static volatile uint16_t stat_min[ADC_PHASES];
static volatile uint16_t stat_max[ADC_PHASES];

static volatile adc_callback_t sample_callback; // set by a higher layer, adc does not know what it does

mod_status_t adc_init(void)
{
    // calibration only works while ADC is disabled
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

    ADC2->ISR = ADC_ISR_JEOS; // clear an old flag before enabling
    ADC2->IER |= ADC_IER_JEOSIE; // last step: from here the ISR can run
    return MOD_OK;
}

void ADC1_2_IRQHandler(void) // overrides weak symbol from startup file, name must match exactly
{
    if ((ADC2->ISR & ADC_ISR_JEOS) != 0U) // vector shared by ADC1 and ADC2
    {
        ADC2->ISR = ADC_ISR_JEOS; // write 1 to clear; '=' not '|=', which would clear all flags

        // ADC1 has 2 conversions, ADC2 has 3: when ADC2 is done, ADC1 is done too
        uint16_t raw[ADC_PHASES] = {
            (uint16_t)ADC1->JDR1, // I_A
            (uint16_t)ADC1->JDR2, // I_B
            (uint16_t)ADC2->JDR1, // I_C
        };
        vbus_raw = (uint16_t)ADC2->JDR2;
        ntc_raw = (uint16_t)ADC2->JDR3;

        for (uint32_t i = 0U; i < ADC_PHASES; i++)
        {
            cur_raw[i] = raw[i];
            cur_amps[i] = adc_to_amps(raw[i], cur_offset[i]);
            if (cal_left > 0U)
            {
                cal_sum[i] += raw[i];
            }
            if (stat_left > 0U)
            {
                int32_t d = (int32_t)raw[i] - STAT_REF;
                stat_sum[i] += d;
                stat_sum_sq[i] += (uint64_t)(d * d);
                if (raw[i] < stat_min[i])
                {
                    stat_min[i] = raw[i];
                }
                if (raw[i] > stat_max[i])
                {
                    stat_max[i] = raw[i];
                }
            }
        }
        if (cal_left > 0U)
        {
            cal_left--;
        }
        if (stat_left > 0U)
        {
            stat_left--;
        }

        sample_count++;

        adc_callback_t cb = sample_callback; // one read: cannot change between the check and the call
        if (cb != NULL)
        {
            cb();
        }
    }
}

void adc_set_callback(adc_callback_t cb)
{
    sample_callback = cb;
}

mod_status_t adc_calibrate_offsets(void)
{
    if (sample_count == 0U)
    {
        return MOD_FAIL;
    }

    for (uint32_t i = 0U; i < ADC_PHASES; i++)
    {
        cal_sum[i] = 0U;
    }
    cal_left = ADC_CAL_SAMPLES; // last: from here the ISR starts summing

    uint32_t start = HAL_GetTick();
    while (cal_left > 0U)
    {
        if (HAL_GetTick() - start > ADC_CAL_TIMEOUT_MS)
        {
            cal_left = 0U;
            return MOD_FAIL;
        }
    }

    float avg[ADC_PHASES];
    for (uint32_t i = 0U; i < ADC_PHASES; i++)
    {
        avg[i] = (float)cal_sum[i] / (float)ADC_CAL_SAMPLES;
        float dev = avg[i] - ADC_CUR_OFFSET_NOMINAL; // check that the measured offset is not too far from the nominal value, which would indicate a problem with the measurement
        if (dev > ADC_CUR_OFFSET_TOL || dev < -ADC_CUR_OFFSET_TOL)
        {
            return MOD_FAIL; // keep old offsets
        }
    }

    for (uint32_t i = 0U; i < ADC_PHASES; i++)
    {
        cur_offset[i] = avg[i];
    }
    calibrated = true;
    return MOD_OK;
}

mod_status_t adc_noise_stats(adc_noise_t out[ADC_PHASES])
{
    if (sample_count == 0U)
    {
        return MOD_FAIL;
    }

    for (uint32_t i = 0U; i < ADC_PHASES; i++)
    {
        stat_sum[i] = 0;
        stat_sum_sq[i] = 0U;
        stat_min[i] = UINT16_MAX;
        stat_max[i] = 0U;
    }
    stat_left = ADC_STAT_SAMPLES; // last: from here the ISR starts collecting

    uint32_t start = HAL_GetTick();
    while (stat_left > 0U)
    {
        if (HAL_GetTick() - start > ADC_CAL_TIMEOUT_MS)
        {
            stat_left = 0U;
            return MOD_FAIL;
        }
    }

    const float n = (float)ADC_STAT_SAMPLES;
    for (uint32_t i = 0U; i < ADC_PHASES; i++)
    {
        float mean_d = (float)stat_sum[i] / n;
        float var = (float)stat_sum_sq[i] / n - mean_d * mean_d; // mean of squares - square of mean
        out[i].mean = (float)STAT_REF + mean_d;
        out[i].stddev = (var > 0.0f) ? sqrtf(var) : 0.0f; // var < 0 only from rounding
        out[i].min = stat_min[i];
        out[i].max = stat_max[i];
    }
    return MOD_OK;
}

bool adc_offsets_calibrated(void)
{
    return calibrated;
}

void adc_currents(float amps[ADC_PHASES])
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq(); // copy all 3 from the same ISR sample
    for (uint32_t i = 0U; i < ADC_PHASES; i++)
    {
        amps[i] = cur_amps[i];
    }
    __set_PRIMASK(primask);
}

void adc_raw_currents(uint16_t raw[ADC_PHASES])
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    for (uint32_t i = 0U; i < ADC_PHASES; i++)
    {
        raw[i] = cur_raw[i];
    }
    __set_PRIMASK(primask);
}

float adc_current_offset(uint32_t phase)
{
    return (phase < ADC_PHASES) ? cur_offset[phase] : 0.0f;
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

/* Register legend: RM0440 Rev 9 (datasheets/), chapter 21 ADC
 * ADC2->ISR   p. 677  status flags, JEOS = sequence done (write 1 to clear)
 * ADC2->IER   p. 679  interrupt enables, JEOSIE = interrupt after the sequence
 * ADCx->JDRy  p. 701  result of conversion y in the injected sequence
 *                     ADC1: JDR1 = I_A, JDR2 = I_B; ADC2: JDR1 = I_C, JDR2 = VBUS, JDR3 = NTC
 * PRIMASK     core register (ARM DDI 0403, Ctrl+F "PRIMASK"): 1 = all maskable interrupts blocked (__disable_irq)
 */
