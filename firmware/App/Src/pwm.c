#include "pwm.h"

#include "config.h"
#include "main.h"

extern TIM_HandleTypeDef htim1;

mod_status_t pwm_init(void)
{
    if (TIM1->ARR != PWM_ARR) // CubeMX and config.h must agree, else CCR4 and duty math are wrong
    {
        return MOD_FAIL;
    } 

    TIM1->BDTR &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE); // AOE=1 would set MOE by hardware at next update = bridge on without command

    TIM1->CCR1 = 0U; // CH1 = phase C 
    TIM1->CCR2 = 0U; // CH2 = phase B
    TIM1->CCR3 = 0U; // CH3 = phase A
    TIM1->CCR4 = PWM_ARR - 1U; // top of the timer triangle waveform; point of trigger for ADC conversion
    TIM1->EGR = TIM_EGR_UG; // CCRx are preloaded: without UG new values wait for the first update event

    if (HAL_TIM_Base_Start(&htim1) != HAL_OK) // from now TRGO2 triggers ADC every PWM period
    {
        return MOD_FAIL;
    }
    return MOD_OK;
}

void pwm_outputs_off(void)
{
    TIM1->BDTR &= ~TIM_BDTR_MOE; // all PWM outputs off; must happen before DRV_EN = 0
}
