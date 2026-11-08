#include "pwm.h"

#include "config.h"
#include "main.h"

extern TIM_HandleTypeDef htim1;

mod_status_t pwm_init(void)
{
    if (TIM1->ARR != PWM_ARR) 
    {
        return MOD_FAIL;
    } 

    TIM1->BDTR &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE); // Disable main output and automatic output

    TIM1->CCR1 = 0U; // initial duty cycle for channel 1
    TIM1->CCR2 = 0U; // initial duty cycle for channel 2
    TIM1->CCR3 = 0U; // initial duty cycle for channel 3
    TIM1->CCR4 = PWM_ARR - 1U; // top of the timer triangle waveform; point of trigger for ADC conversion
    TIM1->EGR = TIM_EGR_UG; // update registers with new values

    if (HAL_TIM_Base_Start(&htim1) != HAL_OK) // start the timer
    {
        return MOD_FAIL;
    }
    return MOD_OK;
}
