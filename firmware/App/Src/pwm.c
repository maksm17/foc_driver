#include "pwm.h"

#include "config.h"
#include "main.h"

extern TIM_HandleTypeDef htim1;

// TIM1 = PWM for the 3 phases (center-aligned, 20 kHz) and ADC trigger (CH4).
// Started with outputs off (MOE = 0); only an explicit command turns the bridge on.

mod_status_t pwm_init(void)
{
    if (TIM1->ARR != PWM_ARR) // CubeMX and config.h must agree, else CCR4 and duty math are wrong
    {
        return MOD_FAIL;
    }

    TIM1->BDTR &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE); // AOE = 1 would turn MOE on by itself = bridge on without a command

    TIM1->CCR1 = 0U; // CH1 = phase C
    TIM1->CCR2 = 0U; // CH2 = phase B
    TIM1->CCR3 = 0U; // CH3 = phase A
    TIM1->CCR4 = PWM_ARR - 1U; // ADC trigger near the top of the triangle: low-side FETs on, shunts see the current
    TIM1->EGR = TIM_EGR_UG; // load CCRx now, otherwise they wait for the next update event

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

/* ---------------------------------------------------------------------------------------------
 * Register legend
 * Doc: RM0440 Rev 9, datasheets/rm0440-...pdf, p. = page in the footer (= PDF page)
 *
 * TIM1->ARR           29.6.14     p. 1263   period: counter goes 0 -> ARR -> 0
 * TIM1->BDTR          29.6.20     p. 1267   MOE = main switch of all PWM outputs; AOE = auto MOE on
 * TIM1->CCR1..CCR3    29.6.16..18 p. 1264   duty of each phase (compare value)
 * TIM1->CCR4          29.6.19     p. 1266   ADC trigger point
 * TIM1->EGR           29.6.6      p. 1248   UG = force an update now (loads preloaded values)
 *
 * Chapter 29 Advanced-control timers (TIM1/TIM8/TIM20), p. 1144.
 * --------------------------------------------------------------------------------------------- */
