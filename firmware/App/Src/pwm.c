#include "pwm.h"

#include "config.h"
#include "main.h"

extern TIM_HandleTypeDef htim1;

#define CCER_PHASE_OUTPUTS (TIM_CCER_CC1E | TIM_CCER_CC1NE | TIM_CCER_CC2E | TIM_CCER_CC2NE | \
                            TIM_CCER_CC3E | TIM_CCER_CC3NE) // high + low side pins of CH1..3

/*
Initialize the PWM timer for the 3 phases (center-aligned, 20 kHz) and ADC trigger (CH4).
Started with outputs off (MOE = 0); only an explicit command turns the bridge on.
*/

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

    TIM1->CCER |= CCER_PHASE_OUTPUTS; // safe while MOE = 0; without these bits MOE = 1 drives nothing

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

void pwm_outputs_on(void)
{
    TIM1->BDTR |= TIM_BDTR_MOE;
}

bool pwm_outputs_enabled(void)
{
    return (TIM1->BDTR & TIM_BDTR_MOE) != 0U;
}

static uint32_t duty_to_ccr(float duty)
{
    if (duty < 0.0f)
    {
        duty = 0.0f;
    }
    if (duty > 1.0f)
    {
        duty = 1.0f;
    }
    return (uint32_t)(duty * (float)PWM_ARR);
}

void pwm_set_duty(float a, float b, float c)
{
    TIM1->CCR3 = duty_to_ccr(a); // CH3 = phase A
    TIM1->CCR2 = duty_to_ccr(b); // CH2 = phase B
    TIM1->CCR1 = duty_to_ccr(c); // CH1 = phase C
}

pwm_regs_t pwm_regs(void)
{
    pwm_regs_t r = {
        .bdtr = TIM1->BDTR,
        .ccer = TIM1->CCER,
        .ccmr1 = TIM1->CCMR1,
        .ccmr2 = TIM1->CCMR2,
        .arr = TIM1->ARR,
        .ccr_a = TIM1->CCR3,
        .ccr_b = TIM1->CCR2,
        .ccr_c = TIM1->CCR1,
    };
    return r;
}

/* Register legend: RM0440 Rev 9 (datasheets/), chapter 29 TIM1
 * TIM1->ARR        p. 1263  period: counter goes 0 -> ARR -> 0
 * TIM1->BDTR       p. 1267  MOE = main switch of PWM outputs, AOE = auto MOE on
 * TIM1->CCR1..3    p. 1264  duty of each phase (CH1 = C, CH2 = B, CH3 = A)
 * TIM1->CCR4       p. 1266  ADC trigger point
 * TIM1->CCER       p. 1258  CCxE / CCxNE = per-pin output switch
 *                  (high / low side); pin works only if CCxE/CCxNE = 1 AND MOE = 1 (table "Output control bits")
 * TIM1->EGR        p. 1248  UG = load waiting CCR values now
 */
