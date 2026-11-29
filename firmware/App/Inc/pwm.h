#ifndef PWM_H
#define PWM_H

#include <stdbool.h>
#include <stdint.h>

#include "status.h"

mod_status_t pwm_init(void); // initialize timer for PWM with pwm outputs off, return status
void pwm_outputs_off(void); // MOE = 0: all PWM outputs off
void pwm_outputs_on(void);  // MOE = 1: bridge drives the motor; only via motor_start()
bool pwm_outputs_enabled(void); // true = MOE = 1, bridge can drive the motor
void pwm_set_duty(float a, float b, float c); // 0..1 per phase, applied at the next PWM period

typedef struct {
    uint32_t bdtr;
    uint32_t ccer;
    uint32_t ccmr1;
    uint32_t ccmr2;
    uint32_t arr;
    uint32_t ccr_a;
    uint32_t ccr_b;
    uint32_t ccr_c;
} pwm_regs_t;

pwm_regs_t pwm_regs(void); // snapshot of TIM1 registers, for the 'pwm' CLI command

#endif // PWM_H
