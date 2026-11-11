#ifndef PWM_H
#define PWM_H

#include <stdbool.h>

#include "status.h"

mod_status_t pwm_init(void); // initialize timer for PWM with pwm outputs off, return status
void pwm_outputs_off(void); // MOE = 0: all PWM outputs off
void pwm_outputs_on(void);  // MOE = 1: bridge drives the motor; only via motor_start()
bool pwm_outputs_enabled(void); // true = MOE = 1, bridge can drive the motor
void pwm_set_duty(float a, float b, float c); // 0..1 per phase, applied at the next PWM period

#endif // PWM_H
