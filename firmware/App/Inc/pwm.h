#ifndef PWM_H
#define PWM_H

#include <stdbool.h>

#include "status.h"

mod_status_t pwm_init(void); // initialize timer for PWM with pwm outputs off, return status
void pwm_outputs_off(void); // MOE = 0: all PWM outputs off
bool pwm_outputs_enabled(void); // true = MOE = 1, bridge can drive the motor

#endif // PWM_H
