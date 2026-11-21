#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

#include "status.h"

typedef enum {
    MOTOR_START_OK,
    MOTOR_START_TRIPPED,    // latched fault, run 'fault clear'
    MOTOR_START_LIMITS,     // VBUS or temperature out of range
    MOTOR_START_DRV_OFF,    // run 'drv on'
    MOTOR_START_NOT_CAL,    // run 'cur cal'
    MOTOR_START_ENCODER,    // bad encoder frame
} motor_start_t;

mod_status_t motor_init(void);
motor_start_t motor_start(void); // MOE = 1 only if every check passes; refs start at 0
void motor_stop(void);           // MOE = 0, DRV stays on, nothing latched
void motor_set_current_ref(float id, float iq); // [A], clamped to CUR_REF_MAX; switches to current mode

// open loop, no encoder, no PI: voltage vd [V] along the electrical angle theta_el [counts]
void motor_set_voltage(float vd, uint16_t theta_el); // vd clamped to CAL_VD_MAX; switches to voltage mode
// open loop rotating field: the ISR advances theta by itself; speed clamped to SPIN_MAX_DEG_S, negative = backwards
void motor_spin(float vd, int32_t deg_el_per_s);

// last good encoder angle [counts mech], updated by the ISR only while MOE = 1
uint16_t motor_mech_angle(void);

#endif // MOTOR_H
