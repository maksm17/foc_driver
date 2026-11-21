#ifndef MOTOR_H
#define MOTOR_H

#include <stdbool.h>
#include <stdint.h>

#include "config.h"
#include "status.h"

typedef enum {
    MOTOR_START_OK,
    MOTOR_START_TRIPPED,    // latched fault, run 'fault clear'
    MOTOR_START_LIMITS,     // VBUS or temperature out of range
    MOTOR_START_DRV_OFF,    // run 'drv on'
    MOTOR_START_NOT_CAL,    // run 'cur cal'
    MOTOR_START_ENCODER,    // bad encoder frame
} motor_start_t;

typedef struct {
    float id, iq; // [A] measured
    float vd, vq; // [V] PI output
    float w_mech; // [rad/s] shaft speed (PLL), + = direction of + iq once calibrated, any mode with MOE = 1
    float pos_mech; // [rad] shaft position with turns, counted from the last 'motor on'; encoder modes only
    float i2t_fill;  // 0..1 = winding heat model, 1 = full
    float i_allowed; // [A] current |i| limit now (I2t)
} motor_dq_t;

mod_status_t motor_init(void);
motor_start_t motor_start(void); // MOE = 1 only if every check passes; refs start at 0
void motor_stop(void);           // MOE = 0, DRV stays on, nothing latched
void motor_set_current_ref(float id, float iq); // [A], clamped to CUR_REF_MAX; switches to current mode

// open loop, no encoder, no PI: voltage vd [V] along the electrical angle theta_el [counts]
void motor_set_voltage(float vd, uint16_t theta_el); // vd clamped to CAL_VD_MAX; switches to voltage mode
// open loop rotating field: the ISR advances theta by itself; speed clamped to SPIN_MAX_DEG_S, negative = backwards
void motor_spin(float vd, int32_t deg_el_per_s);

// encoder angle + calibrated offset, q voltage only, no PI; clamped to +-CAL_VD_MAX, negative = other way
void motor_set_vq(float vq);
// calibration result for the ISR; false (nothing changed) if pole_pairs != MOTOR_POLE_PAIRS or dir not +-1
bool motor_set_angle(uint32_t pole_pairs, uint16_t offset, int8_t dir);
bool motor_angle_ok(void); // false = current and vq modes output 0 V
// encoder error table from 'calib curve', 2^CAL_CURVE_BITS bins per mech turn [counts el], interpolated in the ISR
// motor_set_angle clears it (new offset = old table means nothing); loading switches compensation on
bool motor_set_comp(const int16_t table[1U << CAL_CURVE_BITS]); // false if no angle calibration
bool motor_comp_enable(bool on); // false if no table loaded
bool motor_comp_active(void);
motor_dq_t motor_dq(void); // current mode only, filtered ~3 ms, for display

// inductance test: LM_REPS x (vd at 0 deg, then 0 V), phase A recorded around each step and summed
bool motor_decay_start(float vd); // false if MOE = 0 or already running; vd clamped to CAL_VD_MAX
bool motor_decay_busy(void);      // false when done or stopped (trip, 'motor off')
void motor_decay_result(float out[LM_LEN]); // [A] averaged, LM_PRE_SAMPLES before the step, then the decay

// current loop step test: STEP_REPS x (id_ref = lo, then hi) at theta = 0, id and vd recorded around each step
bool motor_step_start(float id_lo, float id_hi); // false if MOE = 0 or a test runs; refs clamped to CUR_REF_MAX
bool motor_step_busy(void);
void motor_step_result(float id[STEP_LEN], float vd[STEP_LEN]); // [A], [V] averaged, step at STEP_PRE_SAMPLES

// MIT position mode: tau = kp (pos_ref - pos) + kd (0 - vel), iq = tau / Kt, limited to CUR_REF_MAX
bool motor_mit_start(float kp, float kd); // holds the current position; false if MOE = 0, no calibration or gains < 0
bool motor_mit_move(float pos_rel);       // [rad] target relative to the start position; false if not in MIT mode
// speed mode = MIT with kp = 0: tau = kd (vel - w); vel clamped to MIT_VEL_MAX_RAD_S
bool motor_vel_start(float kd, float vel); // false if MOE = 0, no calibration or kd < 0

// inertia test: iq for INERTIA_UP_SAMPLES, then 0; speed and iq recorded every INERTIA_DECIM ISR. Rotor must turn freely
bool motor_inertia_start(float iq); // false if MOE = 0, no calibration or already running
bool motor_inertia_busy(void);
void motor_inertia_result(float w[INERTIA_LEN], float iq[INERTIA_LEN]); // [rad/s], [A]

// last good encoder angle [counts mech], updated by the ISR only while MOE = 1
uint16_t motor_mech_angle(void);

#endif // MOTOR_H
