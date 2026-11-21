#ifndef CALIB_H
#define CALIB_H

#include <stdbool.h>
#include <stdint.h>

#include "motor.h"
#include "params.h"
#include "status.h"

typedef enum {
    CALIB_IDLE,
    CALIB_ALIGN,
    CALIB_FORWARD,
    CALIB_BACKWARD,
    CALIB_DONE,
    CALIB_ERROR,
} calib_state_t;

typedef enum {
    CALIB_ERR_NONE,
    CALIB_ERR_START,     // motor_start refused (see motor_start_t)
    CALIB_ERR_TRIPPED,   // protection tripped during the run
    CALIB_ERR_ENCODER,   // bad encoder frame
    CALIB_ERR_NO_MOVE,   // rotor did not follow the field
    CALIB_ERR_POLES,     // pole pairs not close to an integer or out of range
    CALIB_ERR_MISMATCH,  // forward and backward results disagree
    CALIB_ERR_ABORTED,   // calib_abort()
    CALIB_ERR_CONFIG,    // measured pole pairs != MOTOR_POLE_PAIRS, result not given to the motor
} calib_err_t;

typedef struct {
    uint32_t pole_pairs;
    int8_t dir;          // +1 or -1
    uint16_t el_offset;  // [counts] electrical
    bool valid;
} calib_result_t;

// raw numbers of the last sweep, to see why a run failed
typedef struct {
    calib_state_t failed_in; // CALIB_IDLE if nothing failed yet
    uint32_t field_moved;    // [counts el] field motion while measuring
    int32_t moved;           // [counts mech] rotor motion while measuring, signed
    uint16_t fwd_offset;     // [counts el] per sweep, before averaging
    uint16_t bwd_offset;
} calib_debug_t;

mod_status_t calib_init(void);
bool calib_start(float vd);  // false if already running; vd clamped by motor_set_voltage
void calib_abort(void);
void calib_poll(void);       // call every app_loop pass, never blocks

calib_state_t calib_state(void);
calib_err_t calib_error(void);
motor_start_t calib_start_reason(void); // why motor_start refused, for CALIB_ERR_START
calib_result_t calib_result(void);  // valid only after CALIB_DONE
calib_debug_t calib_debug(void);

// tau of a current decay recorded by motor_decay_*: three equal windows of the decay, so the unknown end level
// (dead time pulls it below 0) cancels. false = start current < LM_MIN_A or the shape is not a decay
bool calib_decay_tau(const float i[LM_LEN], float ts, float *tau, float *i_start);

// encoder error vs. shaft position, 2^CAL_CURVE_BITS bins per mech turn, valid after CALIB_DONE
bool calib_curve_ok(void);
// [counts el] err = encoder error relative to the calibrated offset, lag = friction lag; false = no data in bin
bool calib_curve(uint32_t bin, int32_t *err_el, int32_t *lag_el);

typedef enum {
    CALIB_SAVE_OK,
    CALIB_SAVE_NO_RESULT, // no finished 'calib start' in this power-up
    CALIB_SAVE_MOTOR_ON,  // Flash erase stalls the CPU and the ISR: MOE must be 0
    CALIB_SAVE_FLASH,     // see params_status_t
} calib_save_t;

// offset, dir and curve to Flash; *flash = detail for CALIB_SAVE_FLASH
calib_save_t calib_save(params_status_t *flash);
bool calib_from_flash(void);            // result was loaded at start-up, not measured now
params_status_t calib_flash_status(void); // what the start-up load found

#endif // CALIB_H
