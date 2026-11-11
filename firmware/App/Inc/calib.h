#ifndef CALIB_H
#define CALIB_H

#include <stdbool.h>
#include <stdint.h>

#include "motor.h"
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
} calib_err_t;

typedef struct {
    uint32_t pole_pairs;
    int8_t dir;          // +1 or -1
    uint16_t el_offset;  // [counts] electrical
    bool valid;
} calib_result_t;

mod_status_t calib_init(void);
bool calib_start(float vd);  // false if already running; vd clamped by motor_set_voltage
void calib_abort(void);
void calib_poll(void);       // call every app_loop pass, never blocks

calib_state_t calib_state(void);
calib_err_t calib_error(void);
motor_start_t calib_start_reason(void); // why motor_start refused, for CALIB_ERR_START
calib_result_t calib_result(void);  // valid only after CALIB_DONE

#endif // CALIB_H
