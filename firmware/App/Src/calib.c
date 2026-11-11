#include "calib.h"

#include "angle.h"
#include "board.h"
#include "config.h"
#include "motor.h"
#include "pwm.h"
#include "protection.h"

static calib_state_t state;
static calib_err_t err;
static calib_result_t result;
static float vd;
static motor_start_t start_reason;
static uint32_t t_start;   // [ms] when the current state began
static angle_track_t track;
static uint32_t field;       // [counts el] field angle since the sweep began, unwrapped
static bool counting;        // lead-in turn done, measuring
static bool measured;
static uint16_t mech_start;  // [counts mech] where measuring began
static uint32_t field_start;
static int32_t moved;        // [counts mech] rotor motion while measuring, signed
static uint32_t field_moved; // [counts el] field motion while measuring
static calib_result_t fwd;   // sweep results, compared at the end
static calib_result_t bwd;

#define SWEEP_MS   ((uint32_t)CAL_TURNS * CAL_TURN_MS)
#define OFFSET_TOL ((int32_t)(CAL_OFFSET_TOL_DEG * ANGLE_COUNTS / 360U)) // [counts el]

static void enter(calib_state_t s)
{
    state = s;
    t_start = board_millis();
}

static void fail(calib_err_t e)
{
    motor_stop(); // MOE = 0 first, then report
    err = e;
    state = CALIB_ERROR;
}

/* One sweep: field angle from time (field_dir +1 up, -1 down), then hold at 0. Pole pairs are measured
 * between two points in motion (after a lead-in turn and at the end), so friction lag is the same at both. */
static bool sweep(uint32_t elapsed, int8_t field_dir)
{
    angle_track_update(&track, motor_mech_angle()); // rotor follows the field set in earlier passes

    if (elapsed < SWEEP_MS)
    {
        if (!counting && field >= ANGLE_COUNTS)
        {
            counting = true;
            mech_start = track.raw;
            angle_track_init(&track, mech_start);
            field_start = field;
        }
        field = elapsed * ANGLE_COUNTS / CAL_TURN_MS;
        uint32_t theta = (field_dir > 0) ? field : 0U - field; // unsigned wrap, masked below
        motor_set_voltage(vd, (uint16_t)(theta & ANGLE_MASK));
        return false;
    }
    if (!measured)
    {
        measured = true;
        moved = track.turns * (int32_t)ANGLE_COUNTS + ((int32_t)track.raw - (int32_t)mech_start);
        field_moved = counting ? field - field_start : 0U;
    }
    motor_set_voltage(vd, 0U); // whole turns = back at theta 0, hold it
    return elapsed >= SWEEP_MS + CAL_ALIGN_MS;
}

// rotor motion -> direction, pole pairs, offset; false = err set
static bool evaluate(calib_result_t *r, int8_t field_dir)
{
    uint32_t abs_moved = (uint32_t)(moved > 0 ? moved : -moved);
    if (field_moved == 0U || abs_moved * 2U * CAL_POLES_MAX < field_moved) // would be > 2x the max pole pairs
    {
        err = CALIB_ERR_NO_MOVE;
        return false;
    }
    r->dir = ((moved > 0) == (field_dir > 0)) ? 1 : -1; // encoder agrees with the field = +1

    float pairs = (float)field_moved / (float)abs_moved;
    uint32_t p = (uint32_t)(pairs + 0.5f);
    float frac = pairs - (float)p;
    if (p < CAL_POLES_MIN || p > CAL_POLES_MAX || frac > CAL_POLES_TOL || frac < -CAL_POLES_TOL)
    {
        err = CALIB_ERR_POLES;
        return false;
    }
    r->pole_pairs = p;
    r->el_offset = angle_elec(track.raw, p, 0U, r->dir); // same formula as the ISR: here el angle must read 0
    return true;
}

// both sweeps must agree; offset = middle of the two (friction pulls each one back the way it came)
static bool combine(void)
{
    int32_t diff = angle_diff(bwd.el_offset, fwd.el_offset);
    if (bwd.pole_pairs != fwd.pole_pairs || bwd.dir != fwd.dir || diff > OFFSET_TOL || diff < -OFFSET_TOL)
    {
        err = CALIB_ERR_MISMATCH;
        return false;
    }
    result.pole_pairs = fwd.pole_pairs;
    result.dir = fwd.dir;
    result.el_offset = (uint16_t)(((int32_t)fwd.el_offset + diff / 2) & (int32_t)ANGLE_MASK);
    result.valid = true; // last: the result is complete
    return true;
}

static void sweep_begin(calib_state_t s)
{
    field = 0U;
    counting = false;
    measured = false;
    angle_track_init(&track, motor_mech_angle());
    enter(s);
}

static bool running(void)
{
    return state == CALIB_ALIGN || state == CALIB_FORWARD || state == CALIB_BACKWARD;
}

mod_status_t calib_init(void)
{
    state = CALIB_IDLE;
    err = CALIB_ERR_NONE;
    result.valid = false;
    return MOD_OK;
}

bool calib_start(float vd_set)
{
    if (running())
    {
        return false;
    }
    result.valid = false; // old result dies the moment a new run starts
    err = CALIB_ERR_NONE;
    vd = vd_set;

    start_reason = motor_start();
    if (start_reason != MOTOR_START_OK)
    {
        err = CALIB_ERR_START;
        state = CALIB_ERROR;
        return false;
    }
    motor_set_voltage(vd, 0U);
    enter(CALIB_ALIGN);
    return true;
}

void calib_abort(void)
{
    if (running())
    {
        fail(CALIB_ERR_ABORTED);
    }
}

void calib_poll(void)
{
    if (!running())
    {
        return;
    }
    if (protection_tripped() != 0U) // ISR already set MOE = 0, we only stop the recipe
    {
        fail(CALIB_ERR_TRIPPED);
        return;
    }
    if (!pwm_outputs_enabled()) // someone ran 'motor off'
    {
        fail(CALIB_ERR_ABORTED);
        return;
    }

    uint32_t elapsed = board_millis() - t_start; // correct across the 32-bit wrap

    switch (state)
    {
    case CALIB_ALIGN:
        if (elapsed >= CAL_ALIGN_MS)
        {
            sweep_begin(CALIB_FORWARD);
        }
        break;

    case CALIB_FORWARD:
        if (sweep(elapsed, 1))
        {
            if (!evaluate(&fwd, 1))
            {
                fail(err);
                return;
            }
            sweep_begin(CALIB_BACKWARD);
        }
        break;

    case CALIB_BACKWARD:
        if (sweep(elapsed, -1))
        {
            if (!evaluate(&bwd, -1) || !combine())
            {
                fail(err);
                return;
            }
            motor_stop();
            state = CALIB_DONE;
        }
        break;

    default:
        break;
    }
}

calib_state_t calib_state(void)
{
    return state;
}

calib_err_t calib_error(void)
{
    return err;
}

motor_start_t calib_start_reason(void)
{
    return start_reason;
}

calib_result_t calib_result(void)
{
    return result;
}
