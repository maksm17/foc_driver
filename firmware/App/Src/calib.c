#include "calib.h"

#include <math.h>
#include <string.h>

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
static calib_state_t failed_in;

// encoder error curve: [0] forward sweep, [1] backward; values relative to curve_ref, so they never wrap
#define CURVE_BINS (1U << CAL_CURVE_BITS)
static int32_t curve_sum[2][CURVE_BINS];
static uint16_t curve_n[2][CURVE_BINS];
static uint16_t curve_ref[2];      // [counts el] encoder el - field at the start of measuring
static int8_t curve_dir[2];        // dir guessed from the lead-in turn, checked at the end
static bool curve_ok;
static uint16_t sweep_start_raw;   // [counts mech] where the sweep began
static uint16_t theta_applied;     // [counts el] field angle the rotor is following now
static uint32_t curve_last_ms;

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
    failed_in = state;
    err = e;
    state = CALIB_ERROR;
}

static uint16_t field_error(uint16_t raw, int8_t dir)
{
    return (uint16_t)((angle_elec(raw, MOTOR_POLE_PAIRS, 0U, dir) - theta_applied) & ANGLE_MASK);
}

static void curve_begin(uint32_t k, int8_t field_dir)
{
    int32_t lead = track.turns * (int32_t)ANGLE_COUNTS + ((int32_t)track.raw - (int32_t)sweep_start_raw);
    curve_dir[k] = ((lead > 0) == (field_dir > 0)) ? 1 : -1;
    curve_ref[k] = field_error(track.raw, curve_dir[k]);
}

static void curve_add(uint32_t k, uint32_t elapsed)
{
    if (elapsed == curve_last_ms) // one sample per ms: same weight for every bin, sums cannot overflow
    {
        return;
    }
    curve_last_ms = elapsed;
    uint32_t bin = (uint32_t)track.raw >> (ENC_BITS - CAL_CURVE_BITS);
    if (curve_n[k][bin] < UINT16_MAX)
    {
        curve_sum[k][bin] += angle_diff(field_error(track.raw, curve_dir[k]), curve_ref[k]);
        curve_n[k][bin]++;
    }
}

/* One sweep: field angle from time (field_dir +1 up, -1 down), then hold at 0. Pole pairs are measured
 * between two points in motion (after a lead-in turn and at the end), so friction lag is the same at both. */
static bool sweep(uint32_t elapsed, int8_t field_dir)
{
    angle_track_update(&track, motor_mech_angle()); // rotor follows the field set in earlier passes

    if (elapsed < SWEEP_MS)
    {
        uint32_t k = (field_dir > 0) ? 0U : 1U;
        if (!counting && field >= ANGLE_COUNTS)
        {
            counting = true;
            curve_begin(k, field_dir); // before the re-init: needs the lead-in motion
            mech_start = track.raw;
            angle_track_init(&track, mech_start);
            field_start = field;
        }
        else if (counting)
        {
            curve_add(k, elapsed);
        }
        field = elapsed * ANGLE_COUNTS / CAL_TURN_MS;
        uint32_t theta = (field_dir > 0) ? field : 0U - field; // unsigned wrap, masked below
        theta_applied = (uint16_t)(theta & ANGLE_MASK);
        motor_set_voltage(vd, theta_applied);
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
    sweep_start_raw = motor_mech_angle();
    theta_applied = 0U;
    angle_track_init(&track, sweep_start_raw);
    enter(s);
}

static bool running(void)
{
    return state == CALIB_ALIGN || state == CALIB_FORWARD || state == CALIB_BACKWARD;
}

static bool build_comp(int16_t table[CURVE_BINS]);

static params_calib_t stored; // static: 140 B off the stack
static bool from_flash;
static params_status_t flash_status;

static void restore(void)
{
    flash_status = params_load(&stored);
    if (flash_status != PARAMS_OK)
    {
        return;
    }
    if (stored.pole_pairs != MOTOR_POLE_PAIRS || !motor_set_angle(stored.pole_pairs, stored.el_offset, stored.dir))
    {
        flash_status = PARAMS_BAD_VERSION; // saved for another motor config
        return;
    }
    if (stored.comp_valid == 1U)
    {
        (void)motor_set_comp(stored.comp);
    }
    result.pole_pairs = stored.pole_pairs;
    result.dir = stored.dir;
    result.el_offset = stored.el_offset;
    result.valid = true;
    from_flash = true;
}

mod_status_t calib_init(void)
{
    state = CALIB_IDLE;
    err = CALIB_ERR_NONE;
    result.valid = false;
    from_flash = false;
    restore(); // after motor_init: gives the angle to the motor
    return MOD_OK;
}

calib_save_t calib_save(params_status_t *flash)
{
    if (state != CALIB_DONE || !result.valid || from_flash)
    {
        return CALIB_SAVE_NO_RESULT;
    }
    if (pwm_outputs_enabled())
    {
        return CALIB_SAVE_MOTOR_ON;
    }
    memset(&stored, 0, sizeof(stored));
    stored.pole_pairs = (uint16_t)result.pole_pairs;
    stored.el_offset = result.el_offset;
    stored.dir = result.dir;
    stored.comp_valid = build_comp(stored.comp) ? 1U : 0U;
    *flash = params_save(&stored);
    return (*flash == PARAMS_OK) ? CALIB_SAVE_OK : CALIB_SAVE_FLASH;
}

bool calib_from_flash(void)
{
    return from_flash;
}

params_status_t calib_flash_status(void)
{
    return flash_status;
}

bool calib_start(float vd_set)
{
    if (running())
    {
        return false;
    }
    result.valid = false; // old result dies the moment a new run starts
    from_flash = false;
    err = CALIB_ERR_NONE;
    failed_in = CALIB_IDLE;
    vd = vd_set;
    curve_ok = false;
    for (uint32_t k = 0U; k < 2U; k++)
    {
        for (uint32_t b = 0U; b < CURVE_BINS; b++)
        {
            curve_sum[k][b] = 0;
            curve_n[k][b] = 0U;
        }
    }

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

// The end point holds only the encoder error of that one spot (up to +-55 deg el with an off-center magnet).
// Shift the offset by the mean error over the whole turn, so the angle error is centered on 0 everywhere.
static void center_offset(void)
{
    if (!curve_ok)
    {
        return; // no curve: keep the single-point offset
    }
    int32_t sum = 0;
    int32_t n = 0;
    for (uint32_t b = 0U; b < CURVE_BINS; b++)
    {
        int32_t e;
        int32_t lag;
        if (calib_curve(b, &e, &lag))
        {
            sum += e;
            n++;
        }
    }
    if (n > 0)
    {
        result.el_offset = (uint16_t)(((int32_t)result.el_offset + sum / n) & (int32_t)ANGLE_MASK); // curve now reads around 0
    }
}

// all bins or nothing: a table with holes would correct part of the turn with garbage
static bool build_comp(int16_t table[CURVE_BINS])
{
    for (uint32_t b = 0U; b < CURVE_BINS; b++)
    {
        int32_t e;
        int32_t lag;
        if (!calib_curve(b, &e, &lag))
        {
            return false;
        }
        table[b] = (int16_t)e;
    }
    return true;
}

static void load_comp(void)
{
    static int16_t table[CURVE_BINS];
    if (build_comp(table))
    {
        (void)motor_set_comp(table);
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
            curve_ok = (curve_dir[0] == result.dir) && (curve_dir[1] == result.dir); // the guess used for the curve was right
            center_offset();
            if (!motor_set_angle(result.pole_pairs, result.el_offset, result.dir))
            {
                result.valid = false;
                fail(CALIB_ERR_CONFIG);
                return;
            }
            load_comp();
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

bool calib_decay_tau(const float i[LM_LEN], float ts, float *tau, float *i_start)
{
    float i0 = 0.0f;
    for (uint32_t k = 0U; k < LM_PRE_SAMPLES; k++)
    {
        i0 += i[k];
    }
    i0 /= (float)LM_PRE_SAMPLES;
    *i_start = i0;
    if (i0 < LM_MIN_A)
    {
        return false;
    }

    uint32_t k0 = LM_PRE_SAMPLES;
    while (k0 < LM_LEN && i[k0] > LM_FIT_HI * i0) // clearly on the way down
    {
        k0++;
    }
    uint32_t ke = k0;
    while (ke < LM_LEN && i[ke] > LM_FIT_LO * i0) // stop before 0: there dead time stops acting like a constant
    {
        ke++;
    }
    uint32_t w = (ke - k0) / 3U;
    if (ke >= LM_LEN || w < LM_FIT_MIN_W)
    {
        return false;
    }

    float s[3] = { 0.0f, 0.0f, 0.0f }; // three windows of w samples: sums average the noise away
    for (uint32_t j = 0U; j < 3U; j++)
    {
        for (uint32_t k = k0 + j * w; k < k0 + (j + 1U) * w; k++)
        {
            s[j] += i[k];
        }
    }
    float num = s[0] - s[1];
    float den = s[1] - s[2];
    if (den <= 0.0f || num <= den) // not falling, or not slowing down
    {
        return false;
    }
    *tau = (float)w * ts / logf(num / den); // (S1 - S2) / (S2 - S3) = e^(w ts / tau) for any end level
    return true;
}

bool calib_curve_ok(void)
{
    return curve_ok;
}

// forward and backward lag the field in opposite ways: their mean = encoder error, half the difference = lag
bool calib_curve(uint32_t bin, int32_t *err_el, int32_t *lag_el)
{
    if (!curve_ok || bin >= CURVE_BINS || curve_n[0][bin] == 0U || curve_n[1][bin] == 0U)
    {
        return false;
    }
    int32_t e[2];
    for (uint32_t k = 0U; k < 2U; k++)
    {
        int32_t mean = curve_sum[k][bin] / (int32_t)curve_n[k][bin];
        e[k] = angle_diff((uint16_t)(((int32_t)curve_ref[k] + mean) & (int32_t)ANGLE_MASK), result.el_offset);
    }
    *err_el = (e[0] + e[1]) / 2;
    *lag_el = (e[0] - e[1]) / 2;
    return true;
}

calib_debug_t calib_debug(void)
{
    calib_debug_t d = { .failed_in = failed_in, .field_moved = field_moved, .moved = moved,
                        .fwd_offset = fwd.el_offset, .bwd_offset = bwd.el_offset };
    return d;
}
