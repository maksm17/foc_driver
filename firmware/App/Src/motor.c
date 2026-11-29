#include "motor.h"

#include <math.h>
#include <stdbool.h>

#include "adc.h"
#include "board.h"
#include "adc_sense.h"
#include "angle.h"
#include "config.h"
#include "control.h"
#include "drv8323.h"
#include "cordic.h"
#include "encoder_mt6701.h"
#include "protection.h"
#include "pwm.h"

/*
FOC ISR 20kHZ:
1) read currents from ADC
2) read angle from encoder
3) calculate electrical angle from mechanical angle
4) use CORDIC to get sin/cos of electrical angle
5) call current loop update with currents, sin/cos, vbus, and id/iq references
6) set PWM duty cycles from current loop output
*/

#define DUTY_ZERO_VOLTAGE 0.5f // same duty on all phases = 0 V between them

typedef enum {
    MODE_CURRENT, // FOC: encoder angle + PI
    MODE_VOLTAGE, // open loop: angle and voltage set by software
    MODE_VQ,      // encoder angle, fixed q voltage, no PI: checks the calibrated offset
    MODE_DECAY,   // inductance test: vd at 0 deg, then 0 V, record phase A
    MODE_STEP,    // current loop test: PI at 0 deg, id_ref low then high, record id and vd
    MODE_MIT,     // position: spring + damper -> iq_ref -> current loop
    MODE_INERTIA, // test: iq step, then coast; speed recorded
} motor_mode_t;

static cur_loop_t loop;
static volatile motor_mode_t mode;
static volatile float id_ref;
static volatile float iq_ref;
static volatile float ol_vd;
static volatile float vq_set;
static volatile uint16_t el_offset;
static volatile int8_t el_dir;
static volatile bool angle_ok; // false until calibration: the encoder angle means nothing yet
static float lm_sum[LM_LEN];    // phase A summed over LM_REPS decays
static volatile float lm_vd;
static volatile uint32_t lm_tick;
static volatile uint32_t lm_rep;
static float st_id_sum[STEP_LEN];
static float st_vd_sum[STEP_LEN];
static volatile float st_lo;
static volatile float st_hi;
static volatile uint32_t st_tick;
static volatile uint32_t st_rep;
static volatile motor_dq_t dq_filt; // for the CLI only
static volatile uint32_t ol_phase; // full 2^32 = one electrical turn, wraps by itself
static volatile uint32_t ol_step;  // added every ISR, two's complement = backwards
static volatile uint16_t last_mech; // last good encoder angle, for the main loop
static uint32_t overcur_in_row; // ISR only
static angle_track_t track;      // ISR only
static bool track_ok;            // ISR only: false = next good angle restarts tracking
static angle_pll_t pll;          // ISR only
static i2t_t i2t;                // ISR writes, CLI reads

// MIT command: main loop fills mit_new, then sets mit_pending; the ISR copies it whole (never half old, half new)
typedef struct {
    float kp;
    float kd;
    float pos_rel; // [rad] target relative to where the shaft was at start
    float vel_ref; // [rad/s]
    bool start;    // true = take the current position as the origin (no jump)
} mit_new_t;
static mit_new_t mit_new;
static volatile bool mit_pending;
static mit_cmd_t mit;        // ISR only
static float mit_origin;     // ISR only [rad]
static volatile float pos_now; // [rad] for the CLI
static float in_w[INERTIA_LEN];  // [rad/s]
static float in_iq[INERTIA_LEN]; // [A] measured
static volatile float in_iq_set;
static volatile uint32_t in_tick;

#define COMP_BINS  (1U << CAL_CURVE_BITS)
#define COMP_SHIFT (ENC_BITS - CAL_CURVE_BITS) // mech counts per bin = 2^COMP_SHIFT
#define COMP_HALF  (1U << (COMP_SHIFT - 1U))   // each bin's value belongs to its centre
static int16_t comp_table[COMP_BINS];
static volatile bool comp_loaded;
static volatile bool comp_on;

static int32_t comp_error(uint16_t mech)
{
    uint32_t x = ((uint32_t)mech - COMP_HALF) & ANGLE_MASK; // 0 = centre of bin 0
    uint32_t i0 = x >> COMP_SHIFT;
    uint32_t i1 = (i0 + 1U) & (COMP_BINS - 1U);              // after bin 63 comes bin 0
    int32_t frac = (int32_t)(x & ((1U << COMP_SHIFT) - 1U));
    int32_t e0 = comp_table[i0];
    int32_t e1 = comp_table[i1];
    return e0 + (e1 - e0) * frac / (int32_t)(1U << COMP_SHIFT);
}

static void zero_voltage(void)
{
    pwm_set_duty(DUTY_ZERO_VOLTAGE, DUTY_ZERO_VOLTAGE, DUTY_ZERO_VOLTAGE);
}

static bool read_encoder(uint16_t *mech)
{
    uint32_t frame;
    if (enc_read(mech, &frame) == MT6701_CRC_BAD)
    {
        if (enc_stats().bad_in_row >= ENC_BAD_TRIP)
        {
            protection_trip(PROT_SRC_ENCODER);
        }
        return false;
    }
    last_mech = *mech;
    if (track_ok)
    {
        angle_track_update(&track, *mech);
        angle_pll_update(&pll, *mech);
    }
    else
    {
        angle_track_init(&track, *mech);
        angle_pll_init(&pll, PLL_BW_HZ, CTRL_TS_S, *mech);
        track_ok = true;
    }
    return true;
}

static bool overcurrent(const float i[ADC_PHASES])
{
    bool over = false;
    for (uint32_t k = 0U; k < ADC_PHASES; k++)
    {
        if (i[k] > CUR_TRIP_A || i[k] < -CUR_TRIP_A)
        {
            over = true;
        }
    }
    overcur_in_row = over ? overcur_in_row + 1U : 0U;
    return overcur_in_row >= CUR_TRIP_SAMPLES;
}

static void motor_isr(void)
{
    if (!pwm_outputs_enabled() || protection_tripped() != 0U)
    {
        overcur_in_row = 0U;
        track_ok = false; // encoder not read while stopped: the first delta after a restart would be garbage
        pll.vel = 0.0f;
        i2t_update(&i2t, 0.0f, CTRL_TS_S); // the winding cools while the bridge is off
        cur_loop_reset(&loop);
        zero_voltage();
        return;
    }

    float i[ADC_PHASES];
    adc_currents(i);
    if (overcurrent(i)) // first, in every mode: calibration drives current too
    {
        protection_trip(PROT_SRC_OVERCUR);
        zero_voltage();
        return;
    }
    i2t_update(&i2t, (2.0f / 3.0f) * (i[0] * i[0] + i[1] * i[1] + i[2] * i[2]), CTRL_TS_S); // = id^2 + iq^2, any mode
    if (i2t_fill(&i2t) > I2T_TRIP_FILL)
    {
        protection_trip(PROT_SRC_I2T);
        zero_voltage();
        return;
    }

    uint16_t mech;
    bool enc_ok = read_encoder(&mech); // both modes: the ISR owns the SPI bus

    if (mode == MODE_VOLTAGE)
    {
        cur_loop_reset(&loop); // clean start when switching back to current mode
        float s;
        float c;
        ol_phase += ol_step;
        cordic_sincos((uint16_t)(ol_phase >> (32U - ENC_BITS)), &s, &c);
        foc_dq_t v = { .d = ol_vd, .q = 0.0f };
        foc_duty_t d = foc_svpwm(foc_inv_park(v, s, c), adc_to_vbus(adc_raw_vbus()));
        pwm_set_duty(d.a, d.b, d.c);
        return;
    }

    if (mode == MODE_DECAY)
    {
        cur_loop_reset(&loop);
        uint32_t t = lm_tick;
        if (t < LM_HOLD_SAMPLES)
        {
            foc_dq_t v = { .d = lm_vd, .q = 0.0f };
            foc_duty_t d = foc_svpwm(foc_inv_park(v, 0.0f, 1.0f), adc_to_vbus(adc_raw_vbus())); // theta = 0
            pwm_set_duty(d.a, d.b, d.c);
        }
        else
        {
            zero_voltage(); // MOE stays 1: the winding is shorted through the FETs, current decays with L/R
        }
        if (t >= LM_HOLD_SAMPLES - LM_PRE_SAMPLES)
        {
            lm_sum[t - (LM_HOLD_SAMPLES - LM_PRE_SAMPLES)] += i[0];
        }
        t++;
        if (t >= LM_HOLD_SAMPLES - LM_PRE_SAMPLES + LM_LEN)
        {
            t = 0U;
            lm_rep++;
            if (lm_rep >= LM_REPS)
            {
                ol_vd = 0.0f;
                ol_step = 0U;
                mode = MODE_VOLTAGE; // done: 0 V, main loop reads lm_sum
            }
        }
        lm_tick = t;
        return;
    }

    if (mode == MODE_STEP)
    {
        uint32_t t = st_tick;
        cur_in_t in = { .ia = i[0], .ib = i[1], .ic = i[2], .sin_th = 0.0f, .cos_th = 1.0f,
                        .vbus = adc_to_vbus(adc_raw_vbus()),
                        .id_ref = (t < STEP_HOLD_SAMPLES) ? st_lo : st_hi, .iq_ref = 0.0f };
        foc_duty_t d = cur_loop_update(&loop, &in);
        pwm_set_duty(d.a, d.b, d.c);
        if (t >= STEP_HOLD_SAMPLES - STEP_PRE_SAMPLES)
        {
            uint32_t k = t - (STEP_HOLD_SAMPLES - STEP_PRE_SAMPLES);
            st_id_sum[k] += loop.i.d;
            st_vd_sum[k] += loop.v.d; // voltage computed now, applied from the next PWM period
        }
        t++;
        if (t >= STEP_HOLD_SAMPLES - STEP_PRE_SAMPLES + STEP_LEN)
        {
            t = 0U;
            st_rep++;
            if (st_rep >= STEP_REPS)
            {
                ol_vd = 0.0f;
                ol_step = 0U;
                mode = MODE_VOLTAGE;
            }
        }
        st_tick = t;
        return;
    }

    if (!enc_ok || !angle_ok)
    {
        zero_voltage(); // never drive with an old or uncalibrated angle
        return;
    }

    uint16_t el = angle_elec(mech, MOTOR_POLE_PAIRS, el_offset, el_dir);
    if (comp_on)
    {
        el = (uint16_t)(((int32_t)el - comp_error(mech)) & (int32_t)ANGLE_MASK); // err = encoder - true
    }

    if (mode == MODE_VQ)
    {
        cur_loop_reset(&loop);
        float s;
        float c;
        cordic_sincos(el, &s, &c);
        foc_dq_t v = { .d = 0.0f, .q = vq_set };
        foc_duty_t d = foc_svpwm(foc_inv_park(v, s, c), adc_to_vbus(adc_raw_vbus()));
        pwm_set_duty(d.a, d.b, d.c);
        return;
    }

    float dir_f = (el_dir < 0) ? -1.0f : 1.0f; // + = the way + iq turns the shaft
    float pos = dir_f * angle_track_rad(&track);
    pos_now = pos;
    float idr = id_ref;
    float iqr = iq_ref;
    if (mode == MODE_MIT)
    {
        if (mit_pending)
        {
            if (mit_new.start)
            {
                mit_origin = pos;
            }
            mit.kp = mit_new.kp;
            mit.kd = mit_new.kd;
            mit.pos_ref = mit_origin + mit_new.pos_rel;
            mit.vel_ref = mit_new.vel_ref;
            mit_pending = false;
        }
        float tau = mit_torque(&mit, pos, dir_f * angle_pll_vel_rad(&pll));
        idr = 0.0f;
        iqr = tau / MOTOR_KT; // |tau| <= tau_max = CUR_REF_MAX * Kt
    }
    else if (mode == MODE_INERTIA)
    {
        idr = 0.0f;
        iqr = (in_tick < INERTIA_UP_SAMPLES) ? in_iq_set : 0.0f;
    }

    float i_lim = i2t_allowed(&i2t);
    float ref2 = idr * idr + iqr * iqr;
    if (ref2 > i_lim * i_lim) // shorten the (d, q) vector, keep its direction: both axes heat the same
    {
        float k = i_lim / sqrtf(ref2);
        idr *= k;
        iqr *= k;
    }

    cur_in_t in;
    cordic_sincos(el, &in.sin_th, &in.cos_th);
    in.ia = i[0];
    in.ib = i[1];
    in.ic = i[2];
    in.vbus = adc_to_vbus(adc_raw_vbus());
    in.id_ref = idr;
    in.iq_ref = iqr;

    foc_duty_t d = cur_loop_update(&loop, &in);
    pwm_set_duty(d.a, d.b, d.c);

    if (mode == MODE_INERTIA)
    {
        uint32_t t = in_tick;
        if (t % INERTIA_DECIM == 0U)
        {
            in_w[t / INERTIA_DECIM] = dir_f * angle_pll_vel_rad(&pll);
            in_iq[t / INERTIA_DECIM] = loop.i.q; // measured in this ISR
        }
        t++;
        if (t >= INERTIA_ALL_SAMPLES)
        {
            id_ref = 0.0f;
            iq_ref = 0.0f;
            mode = MODE_CURRENT; // done: no torque, main loop reads the table
        }
        in_tick = t;
    }

    const float k = 1.0f / (float)(1UL << CUR_FILT_SHIFT);
    dq_filt.id += k * (loop.i.d - dq_filt.id);
    dq_filt.iq += k * (loop.i.q - dq_filt.iq);
    dq_filt.vd += k * (loop.v.d - dq_filt.vd);
    dq_filt.vq += k * (loop.v.q - dq_filt.vq);
}

mod_status_t motor_init(void)
{
    cur_loop_init(&loop, CUR_KP, CUR_KI, CTRL_TS_S, CUR_MAX_MOD);
    cur_loop_set_vlimit(&loop, CUR_V_LIMIT);
    track_ok = false;
    i2t_init(&i2t, I2T_CONT_A, I2T_LIMIT_A2S, CUR_REF_MAX, I2T_DERATE_START, I2T_HOLD_FRAC);
    mit.vel_ref = 0.0f;
    mit.tau_ff = 0.0f;
    mit.tau_max = CUR_REF_MAX * MOTOR_KT;
    mode = MODE_CURRENT;
    id_ref = 0.0f;
    iq_ref = 0.0f;
    ol_vd = 0.0f;
    vq_set = 0.0f;
    angle_ok = false;
    adc_set_callback(motor_isr); // last: from here motor_isr runs every 50 us
    return MOD_OK;
}

static float clamp_ref(float x)
{
    if (x > CUR_REF_MAX)
    {
        return CUR_REF_MAX;
    }
    if (x < -CUR_REF_MAX)
    {
        return -CUR_REF_MAX;
    }
    return x;
}

void motor_set_current_ref(float id, float iq)
{
    id_ref = clamp_ref(id);
    iq_ref = clamp_ref(iq);
    mode = MODE_CURRENT;
}

void motor_set_voltage(float vd, uint16_t theta_el)
{
    if (vd > CAL_VD_MAX)
    {
        vd = CAL_VD_MAX;
    }
    if (vd < 0.0f) // negative vd = same as theta + 180 deg, keep one way to say it
    {
        vd = 0.0f;
    }
    ol_step = 0U;
    ol_phase = (uint32_t)(theta_el & ANGLE_MASK) << (32U - ENC_BITS);
    ol_vd = vd;
    mode = MODE_VOLTAGE;
}

void motor_spin(float vd, int32_t deg_el_per_s)
{
    if (deg_el_per_s > SPIN_MAX_DEG_S)
    {
        deg_el_per_s = SPIN_MAX_DEG_S;
    }
    if (deg_el_per_s < -SPIN_MAX_DEG_S)
    {
        deg_el_per_s = -SPIN_MAX_DEG_S;
    }
    motor_set_voltage(vd, (uint16_t)(ol_phase >> (32U - ENC_BITS))); // continue from the current angle, no jump
    float step = (float)deg_el_per_s / 360.0f * 4294967296.0f * CTRL_TS_S;
    ol_step = (uint32_t)(int32_t)step;
}

void motor_set_vq(float vq)
{
    if (vq > CAL_VD_MAX)
    {
        vq = CAL_VD_MAX;
    }
    if (vq < -CAL_VD_MAX) // negative q = torque the other way
    {
        vq = -CAL_VD_MAX;
    }
    vq_set = vq;
    mode = MODE_VQ;
}

bool motor_decay_start(float vd)
{
    if (!pwm_outputs_enabled() || mode == MODE_DECAY)
    {
        return false;
    }
    if (vd > CAL_VD_MAX)
    {
        vd = CAL_VD_MAX;
    }
    if (vd < 0.0f)
    {
        vd = 0.0f;
    }
    mode = MODE_VOLTAGE; // ISR outputs 0 V and leaves lm_* alone while we reset them
    ol_vd = 0.0f;
    ol_step = 0U;
    for (uint32_t k = 0U; k < LM_LEN; k++)
    {
        lm_sum[k] = 0.0f;
    }
    lm_vd = vd;
    lm_tick = 0U;
    lm_rep = 0U;
    mode = MODE_DECAY; // last: from here the ISR runs the test
    return true;
}

bool motor_decay_busy(void)
{
    return mode == MODE_DECAY && pwm_outputs_enabled();
}

void motor_decay_result(float out[LM_LEN])
{
    for (uint32_t k = 0U; k < LM_LEN; k++)
    {
        out[k] = lm_sum[k] / (float)LM_REPS;
    }
}

bool motor_step_start(float id_lo, float id_hi)
{
    if (!pwm_outputs_enabled() || mode == MODE_DECAY || mode == MODE_STEP)
    {
        return false;
    }
    mode = MODE_VOLTAGE; // ISR outputs 0 V and resets the loop while we clear the sums
    ol_vd = 0.0f;
    ol_step = 0U;
    for (uint32_t k = 0U; k < STEP_LEN; k++)
    {
        st_id_sum[k] = 0.0f;
        st_vd_sum[k] = 0.0f;
    }
    st_lo = clamp_ref(id_lo);
    st_hi = clamp_ref(id_hi);
    st_tick = 0U;
    st_rep = 0U;
    mode = MODE_STEP;
    return true;
}

bool motor_step_busy(void)
{
    return mode == MODE_STEP && pwm_outputs_enabled();
}

void motor_step_result(float id[STEP_LEN], float vd[STEP_LEN])
{
    for (uint32_t k = 0U; k < STEP_LEN; k++)
    {
        id[k] = st_id_sum[k] / (float)STEP_REPS;
        vd[k] = st_vd_sum[k] / (float)STEP_REPS;
    }
}

static float clamp_abs(float x, float max)
{
    return (x > max) ? max : ((x < -max) ? -max : x);
}

static void mit_send(float kp, float kd, float pos_rel, float vel_ref, bool start)
{
    uint32_t t0 = board_millis();
    while (mit_pending && pwm_outputs_enabled() && board_millis() - t0 < 2U)
    {
        // ISR takes the last command within 50 us; do not overwrite it half-way
    }
    mit_new.kp = clamp_abs(kp, MIT_KP_MAX);
    mit_new.kd = clamp_abs(kd, MIT_KD_MAX);
    mit_new.pos_rel = clamp_abs(pos_rel, MIT_POS_MAX_RAD);
    mit_new.vel_ref = clamp_abs(vel_ref, MIT_VEL_MAX_RAD_S);
    mit_new.start = start;
    mit_pending = true;
}

bool motor_mit_start(float kp, float kd)
{
    if (!pwm_outputs_enabled() || !angle_ok)
    {
        return false;
    }
    if (kp < 0.0f || kd < 0.0f) // negative spring or damper = pushes away = unstable
    {
        return false;
    }
    mit_send(kp, kd, 0.0f, 0.0f, true);
    mode = MODE_MIT; // after the command: the ISR never runs MIT with an old origin
    return true;
}

bool motor_mit_move(float pos_rel)
{
    if (mode != MODE_MIT || !pwm_outputs_enabled())
    {
        return false;
    }
    mit_send(mit_new.kp, mit_new.kd, pos_rel, 0.0f, false);
    return true;
}

bool motor_vel_start(float kd, float vel)
{
    if (!pwm_outputs_enabled() || !angle_ok || kd < 0.0f)
    {
        return false;
    }
    mit_send(0.0f, kd, 0.0f, vel, true); // kp = 0: no spring, only the damper pulls towards vel
    mode = MODE_MIT;
    return true;
}

bool motor_inertia_start(float iq)
{
    if (!pwm_outputs_enabled() || !angle_ok || mode == MODE_INERTIA)
    {
        return false;
    }
    in_iq_set = clamp_ref(iq);
    in_tick = 0U;
    mode = MODE_INERTIA;
    return true;
}

bool motor_inertia_busy(void)
{
    return mode == MODE_INERTIA && pwm_outputs_enabled();
}

void motor_inertia_result(float w[INERTIA_LEN], float iq[INERTIA_LEN])
{
    for (uint32_t k = 0U; k < INERTIA_LEN; k++)
    {
        w[k] = in_w[k];
        iq[k] = in_iq[k];
    }
}

bool motor_set_angle(uint32_t pole_pairs, uint16_t offset, int8_t dir)
{
    if (pole_pairs != MOTOR_POLE_PAIRS || (dir != 1 && dir != -1))
    {
        return false; // the ISR uses MOTOR_POLE_PAIRS: a different count would give a wrong angle
    }
    angle_ok = false; // offset and dir change together, never half-updated
    comp_on = false;
    comp_loaded = false;
    el_offset = offset & ANGLE_MASK;
    el_dir = dir;
    angle_ok = true;
    return true;
}

motor_dq_t motor_dq(void)
{
    float dir = (angle_ok && el_dir < 0) ? -1.0f : 1.0f;
    motor_dq_t r = { .id = dq_filt.id, .iq = dq_filt.iq, .vd = dq_filt.vd, .vq = dq_filt.vq, .w_mech = dir * angle_pll_vel_rad(&pll),
                     .pos_mech = pos_now,
                     .i2t_fill = i2t_fill(&i2t), .i_allowed = i2t_allowed(&i2t) };
    return r;
}

bool motor_angle_ok(void)
{
    return angle_ok;
}

bool motor_set_comp(const int16_t table[COMP_BINS])
{
    if (!angle_ok)
    {
        return false;
    }
    comp_on = false; // ISR stops reading the table while we write it
    for (uint32_t b = 0U; b < COMP_BINS; b++)
    {
        comp_table[b] = table[b];
    }
    comp_loaded = true;
    comp_on = true;
    return true;
}

bool motor_comp_enable(bool on)
{
    if (on && !comp_loaded)
    {
        return false;
    }
    comp_on = on;
    return true;
}

bool motor_comp_active(void)
{
    return comp_on;
}

motor_start_t motor_start(void)
{
    if (protection_tripped() != 0U)
    {
        return MOTOR_START_TRIPPED;
    }
    if (protection_check_limits() != 0U)
    {
        return MOTOR_START_LIMITS;
    }
    if (!drv_is_enabled())
    {
        return MOTOR_START_DRV_OFF;
    }
    if (!adc_offsets_calibrated())
    {
        return MOTOR_START_NOT_CAL;
    }
    uint16_t mech;
    uint32_t frame;
    if (enc_read(&mech, &frame) == MT6701_CRC_BAD)
    {
        return MOTOR_START_ENCODER;
    }

    mode = MODE_CURRENT;
    id_ref = 0.0f;
    iq_ref = 0.0f;
    ol_vd = 0.0f;
    vq_set = 0.0f;
    pwm_outputs_on(); // ISR kept the loop reset and duty at 50 % while MOE was 0
    return MOTOR_START_OK;
}

uint16_t motor_mech_angle(void)
{
    return last_mech;
}

void motor_stop(void)
{
    pwm_outputs_off();
    mode = MODE_CURRENT;
    id_ref = 0.0f;
    iq_ref = 0.0f;
    ol_vd = 0.0f;
    vq_set = 0.0f;
}
