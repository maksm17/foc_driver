#include "motor.h"

#include <stdbool.h>

#include "adc.h"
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
static volatile motor_dq_t dq_filt; // for the CLI only
static volatile uint32_t ol_phase; // full 2^32 = one electrical turn, wraps by itself
static volatile uint32_t ol_step;  // added every ISR, two's complement = backwards
static volatile uint16_t last_mech; // last good encoder angle, for the main loop
static uint32_t overcur_in_row; // ISR only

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

    if (!enc_ok || !angle_ok)
    {
        zero_voltage(); // never drive with an old or uncalibrated angle
        return;
    }

    uint16_t el = angle_elec(mech, MOTOR_POLE_PAIRS, el_offset, el_dir);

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

    cur_in_t in;
    cordic_sincos(el, &in.sin_th, &in.cos_th);
    in.ia = i[0];
    in.ib = i[1];
    in.ic = i[2];
    in.vbus = adc_to_vbus(adc_raw_vbus());
    in.id_ref = id_ref;
    in.iq_ref = iq_ref;

    foc_duty_t d = cur_loop_update(&loop, &in);
    pwm_set_duty(d.a, d.b, d.c);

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

bool motor_set_angle(uint32_t pole_pairs, uint16_t offset, int8_t dir)
{
    if (pole_pairs != MOTOR_POLE_PAIRS || (dir != 1 && dir != -1))
    {
        return false; // the ISR uses MOTOR_POLE_PAIRS: a different count would give a wrong angle
    }
    angle_ok = false; // offset and dir change together, never half-updated
    el_offset = offset & ANGLE_MASK;
    el_dir = dir;
    angle_ok = true;
    return true;
}

motor_dq_t motor_dq(void)
{
    motor_dq_t r = { .id = dq_filt.id, .iq = dq_filt.iq, .vd = dq_filt.vd, .vq = dq_filt.vq };
    return r;
}

bool motor_angle_ok(void)
{
    return angle_ok;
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
