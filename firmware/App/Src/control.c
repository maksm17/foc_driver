#include "control.h"

#include <math.h>

#define INV_SQRT3 0.57735027f

// PI controllers and the current loop, no HAL (tested on PC)

static float clamp(float x, float lo, float hi)
{
    if (x < lo) {
        return lo;
    }
    if (x > hi) {
        return hi;
    }
    return x;
}

void pi_init(pi_t *pi, float kp, float ki, float ts)
{
    pi->kp = kp;
    pi->ki_ts = ki * ts; // once here, not in every ISR
    pi->integral = 0.0f;
}

void pi_reset(pi_t *pi)
{
    pi->integral = 0.0f;
}

float pi_update(pi_t *pi, float error, float limit)
{
    pi->integral = clamp(pi->integral + pi->ki_ts * error, -limit, limit); // anti-windup: never past the limit
    return clamp(pi->kp * error + pi->integral, -limit, limit);
}

void cur_loop_init(cur_loop_t *cl, float kp, float ki, float ts, float max_mod)
{
    pi_init(&cl->pi_d, kp, ki, ts);
    pi_init(&cl->pi_q, kp, ki, ts);
    cl->max_mod = max_mod;
    cl->v_limit = 1e9f; // no extra cap until cur_loop_set_vlimit
    cur_loop_reset(cl);
}

void cur_loop_reset(cur_loop_t *cl) // before every bridge start: an old integral = current jump
{
    pi_reset(&cl->pi_d);
    pi_reset(&cl->pi_q);
    cl->i.d = 0.0f;
    cl->i.q = 0.0f;
    cl->v.d = 0.0f;
    cl->v.q = 0.0f;
}

void cur_loop_set_vlimit(cur_loop_t *cl, float v_limit)
{
    cl->v_limit = v_limit;
}

foc_duty_t cur_loop_update(cur_loop_t *cl, const cur_in_t *in)
{
    foc_ab_t i_ab = foc_clarke(in->ia, in->ib, in->ic);
    cl->i = foc_park(i_ab, in->sin_th, in->cos_th);

    float v_max = cl->max_mod * in->vbus * INV_SQRT3; // most the bridge can make (SVPWM)
    if (v_max > cl->v_limit)
    {
        v_max = cl->v_limit;
    }
    cl->v.d = pi_update(&cl->pi_d, in->id_ref - cl->i.d, v_max);

    float vq_room = v_max * v_max - cl->v.d * cl->v.d; // d goes first, q gets the rest of the circle
    float vq_max = (vq_room > 0.0f) ? sqrtf(vq_room) : 0.0f;
    cl->v.q = pi_update(&cl->pi_q, in->iq_ref - cl->i.q, vq_max);

    foc_ab_t v_ab = foc_inv_park(cl->v, in->sin_th, in->cos_th);
    return foc_svpwm(v_ab, in->vbus);
}

float mit_torque(const mit_cmd_t *cmd, float pos, float vel)
{
    float tau = cmd->kp * (cmd->pos_ref - pos) + cmd->kd * (cmd->vel_ref - vel) + cmd->tau_ff;
    if (tau > cmd->tau_max) // after tau_ff: the limit is what the motor really gets
    {
        tau = cmd->tau_max;
    }
    else if (tau < -cmd->tau_max)
    {
        tau = -cmd->tau_max;
    }
    return tau;
}

void i2t_init(i2t_t *t, float i_cont, float limit, float i_max, float derate_start, float hold_frac)
{
    t->acc = 0.0f;
    t->i_cont = i_cont;
    t->cont2 = i_cont * i_cont;
    t->i_max = i_max;
    t->limit = limit;
    t->derate_start = derate_start;
    t->hold_frac = hold_frac;
}

void i2t_update(i2t_t *t, float i2, float ts)
{
    t->acc += (i2 - t->cont2) * ts; // above i_cont fills, below drains
    if (t->acc < 0.0f)
    {
        t->acc = 0.0f; // a cold winding cannot store "negative heat"
    }
}

float i2t_allowed(const i2t_t *t)
{
    float fill = t->acc / t->limit;
    float i_hold = t->hold_frac * t->i_cont;
    if (fill <= t->derate_start)
    {
        return t->i_max;
    }
    if (fill >= 1.0f)
    {
        return i_hold;
    }
    float k = (fill - t->derate_start) / (1.0f - t->derate_start); // 0..1: smooth, no jumping at the edge
    return t->i_max + k * (i_hold - t->i_max);
}

float i2t_fill(const i2t_t *t)
{
    return t->acc / t->limit;
}
