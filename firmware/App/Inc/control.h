#ifndef CONTROL_H
#define CONTROL_H

#include "foc.h"

typedef struct {
    float kp;       // [V/A]
    float ki_ts;    // ki * ts, computed in pi_init
    float integral; // [V], the "memory" of the I part
} pi_t;

void pi_init(pi_t *pi, float kp, float ki, float ts);
void pi_reset(pi_t *pi);
float pi_update(pi_t *pi, float error, float limit);

typedef struct {
    float ia;     // phase currents [A]
    float ib;
    float ic;
    float sin_th; // of the electrical angle
    float cos_th;
    float vbus;   // [V]
    float id_ref; // wanted currents [A]
    float iq_ref;
} cur_in_t;

typedef struct {
    pi_t pi_d;
    pi_t pi_q;
    float max_mod; // 0..1, share of the max voltage we allow
    foc_dq_t i;    // last measured current [A]
    foc_dq_t v;    // last output voltage [V]
} cur_loop_t;

void cur_loop_init(cur_loop_t *cl, float kp, float ki, float ts, float max_mod);
void cur_loop_reset(cur_loop_t *cl);
foc_duty_t cur_loop_update(cur_loop_t *cl, const cur_in_t *in);

#endif // CONTROL_H
