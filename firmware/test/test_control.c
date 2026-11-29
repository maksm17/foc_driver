// Host test: gcc -Wall -Wextra -Wdouble-promotion -I../App/Inc test_control.c ../App/Src/control.c ../App/Src/foc.c -lm -o test_control
#include <math.h>
#include <stdio.h>

#include "control.h"

#define PI_F        3.14159265f
#define TS          50e-6f
#define R_OHM       0.2f
#define L_H         100e-6f
#define V_LIMIT     13.86f
#define SUBSTEPS    50
#define VBUS        24.0f
#define MAX_MOD     0.95f

static int failures;

static void check_near(const char *name, float got, float expected, float tol)
{
    int ok = fabsf(got - expected) <= tol;
    printf("%s %-36s got %9.4f expected %9.4f\n", ok ? "PASS" : "FAIL", name, (double)got, (double)expected);
    if (!ok) {
        failures++;
    }
}

static float plant_step(float i, float v)
{
    const float h = TS / (float)SUBSTEPS;
    for (int k = 0; k < SUBSTEPS; k++) {
        i += h * (v - R_OHM * i) / L_H;
    }
    return i;
}

static float run(pi_t *pi, float *i, float target, int cycles)
{
    float v = 0.0f;
    for (int n = 0; n < cycles; n++) {
        v = pi_update(pi, target - *i, V_LIMIT);
        *i = plant_step(*i, v);
    }
    return v;
}

static void init_tuned(pi_t *pi)
{
    const float wc = 2.0f * PI_F * 1000.0f;
    pi_init(pi, L_H * wc, R_OHM * wc, TS);
}

static void test_p_only_steady_error(void)
{
    pi_t pi;
    float i = 0.0f;
    pi_init(&pi, 2.0f, 0.0f, TS);

    run(&pi, &i, 5.0f, 2000);
    check_near("P only: settles below target", i, 10.0f / 2.2f, 1e-3f);
}

static void test_pi_zero_error(void)
{
    pi_t pi;
    float i = 0.0f;
    init_tuned(&pi);

    run(&pi, &i, 5.0f, 200);
    check_near("PI: 5 A after 10 ms", i, 5.0f, 1e-3f);
    check_near("PI: integral holds R*i", pi.integral, R_OHM * 5.0f, 1e-3f);
}

static void test_pi_rise_time(void)
{
    pi_t pi;
    float i = 0.0f;
    init_tuned(&pi);

    run(&pi, &i, 5.0f, 4);
    int ok = i > 0.5f * 5.0f;
    printf("%s %-36s got %9.4f (> 2.5 A)\n", ok ? "PASS" : "FAIL", "PI: fast rise, 200 us", (double)i);
    if (!ok) {
        failures++;
    }
}

static void test_anti_windup(void)
{
    pi_t pi;
    float i = 0.0f;
    init_tuned(&pi);

    float v = run(&pi, &i, 100.0f, 20000);
    check_near("windup: output at limit", v, V_LIMIT, 1e-4f);
    check_near("windup: integral clamped", pi.integral, V_LIMIT, 1e-4f);

    run(&pi, &i, 2.0f, 100);
    check_near("windup: back to 2 A in 5 ms", i, 2.0f, 0.02f);
}

static void test_reset(void)
{
    pi_t pi;
    float i = 0.0f;
    init_tuned(&pi);

    run(&pi, &i, 5.0f, 200);
    pi_reset(&pi);
    check_near("reset clears integral", pi.integral, 0.0f, 0.0f);
}

typedef struct {
    float ia;
    float ib;
    float ic;
} motor_t;

static void motor_step(motor_t *m, foc_duty_t d)
{
    float mean = (d.a + d.b + d.c) / 3.0f;
    float va = (d.a - mean) * VBUS;
    float vb = (d.b - mean) * VBUS;
    float vc = (d.c - mean) * VBUS;
    m->ia = plant_step(m->ia, va);
    m->ib = plant_step(m->ib, vb);
    m->ic = plant_step(m->ic, vc);
}

static void run_loop(cur_loop_t *cl, motor_t *m, float th, float id_ref, float iq_ref, int cycles)
{
    cur_in_t in = { 0 };
    in.sin_th = sinf(th);
    in.cos_th = cosf(th);
    in.vbus = VBUS;
    in.id_ref = id_ref;
    in.iq_ref = iq_ref;

    for (int n = 0; n < cycles; n++) {
        in.ia = m->ia;
        in.ib = m->ib;
        in.ic = m->ic;
        motor_step(m, cur_loop_update(cl, &in));
    }
}

static void init_loop(cur_loop_t *cl)
{
    const float wc = 2.0f * PI_F * 1000.0f;
    cur_loop_init(cl, L_H * wc, R_OHM * wc, TS, MAX_MOD);
}

static void test_loop_locked_rotor(void)
{
    char name[48];

    for (int deg = 0; deg < 360; deg += 72) {
        cur_loop_t cl;
        motor_t m = { 0 };
        init_loop(&cl);

        run_loop(&cl, &m, (float)deg * PI_F / 180.0f, 0.0f, 5.0f, 200);

        snprintf(name, sizeof name, "loop %3d deg id", deg);
        check_near(name, cl.i.d, 0.0f, 1e-3f);
        snprintf(name, sizeof name, "loop %3d deg iq", deg);
        check_near(name, cl.i.q, 5.0f, 1e-3f);
        snprintf(name, sizeof name, "loop %3d deg phase sum", deg);
        check_near(name, m.ia + m.ib + m.ic, 0.0f, 1e-4f);
    }
}

static void test_loop_saturation_d_priority(void)
{
    cur_loop_t cl;
    motor_t m = { 0 };
    init_loop(&cl);

    run_loop(&cl, &m, 0.7f, 10.0f, 500.0f, 2000);

    float v_max = MAX_MOD * VBUS / sqrtf(3.0f);
    float v_len = sqrtf(cl.v.d * cl.v.d + cl.v.q * cl.v.q);
    check_near("saturation: |v| = v_max", v_len, v_max, 1e-3f);
    check_near("saturation: id still on target", cl.i.d, 10.0f, 1e-2f);
    check_near("saturation: iq limited by voltage", cl.i.q, sqrtf(v_max * v_max - 2.0f * 2.0f) / R_OHM, 0.05f);
}

static void test_mit(void)
{
    mit_cmd_t c = { .kp = 0.1f, .kd = 0.002f, .pos_ref = 1.0f, .vel_ref = 0.0f, .tau_ff = 0.0f, .tau_max = 0.083f };
    check_near("mit behind target pushes forward", mit_torque(&c, 0.5f, 0.0f), 0.05f, 1e-6f);
    check_near("mit past target pushes back", mit_torque(&c, 1.5f, 0.0f), -0.05f, 1e-6f);
    check_near("mit damper brakes motion", mit_torque(&c, 1.0f, 10.0f), -0.02f, 1e-6f);
    check_near("mit limit positive", mit_torque(&c, -2.0f, 0.0f), 0.083f, 1e-6f);
    check_near("mit limit negative", mit_torque(&c, 4.0f, 0.0f), -0.083f, 1e-6f);
    c.tau_ff = 0.08f;
    check_near("mit limit applies after tau_ff", mit_torque(&c, 0.5f, 0.0f), 0.083f, 1e-6f);
}

// desk values: i_cont 0.5 A, limit 2.25 A^2 s, i_max 1 A; current follows the allowed limit like the real loop
static void test_i2t(void)
{
    const float ts = 50e-6f;
    i2t_t t;
    i2t_init(&t, 0.5f, 2.25f, 1.0f, 0.9f, 0.9f);
    float t_derate = -1.0f;
    float fill_max = 0.0f;
    for (int k = 1; k <= 20 * 20000; k++) // 20 s asking for 1 A
    {
        float i = fminf(1.0f, i2t_allowed(&t));
        i2t_update(&t, i * i + 0.0128f, ts); // + measured noise (85 mA per phase)
        if (t_derate < 0.0f && i < 0.999f) { t_derate = (float)k * ts; }
        if (i2t_fill(&t) > fill_max) { fill_max = i2t_fill(&t); }
    }
    check_near("i2t full current for (2.25*0.9)/0.76 = 2.7 s", t_derate, 2.68f, 0.05f);
    check_near("i2t holds below trip (fill < 1.2)", fill_max < 1.2f ? 1.0f : 0.0f, 1.0f, 0.0f);
    check_near("i2t long run current ~0.45..0.5 A", i2t_allowed(&t), 0.475f, 0.03f);
    for (int k = 1; k <= 20 * 20000; k++) // 20 s at 0 A: drains at i_cont^2 = 0.25 A^2/s
    {
        i2t_update(&t, 0.0f, ts);
    }
    check_near("i2t cold again after rest", i2t_fill(&t), 0.0f, 1e-6f);
    check_near("i2t full current again", i2t_allowed(&t), 1.0f, 1e-6f);
}

int main(void)
{
    test_p_only_steady_error();
    test_pi_zero_error();
    test_pi_rise_time();
    test_anti_windup();
    test_reset();
    test_loop_locked_rotor();
    test_loop_saturation_d_priority();
    test_mit();
    test_i2t();

    printf("\n%s: %d failure(s)\n", failures ? "FAILED" : "OK", failures);
    return failures ? 1 : 0;
}
