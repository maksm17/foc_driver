// Host test: gcc -Wall -Wextra -Wdouble-promotion -I../App/Inc test_angle.c ../App/Src/angle.c -lm -o test_angle
#include <math.h>
#include <stdio.h>

#include "angle.h"

static int failures;

static void check_int(const char *name, long got, long expected)
{
    int ok = got == expected;
    printf("%s %-36s got %7ld expected %7ld\n", ok ? "PASS" : "FAIL", name, got, expected);
    if (!ok) {
        failures++;
    }
}

static void check_near(const char *name, float got, float expected, float tol)
{
    int ok = fabsf(got - expected) <= tol;
    printf("%s %-36s got %9.4f expected %9.4f\n", ok ? "PASS" : "FAIL", name, (double)got, (double)expected);
    if (!ok) {
        failures++;
    }
}

static void test_diff(void)
{
    check_int("diff normal forward", angle_diff(1010, 1000), 10);
    check_int("diff normal backward", angle_diff(1000, 1010), -10);
    check_int("diff wrap forward 16380 -> 5", angle_diff(5, 16380), 9);
    check_int("diff wrap backward 3 -> 16379", angle_diff(16379, 3), -8);
    check_int("diff no motion", angle_diff(1234, 1234), 0);
}

static void test_track_turns(void)
{
    angle_track_t t;
    uint16_t raw = 16000;
    angle_track_init(&t, raw);

    for (int n = 0; n < 3 * 16384 / 100; n++) {
        raw = (uint16_t)((raw + 100) & ANGLE_MASK);
        angle_track_update(&t, raw);
    }
    check_int("track 3 turns forward: turns", t.turns, 3);
    check_int("track 3 turns forward: last delta", t.delta, 100);

    for (int n = 0; n < 5 * 16384 / 100; n++) {
        raw = (uint16_t)((raw - 100) & ANGLE_MASK);
        angle_track_update(&t, raw);
    }
    check_int("track then 5 back: turns", t.turns, -2);
    check_int("track then 5 back: last delta", t.delta, -100);

    float expected = (float)t.turns * 6.2831853f + (float)t.raw * 6.2831853f / 16384.0f;
    check_near("track position rad", angle_track_rad(&t), expected, 1e-4f);
}

static void test_elec(void)
{
    check_int("elec raw 0 -> 0", angle_elec(0, 20, 0, 1), 0);
    check_int("elec 1/40 turn = half el. turn", angle_elec(16384 / 40, 20, 0, 1), (16384 / 40) * 20);
    check_int("elec 1/20 turn wraps to ~0", angle_elec(819, 20, 0, 1), (819 * 20) & 0x3FFF);
    check_int("elec offset wraps below zero", angle_elec(0, 20, 100, 1), 16284);
    check_int("elec offset removed", angle_elec(500, 20, (500 * 20) & 0x3FFF, 1), 0);
    check_int("elec dir -1 mirrors", angle_elec(100, 20, 0, -1), (16384 - 2000) & 0x3FFF);
    check_int("elec dir -1 at 0 stays 0", angle_elec(0, 20, 0, -1), 0);
}

static void test_to_rad(void)
{
    check_near("rad 0", angle_to_rad(0), 0.0f, 1e-6f);
    check_near("rad quarter", angle_to_rad(4096), 1.5707963f, 1e-5f);
    check_near("rad half", angle_to_rad(8192), 3.1415927f, 1e-5f);
}

#define TS 50e-6f

static void run_rotor(angle_track_t *t, vel_filt_t *v, double *pos, double speed, int cycles,
                      float *vmin, float *vmax)
{
    *vmin = 1e9f;
    *vmax = -1e9f;
    for (int n = 0; n < cycles; n++) {
        *pos += speed * (double)TS;
        double turns = *pos / 6.283185307179586;
        long counts = (long)floor(turns * 16384.0);
        angle_track_update(t, (uint16_t)(counts & ANGLE_MASK));
        float w = vel_update(v, t->delta);
        if (w < *vmin) {
            *vmin = w;
        }
        if (w > *vmax) {
            *vmax = w;
        }
    }
}

static void test_velocity(void)
{
    angle_track_t t;
    vel_filt_t v;
    double pos = 0.0;
    float lo;
    float hi;

    angle_track_init(&t, 0);
    vel_init(&v, 50.0f, TS);

    run_rotor(&t, &v, &pos, 1.0, 4000, &lo, &hi);
    run_rotor(&t, &v, &pos, 1.0, 4000, &lo, &hi);
    check_near("vel 1 rad/s: min", lo, 1.0f, 0.15f);
    check_near("vel 1 rad/s: max", hi, 1.0f, 0.15f);

    run_rotor(&t, &v, &pos, 100.0, 4000, &lo, &hi);
    check_near("vel 100 rad/s after 200 ms", v.value, 100.0f, 0.5f);

    run_rotor(&t, &v, &pos, -30.0, 4000, &lo, &hi);
    check_near("vel -30 rad/s after 200 ms", v.value, -30.0f, 0.5f);

    vel_reset(&v);
    check_near("vel reset", v.value, 0.0f, 0.0f);
}

// simulated shaft: speed step 0 -> 17 rad/s (our free-run speed), encoder quantized to whole counts
static void test_pll(void)
{
    const float ts = 50e-6f;
    const float w_set = 17.0f;
    const float counts_per_rad = (float)ANGLE_COUNTS / 6.28318531f;
    angle_pll_t p;
    vel_filt_t f;
    angle_pll_init(&p, 200.0f, ts, 16380U);
    vel_init(&f, 10.0f, ts);
    double shaft = 16380.0; // [counts], wraps through 0 during the test
    uint16_t prev = 16380U;
    float t_pll = -1.0f;
    float t_lp = -1.0f;
    float noise_max = 0.0f;
    for (int k = 1; k <= 4000; k++) // 200 ms
    {
        shaft += (double)(w_set * counts_per_rad * ts);
        uint16_t raw = (uint16_t)((long)floor(shaft) & (long)ANGLE_MASK);
        angle_pll_update(&p, raw);
        float lp = vel_update(&f, angle_diff(raw, prev));
        prev = raw;
        float t = (float)k * ts;
        if (t_pll < 0.0f && angle_pll_vel_rad(&p) >= 0.9f * w_set) { t_pll = t; }
        if (t_lp < 0.0f && lp >= 0.9f * w_set) { t_lp = t; }
        if (t > 0.05f && fabsf(angle_pll_vel_rad(&p) - w_set) > noise_max) { noise_max = fabsf(angle_pll_vel_rad(&p) - w_set); }
    }
    printf("     PLL 200 Hz: 90 %% after %.2f ms, low-pass 10 Hz: after %.1f ms\n", (double)(t_pll * 1e3f), (double)(t_lp * 1e3f));
    check_near("pll speed after 200 ms [rad/s]", angle_pll_vel_rad(&p), w_set, 0.3f);
    check_near("pll ripple from quantization < 1 rad/s", noise_max, 0.0f, 1.0f);
    check_near("pll faster than low-pass (90 % < 5 ms)", t_pll < 5e-3f ? 0.0f : t_pll, 0.0f, 0.0f);
    check_near("pll pos follows shaft [counts]", (float)angle_diff((uint16_t)p.pos, (uint16_t)((long)floor(shaft) & (long)ANGLE_MASK)), 0.0f, 2.0f);
}

int main(void)
{
    test_diff();
    test_track_turns();
    test_elec();
    test_to_rad();
    test_velocity();
    test_pll();

    printf("\n%s: %d failure(s)\n", failures ? "FAILED" : "OK", failures);
    return failures ? 1 : 0;
}
