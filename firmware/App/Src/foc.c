#include "foc.h"

// FOC math, no HAL (tested on PC). Theory with pictures: docs/FOC_MATEMATYKA.md

#define ONE_THIRD     0.33333333f
#define INV_SQRT3     0.57735027f
#define SQRT3_BY_2    0.86602540f
#define VBUS_MIN      1.0f // [V] below: no PWM math, output 50 %

static float clamp01(float x)
{
    if (x < 0.0f) {
        return 0.0f;
    }
    if (x > 1.0f) {
        return 1.0f;
    }
    return x;
}

static float max3(float a, float b, float c)
{
    float m = (a > b) ? a : b;
    return (m > c) ? m : c;
}

static float min3(float a, float b, float c)
{
    float m = (a < b) ? a : b;
    return (m < c) ? m : c;
}

// 3 phase currents -> 2 axes, alpha along phase A. Uses all 3: noise averages out.
foc_ab_t foc_clarke(float ia, float ib, float ic)
{
    foc_ab_t out;
    out.alpha = (2.0f * ia - ib - ic) * ONE_THIRD; 
    out.beta = (ib - ic) * INV_SQRT3;
    return out;
}

// Rotate into the rotor frame: d along the magnet (no torque), q across it (torque).
foc_dq_t foc_park(foc_ab_t ab, float sin_th, float cos_th)
{
    foc_dq_t out;
    out.d = ab.alpha * cos_th + ab.beta * sin_th;
    out.q = -ab.alpha * sin_th + ab.beta * cos_th;
    return out;
}

// Back from the rotor frame to the stator frame.
foc_ab_t foc_inv_park(foc_dq_t dq, float sin_th, float cos_th)
{
    foc_ab_t out;
    out.alpha = dq.d * cos_th - dq.q * sin_th;
    out.beta = dq.d * sin_th + dq.q * cos_th;
    return out;
}

// Voltage [V] -> duty 0..1 per phase. Same shift on all 3 phases (motor sees only differences)
// gives up to VBUS/sqrt(3) instead of VBUS/2.
foc_duty_t foc_svpwm(foc_ab_t v, float vbus)
{
    foc_duty_t out = { 0.5f, 0.5f, 0.5f };

    if (vbus < VBUS_MIN) {
        return out;
    }

    float va = v.alpha; // inverse Clarke: 2 axes -> 3 phases
    float vb = -0.5f * v.alpha + SQRT3_BY_2 * v.beta;
    float vc = -0.5f * v.alpha - SQRT3_BY_2 * v.beta;

    float v_cm = 0.5f * (max3(va, vb, vc) + min3(va, vb, vc)); // shift that centers the 3 phases
    float inv_vbus = 1.0f / vbus;

    out.a = clamp01(0.5f + (va - v_cm) * inv_vbus);
    out.b = clamp01(0.5f + (vb - v_cm) * inv_vbus);
    out.c = clamp01(0.5f + (vc - v_cm) * inv_vbus);
    return out;
}
