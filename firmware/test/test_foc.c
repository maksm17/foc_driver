// Host test: gcc -Wall -Wextra -I../App/Inc test_foc.c ../App/Src/foc.c -lm -o test_foc
#include <math.h>
#include <stdio.h>

#include "foc.h"

#define PI_F 3.14159265f

static int failures;

static void check_near(const char *name, float got, float expected, float tol)
{
    int ok = fabsf(got - expected) <= tol;
    printf("%s %-32s got %9.4f expected %9.4f\n", ok ? "PASS" : "FAIL", name, (double)got, (double)expected);
    if (!ok) {
        failures++;
    }
}

static void test_clarke_sine(void)
{
    const float amp = 10.0f;
    char name[48];

    for (int deg = 0; deg < 360; deg += 45) {
        float th = (float)deg * PI_F / 180.0f;
        float ia = amp * cosf(th);
        float ib = amp * cosf(th - 2.0f * PI_F / 3.0f);
        float ic = amp * cosf(th + 2.0f * PI_F / 3.0f);

        foc_ab_t ab = foc_clarke(ia, ib, ic);

        snprintf(name, sizeof name, "clarke %3d deg alpha", deg);
        check_near(name, ab.alpha, amp * cosf(th), 1e-3f);
        snprintf(name, sizeof name, "clarke %3d deg beta", deg);
        check_near(name, ab.beta, amp * sinf(th), 1e-3f);
    }
}

static void test_clarke_common_offset(void)
{
    foc_ab_t clean = foc_clarke(3.0f, -1.0f, -2.0f);
    foc_ab_t shifted = foc_clarke(3.5f, -0.5f, -1.5f);

    check_near("clarke common offset alpha", shifted.alpha, clean.alpha, 1e-5f);
    check_near("clarke common offset beta", shifted.beta, clean.beta, 1e-5f);
}

static void test_park_pure_q(void)
{
    const float amp = 5.0f;
    char name[48];

    for (int deg = 0; deg < 360; deg += 60) {
        float th = (float)deg * PI_F / 180.0f;
        float cur = th + PI_F / 2.0f;
        foc_ab_t ab = { amp * cosf(cur), amp * sinf(cur) };

        foc_dq_t dq = foc_park(ab, sinf(th), cosf(th));

        snprintf(name, sizeof name, "park %3d deg d", deg);
        check_near(name, dq.d, 0.0f, 1e-4f);
        snprintf(name, sizeof name, "park %3d deg q", deg);
        check_near(name, dq.q, amp, 1e-4f);
    }
}

static void test_park_roundtrip(void)
{
    float th = 1.234f;
    foc_dq_t dq = { 1.5f, -2.5f };

    foc_dq_t back = foc_park(foc_inv_park(dq, sinf(th), cosf(th)), sinf(th), cosf(th));

    check_near("park roundtrip d", back.d, dq.d, 1e-5f);
    check_near("park roundtrip q", back.q, dq.q, 1e-5f);
}

static void test_svpwm_zero(void)
{
    foc_ab_t v = { 0.0f, 0.0f };
    foc_duty_t d = foc_svpwm(v, 24.0f);

    check_near("svpwm zero a", d.a, 0.5f, 1e-6f);
    check_near("svpwm zero b", d.b, 0.5f, 1e-6f);
    check_near("svpwm zero c", d.c, 0.5f, 1e-6f);
}

static void test_svpwm_max_circle(void)
{
    const float vbus = 24.0f;
    const float amp = 0.999f * vbus / sqrtf(3.0f);
    char name[48];

    for (int deg = 0; deg < 360; deg += 15) {
        float th = (float)deg * PI_F / 180.0f;
        foc_ab_t v = { amp * cosf(th), amp * sinf(th) };
        foc_duty_t d = foc_svpwm(v, vbus);

        float vab_want = amp * (cosf(th) - cosf(th - 2.0f * PI_F / 3.0f));
        float vbc_want = amp * (cosf(th - 2.0f * PI_F / 3.0f) - cosf(th + 2.0f * PI_F / 3.0f));

        snprintf(name, sizeof name, "svpwm %3d deg v_ab", deg);
        check_near(name, (d.a - d.b) * vbus, vab_want, 1e-3f);
        snprintf(name, sizeof name, "svpwm %3d deg v_bc", deg);
        check_near(name, (d.b - d.c) * vbus, vbc_want, 1e-3f);

        float hi = fmaxf(d.a, fmaxf(d.b, d.c));
        float lo = fminf(d.a, fminf(d.b, d.c));
        snprintf(name, sizeof name, "svpwm %3d deg centered", deg);
        check_near(name, hi + lo, 1.0f, 1e-5f);
    }
}

static void test_svpwm_overmodulation(void)
{
    foc_ab_t v = { 30.0f, 0.0f };
    foc_duty_t d = foc_svpwm(v, 24.0f);

    check_near("svpwm overmod a clamped", d.a, 1.0f, 1e-6f);
    check_near("svpwm overmod c clamped", d.c, 0.0f, 1e-6f);
}

static void test_svpwm_low_vbus(void)
{
    foc_ab_t v = { 5.0f, 0.0f };
    foc_duty_t d = foc_svpwm(v, 0.0f);

    check_near("svpwm vbus 0 -> a 0.5", d.a, 0.5f, 1e-6f);
}

int main(void)
{
    test_clarke_sine();
    test_clarke_common_offset();
    test_park_pure_q();
    test_park_roundtrip();
    test_svpwm_zero();
    test_svpwm_max_circle();
    test_svpwm_overmodulation();
    test_svpwm_low_vbus();

    printf("\n%s: %d failure(s)\n", failures ? "FAILED" : "OK", failures);
    return failures ? 1 : 0;
}
