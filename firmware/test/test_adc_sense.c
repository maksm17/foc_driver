// Host test: gcc -I../App/Inc test_adc_sense.c ../App/Src/adc_sense.c -lm -o test_adc_sense
#include <math.h>
#include <stdio.h>

#include "adc_sense.h"

static int failures;

static void check_near(const char *name, float got, float expected, float tol)
{
    int ok = fabsf(got - expected) <= tol;
    printf("%s %-28s got %9.3f expected %9.3f\n", ok ? "PASS" : "FAIL", name, (double)got, (double)expected);
    if (!ok) {
        failures++;
    }
}

static void check_temp(const char *name, unsigned raw, float expected)
{
    float t = 0.0f;
    if (!adc_to_temp((uint16_t)raw, &t)) {
        printf("FAIL %-28s returned fault\n", name);
        failures++;
        return;
    }
    check_near(name, t, expected, 0.5f);
}

static void check_temp_fault(const char *name, unsigned raw)
{
    float t = 123.0f;
    int ok = !adc_to_temp((uint16_t)raw, &t) && t == 123.0f;
    printf("%s %-28s fault, value untouched\n", ok ? "PASS" : "FAIL", name);
    if (!ok) {
        failures++;
    }
}

int main(void)
{
    check_near("vbus raw 0", adc_to_vbus(0), 0.0f, 0.001f);
    check_near("vbus raw 1404 (6S full)", adc_to_vbus(1404), 25.20f, 0.02f);
    check_near("vbus raw 4095 (max)", adc_to_vbus(4095), 73.51f, 0.02f);

    check_near("amps raw = offset", adc_to_amps(2048, 2048.0f), 0.0f, 0.0001f);
    check_near("amps raw 2049 (1 LSB up)", adc_to_amps(2049, 2048.0f), 0.0201f, 0.0002f);
    check_near("amps 100 LSB below offset", adc_to_amps(1948, 2048.0f), -2.015f, 0.005f);
    check_near("amps fractional offset", adc_to_amps(2031, 2031.5f), -0.0101f, 0.0002f);

    check_temp("temp raw 2048 (~25 C)", 2048, 25.0f);
    check_temp("temp raw 267 (~100 C)", 267, 100.0f);
    check_temp("temp raw 20 (min valid)", 20, 224.9f);
    check_temp("temp raw 4075 (max valid)", 4075, -60.4f);

    check_temp_fault("temp raw 0 (short)", 0);
    check_temp_fault("temp raw 19", 19);
    check_temp_fault("temp raw 4076", 4076);
    check_temp_fault("temp raw 4095 (open)", 4095);

    printf("\n%s, %d failure(s)\n", failures ? "FAILED" : "ALL OK", failures);
    return failures ? 1 : 0;
}
