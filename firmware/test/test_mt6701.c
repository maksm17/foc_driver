// Host test: gcc -Wall -Wextra -Wdouble-promotion -I../App/Inc test_mt6701.c ../App/Src/mt6701_frame.c -o test_mt6701
#include <stdio.h>

#include "mt6701_frame.h"

static int failures;

static void check_int(const char *name, long got, long expected)
{
    int ok = got == expected;
    printf("%s %-40s got %7ld expected %7ld\n", ok ? "PASS" : "FAIL", name, got, expected);
    if (!ok) {
        failures++;
    }
}

// Build a frame the way the chip would send it.
static uint32_t make_frame(uint16_t angle, uint8_t mg)
{
    uint32_t data = ((uint32_t)angle << 4) | mg;
    return (data << 6) | mt6701_crc6(data);
}

static void test_crc(void)
{
    check_int("crc of all zeros", mt6701_crc6(0U), 0);
    // single 1 at the lowest bit: remainder of x^6 / (x^6 + x + 1) = x + 1
    check_int("crc of 1 = poly without x^6", mt6701_crc6(1U), 0x03);
}

static void test_parse_ok(void)
{
    uint16_t angles[] = { 0, 1, 4096, 8192, 12288, 16383 };
    for (unsigned i = 0; i < sizeof(angles) / sizeof(angles[0]); i++) {
        uint16_t a = 0xFFFF;
        int st = mt6701_parse(make_frame(angles[i], 0), &a);
        char name[48];
        snprintf(name, sizeof(name), "parse angle %u status", angles[i]);
        check_int(name, st, MT6701_OK);
        snprintf(name, sizeof(name), "parse angle %u value", angles[i]);
        check_int(name, a, angles[i]);
    }
}

static void test_status(void)
{
    uint16_t a;
    check_int("Mg = 1 -> field strong", mt6701_parse(make_frame(100, 0x1), &a), MT6701_FIELD_STRONG);
    check_int("Mg = 2 -> field weak", mt6701_parse(make_frame(100, 0x2), &a), MT6701_FIELD_WEAK);
    check_int("Mg = 8 -> track lost", mt6701_parse(make_frame(100, 0x8), &a), MT6701_TRACK_LOST);
    check_int("Mg = 4 (push button) -> ok", mt6701_parse(make_frame(100, 0x4), &a), MT6701_OK);
    check_int("angle still read with weak field", a, 100);
}

static void test_bit_errors(void)
{
    // flip each of the 24 bits once: the CRC must catch every single-bit error
    uint32_t good = make_frame(5555, 0);
    int caught = 0;
    for (unsigned bit = 0; bit < MT6701_FRAME_BITS; bit++) {
        uint16_t a = 777;
        if (mt6701_parse(good ^ (1UL << bit), &a) == MT6701_CRC_BAD && a == 777) {
            caught++;
        }
    }
    check_int("single bit errors caught (of 24)", caught, 24);

    // Whole frame shifted by one bit (SPI samples on the wrong edge). CRC with start value 0 cannot
    // see this when the bit that falls out is 0: then the shifted frame is valid too (angle x2 or /2).
    // It happens for exactly half of all angles, so a wrong edge shows up as ~50 % CRC errors.
    int rejected_left = 0;
    int rejected_right = 0;
    for (uint32_t ang = 0; ang < 16384U; ang++) {
        uint32_t f = make_frame((uint16_t)ang, 0);
        uint16_t a;
        rejected_left += mt6701_parse((f << 1) & 0xFFFFFFUL, &a) == MT6701_CRC_BAD;
        rejected_right += mt6701_parse(f >> 1, &a) == MT6701_CRC_BAD;
    }
    check_int("shifted left: rejected (of 16384)", rejected_left, 8192);
    check_int("shifted right: rejected (of 16384)", rejected_right, 8192);
}

int main(void)
{
    test_crc();
    test_parse_ok();
    test_status();
    test_bit_errors();

    printf("\n%s: %d failure(s)\n", failures ? "FAILED" : "OK", failures);
    return failures ? 1 : 0;
}
