#include "cli.h"
#include "adc.h"
#include "adc_sense.h"
#include "drv8323.h"
#include "protection.h"
#include "pwm.h"
#include "motor.h"
#include "calib.h"
#include "angle.h"
#include "cordic.h"
#include "encoder_mt6701.h"
#include "foc.h"
#include "timing.h"
#include "board.h"
#include "can.h"
#include "config.h"
#include "uart.h"
#include "watchdog.h"
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Command flow: cli_poll -> handle_char (build line) -> end_of_line (check line)
 *   -> execute (split into words, find in commands[]) -> cmd_xxx (do the work). */

// One row of the command table: name typed by user, function to call, text for help.
typedef struct
{
    const char *name;
    void (*handler)(int argc, char **argv);
    const char *help;
} cli_cmd_t;

static void cmd_help(int argc, char **argv);
static void cmd_led(int argc, char **argv);
static void cmd_uptime(int argc, char **argv);
static void cmd_vbus(int argc, char **argv);
static void cmd_temp(int argc, char **argv);
static void cmd_adc(int argc, char **argv);
static void cmd_drv(int argc, char **argv);
static void cmd_fault(int argc, char **argv);
static void print_sources(uint32_t sources);
static void cmd_hang(int argc, char **argv);
static void cmd_bench(int argc, char **argv);
static void cmd_enc(int argc, char **argv);
static void cmd_cur(int argc, char **argv);
static void cmd_motor(int argc, char **argv);
static void cmd_calib(int argc, char **argv);
static void cmd_pwm(int argc, char **argv);
static void cmd_can(int argc, char **argv);
static void motor_decay(int argc, char **argv);
static void motor_step(int argc, char **argv);
static void motor_inertia(void);

// To add a command: write cmd_xxx() and add one row here.
static const cli_cmd_t commands[] = {
    { "help",   cmd_help,   "list commands" },
    { "led",    cmd_led,    "led on|off|blink" },
    { "uptime", cmd_uptime, "time since boot" },
    { "vbus",   cmd_vbus,   "vbus [raw 0..4095], no arg = measure" },
    { "temp",   cmd_temp,   "temp [raw 0..4095], no arg = measure" },
    { "adc",    cmd_adc,    "adc sample count and rate" },
    { "drv",    cmd_drv,    "drv on|off|regs|config" },
    { "fault",  cmd_fault,  "fault [clear]" },
    { "hang",   cmd_hang,   "endless loop, watchdog test (resets the board)" },
    { "bench",  cmd_bench,  "time math functions in CPU cycles" },
    { "enc",    cmd_enc,    "enc [scope]: read once | read every 1 ms until a key (for oscilloscope)" },
    { "motor",  cmd_motor,  "motor on|off | vd <mV> <deg el> | spin | vq | decay <mV> [dump] | step <mA lo> <mA hi> | idq <mA d> <mA q> | mit <mNm/rad> <uNm*s/rad> | pos <deg> | vel <uNm*s/rad> <mrad/s> | inertia | dq" },
    { "cur",    cmd_cur,    "cur [cal|stat]: phase currents; cal = offsets (drv on, MOE 0); stat = noise" },
    { "calib",  cmd_calib,  "calib [start [mV]|stop|curve|comp [on|off]|save]: pole pairs, dir, offset, encoder error (rotor turns freely)" },
    { "pwm",    cmd_pwm,    "TIM1 registers: output switches and duty per phase" },
    { "can",    cmd_can,    "CAN counters, error state and error types" },
};

#define CMD_COUNT (sizeof(commands) / sizeof(commands[0]))

static char line[CLI_LINE_MAX];
static uint32_t line_len;
static bool line_bad; // too long, whole line will be dropped
static char prev_char;
static bool enc_scope;
static uint32_t enc_scope_last;

// Prints every row of commands[].
static void cmd_help(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    for (size_t i = 0; i < CMD_COUNT; i++)
    {
        printf("  %-8s %s\n", commands[i].name, commands[i].help);
    }
}

// "led on|off" = steady LED, "led blink" = back to blinking. Replies OK or usage.
static void cmd_led(int argc, char **argv)
{
    if (argc == 2 && strcmp(argv[1], "on") == 0)
    {
        board_led_set(true);
    }
    else if (argc == 2 && strcmp(argv[1], "off") == 0)
    {
        board_led_set(false);
    }
    else if (argc == 2 && strcmp(argv[1], "blink") == 0)
    {
        board_led_blink();
    }
    else
    {
        printf("usage: led on|off|blink\n");
        return;
    }
    printf("OK\n");
}

// Prints time since boot.
static void cmd_uptime(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    printf("%lu ms\n", (unsigned long)board_millis());
}

// newlib-nano printf has no %f
static void print_tenths(float x)
{
    int32_t t = (int32_t)lroundf(x * 10.0f);
    const char *sign = (t < 0) ? "-" : "";
    if (t < 0)
    {
        t = -t;
    }
    printf("%s%ld.%ld", sign, (long)(t / 10), (long)(t % 10));
}

static bool parse_raw(const char *s, uint16_t *raw)
{
    char *end;
    unsigned long v = strtoul(s, &end, 10);
    if (end == s || *end != '\0' || v > ADC_MAX_COUNT)
    {
        return false;
    }
    *raw = (uint16_t)v;
    return true;
}

// No argument: latest measured value. One argument: raw value typed by user (test of conversion).
static bool get_raw(int argc, char **argv, uint16_t (*live)(void), uint16_t *raw)
{
    if (argc == 1)
    {
        if (adc_sample_count() == 0U) // no ISR yet: raw would be a fake 0, not a measurement
        {
            printf("ERR no ADC samples (TIM1 trigger not running?)\n");
            return false;
        }
        *raw = live(); // adc_raw_vbus or adc_raw_ntc, passed by caller
        return true;
    }
    if (argc == 2 && parse_raw(argv[1], raw))
    {
        return true;
    }
    printf("usage: %s [raw 0..4095]\n", argv[0]);
    return false;
}

static void cmd_vbus(int argc, char **argv)
{
    uint16_t raw;
    if (!get_raw(argc, argv, adc_raw_vbus, &raw))
    {
        return;
    }
    print_tenths(adc_to_vbus(raw));
    printf(" V (raw %u)\n", (unsigned)raw); // raw shown to tell ADC problem from conversion problem
}

static void cmd_temp(int argc, char **argv)
{
    uint16_t raw;
    if (!get_raw(argc, argv, adc_raw_ntc, &raw))
    {
        return;
    }
    float t;
    if (!adc_to_temp(raw, &t))
    {
        printf("ERR NTC fault (shorted or open), raw %u\n", (unsigned)raw);
        return;
    }
    print_tenths(t);
    printf(" C (raw %u)\n", (unsigned)raw);
}

static void cmd_adc(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    static uint32_t last_count; // static: kept between calls, rate = change since previous call
    static uint32_t last_ms;

    uint32_t count = adc_sample_count();
    uint32_t ms = board_millis();
    uint32_t d_count = count - last_count; // unsigned subtraction stays correct after wrap-around
    uint32_t d_ms = ms - last_ms;
    last_count = count;
    last_ms = ms;

    printf("samples %lu", (unsigned long)count);
    if (d_ms > 0U)
    {
        printf(", %lu/s since last call", (unsigned long)((uint64_t)d_count * 1000U / d_ms)); // 64-bit: d_count * 1000 overflows 32 bit after ~3.5 min
    }
    printf("\n");
}

static const char *const drv_reg_names[DRV_REG_COUNT] = {
    "FAULT1", "FAULT2", "DRIVER", "GATE_HS", "GATE_LS", "OCP", "CSA",
};

static void drv_print_regs(void)
{
    for (uint8_t a = 0; a < DRV_REG_COUNT; a++)
    {
        uint16_t v;
        if (!drv_read(a, &v))
        {
            printf("ERR read 0x%X failed\n", (unsigned)a);
            return;
        }
        printf("  0x%X %-8s 0x%03X\n", (unsigned)a, drv_reg_names[a], (unsigned)v);
    }
}

static void cmd_drv(int argc, char **argv)
{
    if (argc == 2 && strcmp(argv[1], "on") == 0)
    {
        if (drv_is_enabled()) // re-config would mask nFAULT while the bridge may be switching
        {
            printf("ERR drv already on (use 'drv off' first)\n");
            return;
        }
        if (protection_tripped() != 0U)
        {
            printf("ERR fault latched (0x%lX): run 'fault clear' first\n", (unsigned long)protection_tripped());
            return;
        }
        uint32_t limits = protection_check_limits();
        if (limits != 0U)
        {
            printf("ERR limits not OK, DRV stays off:\n");
            print_sources(limits);
            return;
        }
        uint8_t bad;
        if (!protection_drv_on(&bad))
        {
            if (protection_tripped() != 0U)
            {
                printf("ERR nFAULT right after wake, see 'fault'\n");
            }
            else
            {
                printf("ERR config failed at reg 0x%X, DRV_EN=0\n", (unsigned)bad);
            }
            return;
        }
        printf("OK DRV_EN=1, config verified (MOE stays 0)\n");
    }
    else if (argc == 2 && strcmp(argv[1], "off") == 0)
    {
        protection_drv_off();
        printf("OK DRV_EN=0\n");
    }
    else if (argc == 2 && strcmp(argv[1], "regs") == 0)
    {
        if (!drv_is_enabled())
        {
            printf("ERR DRV sleeping, SPI off: run 'drv on' first\n");
            return;
        }
        drv_print_regs();
    }
    else if (argc == 2 && strcmp(argv[1], "config") == 0)
    {
        if (!drv_is_enabled())
        {
            printf("ERR DRV sleeping, SPI off: run 'drv on' first\n");
            return;
        }
        uint8_t bad;
        if (!drv_configure(&bad))
        {
            printf("ERR config failed at reg 0x%X (write or readback mismatch)\n", (unsigned)bad);
            return;
        }
        printf("OK config written and verified\n");
        drv_print_regs();
    }
    else
    {
        printf("usage: drv on|off|regs|config\n");
    }
}

// SLVSDJ3 Table 8-12, index = bit number
static const char *const fault1_bits[DRV_REG_BITS] = {
    [10] = "FAULT    any fault (mirrors nFAULT)",
    [9]  = "VDS_OCP  MOSFET overcurrent (VDS)",
    [8]  = "GDF      gate drive fault",
    [7]  = "UVLO     VM undervoltage",
    [6]  = "OTSD     DRV overtemperature shutdown",
    [5]  = "VDS_HA   overcurrent high-side A",
    [4]  = "VDS_LA   overcurrent low-side A",
    [3]  = "VDS_HB   overcurrent high-side B",
    [2]  = "VDS_LB   overcurrent low-side B",
    [1]  = "VDS_HC   overcurrent high-side C",
    [0]  = "VDS_LC   overcurrent low-side C",
};

// SLVSDJ3 Table 8-13, index = bit number
static const char *const fault2_bits[DRV_REG_BITS] = {
    [10] = "SA_OC    shunt overcurrent A",
    [9]  = "SB_OC    shunt overcurrent B",
    [8]  = "SC_OC    shunt overcurrent C",
    [7]  = "OTW      DRV overtemperature warning",
    [6]  = "CPUV     charge pump undervoltage",
    [5]  = "VGS_HA   gate fault high-side A",
    [4]  = "VGS_LA   gate fault low-side A",
    [3]  = "VGS_HB   gate fault high-side B",
    [2]  = "VGS_LB   gate fault low-side B",
    [1]  = "VGS_HC   gate fault high-side C",
    [0]  = "VGS_LC   gate fault low-side C",
};

static const char *const source_names[] = {
    "NFAULT     DRV8323 reported a fault (see registers below)",
    "VBUS_LOW   bus voltage below minimum",
    "VBUS_HIGH  bus voltage above maximum",
    "OVERTEMP   MOSFET temperature too high",
    "NTC_FAULT  temperature sensor shorted or open",
    "NO_ADC     no ADC samples, limits unknown",
    "ENCODER    too many bad encoder frames in a row",
    "OVERCUR    phase current above CUR_TRIP_A",
    "I2T        winding heat model above I2T_TRIP_FILL",
};

#define SOURCE_COUNT (sizeof(source_names) / sizeof(source_names[0]))

static void print_sources(uint32_t sources)
{
    for (uint32_t bit = 0U; bit < SOURCE_COUNT; bit++)
    {
        if ((sources & (1U << bit)) != 0U)
        {
            printf("    %s\n", source_names[bit]);
        }
    }
}

static void print_fault_bits(const char *reg_name, uint16_t value, const char *const names[DRV_REG_BITS])
{
    printf("  %s 0x%03X%s\n", reg_name, (unsigned)value, (value == 0U) ? " (none)" : "");
    for (int bit = (int)DRV_REG_BITS - 1; bit >= 0; bit--)
    {
        if ((value & (1U << bit)) != 0U)
        {
            printf("    %s\n", names[bit]);
        }
    }
}

static void cmd_fault(int argc, char **argv)
{
    if (argc == 1)
    {
        printf("latched 0x%lX, nFAULT pin %s\n", (unsigned long)protection_tripped(),
               protection_nfault_active() ? "LOW (active)" : "high");
        print_sources(protection_tripped());
        uint32_t limits = protection_check_limits();
        printf("limits now: %s\n", (limits == 0U) ? "OK" : "out of range");
        print_sources(limits);
        uint16_t f1;
        uint16_t f2;
        if (protection_drv_faults(&f1, &f2))
        {
            printf("last DRV fault registers:\n");
            print_fault_bits("FAULT1", f1, fault1_bits);
            print_fault_bits("FAULT2", f2, fault2_bits);
        }
    }
    else if (argc == 2 && strcmp(argv[1], "clear") == 0)
    {
        if (!protection_clear())
        {
            printf("ERR fault registers not saved yet or DRV still on\n");
            return;
        }
        printf("OK cleared, bridge stays off\n");
    }
    else
    {
        printf("usage: fault [clear]\n");
    }
}

static void cmd_hang(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    printf("hanging, watchdog should reset in %u ms\n", (unsigned)WDG_TIMEOUT_MS);
    for (;;)
    {
    }
}

/* bench: how many CPU cycles math functions take.
 * volatile in/out: otherwise the compiler precomputes or deletes the work and we measure 0. */

#define BENCH_STEP_RAD (6.28318531f / (float)BENCH_RUNS)

static volatile float bench_in;
static volatile float bench_out;
static volatile uint16_t bench_counts;

static void bench_empty(void) // cost of the call itself, subtract it from the others
{
}

static void bench_sincos(void)
{
    float x = bench_in;
    bench_out = sinf(x) + cosf(x);
}

static void bench_cordic(void)
{
    float s;
    float c;
    cordic_sincos(bench_counts, &s, &c);
    bench_out = s + c;
}

static void bench_park(void)
{
    foc_ab_t ab = { bench_in, 0.5f };
    foc_dq_t dq = foc_park(ab, 0.6f, 0.8f);
    bench_out = dq.d + dq.q;
}

// min = clean time (an interrupt can only make it longer), max = worst case
static void bench_one(const char *name, void (*fn)(void))
{
    uint32_t min = UINT32_MAX;
    uint32_t max = 0U;

    for (uint32_t i = 0U; i < BENCH_RUNS; i++)
    {
        bench_in = (float)i * BENCH_STEP_RAD;
        bench_counts = (uint16_t)(i * ANGLE_COUNTS / BENCH_RUNS);
        uint32_t t = timing_now();
        fn();
        uint32_t c = timing_since(t);
        if (c < min)
        {
            min = c;
        }
        if (c > max)
        {
            max = c;
        }
    }

    printf("  %-8s min %5lu cyc %6lu ns   max %5lu cyc\n", name,
           (unsigned long)min, (unsigned long)timing_to_ns(min), (unsigned long)max);
}

// largest difference CORDIC vs sinf/cosf, printed in units of 1e-7 (printf has no %f)
static void bench_cordic_error(void)
{
    float max_err = 0.0f;

    for (uint32_t counts = 0U; counts < ANGLE_COUNTS; counts += BENCH_ERR_STEP)
    {
        float s;
        float c;
        cordic_sincos((uint16_t)counts, &s, &c);
        float rad = angle_to_rad((uint16_t)counts);
        float es = fabsf(s - sinf(rad));
        float ec = fabsf(c - cosf(rad));
        if (es > max_err)
        {
            max_err = es;
        }
        if (ec > max_err)
        {
            max_err = ec;
        }
    }

    printf("  cordic max error vs sinf/cosf: %lu e-7\n", (unsigned long)(max_err * 1.0e7f));
}

static void cmd_bench(int argc, char **argv)
{
    (void)argc;
    (void)argv;
#ifdef __OPTIMIZE__
    printf("optimized build, %u runs each\n", (unsigned)BENCH_RUNS);
#else
    printf("-O0 build (Debug), %u runs each, numbers are pessimistic\n", (unsigned)BENCH_RUNS);
#endif
    bench_one("empty", bench_empty);
    bench_one("sin+cos", bench_sincos);
    bench_one("cordic", bench_cordic);
    bench_one("park", bench_park);
    bench_cordic_error();
}

static const char *const enc_status_names[] = {
    [MT6701_OK]           = "OK",
    [MT6701_CRC_BAD]      = "CRC BAD (frame damaged or wrong SPI mode)",
    [MT6701_FIELD_STRONG] = "magnet too close",
    [MT6701_FIELD_WEAK]   = "magnet too far or missing",
    [MT6701_TRACK_LOST]   = "track lost",
};

static void cmd_enc(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    uint16_t angle = 0U;
    uint32_t raw;
    if (pwm_outputs_enabled()) // the ISR owns SPI now
    {
        angle = motor_mech_angle();
        printf("ISR angle %u / %lu = ", (unsigned)angle, (unsigned long)ANGLE_COUNTS);
        print_tenths((float)angle * (360.0f / (float)ANGLE_COUNTS));
        printf(" deg\n");
        return;
    }
    if (argc == 2 && strcmp(argv[1], "scope") == 0)
    {
        enc_scope = true;
        enc_scope_last = board_millis();
        printf("encoder read every %u ms, any key stops\n", (unsigned)ENC_SCOPE_PERIOD_MS);
        return;
    }
    mt6701_status_t st = enc_read(&angle, &raw);

    printf("raw 0x%06lX  %s\n", (unsigned long)raw, enc_status_names[st]); // raw shown: lets you see a 1-bit shift by eye
    if (st != MT6701_CRC_BAD)
    {
        printf("angle %u / %lu = ", (unsigned)angle, (unsigned long)ANGLE_COUNTS);
        print_tenths((float)angle * (360.0f / (float)ANGLE_COUNTS));
        printf(" deg\n");
    }
    enc_stats_t s = enc_stats();
    printf("reads %lu, crc bad %lu, field warnings %lu\n",
           (unsigned long)s.reads, (unsigned long)s.crc_bad, (unsigned long)s.field_bad);
}

static void cur_calibrate(void)
{
    if (!drv_is_enabled()) // asleep DRV: CSA off, ADC sees ~0 V instead of VREF/2
    {
        printf("ERR drv is off, run 'drv on' first\n");
        return;
    }
    if (pwm_outputs_enabled()) // current may flow, offsets would include it
    {
        printf("ERR PWM outputs on (MOE = 1)\n");
        return;
    }
    if (adc_calibrate_offsets() != MOD_OK)
    {
        printf("ERR calibration failed (no samples or offset > %d LSB from nominal), old offsets kept\n",
               (int)ADC_CUR_OFFSET_TOL);
        return;
    }
    printf("OK\n");
}

static const char phase_names[ADC_PHASES] = { 'A', 'B', 'C' };

static void cur_stat(void)
{
    if (!drv_is_enabled()) // asleep CSA: ~0 V, statistics of nothing
    {
        printf("ERR drv is off, run 'drv on' first\n");
        return;
    }
    adc_noise_t s[ADC_PHASES];
    if (adc_noise_stats(s) != MOD_OK)
    {
        printf("ERR no ADC samples\n");
        return;
    }
    printf("%u samples, MOE %u, all in LSB (1 LSB = ", (unsigned)ADC_STAT_SAMPLES, pwm_outputs_enabled() ? 1U : 0U);
    print_tenths(AMPS_PER_LSB * 1000.0f);
    printf(" mA)\n");
    for (uint32_t i = 0U; i < ADC_PHASES; i++)
    {
        printf("%c: mean ", phase_names[i]);
        print_tenths(s[i].mean);
        printf("  min %4u  max %4u  p-p %3u  std ", (unsigned)s[i].min, (unsigned)s[i].max,
               (unsigned)(s[i].max - s[i].min));
        print_tenths(s[i].stddev);
        printf(" = %ld mA\n", (long)lroundf(s[i].stddev * AMPS_PER_LSB * 1000.0f));
    }
}

static void cmd_cur(int argc, char **argv)
{
    if (argc == 2 && strcmp(argv[1], "cal") == 0)
    {
        cur_calibrate();
        return;
    }
    if (argc == 2 && strcmp(argv[1], "stat") == 0)
    {
        cur_stat();
        return;
    }
    if (argc != 1)
    {
        printf("usage: cur [cal|stat]\n");
        return;
    }
    if (adc_sample_count() == 0U)
    {
        printf("ERR no ADC samples (TIM1 trigger not running?)\n");
        return;
    }

    uint16_t raw[ADC_PHASES];
    float amps[ADC_PHASES];
    adc_raw_currents(raw);
    adc_currents(amps); // next ISR sample, may differ from raw by one sample

    float sum = 0.0f;
    for (uint32_t i = 0U; i < ADC_PHASES; i++)
    {
        printf("%c: raw %4u  offset ", phase_names[i], (unsigned)raw[i]);
        print_tenths(adc_current_offset(i));
        printf("  %5ld mA\n", (long)lroundf(amps[i] * 1000.0f));
        sum += amps[i];
    }
    printf("sum %ld mA (should be ~0: what flows in must flow out)\n", (long)lroundf(sum * 1000.0f));
}

static const char *const motor_start_names[] = {
    [MOTOR_START_OK]      = "OK",
    [MOTOR_START_TRIPPED] = "ERR fault latched, see 'fault', then 'fault clear'",
    [MOTOR_START_LIMITS]  = "ERR VBUS or temperature out of range, see 'fault'",
    [MOTOR_START_DRV_OFF] = "ERR drv is off, run 'drv on'",
    [MOTOR_START_NOT_CAL] = "ERR current offsets not calibrated, run 'cur cal'",
    [MOTOR_START_ENCODER] = "ERR bad encoder frame, see 'enc'",
};

static bool calib_running(void)
{
    calib_state_t st = calib_state();
    return st == CALIB_ALIGN || st == CALIB_FORWARD || st == CALIB_BACKWARD;
}

static void cmd_motor(int argc, char **argv)
{
    if (calib_running() && !(argc == 2 && strcmp(argv[1], "off") == 0))
    {
        printf("ERR calib running, 'motor off' or 'calib stop' to abort\n");
        return;
    }
    if (argc == 2 && strcmp(argv[1], "on") == 0)
    {
        printf("%s\n", motor_start_names[motor_start()]);
        return;
    }
    if (argc == 2 && strcmp(argv[1], "off") == 0)
    {
        motor_stop();
        printf("OK\n");
        return;
    }
    if (argc == 4 && strcmp(argv[1], "vd") == 0)
    {
        char *end_v;
        char *end_d;
        long mv = strtol(argv[2], &end_v, 10); // integers: strtof would add ~12 KB of Flash
        long deg = strtol(argv[3], &end_d, 10);
        if (*end_v != '\0' || *end_d != '\0' || end_v == argv[2] || end_d == argv[3] || mv < 0)
        {
            printf("usage: motor vd <mV >= 0> <deg el>\n");
            return;
        }
        if (!pwm_outputs_enabled())
        {
            printf("ERR run 'motor on' first\n");
            return;
        }
        long deg_wrapped = ((deg % 360L) + 360L) % 360L; // -90 deg = 270 deg
        float vd = (float)mv / 1000.0f;
        motor_set_voltage(vd, (uint16_t)((uint32_t)deg_wrapped * ANGLE_COUNTS / 360UL));
        printf("OK vd %ld mV (max %ld mV)\n", (long)lroundf((vd > CAL_VD_MAX ? CAL_VD_MAX : vd) * 1000.0f),
               (long)lroundf(CAL_VD_MAX * 1000.0f));
        return;
    }
    if (argc == 4 && strcmp(argv[1], "spin") == 0)
    {
        char *end_v;
        char *end_s;
        long mv = strtol(argv[2], &end_v, 10);
        long speed = strtol(argv[3], &end_s, 10);
        if (*end_v != '\0' || *end_s != '\0' || end_v == argv[2] || end_s == argv[3] || mv < 0)
        {
            printf("usage: motor spin <mV >= 0> <deg el/s>\n");
            return;
        }
        if (!pwm_outputs_enabled())
        {
            printf("ERR run 'motor on' first\n");
            return;
        }
        motor_spin((float)mv / 1000.0f, (int32_t)speed);
        printf("OK spin (max %d deg el/s, %ld mV), 'motor off' to stop\n", SPIN_MAX_DEG_S,
               (long)lroundf(CAL_VD_MAX * 1000.0f));
        return;
    }
    if (argc == 3 && strcmp(argv[1], "vq") == 0)
    {
        char *end;
        long mv = strtol(argv[2], &end, 10);
        if (*end != '\0' || end == argv[2])
        {
            printf("usage: motor vq <mV>, negative = other way\n");
            return;
        }
        if (!pwm_outputs_enabled())
        {
            printf("ERR run 'motor on' first\n");
            return;
        }
        if (!motor_angle_ok())
        {
            printf("ERR no angle calibration, run 'calib start' first\n");
            return;
        }
        motor_set_vq((float)mv / 1000.0f);
        printf("OK vq (max +-%ld mV), 'motor off' to stop\n", (long)lroundf(CAL_VD_MAX * 1000.0f));
        return;
    }
    if (argc == 4 && strcmp(argv[1], "idq") == 0)
    {
        char *end_d;
        char *end_q;
        long ma_d = strtol(argv[2], &end_d, 10);
        long ma_q = strtol(argv[3], &end_q, 10);
        if (*end_d != '\0' || *end_q != '\0' || end_d == argv[2] || end_q == argv[3])
        {
            printf("usage: motor idq <mA d> <mA q>\n");
            return;
        }
        if (!pwm_outputs_enabled())
        {
            printf("ERR run 'motor on' first\n");
            return;
        }
        if (!motor_angle_ok())
        {
            printf("ERR no angle calibration, run 'calib start' first\n");
            return;
        }
        motor_set_current_ref((float)ma_d / 1000.0f, (float)ma_q / 1000.0f);
        printf("OK idq (max +-%ld mA, loop voltage max %ld mV), 'motor dq' to watch\n",
               (long)lroundf(CUR_REF_MAX * 1000.0f), (long)lroundf(CUR_V_LIMIT * 1000.0f));
        return;
    }
    if (argc == 2 && strcmp(argv[1], "dq") == 0)
    {
        motor_dq_t m = motor_dq();
        printf("id %ld mA, iq %ld mA, vd %ld mV, vq %ld mV, w ", (long)lroundf(m.id * 1000.0f),
               (long)lroundf(m.iq * 1000.0f), (long)lroundf(m.vd * 1000.0f), (long)lroundf(m.vq * 1000.0f));
        print_tenths(m.w_mech);
        printf(" rad/s (%ld rpm), w_el %ld rad/s, pos ", (long)lroundf(m.w_mech * 60.0f / 6.2831853f),
               (long)lroundf(m.w_mech * (float)MOTOR_POLE_PAIRS));
        print_tenths(m.pos_mech * 57.29578f);
        printf(" deg, i2t %ld %%, limit %ld mA\n", (long)lroundf(m.i2t_fill * 100.0f), (long)lroundf(m.i_allowed * 1000.0f));
        return;
    }
    if ((argc == 3 || argc == 4) && strcmp(argv[1], "decay") == 0)
    {
        motor_decay(argc, argv);
        return;
    }
    if (argc == 4 && strcmp(argv[1], "mit") == 0)
    {
        char *end_p;
        char *end_d;
        long kp = strtol(argv[2], &end_p, 10);
        long kd = strtol(argv[3], &end_d, 10);
        if (*end_p != '\0' || *end_d != '\0' || end_p == argv[2] || end_d == argv[3] || kp < 0 || kd < 0)
        {
            printf("usage: motor mit <kp mNm/rad >= 0> <kd uNm*s/rad >= 0>\n");
            return;
        }
        if (!motor_mit_start((float)kp * 1e-3f, (float)kd * 1e-6f))
        {
            printf("ERR run 'motor on' and 'calib start' (or load) first\n");
            return;
        }
        printf("OK holding this position (kp max %ld mNm/rad, kd max %ld uNm*s/rad, torque max %ld mNm), 'motor pos <deg>'\n",
               (long)lroundf(MIT_KP_MAX * 1e3f), (long)lroundf(MIT_KD_MAX * 1e6f),
               (long)lroundf(CUR_REF_MAX * MOTOR_KT * 1e3f));
        return;
    }
    if (argc == 4 && strcmp(argv[1], "vel") == 0)
    {
        char *end_d;
        char *end_v;
        long kd = strtol(argv[2], &end_d, 10);
        long mrad = strtol(argv[3], &end_v, 10);
        if (*end_d != '\0' || *end_v != '\0' || end_d == argv[2] || end_v == argv[3] || kd < 0)
        {
            printf("usage: motor vel <kd uNm*s/rad >= 0> <mrad/s>\n");
            return;
        }
        if (!motor_vel_start((float)kd * 1e-6f, (float)mrad * 1e-3f))
        {
            printf("ERR run 'motor on' and calibrate first\n");
            return;
        }
        printf("OK speed mode (max +-%ld mrad/s), 'motor dq' to watch\n", (long)lroundf(MIT_VEL_MAX_RAD_S * 1000.0f));
        return;
    }
    if (argc == 2 && strcmp(argv[1], "inertia") == 0)
    {
        motor_inertia();
        return;
    }
    if (argc == 3 && strcmp(argv[1], "pos") == 0)
    {
        char *end;
        long deg = strtol(argv[2], &end, 10);
        if (*end != '\0' || end == argv[2])
        {
            printf("usage: motor pos <deg from the start position>\n");
            return;
        }
        if (!motor_mit_move((float)deg / 57.29578f))
        {
            printf("ERR run 'motor mit' first\n");
            return;
        }
        printf("OK target %ld deg (max +-%ld)\n", deg, (long)lroundf(MIT_POS_MAX_RAD * 57.29578f));
        return;
    }
    if (argc == 4 && strcmp(argv[1], "step") == 0)
    {
        motor_step(argc, argv);
        return;
    }
    printf("usage: motor on|off | vd <mV> <deg el> | spin <mV> <deg el/s> | vq <mV> | decay <mV> [dump] | step <mA> <mA> | idq <mA> <mA> | mit <mNm/rad> <uNm*s/rad> | pos <deg> | vel <uNm*s/rad> <mrad/s> | inertia | dq\n");
}

static void motor_decay(int argc, char **argv)
{
    char *end;
    long mv = strtol(argv[2], &end, 10);
    bool dump = (argc == 4 && strcmp(argv[3], "dump") == 0);
    if (*end != '\0' || end == argv[2] || mv <= 0 || (argc == 4 && !dump))
    {
        printf("usage: motor decay <mV > 0> [dump]\n");
        return;
    }
    if (!motor_decay_start((float)mv / 1000.0f))
    {
        printf("ERR run 'motor on' first\n");
        return;
    }
    uint32_t t0 = board_millis();
    while (motor_decay_busy() && board_millis() - t0 < LM_TIMEOUT_MS)
    {
        watchdog_poll(adc_sample_count()); // bounded wait, still only fed while the ISR runs
    }
    if (motor_decay_busy() || protection_tripped() != 0U || !pwm_outputs_enabled())
    {
        motor_stop();
        printf("ERR decay test stopped (trip or timeout), see 'fault'\n");
        return;
    }

    static float i[LM_LEN]; // static: 512 B off the stack
    motor_decay_result(i);
    if (dump)
    {
        const long us = lroundf(CTRL_TS_S * 1e6f);
        printf("us\tmA (step at %ld us)\n", (long)LM_PRE_SAMPLES * us);
        for (uint32_t k = 0U; k < LM_LEN; k++)
        {
            printf("%ld\t%ld\n", (long)k * us, (long)lroundf(i[k] * 1000.0f));
        }
    }
    float tau;
    float i0;
    bool ok = calib_decay_tau(i, CTRL_TS_S, &tau, &i0);
    printf("start %ld mA", (long)lroundf(i0 * 1000.0f));
    if (!ok)
    {
        printf(", ERR no usable decay (need > %ld mA, try more mV)\n", (long)lroundf(LM_MIN_A * 1000.0f));
        return;
    }
    printf(", tau %ld us, L = tau * R = %ld uH (R = ", (long)lroundf(tau * 1e6f),
           (long)lroundf(tau * MOTOR_R_PHASE * 1e6f));
    print_tenths(MOTOR_R_PHASE * 1000.0f);
    printf(" mOhm)\n");
}

static const char *const calib_state_names[] = {
    [CALIB_IDLE]     = "idle",
    [CALIB_ALIGN]    = "align",
    [CALIB_FORWARD]  = "forward",
    [CALIB_BACKWARD] = "backward",
    [CALIB_DONE]     = "done",
    [CALIB_ERROR]    = "error",
};

static const char *const calib_err_names[] = {
    [CALIB_ERR_NONE]     = "none",
    [CALIB_ERR_START]    = "motor start refused",
    [CALIB_ERR_TRIPPED]  = "protection tripped, see 'fault'",
    [CALIB_ERR_ENCODER]  = "bad encoder frame",
    [CALIB_ERR_NO_MOVE]  = "rotor did not move (blocked? vd too low?)",
    [CALIB_ERR_POLES]    = "pole pairs not an integer (rotor slipped?)",
    [CALIB_ERR_MISMATCH] = "forward and backward disagree",
    [CALIB_ERR_ABORTED]  = "aborted",
    [CALIB_ERR_CONFIG]   = "pole pairs differ from MOTOR_POLE_PAIRS in config.h",
};

static void calib_print_status(void)
{
    calib_state_t st = calib_state();
    printf("state %s", calib_state_names[st]);
    if (st == CALIB_ERROR)
    {
        printf(", error: %s", calib_err_names[calib_error()]);
        if (calib_error() == CALIB_ERR_START)
        {
            printf("\n%s", motor_start_names[calib_start_reason()]);
        }
    }
    printf("\n");

    calib_debug_t d = calib_debug();
    if (st == CALIB_ERROR && (d.failed_in == CALIB_FORWARD || d.failed_in == CALIB_BACKWARD))
    {
        long mech = d.moved >= 0 ? (long)d.moved : -(long)d.moved;
        printf("in %s: field %lu counts el, rotor %ld counts mech", calib_state_names[d.failed_in],
               (unsigned long)d.field_moved, (long)d.moved);
        if (mech > 0)
        {
            printf(" = ");
            print_tenths((float)mech * (360.0f / (float)ANGLE_COUNTS));
            printf(" deg mech, ratio %ld/100", lroundf((float)d.field_moved * 100.0f / (float)mech));
        }
        printf("\n");
        if (calib_error() == CALIB_ERR_MISMATCH)
        {
            printf("offset fwd ");
            print_tenths((float)d.fwd_offset * (360.0f / (float)ANGLE_COUNTS));
            printf(", bwd ");
            print_tenths((float)d.bwd_offset * (360.0f / (float)ANGLE_COUNTS));
            printf(" deg el (max diff %u)\n", (unsigned)CAL_OFFSET_TOL_DEG);
        }
    }

    calib_result_t r = calib_result();
    if (r.valid)
    {
        printf("pole pairs %lu, dir %+d, offset %u counts el = ", (unsigned long)r.pole_pairs, (int)r.dir,
               (unsigned)r.el_offset);
        print_tenths((float)r.el_offset * (360.0f / (float)ANGLE_COUNTS));
        printf(" deg el, %s, compensation %s\n", calib_from_flash() ? "from Flash" : "RAM only, 'calib save' to keep",
               motor_comp_active() ? "on" : "off");
    }
    else
    {
        printf("Flash: %s\n", params_status_str(calib_flash_status()));
    }
}

static void calib_print_curve(void)
{
    if (!calib_curve_ok())
    {
        printf("ERR no curve, run 'calib start' until done\n");
        return;
    }
    const float deg_per_count = 360.0f / (float)ANGLE_COUNTS;
    const uint32_t bins = 1UL << CAL_CURVE_BITS;
    int32_t lo = INT32_MAX;
    int32_t hi = INT32_MIN;
    int32_t sum = 0;
    uint32_t n = 0U;
    printf("mech deg | enc error deg el | friction lag deg el\n");
    for (uint32_t b = 0U; b < bins; b++)
    {
        int32_t err;
        int32_t lag;
        print_tenths((float)b * 360.0f / (float)bins);
        if (!calib_curve(b, &err, &lag))
        {
            printf("\t-\n");
            continue;
        }
        printf("\t");
        print_tenths((float)err * deg_per_count);
        printf("\t");
        print_tenths((float)lag * deg_per_count);
        printf("\n");
        lo = err < lo ? err : lo;
        hi = err > hi ? err : hi;
        sum += err;
        n++;
    }
    if (n == 0U)
    {
        return;
    }
    printf("error min ");
    print_tenths((float)lo * deg_per_count);
    printf(", max ");
    print_tenths((float)hi * deg_per_count);
    printf(", mean ");
    print_tenths((float)sum / (float)n * deg_per_count);
    printf(" deg el; peak-peak ");
    print_tenths((float)(hi - lo) * deg_per_count / (float)MOTOR_POLE_PAIRS);
    printf(" deg mech\n");
}

static void cmd_calib(int argc, char **argv)
{
    if (argc == 1)
    {
        calib_print_status();
        return;
    }
    if (argc == 2 && strcmp(argv[1], "stop") == 0)
    {
        calib_abort();
        printf("OK\n");
        return;
    }
    if ((argc == 2 || argc == 3) && strcmp(argv[1], "start") == 0)
    {
        long mv = CAL_VD_DEFAULT_MV;
        if (argc == 3)
        {
            char *end;
            mv = strtol(argv[2], &end, 10);
            if (*end != '\0' || end == argv[2] || mv <= 0)
            {
                printf("usage: calib start [mV > 0]\n");
                return;
            }
        }
        if (calib_start((float)mv / 1000.0f))
        {
            printf("OK started, ~%lu s; type 'calib' for status\n",
                   (unsigned long)((CAL_ALIGN_MS + 2U * (CAL_TURNS * CAL_TURN_MS + CAL_ALIGN_MS)) / 1000U));
        }
        else
        {
            calib_print_status();
        }
        return;
    }
    if (argc == 2 && strcmp(argv[1], "curve") == 0)
    {
        calib_print_curve();
        return;
    }
    if ((argc == 2 || argc == 3) && strcmp(argv[1], "comp") == 0)
    {
        if (argc == 3)
        {
            bool on = strcmp(argv[2], "on") == 0;
            if ((!on && strcmp(argv[2], "off") != 0) || !motor_comp_enable(on))
            {
                printf("ERR usage: calib comp on|off (on needs a curve from 'calib start')\n");
                return;
            }
        }
        printf("encoder compensation %s\n", motor_comp_active() ? "on" : "off");
        return;
    }
    if (argc == 2 && strcmp(argv[1], "save") == 0)
    {
        params_status_t ps = PARAMS_OK;
        switch (calib_save(&ps))
        {
        case CALIB_SAVE_OK:
            printf("OK saved to Flash (offset, dir, curve %s)\n", motor_comp_active() ? "on" : "off");
            break;
        case CALIB_SAVE_NO_RESULT:
            printf("ERR no new calibration, run 'calib start' first\n");
            break;
        case CALIB_SAVE_MOTOR_ON:
            printf("ERR Flash erase stops the CPU for ~20 ms, run 'motor off' first\n");
            break;
        default:
            printf("ERR %s\n", params_status_str(ps));
            break;
        }
        return;
    }
    printf("usage: calib [start [mV]|stop|curve|comp [on|off]|save]\n");
}

/* 1. Split line into words: "led on" -> argv[0]="led", argv[1]="on", argc=2.
 * 2. Find argv[0] in commands[] and call its handler.
 * argv points into line[], valid only until the next line is typed. */
static void execute(char *s)
{
    char *argv[CLI_MAX_ARGS];
    int argc = 0;

    char *tok = strtok(s, " "); // replaces spaces with '\0', argv points into line[]
    while (tok != NULL && argc < (int)CLI_MAX_ARGS)
    {
        argv[argc++] = tok;
        tok = strtok(NULL, " ");
    }

    if (argc == 0)
    {
        return;
    }
    if (tok != NULL)
    {
        printf("ERR too many arguments\n");
        return;
    }

    for (size_t i = 0; i < CMD_COUNT; i++)
    {
        if (strcmp(argv[0], commands[i].name) == 0)
        {
            commands[i].handler(argc, argv);
            return;
        }
    }
    printf("ERR unknown command '%s', try help\n", argv[0]);
}

/* Called on Enter. Drops the line if it was too long or UART lost bytes,
 * otherwise terminates it with '\0' and executes it. Then resets for the next line. */
static void end_of_line(void)
{
    bool lost = uart_take_overflow();

    if (line_bad || (lost && line_len > 0U))
    {
        printf("ERR line dropped\n");
    }
    else
    {
        line[line_len] = '\0';
        execute(line);
    }

    line_len = 0;
    line_bad = false;
    printf("> ");
}

/* Processes one received char: Enter ends the line, Backspace removes last char,
 * printable chars are stored in line[] and echoed back. Other chars are ignored. */
static void handle_char(char c)
{
    if (c == '\n' && prev_char == '\r') // "\r\n" = one Enter, not two
    {
        prev_char = c;
        return;
    }
    prev_char = c;

    if (c == '\r' || c == '\n')
    {
        printf("\n");
        end_of_line();
    }
    else if (c == '\b' || c == 0x7F) // Backspace (terminals send one of the two)
    {
        if (line_len > 0U)
        {
            line_len--;
            printf("\b \b"); // move back, overwrite with space, move back
        }
    }
    else if (c >= ' ' && c <= '~') // printable ASCII only
    {
        if (line_len < CLI_LINE_MAX - 1U) // keep 1 byte for '\0'
        {
            if (line_len == 0U)
            {
                (void)uart_take_overflow();
            }
            line[line_len++] = c;
            putchar(c); // echo, terminal does not show typed chars itself
        }
        else
        {
            line_bad = true;
        }
    }
}

// Resets line state and prints the first prompt.
mod_status_t cli_init(void)
{
    setvbuf(stdout, NULL, _IONBF, 0); // no stdout buffering, otherwise echo waits for '\n'
    line_len = 0;
    line_bad = false;
    prev_char = 0;
    printf("> ");
    return MOD_OK;
}

// Takes all bytes waiting in UART buffer, returns at once if there are none.
void cli_poll(void)
{
    uint8_t c;
    while (uart_read_byte(&c))
    {
        if (enc_scope) // key only stops the scope mode, it is not part of a command
        {
            enc_scope = false;
            enc_stats_t s = enc_stats();
            printf("stopped: reads %lu, crc bad %lu, field warnings %lu\n> ",
                   (unsigned long)s.reads, (unsigned long)s.crc_bad, (unsigned long)s.field_bad);
            continue;
        }
        handle_char((char)c);
    }

    if (enc_scope && board_millis() - enc_scope_last >= ENC_SCOPE_PERIOD_MS) // typing a command stops the scope first, so the ISR never owns SPI here
    {
        enc_scope_last = board_millis();
        uint16_t angle;
        uint32_t raw;
        (void)enc_read(&angle, &raw);
    }
}

static void print_duty(const char *name, uint32_t ccr, uint32_t arr)
{
    printf("  %s CCR %4lu = ", name, (unsigned long)ccr);
    print_tenths(100.0f * (float)ccr / (float)arr);
    printf(" %%\n");
}

static void cmd_pwm(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    pwm_regs_t r = pwm_regs();
    printf("BDTR  0x%08lX  MOE %s\n", (unsigned long)r.bdtr, pwm_outputs_enabled() ? "1 (bridge on)" : "0 (off)");
    printf("CCER  0x%04lX  (0x0555 or more = 6 phase pins enabled)\n", (unsigned long)r.ccer);
    printf("CCMR1 0x%08lX  CCMR2 0x%08lX  (0x6868 = PWM mode 1 + preload)\n",
           (unsigned long)r.ccmr1, (unsigned long)r.ccmr2);
    printf("ARR   %lu\n", (unsigned long)r.arr);
    print_duty("A", r.ccr_a, r.arr);
    print_duty("B", r.ccr_b, r.arr);
    print_duty("C", r.ccr_c, r.arr);
}

static void motor_step(int argc, char **argv)
{
    (void)argc;
    char *end_lo;
    char *end_hi;
    long lo = strtol(argv[2], &end_lo, 10);
    long hi = strtol(argv[3], &end_hi, 10);
    if (*end_lo != '\0' || *end_hi != '\0' || end_lo == argv[2] || end_hi == argv[3])
    {
        printf("usage: motor step <mA lo> <mA hi>\n");
        return;
    }
    if (!motor_step_start((float)lo / 1000.0f, (float)hi / 1000.0f))
    {
        printf("ERR run 'motor on' first\n");
        return;
    }
    uint32_t t0 = board_millis();
    while (motor_step_busy() && board_millis() - t0 < STEP_TIMEOUT_MS)
    {
        watchdog_poll(adc_sample_count());
    }
    if (motor_step_busy() || protection_tripped() != 0U || !pwm_outputs_enabled())
    {
        motor_stop();
        printf("ERR step test stopped (trip or timeout), see 'fault'\n");
        return;
    }

    static float id[STEP_LEN];
    static float vd[STEP_LEN];
    motor_step_result(id, vd);
    const long us = lroundf(CTRL_TS_S * 1e6f);
    printf("us\tid mA\tvd mV (ref step at 0 us)\n");
    for (uint32_t k = 0U; k < STEP_LEN; k++)
    {
        printf("%ld\t%ld\t%ld\n", ((long)k - (long)STEP_PRE_SAMPLES) * us, (long)lroundf(id[k] * 1000.0f),
               (long)lroundf(vd[k] * 1000.0f));
    }

    float i0 = 0.0f;
    for (uint32_t k = 0U; k < STEP_PRE_SAMPLES; k++)
    {
        i0 += id[k];
    }
    i0 /= (float)STEP_PRE_SAMPLES;
    float i1 = 0.0f;
    for (uint32_t k = STEP_LEN - STEP_TAIL; k < STEP_LEN; k++)
    {
        i1 += id[k];
    }
    i1 /= (float)STEP_TAIL;
    float span = i1 - i0;
    printf("start %ld mA, end %ld mA", (long)lroundf(i0 * 1000.0f), (long)lroundf(i1 * 1000.0f));
    if (fabsf(span) < STEP_MIN_A)
    {
        printf(", ERR step < %ld mA, nothing to measure\n", (long)lroundf(STEP_MIN_A * 1000.0f));
        return;
    }

    float t63 = -1.0f;
    float peak = 0.0f;
    for (uint32_t k = STEP_PRE_SAMPLES; k < STEP_LEN; k++)
    {
        float y = (id[k] - i0) / span; // 0 = start, 1 = end, sign of the step does not matter
        float y_prev = (id[k - 1U] - i0) / span;
        if (t63 < 0.0f && y >= 0.632f)
        {
            float frac = (y > y_prev) ? (0.632f - y_prev) / (y - y_prev) : 0.0f;
            t63 = ((float)(k - 1U - STEP_PRE_SAMPLES) + frac) * CTRL_TS_S;
        }
        if (y > peak)
        {
            peak = y;
        }
    }
    printf(", t63 %ld us, overshoot %ld %%", (long)lroundf(t63 * 1e6f), (long)lroundf((peak - 1.0f) * 100.0f));
    printf(", vd jump %ld mV\n", (long)lroundf((vd[STEP_PRE_SAMPLES] - vd[STEP_PRE_SAMPLES - 1U]) * 1000.0f));
}

static void motor_inertia(void)
{
    if (!motor_inertia_start(INERTIA_IQ_A))
    {
        printf("ERR run 'motor on' and calibrate first\n");
        return;
    }
    uint32_t t0 = board_millis();
    while (motor_inertia_busy() && board_millis() - t0 < INERTIA_TIMEOUT_MS)
    {
        watchdog_poll(adc_sample_count());
    }
    if (motor_inertia_busy() || protection_tripped() != 0U || !pwm_outputs_enabled())
    {
        motor_stop();
        printf("ERR inertia test stopped (trip or timeout), see 'fault'\n");
        return;
    }
    static float w[INERTIA_LEN];
    static float iq[INERTIA_LEN];
    motor_inertia_result(w, iq);
    const long ms_per_row = lroundf((float)INERTIA_DECIM * CTRL_TS_S * 1000.0f);
    printf("ms\tiq mA\tw mrad/s (iq %ld mA until %ld ms, then 0)\n", (long)lroundf(INERTIA_IQ_A * 1000.0f),
           (long)lroundf((float)INERTIA_UP_SAMPLES * CTRL_TS_S * 1000.0f));
    for (uint32_t k = 0U; k < INERTIA_LEN; k++)
    {
        printf("%ld\t%ld\t%ld\n", (long)k * ms_per_row, (long)lroundf(iq[k] * 1000.0f), (long)lroundf(w[k] * 1000.0f));
        watchdog_poll(adc_sample_count()); // 200 rows take ~300 ms at 115200 baud, longer than the watchdog
    }
    printf("J = tau / (a_up - a_coast), tau = iq * Kt = iq * %ld mNm/A\n", (long)lroundf(MOTOR_KT * 1000.0f));
}

static const char *const can_err_names[CAN_ERR_TYPES] = {
    "none", "stuff", "form", "ACK", "bit1", "bit0", "CRC", "-",
};

static void cmd_can(int argc, char **argv)
{
    (void)argc;
    (void)argv;
    can_stats_t st;
    can_get_stats(&st);
    printf("rx %lu (drop %lu), tx %lu (drop %lu)\n",
           (unsigned long)st.rx_count, (unsigned long)st.rx_drop,
           (unsigned long)st.tx_count, (unsigned long)st.tx_drop);
    printf("TEC %u REC %u, %s, bus-off recoveries %lu\n", st.tec, st.rec,
           st.bus_off ? "BUS-OFF" : (st.error_passive ? "error passive" : "error active"),
           (unsigned long)st.bus_off_count);
    printf("errors:");
    for (uint32_t i = 1U; i < CAN_ERR_TYPES - 1U; i++)
    {
        printf(" %s %lu", can_err_names[i], (unsigned long)st.err_count[i]);
    }
    printf("\n");
}
