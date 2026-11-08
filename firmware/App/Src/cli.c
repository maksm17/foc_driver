#include "cli.h"
#include "adc.h"
#include "adc_sense.h"
#include "drv8323.h"
#include "board.h"
#include "config.h"
#include "uart.h"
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

// To add a command: write cmd_xxx() and add one row here.
static const cli_cmd_t commands[] = {
    { "help",   cmd_help,   "list commands" },
    { "led",    cmd_led,    "led on|off|blink" },
    { "uptime", cmd_uptime, "time since boot" },
    { "vbus",   cmd_vbus,   "vbus [raw 0..4095], no arg = measure" },
    { "temp",   cmd_temp,   "temp [raw 0..4095], no arg = measure" },
    { "adc",    cmd_adc,    "adc sample count and rate" },
    { "drv",    cmd_drv,    "drv on|off|regs|config" },
};

#define CMD_COUNT (sizeof(commands) / sizeof(commands[0]))

static char line[CLI_LINE_MAX];
static uint32_t line_len;
static bool line_bad; // too long, whole line will be dropped
static char prev_char;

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
        drv_enable();
        printf("OK DRV_EN=1 (MOE stays 0)\n");
    }
    else if (argc == 2 && strcmp(argv[1], "off") == 0)
    {
        drv_disable();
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

    if (line_bad || lost)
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
        handle_char((char)c);
    }
}
