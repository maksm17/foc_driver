#include "cli.h"
#include "adc_sense.h"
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

// To add a command: write cmd_xxx() and add one row here.
static const cli_cmd_t commands[] = {
    { "help",   cmd_help,   "list commands" },
    { "led",    cmd_led,    "led on|off|blink" },
    { "uptime", cmd_uptime, "time since boot" },
    { "vbus",   cmd_vbus,   "vbus <raw 0..4095>" },
    { "temp",   cmd_temp,   "temp <raw 0..4095>" },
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

static void cmd_vbus(int argc, char **argv)
{
    uint16_t raw;
    if (argc != 2 || !parse_raw(argv[1], &raw))
    {
        printf("usage: vbus <raw 0..4095>\n");
        return;
    }
    print_tenths(adc_to_vbus(raw));
    printf(" V\n");
}

static void cmd_temp(int argc, char **argv)
{
    uint16_t raw;
    if (argc != 2 || !parse_raw(argv[1], &raw))
    {
        printf("usage: temp <raw 0..4095>\n");
        return;
    }
    float t;
    if (!adc_to_temp(raw, &t))
    {
        printf("ERR NTC fault (shorted or open)\n");
        return;
    }
    print_tenths(t);
    printf(" C\n");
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
