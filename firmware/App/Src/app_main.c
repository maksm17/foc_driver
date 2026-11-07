#include "app_main.h"
#include "board.h"
#include "uart.h"
#include "config.h"
#include <stdio.h>
#include <stdint.h>
#include "main.h"

static void module_status_handler(const char* module_name, mod_status_t status)
{
    switch (status)
    {
        case MOD_OK:
            printf("Module %s OK\n", module_name);
            break;
        case MOD_FAIL:
            printf("Module %s FAIL\n", module_name);
            break;
        case MOD_SKIP:
            printf("Module %s SKIP\n", module_name);
            break;
        default:
            printf("Unknown module status for %s\n", module_name);
            break;
    }
}

void app_init(void)
{
    printf("Hello, World!\n");
    mod_status_t status = board_init();
    module_status_handler("board", status);

    status = uart_init();
    module_status_handler("uart", status);
}

void app_loop(void)
{
    static uint32_t last_blink_time = 0;
    uint32_t current_time = HAL_GetTick();

    if (current_time - last_blink_time >= LED_BLINK_MS)
    {
        board_led_toggle();
        last_blink_time = current_time;
        printf("Current time: %lu ms\n", current_time);
    }

    
}

