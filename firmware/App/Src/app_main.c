#include "app_main.h"
#include "board.h"
#include "uart.h"
#include "cli.h"
#include "adc.h"
#include "pwm.h"
#include "drv8323.h"
#include "encoder_mt6701.h"
#include "protection.h"
#include "spi_bus.h"
#include "cordic.h"
#include "timing.h"
#include "watchdog.h"
#include "motor.h"
#include "calib.h"
#include "params.h"
#include "can.h"
#include "config.h"
#include <stdio.h>

// Start-up order and the main loop. main.c calls only app_init() and app_loop().

// Stage 3 test, to be replaced by can_proto: heartbeat + echo of every received frame.
static void can_test_poll(void)
{
    static uint32_t last_heartbeat_ms;
    uint32_t now = board_millis();
    if (now - last_heartbeat_ms >= CAN_HEARTBEAT_MS)
    {
        last_heartbeat_ms = now;
        can_frame_t hb = { .id = CAN_HEARTBEAT_ID_BASE + CAN_NODE_ID, .len = 4U };
        hb.data[0] = (uint8_t)now; // uptime [ms], little endian
        hb.data[1] = (uint8_t)(now >> 8);
        hb.data[2] = (uint8_t)(now >> 16);
        hb.data[3] = (uint8_t)(now >> 24);
        (void)can_send(&hb);
    }

    can_frame_t rx;
    while (can_receive(&rx))
    {
        rx.id = CAN_REPLY_ID_BASE + CAN_NODE_ID;
        (void)can_send(&rx);
    }
}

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
    if (watchdog_caused_reset())
    {
        printf("WARNING: last reset was caused by the watchdog\n");
    }
    mod_status_t status = board_init();
    module_status_handler("board", status);

    status = uart_init();
    module_status_handler("uart", status);

    status = timing_init();
    module_status_handler("timing", status);

    status = cordic_init();
    module_status_handler("cordic", status);

    status = adc_init();
    module_status_handler("adc", status);

    status = pwm_init(); // after adc: starts TRGO2 triggers
    module_status_handler("pwm", status);

    status = spi_bus_init(); // before drv and encoder: SPI1 set to DRV mode
    module_status_handler("spi_bus", status);

    status = drv_init(); // DRV_EN stays 0
    module_status_handler("drv8323", status);

    status = enc_init(); // FAIL without the chip or with a wrong SPI mode (bad CRC)
    module_status_handler("encoder", status);

    status = protection_init(); // EXTI is already on since MX_GPIO_Init, a fault before this is latched too
    module_status_handler("protection", status);

    status = motor_init(); // after adc, pwm, encoder, cordic: hooks into the ADC ISR
    module_status_handler("motor", status);

    status = params_init(); // FAIL = code reaches the params page, saving refused
    module_status_handler("params", status);

    status = calib_init(); // after motor and params: loads the saved calibration into the motor
    module_status_handler("calib", status);

    status = can_init(); // CAN_STBY = 0 already set by board_init
    module_status_handler("can", status);

    status = watchdog_init(); // after all init steps; from now app_loop must keep running
    module_status_handler("watchdog", status);

    status = cli_init(); // last: prints the first prompt
    module_status_handler("cli", status);
}

void app_loop(void)
{
    protection_poll(); // first: saves DRV fault registers, then DRV_EN = 0
    watchdog_poll(adc_sample_count()); // refresh only if the ADC ISR is alive
    board_poll();
    calib_poll();
    can_poll();
    can_test_poll();
    cli_poll();
}
