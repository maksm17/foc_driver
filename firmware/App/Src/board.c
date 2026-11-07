#include "board.h"
#include "config.h"
#include "main.h"

static bool led_blinking = true;

mod_status_t board_init(void)
{
    HAL_GPIO_WritePin(DRV_EN_GPIO_Port,   DRV_EN_Pin,   GPIO_PIN_RESET);
    HAL_GPIO_WritePin(CAN_STBY_GPIO_Port, CAN_STBY_Pin, GPIO_PIN_RESET);
    return MOD_OK;
}

void board_poll(void)
{
    static uint32_t last_toggle = 0;
    uint32_t now = HAL_GetTick();

    if (led_blinking && (now - last_toggle >= LED_BLINK_MS))
    {
        HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
        last_toggle = now;
    }
}

void board_led_set(bool on)
{
    led_blinking = false;
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void board_led_blink(void)
{
    led_blinking = true;
}

uint32_t board_millis(void)
{
    return HAL_GetTick();
}
