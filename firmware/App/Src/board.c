#include "board.h"
#include "main.h"


mod_status_t board_init(void)
{
    HAL_GPIO_WritePin(DRV_EN_GPIO_Port,   DRV_EN_Pin,   GPIO_PIN_RESET);
    HAL_GPIO_WritePin(CAN_STBY_GPIO_Port, CAN_STBY_Pin, GPIO_PIN_RESET);
    return MOD_OK;
} 

void board_led_set(bool on)
{
    if (on)
    {
        HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
    }
    else
    {
        HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);
    }
}

void board_led_toggle(void)
{
    HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
}
