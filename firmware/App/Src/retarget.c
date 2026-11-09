#include "main.h"

extern UART_HandleTypeDef huart2;

// printf ends here. Blocking: ~87 us per byte at 115200 baud.
int _write(int file, char *ptr, int len)
{
    (void)file;
    HAL_UART_Transmit(&huart2, (uint8_t *)ptr, len, HAL_MAX_DELAY);
    return len;
}