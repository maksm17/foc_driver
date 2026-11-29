#ifndef UART_H
#define UART_H

#include <stdbool.h>
#include <stdint.h>
#include "status.h"

mod_status_t uart_init(void);
bool uart_read_byte(uint8_t *out); // false = buffer empty, *out untouched
bool uart_take_overflow(void); // true once if bytes were lost since last call

#endif // UART_H
