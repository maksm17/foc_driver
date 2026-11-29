#ifndef BOARD_H
#define BOARD_H

#include <stdbool.h>
#include <stdint.h>
#include "status.h"

mod_status_t board_init(void); // safe pin state: DRV_EN = 0, CAN on
void board_poll(void); // call every loop, runs LED blinking
void board_led_set(bool on); // steady on/off, stops blinking
void board_led_blink(void); // back to blinking
uint32_t board_millis(void); // time since boot [ms] 

#endif // BOARD_H
