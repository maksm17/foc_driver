#ifndef BOARD_H
#define BOARD_H

#include <stdbool.h>
#include "status.h"

mod_status_t board_init(void); //deafult board initialization
void board_led_set(bool on); //set led state
void board_led_toggle(void); //toggle led state

#endif // BOARD_H

