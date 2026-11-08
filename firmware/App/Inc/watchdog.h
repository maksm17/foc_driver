#ifndef WATCHDOG_H
#define WATCHDOG_H

#include <stdbool.h>
#include <stdint.h>

#include "status.h"

bool watchdog_caused_reset(void);
mod_status_t watchdog_init(void);
void watchdog_poll(uint32_t isr_count);

#endif // WATCHDOG_H
