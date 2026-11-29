#ifndef WATCHDOG_H
#define WATCHDOG_H

#include <stdbool.h>
#include <stdint.h>

#include "status.h"

bool watchdog_caused_reset(void); // ask once, before watchdog_init
mod_status_t watchdog_init(void);
void watchdog_poll(uint32_t isr_count); // refreshes only if isr_count changed

#endif // WATCHDOG_H
