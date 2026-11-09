#ifndef TIMING_H
#define TIMING_H

#include <stdint.h>

#include "status.h"

mod_status_t timing_init(void); // Initialize the timing module inside Cortex-M4 core
uint32_t timing_now(void); // Get the current time in cycles
uint32_t timing_since(uint32_t start); // Get the time in cycles since a given start time
uint32_t timing_to_ns(uint32_t cycles); // Convert cycles to nanoseconds

#endif // TIMING_H
