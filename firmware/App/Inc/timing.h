#ifndef TIMING_H
#define TIMING_H

#include <stdint.h>

#include "status.h"

mod_status_t timing_init(void); // start the CPU cycle counter
uint32_t timing_now(void); // stopwatch reading now [cycles]
uint32_t timing_since(uint32_t start); // cycles since start, minus the measurement cost
uint32_t timing_to_ns(uint32_t cycles); // cycles -> ns, ok up to ~25 ms
void timing_delay_cycles(uint32_t n);   // busy wait at least n CPU cycles (for short ns delays)

#endif // TIMING_H
