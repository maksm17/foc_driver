#include "timing.h"

#include "main.h"

// Stopwatch in CPU clock cycles (170 per us): t = timing_now(); ...code...; n = timing_since(t);

static uint32_t overhead; // cost of the measurement itself, subtracted from every result

mod_status_t timing_init(void) // start the cycle counter (part of the ARM core, not an ST peripheral)
{
    if ((DWT->CTRL & DWT_CTRL_NOCYCCNT_Msk) != 0U) // this core has no cycle counter (it is optional in ARM)
    {
        return MOD_FAIL;
    }

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; // main switch of DWT; |= keeps the debugger bits
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk; // start the cycle counter

    overhead = 0U;
    uint32_t t = timing_now();
    overhead = timing_since(t); // tare: measure "nothing"

    return MOD_OK;
}

uint32_t timing_now(void)
{
    return DWT->CYCCNT;
}

uint32_t timing_since(uint32_t start)
{
    uint32_t d = DWT->CYCCNT - start;
    return (d > overhead) ? (d - overhead) : 0U; // unsigned cannot go below 0, it would wrap to ~4 billion
}

uint32_t timing_to_ns(uint32_t cycles) // ok up to ~25 ms, above that cycles * 1000 overflows
{
    return cycles * 1000U / (SystemCoreClock / 1000000U);
}

void timing_delay_cycles(uint32_t n)
{
    uint32_t start = DWT->CYCCNT;
    while ((DWT->CYCCNT - start) < n)
    {
    }
}

/* ---------------------------------------------------------------------------------------------
 * Register legend
 * ARM core registers, so NOT in RM0440. Doc: ARMv7-M Architecture Reference Manual (ARM DDI 0403),
 * not in datasheets/ yet: https://developer.arm.com/documentation/ddi0403/latest/
 *
 * CoreDebug->DEMCR   DEMCR        debug control; bit TRCENA = main switch of DWT
 * DWT->CTRL          DWT_CTRL     bit CYCCNTENA = start counter; bit NOCYCCNT (read only) = no counter here
 * DWT->CYCCNT        DWT_CYCCNT   the counter, +1 every CPU clock, 32 bit, wraps every ~25 s
 *
 * Chapter: "The Data Watchpoint and Trace unit" (DWT); DEMCR in the debug chapter.
 * --------------------------------------------------------------------------------------------- */
