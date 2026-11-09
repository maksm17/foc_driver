#include "timing.h"

#include "main.h"

static uint32_t overhead; // cycles taken by timing_now() + timing_since() themselves, subtracted from every result

mod_status_t timing_init(void) // enable the CPU cycle counter (DWT, inside the Cortex-M4 core)
{
    if ((DWT->CTRL & DWT_CTRL_NOCYCCNT_Msk) != 0U) // NOCYCCNT = 1: this core has no cycle counter (optional in ARMv7-M)
    {
        return MOD_FAIL;
    }

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; // main switch of the DWT block; a debugger usually sets it, without one we must; |= keeps the debugger bits
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk; // start the cycle counter

    overhead = 0U;
    uint32_t t = timing_now();
    overhead = timing_since(t); // measure the overhead

    return MOD_OK;
}

uint32_t timing_now(void) 
{
    return DWT->CYCCNT;
}

uint32_t timing_since(uint32_t start)
{
    uint32_t d = DWT->CYCCNT - start;
    return (d > overhead) ? (d - overhead) : 0U; // never below 0: unsigned would wrap to ~4 billion
}

uint32_t timing_to_ns(uint32_t cycles)
{
    return cycles * 1000U / (SystemCoreClock / 1000000U);
}

/* ---------------------------------------------------------------------------------------------
 * Register legend
 * These are ARM core registers, not ST peripherals, so they are NOT in RM0440.
 * Doc: ARMv7-M Architecture Reference Manual (ARM DDI 0403), search the PDF for the name in [brackets]
 * https://developer.arm.com/documentation/ddi0403/latest/
 *
 * CoreDebug->DEMCR [DEMCR]       debug control; bit TRCENA = main switch of DWT (and ITM)
 * DWT->CTRL        [DWT_CTRL]    DWT settings; bit CYCCNTENA = start cycle counter,
 *                                bit NOCYCCNT (read only) = 1 if this core has no cycle counter
 * DWT->CYCCNT      [DWT_CYCCNT]  the cycle counter itself, +1 every CPU clock, 32 bit, wraps every ~25 s
 *
 * Chapter: [The Data Watchpoint and Trace unit] (DWT), DEMCR in the debug chapter.
 * --------------------------------------------------------------------------------------------- */
