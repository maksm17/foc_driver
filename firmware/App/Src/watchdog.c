#include "watchdog.h"

#include "config.h"
#include "main.h"

// Watchdog (IWDG): resets the MCU if not refreshed within WDG_TIMEOUT_MS.
// Runs from its own LSI clock; once started it cannot be stopped (only by reset).

#define IWDG_KEY_START   0xCCCCU // start the watchdog counting down
#define IWDG_KEY_UNLOCK  0x5555U // unlock the watchdog registers
#define IWDG_KEY_REFRESH 0xAAAAU // refresh the watchdog
#define IWDG_PR_DIV32    3U // PR code 3 = divide LSI by 32
#define IWDG_DIV         32U // the same divider as a number
#define IWDG_RLR_MAX     0xFFFU // reload value is 12 bit

#define WDG_RELOAD ((WDG_LSI_HZ / IWDG_DIV) * WDG_TIMEOUT_MS / 1000U - 1U) // 200 ms -> 199, counts down to 0

static uint32_t last_isr_count; // ISR counter at the last refresh (now ADC samples, later FOC ISR)

bool watchdog_caused_reset(void) // also clears the reset flags, so ask only once
{
    bool by_wdg = (RCC->CSR & RCC_CSR_IWDGRSTF) != 0U;
    RCC->CSR |= RCC_CSR_RMVF;
    return by_wdg;
}

mod_status_t watchdog_init(void)
{
    if (WDG_RELOAD > IWDG_RLR_MAX)
    {
        return MOD_FAIL;
    }

    DBGMCU->APB1FZR1 |= DBGMCU_APB1FZR1_DBG_IWDG_STOP; // watchdog pauses while the debugger halts the CPU

    IWDG->KR = IWDG_KEY_START;
    IWDG->KR = IWDG_KEY_UNLOCK;
    IWDG->PR = IWDG_PR_DIV32;
    IWDG->RLR = WDG_RELOAD;
    while (IWDG->SR != 0U)
    {
        // wait: PR and RLR are copied into the slow LSI clock
    }
    IWDG->KR = IWDG_KEY_REFRESH;
    return MOD_OK;
}

void watchdog_poll(uint32_t isr_count) // refresh only if the ISR counter moved: catches a stuck loop AND a dead ISR
{
    if (isr_count != last_isr_count)
    {
        last_isr_count = isr_count;
        IWDG->KR = IWDG_KEY_REFRESH;
    }
}

/* ---------------------------------------------------------------------------------------------
 * Register legend
 * Doc: RM0440 Rev 9, datasheets/rm0440-...pdf, p. = page in the footer (= PDF page)
 *
 * RCC->CSR          7.4.28  p. 327    reset flags: IWDGRSTF = last reset by watchdog; RMVF = clear flags
 * DBGMCU->APB1FZR1  47.16.4 p. 2109   DBG_IWDG_STOP = pause watchdog while the debugger halts the CPU
 * IWDG->KR          35.4.1  p. 1559   key register: magic numbers start / unlock / refresh
 * IWDG->PR          35.4.2  p. 1560   prescaler: how much LSI is divided
 * IWDG->RLR         35.4.3  p. 1561   reload: counts down from here to 0, then reset
 * IWDG->SR          35.4.4  p. 1562   busy flags while PR/RLR are being copied
 *
 * Chapter 35 Independent watchdog (IWDG), p. 1556.
 * --------------------------------------------------------------------------------------------- */
