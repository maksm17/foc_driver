#include "watchdog.h"

#include "config.h"
#include "main.h"

#define IWDG_KEY_START   0xCCCCU // start the watchdog counting down
#define IWDG_KEY_UNLOCK  0x5555U // unlock the watchdog registers
#define IWDG_KEY_REFRESH 0xAAAAU // refresh the watchdog
#define IWDG_PR_DIV32    3U // prescaler = 32, 1 tick = 32 / LSI_HZ seconds
#define IWDG_DIV         32U 
#define IWDG_RLR_MAX     0xFFFU

#define WDG_RELOAD ((WDG_LSI_HZ / IWDG_DIV) * WDG_TIMEOUT_MS / 1000U - 1U) // 199 -> 0

static uint32_t last_isr_count; // ISR counter value at the last refresh (passed by app_loop, now ADC samples, later FOC ISR)

bool watchdog_caused_reset(void) // return true if the last reset was caused by the watchdog, false if it was caused by something else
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

    DBGMCU->APB1FZR1 |= DBGMCU_APB1FZR1_DBG_IWDG_STOP; // stop the watchdog while debugging, so it doesn't reset the MCU while stepping through code

    IWDG->KR = IWDG_KEY_START;
    IWDG->KR = IWDG_KEY_UNLOCK;
    IWDG->PR = IWDG_PR_DIV32;
    IWDG->RLR = WDG_RELOAD;
    while (IWDG->SR != 0U)
    {
        // wait until PR and RLR are copied into the slow LSI clock domain
    }
    IWDG->KR = IWDG_KEY_REFRESH;
    return MOD_OK;
}

void watchdog_poll(uint32_t isr_count) // refresh only if the ISR counter changed: catches a stuck main loop AND a dead ISR (ADC, triggered by TIM1)
{
    if (isr_count != last_isr_count)
    {
        last_isr_count = isr_count;
        IWDG->KR = IWDG_KEY_REFRESH;
    }
}
