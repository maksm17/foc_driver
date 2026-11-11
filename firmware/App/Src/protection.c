#include "protection.h"

#include "adc.h"
#include "adc_sense.h"
#include "board.h"
#include "config.h"
#include "drv8323.h"
#include "main.h"
#include "pwm.h"

#define NFAULT_EXTI_LINE ((uint32_t)DRV_NFAULT_Pin) // GPIO pin n = EXTI line n, same bit

// Any fault: MOE = 0 at once and the fault stays latched until "fault clear".
// nFAULT: only MOE = 0 in the interrupt; protection_poll() reads the DRV registers, then DRV_EN = 0.

static volatile uint32_t tripped; // which faults happened, one bit per source, 0 = no fault
static volatile bool nfault_unread; // drv has a fault, but we haven't read the registers yet
static uint16_t saved_fault1; // copy of DRV register 0x00
static uint16_t saved_fault2; // copy of DRV register 0x01
static bool saved_valid; // copies above are real
static bool limit_bad; // a limit is violated right now while DRV is on
static uint32_t limit_bad_since_ms;

static uint32_t irq_save(void) // interrupts off, returns the old state for irq_restore()
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static void irq_restore(uint32_t primask)
{
    __set_PRIMASK(primask);
}

static void nfault_irq_enable(bool on) // nFAULT interrupt on/off (EXTI mask)
{
    uint32_t primask = irq_save();
    if (on)
    {
        EXTI->IMR1 |= NFAULT_EXTI_LINE;
    }
    else
    {
        EXTI->IMR1 &= ~NFAULT_EXTI_LINE;
    }
    irq_restore(primask);
}

static void nfault_irq_clear_pending(void) // forget an edge remembered while masked
{
    EXTI->PR1 = NFAULT_EXTI_LINE;
    NVIC_ClearPendingIRQ(DRV_NFAULT_EXTI_IRQn);
}

static void drv_power_off(void) // mask first: DRV pulls nFAULT low when going to sleep (fake fault)
{
    nfault_irq_enable(false);
    drv_disable();
}

mod_status_t protection_init(void) // DRV sleeps since reset: any earlier nFAULT edge was noise
{
    nfault_irq_enable(false);
    nfault_irq_clear_pending();
    tripped = 0U;
    nfault_unread = false;
    saved_valid = false;
    limit_bad = false;
    return MOD_OK;
}

void protection_trip(uint32_t sources) // MOE = 0 at once, remember the source until fault clear
{
    pwm_outputs_off();

    if ((sources & PROT_SRC_NFAULT) != 0U)
    {
        nfault_unread = true; // DRV_EN stays 1: sleep would erase the fault registers
    }
    if ((sources & ~PROT_SRC_NFAULT) != 0U) // other sources: nothing to read, sleep now
    {
        drv_power_off();
    }

    uint32_t primask = irq_save(); // atomic update of tripped
    tripped |= sources;
    irq_restore(primask);
}

uint32_t protection_check_limits(void)
{
    if (adc_sample_count() == 0U)
    {
        return PROT_SRC_NO_ADC;
    }

    uint32_t bad = 0U;
    float vbus = adc_to_vbus(adc_raw_vbus());
    if (vbus < PROT_VBUS_MIN)
    {
        bad |= PROT_SRC_VBUS_LOW;
    }
    if (vbus > PROT_VBUS_MAX)
    {
        bad |= PROT_SRC_VBUS_HIGH;
    }

    float temp_c;
    if (!adc_to_temp(adc_raw_ntc(), &temp_c))
    {
        bad |= PROT_SRC_NTC_FAULT;
    }
    else if (temp_c > PROT_TEMP_MAX)
    {
        bad |= PROT_SRC_OVERTEMP;
    }
    return bad;
}

static void limits_poll(void) // limits count only while DRV is on, and must stay bad PROT_LIMIT_DEBOUNCE_MS
{
    uint32_t bad = protection_check_limits();
    if (!drv_is_enabled() || bad == 0U)
    {
        limit_bad = false;
        return;
    }

    uint32_t now = board_millis();
    if (!limit_bad)
    {
        limit_bad = true;
        limit_bad_since_ms = now;
    }
    else if (now - limit_bad_since_ms >= PROT_LIMIT_DEBOUNCE_MS)
    {
        protection_trip(bad);
        limit_bad = false;
    }
}

void protection_poll(void) // call first in app_loop: read DRV fault registers, then sleep
{
    limits_poll();

    if (!nfault_unread)
    {
        return;
    }

    saved_valid = drv_read(DRV_REG_FAULT1, &saved_fault1) &&
                  drv_read(DRV_REG_FAULT2, &saved_fault2);
    drv_power_off();
    nfault_unread = false;
}

uint32_t protection_tripped(void)
{
    return tripped;
}

bool protection_nfault_active(void) // true = pin low = fault
{
    return (DRV_NFAULT_GPIO_Port->IDR & DRV_NFAULT_Pin) == 0U;
}

bool protection_clear(void) // only when registers are saved and DRV is off; never turns anything on
{
    bool ok = false;

    uint32_t primask = irq_save();
    if (!nfault_unread && !drv_is_enabled())
    {
        tripped = 0U;
        ok = true;
    }
    irq_restore(primask);

    return ok;
}

bool protection_drv_on(uint8_t *bad_addr)
{
    if (tripped != 0U || protection_check_limits() != 0U)
    {
        return false;
    }

    nfault_irq_enable(false); // DRV pulls nFAULT low while waking up (fake fault)
    if (!drv_enable(bad_addr)) // wake + write config + verify
    {
        return false;
    }

    nfault_irq_clear_pending(); // drop the fake edge from wake-up
    nfault_irq_enable(true); // from now on every edge is a real fault
    if (protection_nfault_active()) // real fault already present before unmask: no edge will come, report it here
    {
        protection_trip(PROT_SRC_NFAULT);
    }
    return tripped == 0U;
}

void protection_drv_off(void)
{
    drv_power_off();
}

bool protection_drv_faults(uint16_t *fault1, uint16_t *fault2) // false = no nFAULT yet or SPI read failed
{
    *fault1 = saved_fault1;
    *fault2 = saved_fault2;
    return saved_valid;
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) // if nFAULT pin goes low call protection_trip, call from EXTI9_5_IRQHandler
{
    if (GPIO_Pin == DRV_NFAULT_Pin)
    {
        protection_trip(PROT_SRC_NFAULT);
    }
}

/* ---------------------------------------------------------------------------------------------
 * Register legend
 * Doc: RM0440 Rev 9, datasheets/rm0440-...pdf, p. = page in the footer (= PDF page)
 *
 * EXTI->IMR1               15.5.1  p. 446   interrupt mask: 1 = line may interrupt
 * EXTI->PR1                15.5.6  p. 449   pending edges; write 1 to forget one
 * DRV_NFAULT_GPIO->IDR     9.4.5   p. 357   pin input levels
 * PRIMASK, NVIC            ARM core (CMSIS __disable_irq, NVIC_ClearPendingIRQ), not in RM0440:
 *                          Cortex-M4 programming manual PM0214
 *
 * Chapter 15 Extended interrupts and events controller (EXTI), p. 441.
 * --------------------------------------------------------------------------------------------- */
