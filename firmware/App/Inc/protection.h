#ifndef PROTECTION_H
#define PROTECTION_H

#include <stdbool.h>
#include <stdint.h>

#include "status.h"

#define PROT_SRC_NFAULT    (1U << 0) // DRV8323 nFAULT pin pulled low
#define PROT_SRC_VBUS_LOW  (1U << 1) // VBUS < PROT_VBUS_MIN
#define PROT_SRC_VBUS_HIGH (1U << 2) // VBUS > PROT_VBUS_MAX
#define PROT_SRC_OVERTEMP  (1U << 3) // NTC > PROT_TEMP_MAX
#define PROT_SRC_NTC_FAULT (1U << 4) // NTC shorted or open
#define PROT_SRC_NO_ADC    (1U << 5) // no ADC samples yet, limits cannot be checked

mod_status_t protection_init(void);
void protection_poll(void);

void protection_trip(uint32_t sources);
uint32_t protection_tripped(void);
bool protection_nfault_active(void);
bool protection_clear(void);
uint32_t protection_check_limits(void);

bool protection_drv_on(uint8_t *bad_addr); // the only way to turn the DRV on: checks faults and limits first
void protection_drv_off(void);
bool protection_drv_faults(uint16_t *fault1, uint16_t *fault2);

#endif // PROTECTION_H
