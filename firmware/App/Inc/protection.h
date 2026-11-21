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
#define PROT_SRC_ENCODER   (1U << 6) // ENC_BAD_TRIP bad encoder frames in a row while driving
#define PROT_SRC_OVERCUR   (1U << 7) // |i| > CUR_TRIP_A on any phase, CUR_TRIP_SAMPLES in a row
#define PROT_SRC_I2T       (1U << 8) // winding I2t fill > I2T_TRIP_FILL

mod_status_t protection_init(void);
void protection_poll(void);

void protection_trip(uint32_t sources); // MOE = 0 at once, remember the source until fault clear
uint32_t protection_tripped(void); // bitmask of tripped sources, cleared by protection_clear()
bool protection_nfault_active(void);
bool protection_clear(void); // clear tripped sources, only when registers are saved and DRV is off
uint32_t protection_check_limits(void); // check vbus and ntc against limits, return bitmask of bad sources

bool protection_drv_on(uint8_t *bad_addr); // the only way to turn the DRV on: checks faults and limits first
void protection_drv_off(void); 
bool protection_drv_faults(uint16_t *fault1, uint16_t *fault2);

#endif // PROTECTION_H
