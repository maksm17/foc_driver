#ifndef DRV8323_H
#define DRV8323_H

#include <stdbool.h>
#include <stdint.h>

#include "status.h"

// register addresses, SLVSDJ3 Table 8-10
// fault registers are read- only, others are set in config.h
#define DRV_REG_FAULT1   0x0U
#define DRV_REG_FAULT2   0x1U
#define DRV_REG_DRIVER   0x2U
#define DRV_REG_GATE_HS  0x3U
#define DRV_REG_GATE_LS  0x4U
#define DRV_REG_OCP      0x5U
#define DRV_REG_CSA      0x6U
#define DRV_REG_COUNT    7U // number of registers, 0..6
#define DRV_REG_BITS     11U // data bits in every DRV register

mod_status_t drv_init(void);

bool drv_enable(uint8_t *bad_addr);
void drv_disable(void);
bool drv_is_enabled(void);

bool drv_read(uint8_t addr, uint16_t *data);
bool drv_write(uint8_t addr, uint16_t data);

bool drv_configure(uint8_t *bad_addr);

#endif // DRV8323_H
