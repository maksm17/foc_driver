#ifndef SPI_BUS_H
#define SPI_BUS_H

#include <stdbool.h>
#include <stdint.h>

#include "status.h"

typedef enum {
    SPI_BUS_NONE,
    SPI_BUS_DRV, // DRV8323: mode 1, 16 bit
    SPI_BUS_ENC, // MT6701: mode 2, 13 bit (frame read as 2 x 13, see encoder_mt6701.c)
} spi_bus_dev_t;

mod_status_t spi_bus_init(void);
bool spi_bus_use(spi_bus_dev_t dev);           // call with every CS high; does nothing if already set
bool spi_bus_xfer(uint16_t tx, uint16_t *rx);  // one frame in the current size; CS is the caller's job

// The bus belongs to the ADC interrupt. Everyone else locks it for a whole CS-low frame.
uint32_t spi_bus_lock(void);
void spi_bus_unlock(uint32_t was_enabled);

#endif // SPI_BUS_H
