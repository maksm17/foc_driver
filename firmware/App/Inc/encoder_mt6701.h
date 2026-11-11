#ifndef ENCODER_MT6701_H
#define ENCODER_MT6701_H

#include <stdbool.h>
#include <stdint.h>

#include "mt6701_frame.h"
#include "status.h"

typedef struct {
    uint32_t reads;
    uint32_t crc_bad;   // frames rejected by CRC
    uint32_t field_bad; // good frames with a magnet / tracking warning
    uint32_t bad_in_row; // CRC errors since the last good frame (for a fault: N in a row)
} enc_stats_t;

mod_status_t enc_init(void);                                        // after spi_bus_init; one test read
mt6701_status_t enc_read(uint16_t *angle, uint32_t *raw_frame);     // *angle untouched on CRC error
enc_stats_t enc_stats(void); // read-only copy of the stats counters

#endif // ENCODER_MT6701_H
