#ifndef MT6701_FRAME_H
#define MT6701_FRAME_H

#include <stdbool.h>
#include <stdint.h>

#define MT6701_FRAME_BITS 24U

typedef enum {
    MT6701_OK, //ok frame, angle valid
    MT6701_CRC_BAD,      // frame damaged on the wire, angle not usable
    MT6701_FIELD_STRONG, // magnet too close
    MT6701_FIELD_WEAK,   // magnet too far or missing
    MT6701_TRACK_LOST,   // chip lost track of the angle
} mt6701_status_t;

uint8_t mt6701_crc6(uint32_t data18);
mt6701_status_t mt6701_parse(uint32_t frame, uint16_t *angle); // frame: first received bit = bit 23

#endif // MT6701_FRAME_H
