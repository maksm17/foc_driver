#include "mt6701_frame.h"

// MT6701 SSI frame (24 bit), decoding only, no HAL (tested on PC).
// bits 23..10 angle D13..D0 | bits 9..6 status Mg3..Mg0 | bits 5..0 CRC (datasheet 6.8.2, p. 24)

#define FRAME_ANGLE_SHIFT 10U
#define FRAME_ANGLE_MASK  0x3FFFU
#define FRAME_MG_SHIFT    6U
#define FRAME_MG_MASK     0xFU
#define FRAME_DATA_SHIFT  6U       // angle + status = the 18 bits covered by the CRC
#define FRAME_DATA_BITS   18U
#define FRAME_CRC_MASK    0x3FU

#define CRC6_POLY 0x03U // x^6 + x + 1, the x^6 term is implied
#define CRC6_TOP  0x20U // bit 5, the one that falls out on the next shift

#define MG_FIELD_MASK   0x3U // Mg1..Mg0: 0 normal, 1 too strong, 2 too weak
#define MG_FIELD_STRONG 0x1U
#define MG_FIELD_WEAK   0x2U
#define MG_TRACK_LOST   0x8U // Mg3; Mg2 = push button, not used

// Long division by the polynomial, one bit at a time, MSB first. The remainder is the CRC.
uint8_t mt6701_crc6(uint32_t data18)
{
    uint8_t crc = 0U;

    for (int i = (int)FRAME_DATA_BITS - 1; i >= 0; i--)
    {
        bool in = ((data18 >> i) & 1U) != 0U;
        bool top = (crc & CRC6_TOP) != 0U;
        crc = (uint8_t)((crc << 1) & FRAME_CRC_MASK);
        if (in != top)
        {
            crc ^= CRC6_POLY;
        }
    }
    return crc;
}

mt6701_status_t mt6701_parse(uint32_t frame, uint16_t *angle)
{
    uint32_t data = frame >> FRAME_DATA_SHIFT;
    if (mt6701_crc6(data) != (frame & FRAME_CRC_MASK))
    {
        return MT6701_CRC_BAD; // *angle untouched: keep using the last good one
    }

    *angle = (uint16_t)((frame >> FRAME_ANGLE_SHIFT) & FRAME_ANGLE_MASK);

    uint32_t mg = (frame >> FRAME_MG_SHIFT) & FRAME_MG_MASK;
    if ((mg & MG_TRACK_LOST) != 0U)
    {
        return MT6701_TRACK_LOST;
    }
    if ((mg & MG_FIELD_MASK) == MG_FIELD_STRONG)
    {
        return MT6701_FIELD_STRONG;
    }
    if ((mg & MG_FIELD_MASK) == MG_FIELD_WEAK)
    {
        return MT6701_FIELD_WEAK;
    }
    return MT6701_OK;
}
