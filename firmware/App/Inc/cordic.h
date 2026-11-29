#ifndef CORDIC_H
#define CORDIC_H

#include <stdint.h>

#include "status.h"

mod_status_t cordic_init(void);
void cordic_sincos(uint16_t counts, float *sin_out, float *cos_out); // counts: electrical angle, one turn = ANGLE_COUNTS

#endif // CORDIC_H
