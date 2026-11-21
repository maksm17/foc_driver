#ifndef PARAMS_H
#define PARAMS_H

#include <stdint.h>

#include "config.h"
#include "status.h"

// calibration kept in the last Flash page, survives power-off
typedef struct {
    uint16_t pole_pairs;
    uint16_t el_offset;  // [counts el]
    int8_t dir;          // +1 or -1
    uint8_t comp_valid;  // 1 = comp[] holds the encoder error curve
    uint16_t reserved;
    int16_t comp[1U << CAL_CURVE_BITS]; // [counts el], same as motor_set_comp
} params_calib_t;

typedef enum {
    PARAMS_OK,
    PARAMS_EMPTY,       // page erased, nothing saved yet
    PARAMS_BAD_VERSION, // saved by firmware with another layout
    PARAMS_BAD_CRC,     // data damaged
    PARAMS_FLASH_ERR,   // erase, write or read-back failed
    PARAMS_NO_ROOM,     // program code reaches the params page (linker script changed?)
} params_status_t;

mod_status_t params_init(void); // FAIL if the code overlaps the params page
params_status_t params_load(params_calib_t *out);
params_status_t params_save(const params_calib_t *in); // stalls the CPU ~tens of ms: only with MOE = 0
const char *params_status_str(params_status_t s);

#endif // PARAMS_H
