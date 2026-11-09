#ifndef ANGLE_H
#define ANGLE_H

#include <stdint.h>

#include "config.h"

#define ANGLE_COUNTS    (1UL << ENC_BITS) // counts in one turn
#define ANGLE_MASK      (ANGLE_COUNTS - 1UL)
#define ANGLE_HALF      ((int32_t)(ANGLE_COUNTS / 2UL))

typedef struct {
    uint16_t raw;  // last angle [counts]
    int32_t turns; // full turns since init
    int32_t delta; // change in the last update [counts]
} angle_track_t;

int32_t angle_diff(uint16_t now, uint16_t prev);
void angle_track_init(angle_track_t *t, uint16_t raw);
void angle_track_update(angle_track_t *t, uint16_t raw);
float angle_track_rad(const angle_track_t *t);

uint16_t angle_elec(uint16_t raw, uint32_t pole_pairs, uint16_t offset, int8_t dir);
float angle_to_rad(uint16_t counts);

typedef struct {
    float alpha; // filter factor 0..1, from fc in vel_init
    float scale; // counts per sample -> rad/s
    float value; // filtered speed [rad/s]
} vel_filt_t;

void vel_init(vel_filt_t *v, float fc_hz, float ts);
void vel_reset(vel_filt_t *v);
float vel_update(vel_filt_t *v, int32_t delta);

#endif // ANGLE_H
