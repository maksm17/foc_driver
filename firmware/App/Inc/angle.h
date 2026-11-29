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

// Speed by a tracking loop (PLL): an estimate (pos, vel) is pulled towards the encoder by a PI.
// kp = 2 w, ki = w^2: critically damped, lag ~ 1/w instead of the slow low-pass filter
typedef struct {
    float pos; // [counts] estimated angle, 0..ANGLE_COUNTS
    float vel; // [counts/s] estimated speed
    float kp;  // [1/s]
    float ki;  // [1/s^2]
    float ts;  // [s]
} angle_pll_t;

void angle_pll_init(angle_pll_t *p, float bw_hz, float ts, uint16_t raw);
void angle_pll_update(angle_pll_t *p, uint16_t raw);
float angle_pll_vel_rad(const angle_pll_t *p); // [rad/s]

#endif // ANGLE_H
