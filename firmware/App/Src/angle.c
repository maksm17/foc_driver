#include "angle.h"

#include <math.h>

#define TWO_PI_F       6.28318531f
#define RAD_PER_COUNT  (TWO_PI_F / (float)ANGLE_COUNTS)

// Encoder angle math
// Angle in counts: 0..ANGLE_COUNTS-1 = one turn

// Shortest way between two angles: in 50 us the rotor never turns half a turn.
int32_t angle_diff(uint16_t now, uint16_t prev)
{
    int32_t d = (int32_t)now - (int32_t)prev;
    if (d > ANGLE_HALF) {
        d -= (int32_t)ANGLE_COUNTS;
    } else if (d < -ANGLE_HALF) {
        d += (int32_t)ANGLE_COUNTS;
    }
    return d;
}

void angle_track_init(angle_track_t *t, uint16_t raw)
{
    t->raw = (uint16_t)(raw & ANGLE_MASK);
    t->turns = 0;
    t->delta = 0;
}

// calculate turns
void angle_track_update(angle_track_t *t, uint16_t raw)
{
    raw = (uint16_t)(raw & ANGLE_MASK);
    t->delta = angle_diff(raw, t->raw);

    if ((int32_t)raw - (int32_t)t->raw < -ANGLE_HALF) { // jumped over 0 forward
        t->turns++;
    } else if ((int32_t)raw - (int32_t)t->raw > ANGLE_HALF) {
        t->turns--;
    }
    t->raw = raw;
}

// calculate absolute angle in radians, with turns
float angle_track_rad(const angle_track_t *t)
{
    return (float)t->turns * TWO_PI_F + (float)t->raw * RAD_PER_COUNT; // float only here, turns stay exact in int
}

// Electrical angle = pole_pairs * mechanical - offset, wrapped to one turn.
uint16_t angle_elec(uint16_t raw, uint32_t pole_pairs, uint16_t offset, int8_t dir)
{
    uint32_t mech = raw & ANGLE_MASK;
    if (dir < 0) {
        mech = (ANGLE_COUNTS - mech) & ANGLE_MASK; // encoder counts the other way than the motor
    }
    return (uint16_t)((mech * pole_pairs - offset) & ANGLE_MASK);
}

float angle_to_rad(uint16_t counts)
{
    return (float)(counts & ANGLE_MASK) * RAD_PER_COUNT;
}

// Speed = low-pass filtered expoonential moving average
void vel_init(vel_filt_t *v, float fc_hz, float ts)
{
    v->alpha = 1.0f - expf(-TWO_PI_F * fc_hz * ts);
    v->scale = RAD_PER_COUNT / ts; // counts per sample -> rad/s
    v->value = 0.0f;
}

void vel_reset(vel_filt_t *v)
{
    v->value = 0.0f;
}

// Update the velocity filter with a new delta value
float vel_update(vel_filt_t *v, int32_t delta)
{
    float raw = (float)delta * v->scale;
    v->value += v->alpha * (raw - v->value);
    return v->value;
}
