#ifndef FOC_H
#define FOC_H

typedef struct {
    float alpha; // along phase A
    float beta;  // 90 deg ahead of alpha
} foc_ab_t;

typedef struct {
    float d; // along the rotor magnet (no torque)
    float q; // across the magnet (torque)
} foc_dq_t;

typedef struct {
    float a;
    float b;
    float c;
} foc_duty_t; // duty per phase, 0..1.

foc_ab_t foc_clarke(float ia, float ib, float ic);
foc_dq_t foc_park(foc_ab_t ab, float sin_th, float cos_th);
foc_ab_t foc_inv_park(foc_dq_t dq, float sin_th, float cos_th);
foc_duty_t foc_svpwm(foc_ab_t v, float vbus);

#endif // FOC_H
