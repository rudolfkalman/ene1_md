#include "pid.h"
#include <math.h>

void FocCurrentPI(
    FOC_PI_t *pi,
    float Id, float Iq,
    float Id_ref, float Iq_ref,
    float voltage_limit_v, float dt,
    float *Vd, float *Vq
){
    float ed = Id_ref - Id;
    float eq = Iq_ref - Iq;

    // PI output
    float Vd_raw = pi->d.kp * ed + pi->d.integral;
    float Vq_raw = pi->q.kp * eq + pi->q.integral;

    // Voltage vector limitation
    float V = sqrtf(Vd_raw * Vd_raw + Vq_raw * Vq_raw);
    float V_lim = voltage_limit_v;

    float k = 1.0f;

    if(V > V_lim){
        k = V_lim / V;
    }

    *Vd = k * Vd_raw;
    *Vq = k * Vq_raw;

    // Integration with anti-windup
    pi->d.integral += (
        pi->d.ki * ed
        - pi->d.kaw * (Vd_raw - *Vd)
    ) * dt;

    pi->q.integral += (
        pi->q.ki * eq
        - pi->q.kaw * (Vq_raw - *Vq)
    ) * dt;
}
