#ifndef __PID_H__
#define __PID_H__

typedef struct {
    float kp;
    float ki;
    float kaw;
    float integral;
} PI_t;

typedef struct {
    PI_t d;
    PI_t q;
} FOC_PI_t;

extern FOC_PI_t foc_pi;

float clamp(float value, float min, float max);

void FocCurrentPI(
    FOC_PI_t *pi,
    float Id, float Iq,
    float Id_ref, float Iq_ref,
    float voltage_limit_v, float dt,
    float *Vd, float *Vq
);

#endif
