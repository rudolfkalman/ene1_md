#ifndef ENE1_FOC_FW_H
#define ENE1_FOC_FW_H

#include <stdint.h>

/* Absolute current-reference limit for startup and running torque. */
#define FOC_MAX_CURRENT_REF_A 15.0f

/* CH4 samples the low-side shunts at 95% of the PWM half-cycle. Keeping
 * every duty in 15..85% leaves the same 10% settling gap as the old
 * 20..80% duty / 90% trigger arrangement. */
#define FOC_SVM_MIN_DUTY 0.15f
#define FOC_SVM_MAX_DUTY 0.85f
#define FOC_SVM_MAX_SPAN_FRACTION (FOC_SVM_MAX_DUTY - FOC_SVM_MIN_DUTY)

/* These are called only from CubeMX-preserved USER CODE blocks in main.c. */
void FocFw_Init(void);
void FocFw_Poll(void);
/* Calibrated electrical angle at the boundary entering a Hall state.
 * Returns -1 for invalid states. This is not the angle within the sector. */
float FocFw_HallEdgeDeg(uint8_t hall_state);
void FocSpaceVectorModulation(float alpha, float beta, float vdc,
                              float *pwm_duty);
void FocClarke(float Iu, float Iv, float* Ialpha, float* Ibeta);
void FocPark(float Ialpha, float Ibeta, float theta, float* Id, float* Iq);
void FocInversePark(float Vd, float Vq, float theta, float* Valpha, float* Vbeta);
void FocFw_Fault(void);

#endif
