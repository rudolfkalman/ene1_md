#include "foc_fw.h"
#include "foc_hw.h"
#include "foc_cal.h"
#include "main.h"
#include <math.h>

/* GDB snapshots for board bring-up. The control loop will use the same
 * hardware API directly, at the PWM sample rate. */
volatile FocCurrentSample foc_current_diag;
volatile FocHallSample foc_hall_diag;
volatile FocSlowAdcSample foc_slow_adc_diag;
volatile FocDriverSample foc_driver_diag;
volatile uint32_t foc_slow_adc_errors;

static uint32_t last_sample_ms;

/* Hall state entered at each forward boundary, from the 10-turn forward and
 * reverse calibration in HallCal/logs/hall_cal_20261203_210250.summary.json.
 * These are electrical boundary angles, not sector center angles. */
static const float hall_edge_deg[8] = {
    [0b000] = -1.0f,
    [0b001] = 212.290f,
    [0b010] =  84.409f,
    [0b011] = 148.284f,
    [0b100] = 333.201f,
    [0b101] = 270.174f,
    [0b110] =  38.953f,
    [0b111] = -1.0f
};

float FocFw_HallEdgeDeg(uint8_t hall_state)
{
    return hall_state < 8U ? hall_edge_deg[hall_state] : -1.0f;
}

void FocFw_Init(void)
{
    if (!FocHw_Init()) Error_Handler();
    FocCal_Init();
    last_sample_ms = HAL_GetTick();
}

void FocFw_Poll(void)
{
    FocCal_Poll();
    uint32_t now = HAL_GetTick();
    if (now - last_sample_ms < 10U) return;
    last_sample_ms = now;

    FocCurrentSample currents;
    FocHallSample halls;
    FocSlowAdcSample slow;
    FocDriverSample driver;
    (void)FocHw_GetCurrent(&currents);
    (void)FocHw_GetHall(&halls);
    foc_current_diag = currents;
    foc_hall_diag = halls;
    if (FocHw_ReadSlowAdc(&slow))
        foc_slow_adc_diag = slow;
    else
        foc_slow_adc_errors++;
    if (FocHw_GetDriverStatus(&driver))
        foc_driver_diag = driver;
}

void FocSpaceVectorModulation(float alpha,
                           float beta,
                           float vdc,
                           float* PWM_DUTY)
{
    if (PWM_DUTY == NULL) return;
    PWM_DUTY[0] = PWM_DUTY[1] = PWM_DUTY[2] = 0.5f;
    if (!isfinite(alpha) || !isfinite(beta) || !isfinite(vdc) ||
        vdc <= 0.0f) return;

    /* Min-max SVM. A common-mode offset centres the voltage vector without
     * changing any line-to-line voltage. Unlike sector/trig SVM, this is
     * cheap enough to call from the 20 kHz injected ADC interrupt. */
    float phase_u = alpha;
    float phase_v = -0.5f * alpha + 0.8660254038f * beta;
    float phase_w = -0.5f * alpha - 0.8660254038f * beta;
    float maximum = phase_u;
    float minimum = phase_u;
    if (phase_v > maximum) maximum = phase_v;
    if (phase_w > maximum) maximum = phase_w;
    if (phase_v < minimum) minimum = phase_v;
    if (phase_w < minimum) minimum = phase_w;
    float common = 0.5f * (maximum + minimum);
    float span = maximum - minimum;

    /* CH4 triggers injected ADC at 95% ARR. Limit high-side duty to 85%
     * to preserve a 10%-of-half-cycle all-low settling interval. */
    float max_span = FOC_SVM_MAX_SPAN_FRACTION * vdc;
    float scale = span > max_span ? (max_span / span) : 1.0f;
    float inv_vdc = scale / vdc;
    PWM_DUTY[0] = 0.5f + (phase_u - common) * inv_vdc;
    PWM_DUTY[1] = 0.5f + (phase_v - common) * inv_vdc;
    PWM_DUTY[2] = 0.5f + (phase_w - common) * inv_vdc;
}

void FocClarke(float Iu, float Iv, float* Ialpha, float* Ibeta){
  *Ialpha = Iu;
  *Ibeta = (Iu + 2.0f * Iv) * 0.5773502692f;
}

void FocPark(float Ialpha, float Ibeta, float theta, float* Id, float* Iq){
  *Id =  Ialpha * cosf(theta) + Ibeta * sinf(theta);
  *Iq = -Ialpha * sinf(theta) + Ibeta * cosf(theta);
}

void FocInversePark(float Vd, float Vq, float theta, float* Valpha, float* Vbeta){
  *Valpha = Vd * cosf(theta) - Vq * sinf(theta);
  *Vbeta = Vd * sinf(theta) + Vq * cosf(theta);
}

void FocFw_Fault(void)
{
    FocHw_Disarm();
}
