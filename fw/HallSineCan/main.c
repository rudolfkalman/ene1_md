/* Hall-assisted sine PWM bench image for the 7-pole-pair IS-series motor.
 * The proven 20 kHz PWM, DRV SPI, ADC and CAN setup comes from SinePwmCan.
 * This image has its own main and does not change the open-loop test image. */
#define HALL_SINE_REUSE 1
#include "../SinePwmCan/main.c"

#define HALL_POLE_PAIRS 7U
#define HALL_SINE_TARGET_MHZ 300000U /* 300 electrical Hz = 2571 mechanical rpm */
#define HALL_SINE_ACCEL_MS 60000U
#define HALL_SINE_HOLD_MS 5000U
#define HALL_SINE_MAX_MS 100000U
#define HALL_SINE_ALIGN_AMPLITUDE 15U
#define HALL_SINE_MAX_AMPLITUDE 360U
#define HALL_SINE_CAN_STATUS 0x524U
#define HALL_MIN_EDGE_US 80U
#define HALL_BAD_VERIFY_US 100U

typedef struct {
    volatile uint32_t ready, mode, hall_state, hall_edges, sequence_errors;
    volatile uint32_t forward_streak;
    volatile uint32_t hall_period_us, actual_mhz, target_mhz;
    volatile uint32_t amplitude_ticks, mechanical_rpm, last_edge_us;
    volatile uint32_t last_command_angle;
    volatile uint32_t tim1_updates, tim2_counter, slip_ms;
    volatile uint32_t glitch_edges, capture_overruns, simultaneous_captures;
    volatile uint32_t last_bad_from, last_bad_to, last_bad_interval_us;
    volatile uint32_t reverse_edges, multibit_edges, invalid_state_edges;
    volatile uint32_t suspect_edges, rejected_bad_edges, confirmed_bad_edges;
    volatile uint32_t last_suspect_from, last_suspect_to;
    volatile int32_t speed_trim_ticks;
    volatile int32_t handover_offset;
    volatile uint32_t handover_open_angle, handover_hall_angle;
    volatile uint32_t handover_actual_mhz, ramp_progress_ms;
} HallSineDiag;
volatile HallSineDiag hall_sine_diag;

/* Command phase measured at entry into each Hall state while the existing
 * 16.7 eHz open-loop sine drove the motor in the desired direction.
 * Fine electrical alignment remains a motor-specific bench calibration. */
static const uint16_t hall_entry_angle[8] = {
    0U, 61526U, 39683U, 50605U, 17840U, 6918U, 28762U, 0U
};
static const uint8_t hall_next[8] = {
    0U, 5U, 3U, 1U, 6U, 4U, 2U, 0U
}; /* 5 -> 4 -> 6 -> 2 -> 3 -> 1 */

static volatile uint32_t hall_last_us, hall_period_us;
static volatile uint32_t pwm_freq_mhz;
static volatile uint32_t pwm_amplitude = HALL_SINE_ALIGN_AMPLITUDE;
static volatile int32_t phase_offset;
static volatile uint32_t pwm_mode; /* 1: startup sine, 2: Hall-locked sine */
static uint16_t open_angle;
static volatile uint32_t pending_bad, pending_bad_us;

__attribute__((noinline)) void HallSine_ReadyToRun(void)
{
    __asm volatile ("nop");
}

static void HallFast_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_TIM2_CLK_ENABLE();
    TIM2->CR1 = 0U;
    TIM2->CR2 = 0U;
    TIM2->SMCR = 0U;
    TIM2->PSC = 15U; /* 16 MHz / 16 = 1 MHz, 1 us per count. */
    TIM2->ARR = 0xFFFFFFFFU;
    /* Three independent, both-edge captures. ICxF=0xF requires eight
     * samples at fDTS/32, about 16 us at the 16 MHz timer input clock. */
    TIM2->CCMR1 = (1U << 0) | (15U << 4) |
                  (1U << 8) | (15U << 12);
    TIM2->CCMR2 = (1U << 0) | (15U << 4);
    TIM2->CCER = TIM_CCER_CC1E | TIM_CCER_CC1P | TIM_CCER_CC1NP |
                 TIM_CCER_CC2E | TIM_CCER_CC2P | TIM_CCER_CC2NP |
                 TIM_CCER_CC3E | TIM_CCER_CC3P | TIM_CCER_CC3NP;
    TIM2->DIER = TIM_DIER_CC1IE | TIM_DIER_CC2IE | TIM_DIER_CC3IE;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SR = 0U;
    TIM2->CNT = 0U;

    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL; /* external 3V3 pull-ups on all three Hall lines */
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF1_TIM2;
    gpio.Pin = GPIO_PIN_15;
    HAL_GPIO_Init(GPIOA, &gpio);
    gpio.Pin = GPIO_PIN_3 | GPIO_PIN_10;
    HAL_GPIO_Init(GPIOB, &gpio);
    uint32_t state = Hall_Read();
    hall_sine_diag.hall_state = state;
    hall_sine_diag.tim2_counter = TIM2->CNT;
    if (state == 0U || state == 7U) Trip(10U);
    hall_last_us = TIM2->CNT;
    hall_sine_diag.last_edge_us = hall_last_us;
    HAL_NVIC_SetPriority(TIM2_IRQn, 1U, 0U);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);
    TIM2->CR1 = TIM_CR1_CEN;
}

static void HallFast_BadEdge(uint32_t previous, uint32_t state, uint32_t now)
{
    hall_sine_diag.sequence_errors++;
    hall_sine_diag.last_bad_from = previous;
    hall_sine_diag.last_bad_to = state;
    hall_sine_diag.last_bad_interval_us = now - hall_last_us;
    if (state == 0U || state == 7U)
        hall_sine_diag.invalid_state_edges++;
    else if (((previous ^ state) & ((previous ^ state) - 1U)) == 0U)
        hall_sine_diag.reverse_edges++;
    else
        hall_sine_diag.multibit_edges++;
}

static void HallFast_ArmBadEdge(uint32_t previous, uint32_t state, uint32_t now)
{
    if (pending_bad != 0U) return;
    pending_bad = 1U;
    pending_bad_us = now;
    hall_sine_diag.suspect_edges++;
    hall_sine_diag.last_suspect_from = previous;
    hall_sine_diag.last_suspect_to = state;
    /* Channel 4 is an internal one-shot compare; it drives no PCB pin. */
    TIM2->CCR4 = TIM2->CNT + HALL_BAD_VERIFY_US;
    TIM2->SR = ~TIM_SR_CC4IF;
    TIM2->DIER |= TIM_DIER_CC4IE;
}

static void HallFast_Edge(uint32_t now)
{
    uint32_t state = Hall_Read();
    uint32_t previous = hall_sine_diag.hall_state;
    if (state == previous) return;
    if (now - hall_last_us < HALL_MIN_EDGE_US) {
        hall_sine_diag.glitch_edges++;
        return;
    }
    if (pending_bad != 0U) {
        if (hall_next[previous] != state) return;
        pending_bad = 0U;
        TIM2->DIER &= ~TIM_DIER_CC4IE;
        hall_sine_diag.rejected_bad_edges++;
    }
    if (state == 0U || state == 7U) {
        if (pwm_mode == 2U) {
            HallFast_ArmBadEdge(previous, state, now);
            return;
        }
        HallFast_BadEdge(previous, state, now);
        if (pwm_mode != 0U) Trip(11U);
        return;
    }
    if (hall_next[previous] != state) {
        if (pwm_mode == 2U) {
            HallFast_ArmBadEdge(previous, state, now);
            return;
        }
        HallFast_BadEdge(previous, state, now);
        hall_sine_diag.forward_streak = 0U;
        hall_sine_diag.hall_state = state;
        hall_last_us = now;
        hall_period_us = 0U;
        /* Alignment can pull the stationary rotor briefly backward.
         * Require a clean forward streak before Hall handover. */
        if (pwm_mode == 2U) Trip(11U);
        return;
    }
    hall_sine_diag.forward_streak++;
    uint32_t period = now - hall_last_us;
    hall_last_us = now;
    hall_sine_diag.last_edge_us = now;
    hall_sine_diag.hall_state = state;
    hall_sine_diag.hall_edges++;
    hall_sine_diag.last_command_angle = sine_diag.angle_u16;
    if (period >= 100U && period <= 200000U) {
        /* Light low-pass filtering avoids abrupt speed changes caused by
         * Hall placement error while retaining sub-ms edge timing. */
        hall_period_us = hall_period_us == 0U
            ? period : (hall_period_us * 3U + period) / 4U;
        hall_sine_diag.hall_period_us = hall_period_us;
        hall_sine_diag.actual_mhz =
            1000000000U / (6U * hall_period_us);
        hall_sine_diag.mechanical_rpm =
            (hall_sine_diag.actual_mhz * 60U) /
            (1000U * HALL_POLE_PAIRS);
    }
}

static void HallFast_VerifyBadEdge(void)
{
    if (pending_bad == 0U) return;
    pending_bad = 0U;
    TIM2->DIER &= ~TIM_DIER_CC4IE;
    uint32_t previous = hall_sine_diag.hall_state;
    uint32_t state = Hall_Read();
    if (state == previous) {
        hall_sine_diag.rejected_bad_edges++;
        return;
    }
    if (state >= 1U && state <= 6U && hall_next[previous] == state) {
        hall_sine_diag.rejected_bad_edges++;
        HallFast_Edge(TIM2->CNT);
        return;
    }
    HallFast_BadEdge(previous, state, pending_bad_us);
    hall_sine_diag.confirmed_bad_edges++;
    Trip(11U);
}

void TIM2_IRQHandler(void)
{
    uint32_t flags = TIM2->SR;
    const uint32_t capture_mask =
        TIM_SR_CC1IF | TIM_SR_CC2IF | TIM_SR_CC3IF;
    const uint32_t overrun_mask =
        TIM_SR_CC1OF | TIM_SR_CC2OF | TIM_SR_CC3OF;
    uint32_t captures = flags & capture_mask;
    uint32_t overruns = flags & overrun_mask;
    uint32_t verify = flags & TIM_SR_CC4IF;
    TIM2->SR = ~(captures | overruns | verify);
    if (overruns != 0U) {
        hall_sine_diag.capture_overruns++;
        if (pwm_mode == 2U) Trip(11U);
    }
    if (captures != 0U) {
        if ((captures & (captures - 1U)) != 0U) {
            hall_sine_diag.simultaneous_captures++;
            if (pwm_mode == 2U) Trip(11U);
        } else {
            uint32_t edge_us = (captures & TIM_SR_CC1IF) != 0U ? TIM2->CCR1 :
                               (captures & TIM_SR_CC2IF) != 0U ? TIM2->CCR2 :
                                                                   TIM2->CCR3;
            HallFast_Edge(edge_us);
        }
    }
    if (verify != 0U) HallFast_VerifyBadEdge();
}

static uint16_t HallFast_Angle(void)
{
    uint32_t state = hall_sine_diag.hall_state;
    uint32_t period = hall_period_us;
    if (state == 0U || state == 7U) return open_angle;
    if (period == 0U) return (uint16_t)(hall_entry_angle[state] + 5461U);
    uint32_t elapsed = TIM2->CNT - hall_last_us;
    if (elapsed > period) elapsed = period;
    return (uint16_t)(hall_entry_angle[state] +
                      (elapsed * 10923U) / period);
}

static void HallFast_SetSine(uint16_t angle, uint32_t amplitude)
{
    int32_t u = (int32_t)(PWM_PERIOD_TICKS / 2U) +
                ((int32_t)amplitude * SineQ15(angle)) / 32768;
    int32_t v = (int32_t)(PWM_PERIOD_TICKS / 2U) +
                ((int32_t)amplitude *
                 SineQ15((uint16_t)(angle - 21845U))) / 32768;
    int32_t w = (int32_t)(PWM_PERIOD_TICKS / 2U) +
                ((int32_t)amplitude *
                 SineQ15((uint16_t)(angle + 21845U))) / 32768;
    TIM1->CCR1 = (uint32_t)u;
    TIM1->CCR2 = (uint32_t)v;
    TIM1->CCR3 = (uint32_t)w;
    sine_diag.angle_u16 = angle;
    sine_diag.duty_u = (uint32_t)u;
    sine_diag.duty_v = (uint32_t)v;
    sine_diag.duty_w = (uint32_t)w;
    sine_diag.sector = ((uint32_t)angle * 6U) >> 16;
}

/* One duty update per two 20 kHz PWM cycles: 10 kHz sine sample rate.
 * CCR preload latches all three phases on a common PWM boundary. */
void TIM1_UP_TIM16_IRQHandler(void)
{
    if ((TIM1->SR & TIM_SR_UIF) == 0U) return;
    TIM1->SR &= ~TIM_SR_UIF;
    if (pwm_mode == 0U) return;
    uint16_t angle;
    if (pwm_mode == 1U) {
        uint32_t step = (pwm_freq_mhz * 65536U + 5000000U) / 10000000U;
        open_angle = (uint16_t)(open_angle + step);
        angle = open_angle;
    } else {
        angle = (uint16_t)(HallFast_Angle() + phase_offset);
    }
    HallFast_SetSine(angle, pwm_amplitude);
    hall_sine_diag.tim1_updates++;
}

static void HallFast_SendStatus(void)
{
    uint8_t data[8] = {0};
    data[0] = (uint8_t)hall_sine_diag.hall_state;
    data[1] = data[0];
    put16(data + 2,
          (uint16_t)(hall_sine_diag.actual_mhz > 65535U
                         ? 65535U : hall_sine_diag.actual_mhz));
    put16(data + 4, (uint16_t)hall_sine_diag.last_command_angle);
    data[6] = (uint8_t)hall_sine_diag.hall_edges;
    data[7] = (uint8_t)hall_sine_diag.sequence_errors;
    CAN_Send(CAN_ID_HALL, data);
    put16(data, (uint16_t)(hall_sine_diag.actual_mhz / 100U));
    put16(data + 2, (uint16_t)(hall_sine_diag.target_mhz / 100U));
    put16(data + 4, (uint16_t)hall_sine_diag.mechanical_rpm);
    put16(data + 6, (uint16_t)pwm_amplitude);
    CAN_Send(HALL_SINE_CAN_STATUS, data);
}

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    GPIO_SafeInit();
    SPI1_Init();
    ADC_InitOne(&hadc1, ADC1);
    ADC_InitOne(&hadc2, ADC2);
    CAN_Init();
    HallFast_Init();
    sine_diag.adc_vbus = ADC_Read(&hadc2, ADC_CHANNEL_12);
    sine_diag.vbus_mv = sine_diag.adc_vbus * 3300U * 34U / 4095U;
    if (sine_diag.vbus_mv < VBUS_MIN_MV ||
        sine_diag.vbus_mv > VBUS_MAX_MV) Trip(4U);
    HAL_GPIO_WritePin(DRV_EN_PORT, DRV_EN_PIN, GPIO_PIN_SET);
    HAL_Delay(2U);
    uint16_t x = 0U, hs = 0U, ls = 0U, control = 0U;
    if (DRV_ReadRegister(0U, &x) != HAL_OK || x != 0U ||
        DRV_ReadRegister(1U, &x) != HAL_OK || x != 0U ||
        DRV_ReadRegister(2U, &control) != HAL_OK || control == 0x7FFU ||
        (control & ((3U << 5) | (1U << 2) | (1U << 1))) != 0U ||
        DRV_SetGateCurrent() != HAL_OK ||
        DRV_ReadRegister(3U, &hs) != HAL_OK ||
        hs != (DRV_UNLOCK | DRV_GATE_CURRENT_FIELD) ||
        DRV_ReadRegister(4U, &ls) != HAL_OK ||
        (ls & DRV_GATE_CURRENT_MASK) != DRV_GATE_CURRENT_FIELD)
        Trip(5U);
    if (DRV_ReadRegister(6U, &x) != HAL_OK ||
        (x & 0x7F8U) != 0x280U) Trip(5U);
    if (DRV_ReadRegister(5U, &x) != HAL_OK || x == 0x7FFU) Trip(5U);
    uint16_t ocp_target = (uint16_t)(x & ~(3U << 6));
    if (DRV_WriteRegister(5U, ocp_target) != HAL_OK ||
        DRV_ReadRegister(5U, &x) != HAL_OK || x != ocp_target) Trip(5U);
    HAL_Delay(3U);
    for (uint32_t n = 0U; n < 32U; ++n) {
        baseline_ibat += ADC_Read(&hadc1, ADC_CHANNEL_11);
        baseline_iu += ADC_Read(&hadc1, ADC_CHANNEL_1);
        baseline_iv += ADC_Read(&hadc2, ADC_CHANNEL_2);
        baseline_iw += ADC_Read(&hadc2, ADC_CHANNEL_4);
    }
    baseline_ibat /= 32U;
    baseline_iu /= 32U;
    baseline_iv /= 32U;
    baseline_iw /= 32U;
    if (baseline_iu < 1024U || baseline_iu > 3071U ||
        baseline_iv < 1024U || baseline_iv > 3071U ||
        baseline_iw < 1024U || baseline_iw > 3071U) Trip(5U);
    SampleAnalog();
    hall_sine_diag.ready = 1U;
    sine_diag.ready = 1U;
    HallSine_ReadyToRun();

    PWM_InitThree();
    TIM1->CCMR1 |= TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE;
    TIM1->CCMR2 |= TIM_CCMR2_OC3PE;
    HallFast_SetSine(0U, HALL_SINE_ALIGN_AMPLITUDE);
    TIM1->EGR = TIM_EGR_UG;
    TIM1->SR &= ~TIM_SR_UIF;
    HAL_NVIC_SetPriority(TIM1_UP_TIM16_IRQn, 2U, 0U);
    HAL_NVIC_EnableIRQ(TIM1_UP_TIM16_IRQn);
    TIM1->DIER |= TIM_DIER_UIE;
    pwm_mode = 1U;
    EnableAllGates();

    uint32_t started = HAL_GetTick();
    uint32_t next_control = started, next_sample = started;
    uint32_t next_fault = started, next_can = started;
    uint32_t next_hall_can = started + 50U;
    uint32_t slip_since = 0U;
    uint32_t ramp_progress_ms = 0U;
    int32_t speed_integral_q8 = 0;
    for (;;) {
        uint32_t now = HAL_GetTick();
        uint32_t elapsed = now - started;
        if (elapsed >= HALL_SINE_MAX_MS) Trip(20U);
        if ((int32_t)(now - next_control) >= 0) {
            uint32_t target;
            if (elapsed < SINE_ALIGN_MS) {
                pwm_freq_mhz = 0U;
                pwm_amplitude = HALL_SINE_ALIGN_AMPLITUDE;
                target = 0U;
            } else if (elapsed < SINE_ALIGN_MS + SINE_RAMP_MS) {
                uint32_t ramp = elapsed - SINE_ALIGN_MS;
                pwm_freq_mhz = SINE_START_MHZ +
                    (SINE_END_MHZ - SINE_START_MHZ) *
                    ramp / SINE_RAMP_MS;
                pwm_amplitude = HALL_SINE_ALIGN_AMPLITUDE +
                    (SINE_AMPLITUDE_TICKS - HALL_SINE_ALIGN_AMPLITUDE) *
                    ramp / SINE_RAMP_MS;
                target = pwm_freq_mhz;
            } else {
                uint32_t after_open_loop =
                    elapsed - SINE_ALIGN_MS - SINE_RAMP_MS;
                if (pwm_mode == 1U) {
                    if (hall_sine_diag.forward_streak < 12U ||
                        hall_period_us == 0U ||
                        TIM2->CNT - hall_last_us > 50000U ||
                        hall_sine_diag.actual_mhz < SINE_END_MHZ * 7U / 10U ||
                        hall_sine_diag.actual_mhz > SINE_END_MHZ * 13U / 10U)
                        Trip(12U);
                    __disable_irq();
                    hall_sine_diag.handover_open_angle = open_angle;
                    hall_sine_diag.handover_hall_angle = HallFast_Angle();
                    phase_offset =
                        (int16_t)(open_angle -
                                  hall_sine_diag.handover_hall_angle);
                    hall_sine_diag.handover_offset = phase_offset;
                    hall_sine_diag.handover_actual_mhz =
                        hall_sine_diag.actual_mhz;
                    pwm_mode = 2U;
                    __enable_irq();
                }
                /* Preserve the phase measured at handover so the Hall
                 * transition does not gradually shift the commanded field. */
                if (after_open_loop >= HALL_SINE_HOLD_MS &&
                    ramp_progress_ms < HALL_SINE_ACCEL_MS &&
                    hall_sine_diag.actual_mhz * 10U >=
                        hall_sine_diag.target_mhz * 9U)
                    ramp_progress_ms += 10U;
                target = SINE_END_MHZ +
                    (uint32_t)(((uint64_t)(HALL_SINE_TARGET_MHZ -
                                           SINE_END_MHZ) *
                                ramp_progress_ms) / HALL_SINE_ACCEL_MS);
                hall_sine_diag.ramp_progress_ms = ramp_progress_ms;
                int32_t speed_error =
                    (int32_t)target - (int32_t)hall_sine_diag.actual_mhz;
                speed_integral_q8 += speed_error / 1000;
                if (speed_integral_q8 > 10240)
                    speed_integral_q8 = 10240;
                if (speed_integral_q8 < -10240)
                    speed_integral_q8 = -10240;
                hall_sine_diag.speed_trim_ticks =
                    speed_integral_q8 / 256;
                int32_t amplitude = 40 +
                    ((int32_t)target - 16667) * 11 / 10000 +
                    speed_error / 3000 +
                    hall_sine_diag.speed_trim_ticks;
                if (amplitude < 40) amplitude = 40;
                if (amplitude > (int32_t)HALL_SINE_MAX_AMPLITUDE)
                    amplitude = HALL_SINE_MAX_AMPLITUDE;
                pwm_amplitude = (uint32_t)amplitude;
                uint32_t timeout_us = hall_period_us * 3U;
                if (timeout_us < 30000U) timeout_us = 30000U;
                if (TIM2->CNT - hall_last_us > timeout_us) Trip(13U);
                if (hall_sine_diag.actual_mhz > 330000U) Trip(14U);
                if (target > 25000U &&
                    hall_sine_diag.actual_mhz < target * 85U / 100U) {
                    if (slip_since == 0U) slip_since = now;
                    if (now - slip_since > 2000U) Trip(15U);
                } else slip_since = 0U;
                hall_sine_diag.slip_ms =
                    slip_since == 0U ? 0U : now - slip_since;
            }
            hall_sine_diag.target_mhz = target;
            hall_sine_diag.mode = pwm_mode;
            hall_sine_diag.tim2_counter = TIM2->CNT;
            sine_diag.state = pwm_mode;
            sine_diag.electrical_mhz = target;
            hall_sine_diag.amplitude_ticks = pwm_amplitude;
            next_control = now + 10U;
        }
        if ((int32_t)(now - next_sample) >= 0) {
            SampleAnalog();
            if (sine_diag.vbus_mv < VBUS_MIN_MV ||
                sine_diag.vbus_mv > VBUS_MAX_MV) Trip(6U);
            next_sample = now + SAMPLE_MS;
        }
        if ((int32_t)(now - next_fault) >= 0) {
            sine_diag.n_fault_level =
                HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_4) == GPIO_PIN_SET;
            if (DRV_ReadRegister(0U, &x) != HAL_OK) Trip(8U);
            sine_diag.drv_fs1 = x;
            if (DRV_ReadRegister(1U, &x) != HAL_OK) Trip(8U);
            sine_diag.drv_fs2 = x;
            if (sine_diag.n_fault_level == 0U ||
                sine_diag.drv_fs1 != 0U || sine_diag.drv_fs2 != 0U) Trip(8U);
            next_fault = now + FAULT_CHECK_MS;
        }
        if ((int32_t)(now - next_can) >= 0) {
            SendTelemetry(); /* 0x520/0x521/0x522; 0x522 reports target mHz. */
            next_can = now + TELEMETRY_MS;
        }
        if ((int32_t)(now - next_hall_can) >= 0) {
            HallFast_SendStatus();
            next_hall_can = now + TELEMETRY_MS;
        }
    }
}
