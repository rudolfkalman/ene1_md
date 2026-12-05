/* Open-loop three-phase sinusoidal PWM bring-up image. Reuse the verified
 * SPI, clock, GPIO and gate-current routines from UPhasePwmCheck. */
#define DRV_GATE_DRIVE_CODE 2U /* 100 mA source / 200 mA sink */
#define main u_phase_scope_main_unused
#include "../UPhasePwmCheck/main.c"
#undef main

#ifdef HALL_SINE_REUSE
#define SINE_ONLY __attribute__((unused))
#else
#define SINE_ONLY
#endif

#ifndef HALL_SINE_REUSE
#define CAN_ID_BATTERY 0x520U
#define CAN_ID_PHASES  0x521U
#define CAN_ID_SINE    0x522U
#define CAN_ID_HALL    0x523U
#endif
#define SINE_AMPLITUDE_TICKS 40U /* +/-5% duty; ~8.7% bus peak line-line */
#define SINE_ALIGN_MS 300U
#define SINE_RAMP_MS 20000U
#define SINE_START_MHZ 500U     /* 0.5 electrical Hz */
#define SINE_END_MHZ 16667U     /* about 10 ms per six-step sector */
#define SINE_MAX_RUN_MS 30000U  /* 20 s ramp, then about 10 s at target */
#define VBUS_MIN_MV 30000U
#define VBUS_MAX_MV 62000U
#define IBAT_LIMIT_MA 5000      /* bring-up only; see README */
#define PHASE_LIMIT_MA 8000
#define ENABLE_SOFTWARE_CURRENT_TRIP 0U /* as in OpenLoopCan bench image */
#define TELEMETRY_MS 100U
#define SAMPLE_MS 1U
#define FAULT_CHECK_MS 10U

ADC_HandleTypeDef hadc1, hadc2;
#ifndef HALL_SINE_REUSE
FDCAN_HandleTypeDef hfdcan1;
#endif
typedef struct {
    volatile uint32_t ready, running, sector, electrical_mhz, fault;
    volatile uint32_t angle_u16, duty_u, duty_v, duty_w, state;
    volatile uint32_t vbus_mv, adc_vbus, adc_ibat, adc_iu, adc_iv, adc_iw;
    volatile int32_t ibat_ma, iu_ma, iv_ma, iw_ma;
    volatile uint32_t can_sent, can_errors, adc_errors, drv_fs1, drv_fs2;
    volatile uint32_t n_fault_level, fault_detail;
} SineDiag;
volatile SineDiag sine_diag;

typedef struct {
    volatile uint32_t raw, stable, seen_mask, transitions;
    volatile uint32_t multibit_changes, invalid_samples;
    volatile uint32_t last_interval_ms, electrical_mhz, last_edge_ms;
    volatile uint32_t last_command_angle, history_count;
    volatile uint8_t history[16];
    volatile uint16_t edge_command_angle[8]; /* latest entry into each state */
} HallRunDiag;
volatile HallRunDiag hall_run_diag;
static uint32_t hall_candidate, hall_candidate_since, hall_candidate_angle;

static uint32_t Hall_Read(void)
{
    uint32_t state = 0U;
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15) == GPIO_PIN_SET) state |= 1U;
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3) == GPIO_PIN_SET) state |= 2U;
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10) == GPIO_PIN_SET) state |= 4U;
    return state;
}

static SINE_ONLY void Hall_Init(void)
{
    GPIO_InitTypeDef input = {0};
    input.Mode = GPIO_MODE_INPUT;
    input.Pull = GPIO_NOPULL; /* R43/R44/R45 provide 3V3 pull-ups. */
    input.Pin = GPIO_PIN_15;
    HAL_GPIO_Init(GPIOA, &input);
    input.Pin = GPIO_PIN_3 | GPIO_PIN_10;
    HAL_GPIO_Init(GPIOB, &input);
    hall_candidate = Hall_Read();
    hall_candidate_since = HAL_GetTick();
    hall_run_diag.raw = hall_candidate;
    if (hall_candidate >= 1U && hall_candidate <= 6U) {
        hall_run_diag.stable = hall_candidate;
        hall_run_diag.seen_mask = 1U << hall_candidate;
    }
}

static SINE_ONLY void Hall_Sample(uint32_t now)
{
    uint32_t raw = Hall_Read();
    hall_run_diag.raw = raw;
    if (raw != hall_candidate) {
        hall_candidate = raw;
        hall_candidate_since = now;
        hall_candidate_angle = sine_diag.angle_u16;
        if (raw == 0U || raw == 7U) hall_run_diag.invalid_samples++;
    }
    uint32_t old = hall_run_diag.stable;
    if (raw >= 1U && raw <= 6U && raw != old &&
        now - hall_candidate_since >= 2U) {
        hall_run_diag.stable = raw;
        hall_run_diag.seen_mask |= 1U << raw;
        hall_run_diag.history[hall_run_diag.history_count & 15U] = (uint8_t)raw;
        hall_run_diag.history_count++;
        hall_run_diag.last_command_angle = hall_candidate_angle;
        hall_run_diag.edge_command_angle[raw] = (uint16_t)hall_candidate_angle;
        if (old >= 1U && old <= 6U) {
            uint32_t changed = old ^ raw;
            if ((changed & (changed - 1U)) != 0U)
                hall_run_diag.multibit_changes++;
            hall_run_diag.transitions++;
            if (hall_run_diag.last_edge_ms != 0U) {
                uint32_t interval = hall_candidate_since - hall_run_diag.last_edge_ms;
                hall_run_diag.last_interval_ms = interval;
                hall_run_diag.electrical_mhz = interval != 0U
                    ? 1000000U / (6U * interval) : 0U;
            }
            hall_run_diag.last_edge_ms = hall_candidate_since;
        }
    }
    if (hall_run_diag.last_edge_ms != 0U &&
        now - hall_run_diag.last_edge_ms >= 500U)
        hall_run_diag.electrical_mhz = 0U;
}

/* GDB can stop here before the first power-stage PWM pulse. */
__attribute__((noinline)) void Sine_ReadyToRun(void)
{
    __asm volatile ("nop");
}

static void OutputsOff(void)
{
    TIM1->DIER &= ~TIM_DIER_UIE;
    TIM1->CCER &= ~(TIM_CCER_CC1E | TIM_CCER_CC1NE |
                    TIM_CCER_CC2E | TIM_CCER_CC2NE |
                    TIM_CCER_CC3E | TIM_CCER_CC3NE);
    TIM1->CR1 &= ~TIM_CR1_CEN;
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0 | GPIO_PIN_1, GPIO_PIN_RESET);
}

static void Trip(uint32_t reason)
{
#ifdef HALL_SINE_REUSE
    if (sine_diag.fault != 0U) return;
#endif
    sine_diag.fault = reason;
    OutputsOff();
    HAL_GPIO_WritePin(DRV_EN_PORT, DRV_EN_PIN, GPIO_PIN_RESET);
    sine_diag.running = 0U;
#ifdef HALL_SINE_REUSE
    HallUsb_FaultSnapshot(reason);
    /* An IRQ cannot wait for the lower-priority USB interrupt. Gates are
     * already off; let thread mode drain the fault record. */
    if (__get_IPSR() != 0U) return;
    for (;;) { HallUsb_Pump(); __NOP(); }
#else
    for (;;) { __NOP(); }
#endif
}

static void ADC_InitOne(ADC_HandleTypeDef *adc, ADC_TypeDef *instance)
{
    adc->Instance = instance;
    adc->Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
    adc->Init.Resolution = ADC_RESOLUTION_12B;
    adc->Init.DataAlign = ADC_DATAALIGN_RIGHT;
    adc->Init.GainCompensation = 0U;
    adc->Init.ScanConvMode = ADC_SCAN_DISABLE;
    adc->Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    adc->Init.LowPowerAutoWait = DISABLE;
    adc->Init.ContinuousConvMode = DISABLE;
    adc->Init.NbrOfConversion = 1U;
    adc->Init.DiscontinuousConvMode = DISABLE;
    adc->Init.ExternalTrigConv = ADC_SOFTWARE_START;
    adc->Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    adc->Init.DMAContinuousRequests = DISABLE;
    adc->Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
    adc->Init.OversamplingMode = DISABLE;
    if (HAL_ADC_Init(adc) != HAL_OK ||
        HAL_ADCEx_Calibration_Start(adc, ADC_SINGLE_ENDED) != HAL_OK)
        Trip(1U);
}

static uint32_t ADC_Read(ADC_HandleTypeDef *adc, uint32_t channel)
{
    ADC_ChannelConfTypeDef config = {0};
    config.Channel = channel;
    config.Rank = ADC_REGULAR_RANK_1;
    config.SamplingTime = ADC_SAMPLETIME_92CYCLES_5;
    config.SingleDiff = ADC_SINGLE_ENDED;
    config.OffsetNumber = ADC_OFFSET_NONE;
    if (HAL_ADC_ConfigChannel(adc, &config) != HAL_OK ||
        HAL_ADC_Start(adc) != HAL_OK ||
        HAL_ADC_PollForConversion(adc, 2U) != HAL_OK) {
        sine_diag.adc_errors++;
        Trip(2U);
    }
    uint32_t value = HAL_ADC_GetValue(adc);
    (void)HAL_ADC_Stop(adc);
    return value;
}

static int32_t MilliampFromAdc(uint32_t raw, uint32_t zero, uint32_t mv_per_amp)
{
    int64_t numerator = ((int64_t)raw - (int64_t)zero) * 3300000LL;
    return (int32_t)(numerator / (4095LL * (int64_t)mv_per_amp));
}

static uint32_t baseline_ibat, baseline_iu, baseline_iv, baseline_iw;
static void SampleAnalog(void)
{
    sine_diag.adc_vbus = ADC_Read(&hadc2, ADC_CHANNEL_12); /* PB2 */
    sine_diag.adc_ibat = ADC_Read(&hadc1, ADC_CHANNEL_11); /* PB12 */
    sine_diag.adc_iu = ADC_Read(&hadc1, ADC_CHANNEL_1);   /* PA0 */
    sine_diag.adc_iv = ADC_Read(&hadc2, ADC_CHANNEL_2);   /* PA1 */
    sine_diag.adc_iw = ADC_Read(&hadc2, ADC_CHANNEL_4);   /* PA7 */
    sine_diag.vbus_mv = sine_diag.adc_vbus * 3300U * 34U / 4095U;
    sine_diag.ibat_ma = MilliampFromAdc(sine_diag.adc_ibat, baseline_ibat, 20U);
    sine_diag.iu_ma = MilliampFromAdc(sine_diag.adc_iu, baseline_iu, 40U);
    sine_diag.iv_ma = MilliampFromAdc(sine_diag.adc_iv, baseline_iv, 40U);
    sine_diag.iw_ma = MilliampFromAdc(sine_diag.adc_iw, baseline_iw, 40U);
}

#ifndef HALL_SINE_REUSE
static void CAN_Init(void)
{
    hfdcan1.Instance = FDCAN1;
    hfdcan1.Init.ClockDivider = FDCAN_CLOCK_DIV1;
    hfdcan1.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
    hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
    hfdcan1.Init.AutoRetransmission = DISABLE;
    hfdcan1.Init.TransmitPause = DISABLE;
    hfdcan1.Init.ProtocolException = DISABLE;
    /* HSI/PCLK1=16 MHz: 16 / (2 * 16 TQ) = 500 kbit/s,
     * sample point (1 + 13) / 16 = 87.5%. HAL requires TSEG2 >= 2. */
    hfdcan1.Init.NominalPrescaler = 2U;
    hfdcan1.Init.NominalSyncJumpWidth = 1U;
    hfdcan1.Init.NominalTimeSeg1 = 13U;
    hfdcan1.Init.NominalTimeSeg2 = 2U;
    hfdcan1.Init.DataPrescaler = 2U;
    hfdcan1.Init.DataSyncJumpWidth = 1U;
    hfdcan1.Init.DataTimeSeg1 = 13U;
    hfdcan1.Init.DataTimeSeg2 = 2U;
    hfdcan1.Init.StdFiltersNbr = 0U;
    hfdcan1.Init.ExtFiltersNbr = 0U;
    hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
    if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK ||
        HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT,
             FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK ||
        HAL_FDCAN_Start(&hfdcan1) != HAL_OK) Trip(3U);
}

static void put16(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)value;
    dst[1] = (uint8_t)(value >> 8);
}
static int16_t clamp16(int32_t value)
{
    if (value > 32767) return 32767;
    if (value < -32768) return -32768;
    return (int16_t)value;
}
static void CAN_Send(uint32_t id, uint8_t *data)
{
    FDCAN_TxHeaderTypeDef h = {0};
    h.Identifier = id;
    h.IdType = FDCAN_STANDARD_ID;
    h.TxFrameType = FDCAN_DATA_FRAME;
    h.DataLength = FDCAN_DLC_BYTES_8;
    h.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    h.BitRateSwitch = FDCAN_BRS_OFF;
    h.FDFormat = FDCAN_CLASSIC_CAN;
    h.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == 0U ||
        HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &h, data) != HAL_OK)
        sine_diag.can_errors++;
    else sine_diag.can_sent++;
}
static void SendTelemetry(void)
{
    uint8_t data[8] = {0};
    put16(data, (uint16_t)(sine_diag.vbus_mv / 10U));
    put16(data+2, (uint16_t)clamp16(sine_diag.ibat_ma / 10));
    put16(data+4, (uint16_t)sine_diag.adc_vbus);
    put16(data+6, (uint16_t)sine_diag.adc_ibat);
    CAN_Send(CAN_ID_BATTERY, data);
    put16(data, (uint16_t)clamp16(sine_diag.iu_ma / 10));
    put16(data+2, (uint16_t)clamp16(sine_diag.iv_ma / 10));
    put16(data+4, (uint16_t)clamp16(sine_diag.iw_ma / 10));
    data[6] = (uint8_t)sine_diag.sector;
    data[7] = (uint8_t)sine_diag.fault;
    CAN_Send(CAN_ID_PHASES, data);
    put16(data, (uint16_t)(sine_diag.electrical_mhz > 65535U
                              ? 65535U : sine_diag.electrical_mhz));
    put16(data+2, (uint16_t)sine_diag.angle_u16);
    put16(data+4, (uint16_t)sine_diag.duty_u);
    data[6] = (uint8_t)sine_diag.state;
    data[7] = 0U;
    CAN_Send(CAN_ID_SINE, data);
}

static void SendHallTelemetry(void)
{
    uint8_t data[8] = {0};
    data[0] = (uint8_t)hall_run_diag.raw;
    data[1] = (uint8_t)hall_run_diag.stable;
    put16(data+2, (uint16_t)(hall_run_diag.electrical_mhz > 65535U
                               ? 65535U : hall_run_diag.electrical_mhz));
    put16(data+4, (uint16_t)hall_run_diag.last_command_angle);
    data[6] = (uint8_t)hall_run_diag.transitions;
    data[7] = (uint8_t)(hall_run_diag.multibit_changes +
                        hall_run_diag.invalid_samples);
    CAN_Send(CAN_ID_HALL, data);
}
#endif

static void PWM_InitThree(void)
{
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_TIM1_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLDOWN;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF6_TIM1;
    HAL_GPIO_Init(GPIOA, &gpio);
    gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1; /* TIM1_CH2N/CH3N */
    HAL_GPIO_Init(GPIOB, &gpio);
    gpio.Pin = GPIO_PIN_13;            /* TIM1_CH1N uses AF4 */
    gpio.Alternate = GPIO_AF4_TIM1;
    HAL_GPIO_Init(GPIOC, &gpio);
    htim1.Instance = TIM1;
    htim1.Init.Prescaler = 0U;
    htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim1.Init.Period = PWM_PERIOD_TICKS - 1U;
    htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
#ifdef HALL_SINE_REUSE
    htim1.Init.RepetitionCounter = 1U; /* 10 kHz update IRQ, 20 kHz carrier */
#else
    htim1.Init.RepetitionCounter = 0U;
#endif
    htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_PWM_Init(&htim1) != HAL_OK) Trip(7U);
    TIM_OC_InitTypeDef oc = {0};
    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = PWM_PERIOD_TICKS / 2U;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCNPolarity = TIM_OCNPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    oc.OCIdleState = TIM_OCIDLESTATE_RESET;
    oc.OCNIdleState = TIM_OCNIDLESTATE_RESET;
    if (HAL_TIM_PWM_ConfigChannel(&htim1, &oc, TIM_CHANNEL_1) != HAL_OK ||
        HAL_TIM_PWM_ConfigChannel(&htim1, &oc, TIM_CHANNEL_2) != HAL_OK ||
        HAL_TIM_PWM_ConfigChannel(&htim1, &oc, TIM_CHANNEL_3) != HAL_OK) Trip(7U);
    TIM_BreakDeadTimeConfigTypeDef bd = {0};
    bd.DeadTime = PWM_DEADTIME_TICKS;
    bd.BreakState = TIM_BREAK_DISABLE;
    bd.Break2State = TIM_BREAK2_DISABLE;
    if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &bd) != HAL_OK) Trip(7U);
    /* Keep all six inputs disabled until every CCR has an initial value. */
    OutputsOff();
    TIM1->BDTR |= TIM_BDTR_MOE;
    TIM1->CR1 |= TIM_CR1_CEN;
}

/* 0..90 degree quarter wave, Q15, with linear interpolation. */
static const uint16_t quarter_sine_q15[65] = {
    0U, 804U, 1608U, 2410U, 3212U, 4011U, 4808U, 5602U,
    6393U, 7179U, 7962U, 8739U, 9512U, 10278U, 11039U, 11793U,
    12539U, 13279U, 14010U, 14732U, 15446U, 16151U, 16846U, 17530U,
    18204U, 18868U, 19519U, 20159U, 20787U, 21403U, 22005U, 22594U,
    23170U, 23731U, 24279U, 24811U, 25329U, 25832U, 26319U, 26790U,
    27245U, 27683U, 28105U, 28510U, 28898U, 29268U, 29621U, 29956U,
    30273U, 30571U, 30852U, 31113U, 31356U, 31580U, 31785U, 31971U,
    32137U, 32285U, 32412U, 32521U, 32609U, 32678U, 32728U, 32757U,
    32767U
};

static int16_t SineQ15(uint16_t phase)
{
    uint16_t quadrant = phase >> 14;
    uint16_t x = phase & 0x3FFFU;
    if ((quadrant & 1U) != 0U) x = 0x4000U - x;
    uint16_t index = x >> 8;
    int32_t value = quarter_sine_q15[index];
    if (index < 64U) {
        value += ((int32_t)(quarter_sine_q15[index + 1U] -
                            quarter_sine_q15[index]) * (x & 0xFFU) + 128) >> 8;
    }
    return (int16_t)(quadrant >= 2U ? -value : value);
}

static uint16_t DutyTicks(uint16_t phase)
{
    int32_t delta = ((int32_t)SINE_AMPLITUDE_TICKS * SineQ15(phase)) / 32768;
    return (uint16_t)((int32_t)(PWM_PERIOD_TICKS / 2U) + delta);
}

static SINE_ONLY void SetSine(uint16_t angle)
{
    uint16_t duty_u = DutyTicks(angle);
    uint16_t duty_v = DutyTicks((uint16_t)(angle - 21845U));
    uint16_t duty_w = DutyTicks((uint16_t)(angle + 21845U));
    /* Preload all three compares together at the next PWM period boundary. */
    TIM1->CR1 |= TIM_CR1_UDIS;
    TIM1->CCR1 = duty_u;
    TIM1->CCR2 = duty_v;
    TIM1->CCR3 = duty_w;
    TIM1->CR1 &= ~TIM_CR1_UDIS;
    sine_diag.angle_u16 = angle;
    sine_diag.duty_u = duty_u;
    sine_diag.duty_v = duty_v;
    sine_diag.duty_w = duty_w;
    sine_diag.sector = ((uint32_t)angle * 6U) >> 16;
}

static void EnableAllGates(void)
{
    TIM1->CCER |= TIM_CCER_CC1E | TIM_CCER_CC1NE |
                  TIM_CCER_CC2E | TIM_CCER_CC2NE |
                  TIM_CCER_CC3E | TIM_CCER_CC3NE;
    sine_diag.running = 1U;
}

#ifndef HALL_SINE_REUSE
int main(void)
{
    HAL_Init();
    SystemClock_Config();
    GPIO_SafeInit();
    Hall_Init();
    SPI1_Init();
    ADC_InitOne(&hadc1, ADC1);
    ADC_InitOne(&hadc2, ADC2);
    CAN_Init();
    /* Divider is available before the gate driver is enabled. */
    sine_diag.adc_vbus = ADC_Read(&hadc2, ADC_CHANNEL_12);
    sine_diag.vbus_mv =
        sine_diag.adc_vbus * 3300U * 34U / 4095U;
    if (sine_diag.vbus_mv < VBUS_MIN_MV || sine_diag.vbus_mv > VBUS_MAX_MV)
        Trip(4U);
    HAL_GPIO_WritePin(DRV_EN_PORT, DRV_EN_PIN, GPIO_PIN_SET);
    HAL_Delay(2U);
    uint16_t x=0U, hs=0U, ls=0U, control=0U;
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
    /* Keep the CSA in the schematic's bipolar, 20 V/V shunt mode. */
    if (DRV_ReadRegister(6U, &x) != HAL_OK ||
        (x & 0x7F8U) != 0x280U) Trip(5U);
    /* Latched VDS overcurrent instead of the power-on auto-retry mode.
     * Keep the original threshold and deglitch setting. */
    if (DRV_ReadRegister(5U, &x) != HAL_OK || x == 0x7FFU)
        Trip(5U);
    uint16_t ocp_target = (uint16_t)(x & ~(3U << 6));
    if (DRV_WriteRegister(5U, ocp_target) != HAL_OK ||
        DRV_ReadRegister(5U, &x) != HAL_OK || x != ocp_target)
        Trip(5U);
    /* The DRV CSA outputs are invalid while ENABLE is Low. Calibrate only
     * after the driver has started, with every PWM input still held Low. */
    HAL_Delay(3U);
    for (uint32_t n=0; n<32; ++n) {
        baseline_ibat += ADC_Read(&hadc1, ADC_CHANNEL_11);
        baseline_iu += ADC_Read(&hadc1, ADC_CHANNEL_1);
        baseline_iv += ADC_Read(&hadc2, ADC_CHANNEL_2);
        baseline_iw += ADC_Read(&hadc2, ADC_CHANNEL_4);
    }
    baseline_ibat /= 32U; baseline_iu /= 32U;
    baseline_iv /= 32U; baseline_iw /= 32U;
    /* In VREF/2 mode, a zero-current CSA output should be near midscale.
     * Reject a missing or unpowered output instead of zero-calibrating it. */
    if (baseline_iu < 1024U || baseline_iu > 3071U ||
        baseline_iv < 1024U || baseline_iv > 3071U ||
        baseline_iw < 1024U || baseline_iw > 3071U)
        Trip(5U);
    SampleAnalog();
    sine_diag.ready = 1U;
    Sine_ReadyToRun();
    PWM_InitThree();
    SetSine(0U);
    TIM1->EGR = TIM_EGR_UG; /* latch all three initial preloads while disabled */
    EnableAllGates();
    uint32_t next_angle = HAL_GetTick(), next_sample = HAL_GetTick();
    uint32_t next_can = HAL_GetTick(), next_fault = HAL_GetTick();
    uint32_t next_hall_can = HAL_GetTick() + TELEMETRY_MS / 2U;
    uint32_t started = HAL_GetTick();
    uint32_t last_angle_tick = started;
    uint16_t angle = 0U;
    for (;;) {
        uint32_t now = HAL_GetTick();
        if (now - started >= SINE_MAX_RUN_MS) Trip(9U);
        if ((int32_t)(now - next_angle) >= 0) {
            uint32_t elapsed = now - started;
            uint32_t freq_mhz = 0U;
            if (elapsed < SINE_ALIGN_MS) {
                sine_diag.state = 1U; /* hold one stator angle */
            } else {
                uint32_t ramp_elapsed = elapsed - SINE_ALIGN_MS;
                if (ramp_elapsed < SINE_RAMP_MS) {
                    sine_diag.state = 2U;
                    freq_mhz = SINE_START_MHZ +
                        (SINE_END_MHZ - SINE_START_MHZ) *
                        ramp_elapsed / SINE_RAMP_MS;
                } else {
                    sine_diag.state = 3U;
                    freq_mhz = SINE_END_MHZ;
                }
            }
            uint32_t angle_step = (freq_mhz * 65536U + 500000U) / 1000000U;
            angle = (uint16_t)(angle + angle_step * (now - last_angle_tick));
            last_angle_tick = now;
            sine_diag.electrical_mhz = freq_mhz;
            SetSine(angle);
            next_angle = now + 1U;
        }
        if ((int32_t)(now - next_sample) >= 0) {
            Hall_Sample(now);
            SampleAnalog();
            if (sine_diag.vbus_mv < VBUS_MIN_MV ||
                sine_diag.vbus_mv > VBUS_MAX_MV) Trip(6U);
#if ENABLE_SOFTWARE_CURRENT_TRIP
            if (sine_diag.ibat_ma > IBAT_LIMIT_MA ||
                sine_diag.ibat_ma < -IBAT_LIMIT_MA ||
                sine_diag.iu_ma > PHASE_LIMIT_MA ||
                sine_diag.iu_ma < -PHASE_LIMIT_MA ||
                sine_diag.iv_ma > PHASE_LIMIT_MA ||
                sine_diag.iv_ma < -PHASE_LIMIT_MA ||
                sine_diag.iw_ma > PHASE_LIMIT_MA ||
                sine_diag.iw_ma < -PHASE_LIMIT_MA) Trip(6U);
#endif
            next_sample = now + SAMPLE_MS;
        }
        if ((int32_t)(now - next_fault) >= 0) {
            sine_diag.n_fault_level =
                HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_4) == GPIO_PIN_SET;
            if (DRV_ReadRegister(0U, &x) != HAL_OK) {
                sine_diag.fault_detail |= 2U;
                Trip(8U);
            }
            sine_diag.drv_fs1 = x;
            if (DRV_ReadRegister(1U, &x) != HAL_OK) {
                sine_diag.fault_detail |= 8U;
                Trip(8U);
            }
            sine_diag.drv_fs2 = x;
            if (sine_diag.n_fault_level == 0U)
                sine_diag.fault_detail |= 1U;
            if (sine_diag.drv_fs1 != 0U)
                sine_diag.fault_detail |= 4U;
            if (sine_diag.drv_fs2 != 0U)
                sine_diag.fault_detail |= 16U;
            if (sine_diag.fault_detail != 0U) Trip(8U);
            next_fault = now + FAULT_CHECK_MS;
        }
        if ((int32_t)(now - next_can) >= 0) {
            SendTelemetry();
            next_can = now + TELEMETRY_MS;
        }
        if ((int32_t)(now - next_hall_can) >= 0) {
            SendHallTelemetry();
            next_hall_can = now + TELEMETRY_MS;
        }
    }
}
#endif
