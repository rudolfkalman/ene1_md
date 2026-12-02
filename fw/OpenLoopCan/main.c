/* Standalone, conservative six-step bring-up image. Reuse the verified SPI,
 * clock, GPIO and gate-current routines from UPhasePwmCheck. */
#define DRV_GATE_DRIVE_CODE 2U /* 100 mA source / 200 mA sink */
#define main u_phase_scope_main_unused
#include "../UPhasePwmCheck/main.c"
#undef main

#define CAN_ID_BATTERY 0x520U
#define CAN_ID_PHASES  0x521U
#define PWM_DUTY_TICKS 80U       /* 10% of 800, 20 kHz */
#define VBUS_MIN_MV 30000U
#define VBUS_MAX_MV 62000U
#define IBAT_LIMIT_MA 5000      /* bring-up only; see README */
#define PHASE_LIMIT_MA 8000
#define ENABLE_SOFTWARE_CURRENT_TRIP 0U /* bench test: ADC/CAN remain active */
#define TELEMETRY_MS 100U
#define SAMPLE_MS 1U
#define FAULT_CHECK_MS 10U

ADC_HandleTypeDef hadc1, hadc2;
FDCAN_HandleTypeDef hfdcan1;
typedef struct {
    volatile uint32_t ready, running, sector, step_ms, fault;
    volatile uint32_t vbus_mv, adc_vbus, adc_ibat, adc_iu, adc_iv, adc_iw;
    volatile int32_t ibat_ma, iu_ma, iv_ma, iw_ma;
    volatile uint32_t can_sent, can_errors, adc_errors, drv_fs1, drv_fs2;
    volatile uint32_t n_fault_level, fault_detail;
} OpenLoopDiag;
volatile OpenLoopDiag open_loop_diag;

/* GDB can stop here before the first power-stage PWM pulse. */
__attribute__((noinline)) void OpenLoop_ReadyToRun(void)
{
    __asm volatile ("nop");
}

static void OutputsOff(void)
{
    TIM1->CCER &= ~(TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0 | GPIO_PIN_1, GPIO_PIN_RESET);
}

static void Trip(uint32_t reason)
{
    open_loop_diag.fault = reason;
    OutputsOff();
    HAL_GPIO_WritePin(DRV_EN_PORT, DRV_EN_PIN, GPIO_PIN_RESET);
    open_loop_diag.running = 0U;
    for (;;) { __NOP(); }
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
        open_loop_diag.adc_errors++;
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
    open_loop_diag.adc_vbus = ADC_Read(&hadc2, ADC_CHANNEL_12); /* PB2 */
    open_loop_diag.adc_ibat = ADC_Read(&hadc1, ADC_CHANNEL_11); /* PB12 */
    open_loop_diag.adc_iu = ADC_Read(&hadc1, ADC_CHANNEL_1);   /* PA0 */
    open_loop_diag.adc_iv = ADC_Read(&hadc2, ADC_CHANNEL_2);   /* PA1 */
    open_loop_diag.adc_iw = ADC_Read(&hadc2, ADC_CHANNEL_4);   /* PA7 */
    open_loop_diag.vbus_mv = open_loop_diag.adc_vbus * 3300U * 34U / 4095U;
    open_loop_diag.ibat_ma = MilliampFromAdc(open_loop_diag.adc_ibat, baseline_ibat, 20U);
    open_loop_diag.iu_ma = MilliampFromAdc(open_loop_diag.adc_iu, baseline_iu, 40U);
    open_loop_diag.iv_ma = MilliampFromAdc(open_loop_diag.adc_iv, baseline_iv, 40U);
    open_loop_diag.iw_ma = MilliampFromAdc(open_loop_diag.adc_iw, baseline_iw, 40U);
}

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
        open_loop_diag.can_errors++;
    else open_loop_diag.can_sent++;
}
static void SendTelemetry(void)
{
    uint8_t data[8] = {0};
    put16(data, (uint16_t)(open_loop_diag.vbus_mv / 10U));
    put16(data+2, (uint16_t)clamp16(open_loop_diag.ibat_ma / 10));
    put16(data+4, (uint16_t)open_loop_diag.adc_vbus);
    put16(data+6, (uint16_t)open_loop_diag.adc_ibat);
    CAN_Send(CAN_ID_BATTERY, data);
    put16(data, (uint16_t)clamp16(open_loop_diag.iu_ma / 10));
    put16(data+2, (uint16_t)clamp16(open_loop_diag.iv_ma / 10));
    put16(data+4, (uint16_t)clamp16(open_loop_diag.iw_ma / 10));
    data[6] = (uint8_t)open_loop_diag.sector;
    data[7] = (uint8_t)open_loop_diag.fault;
    CAN_Send(CAN_ID_PHASES, data);
}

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
    htim1.Instance = TIM1;
    htim1.Init.Prescaler = 0U;
    htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim1.Init.Period = PWM_PERIOD_TICKS - 1U;
    htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim1.Init.RepetitionCounter = 0U;
    htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_PWM_Init(&htim1) != HAL_OK) Trip(7U);
    TIM_OC_InitTypeDef oc = {0};
    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = PWM_DUTY_TICKS;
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
    /* Start timer with all output enables clear, then select one high phase. */
    TIM1->BDTR |= TIM_BDTR_MOE;
    TIM1->CR1 |= TIM_CR1_CEN;
    OutputsOff();
}

static const uint8_t high_phase[6] = {0, 0, 1, 1, 2, 2};
static const uint8_t low_phase[6]  = {1, 2, 2, 0, 0, 1};
static void SetSector(uint32_t sector)
{
    OutputsOff();
    /* Break-before-make: at least one full 20 kHz PWM period. */
    HAL_Delay(1U);
    static const uint16_t low_pin[3] = {GPIO_PIN_13, GPIO_PIN_0, GPIO_PIN_1};
    static GPIO_TypeDef *const low_port[3] = {GPIOC, GPIOB, GPIOB};
    HAL_GPIO_WritePin(low_port[low_phase[sector]], low_pin[low_phase[sector]], GPIO_PIN_SET);
    const uint32_t enable[3] = {TIM_CCER_CC1E, TIM_CCER_CC2E, TIM_CCER_CC3E};
    TIM1->CCER |= enable[high_phase[sector]];
    open_loop_diag.sector = sector;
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
    /* Divider is available before the gate driver is enabled. */
    open_loop_diag.adc_vbus = ADC_Read(&hadc2, ADC_CHANNEL_12);
    open_loop_diag.vbus_mv =
        open_loop_diag.adc_vbus * 3300U * 34U / 4095U;
    if (open_loop_diag.vbus_mv < VBUS_MIN_MV || open_loop_diag.vbus_mv > VBUS_MAX_MV)
        Trip(4U);
    HAL_GPIO_WritePin(DRV_EN_PORT, DRV_EN_PIN, GPIO_PIN_SET);
    HAL_Delay(2U);
    uint16_t x=0U, hs=0U, ls=0U, control=0U;
    if (DRV_ReadRegister(0U, &x) != HAL_OK || x != 0U ||
        DRV_ReadRegister(1U, &x) != HAL_OK || x != 0U ||
        DRV_ReadRegister(2U, &control) != HAL_OK || control == 0x7FFU ||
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
    open_loop_diag.ready = 1U;
    OpenLoop_ReadyToRun();
    PWM_InitThree();
    uint32_t next_step = HAL_GetTick(), next_sample = HAL_GetTick();
    uint32_t next_can = HAL_GetTick(), next_fault = HAL_GetTick();
    uint32_t started = HAL_GetTick();
    uint32_t sector = 0U;
    for (;;) {
        uint32_t now = HAL_GetTick();
        if ((int32_t)(now - next_step) >= 0) {
            SetSector(sector);
            open_loop_diag.running = 1U;
            sector = (sector + 1U) % 6U;
            uint32_t elapsed = now - started;
            open_loop_diag.step_ms = elapsed < 1000U ? 30U :
                                     elapsed < 3000U ? 20U : 10U;
            next_step = HAL_GetTick() + open_loop_diag.step_ms;
        }
        if ((int32_t)(now - next_sample) >= 0) {
            SampleAnalog();
            if (open_loop_diag.vbus_mv < VBUS_MIN_MV ||
                open_loop_diag.vbus_mv > VBUS_MAX_MV) Trip(6U);
#if ENABLE_SOFTWARE_CURRENT_TRIP
            if (open_loop_diag.ibat_ma > IBAT_LIMIT_MA ||
                open_loop_diag.ibat_ma < -IBAT_LIMIT_MA ||
                open_loop_diag.iu_ma > PHASE_LIMIT_MA ||
                open_loop_diag.iu_ma < -PHASE_LIMIT_MA ||
                open_loop_diag.iv_ma > PHASE_LIMIT_MA ||
                open_loop_diag.iv_ma < -PHASE_LIMIT_MA ||
                open_loop_diag.iw_ma > PHASE_LIMIT_MA ||
                open_loop_diag.iw_ma < -PHASE_LIMIT_MA) Trip(6U);
#endif
            next_sample = now + SAMPLE_MS;
        }
        if ((int32_t)(now - next_fault) >= 0) {
            open_loop_diag.n_fault_level =
                HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_4) == GPIO_PIN_SET;
            if (DRV_ReadRegister(0U, &x) != HAL_OK) {
                open_loop_diag.fault_detail |= 2U;
                Trip(8U);
            }
            open_loop_diag.drv_fs1 = x;
            if (DRV_ReadRegister(1U, &x) != HAL_OK) {
                open_loop_diag.fault_detail |= 8U;
                Trip(8U);
            }
            open_loop_diag.drv_fs2 = x;
            if (open_loop_diag.n_fault_level == 0U)
                open_loop_diag.fault_detail |= 1U;
            if (open_loop_diag.drv_fs1 != 0U)
                open_loop_diag.fault_detail |= 4U;
            if (open_loop_diag.drv_fs2 != 0U)
                open_loop_diag.fault_detail |= 16U;
            if (open_loop_diag.fault_detail != 0U) Trip(8U);
            next_fault = now + FAULT_CHECK_MS;
        }
        if ((int32_t)(now - next_can) >= 0) {
            SendTelemetry();
            next_can = now + TELEMETRY_MS;
        }
    }
}
