#include "foc_hw.h"
#include "foc_cal.h"
#include "main.h"

#include <stddef.h>

/* CubeMX owns clock, GPIO and peripheral configuration. This module validates
 * the generated setup, starts acquisition, and controls the power stage. */
#define FOC_ADC_ZERO_SAMPLES 1024U
#define FOC_ADC_TRIGGER_TICKS 3825U
#define FOC_PWM_MIN_TICKS 425U
#define FOC_PWM_MAX_TICKS 3400U
#define FOC_HALL_MIN_EDGE_US 50U
#define FOC_HALL_MAX_PERIOD_US 200000U
#define FOC_CURRENT_TRIP_COUNTS 1490U /* about 30 A: DRV 20 V/V x 2 mOhm */
#define FOC_COMMAND_TIMEOUT_US 2000U
#define FOC_VBUS_MIN_MV 30000U
#define FOC_VBUS_MAX_MV 62000U
#define DRV_REG_FAULT_STATUS_1 0U
#define DRV_REG_FAULT_STATUS_2 1U
#define DRV_REG_DRIVER_CONTROL 2U
#define DRV_REG_GATE_DRIVE_HS 3U
#define DRV_REG_GATE_DRIVE_LS 4U
#define DRV_REG_CSA_CONTROL 6U
#define DRV_CSA_EXPECTED_MASK 0x07f8U
#define DRV_CSA_EXPECTED_BITS 0x0280U /* VREF/2, 20 V/V, shunt mode */
#define DRV_OTW_REPORT_BIT (1U << 7)
#define DRV_CLEAR_FAULT_BIT (1U << 0)
#define DRV_UNLOCK 0x0300U
#define DRV_GATE_CURRENT_MASK 0x00ffU
#define DRV_GATE_CURRENT_FIELD 0x22U /* 100 mA source / 200 mA sink */

extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
extern SPI_HandleTypeDef hspi1;
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;
static volatile FocCurrentSample current;
static volatile FocHallSample hall;
static volatile FocDriverSample driver;
static volatile uint32_t zero_count;
static volatile uint32_t zero_sum_u, zero_sum_v, zero_sum_w;
static volatile bool zero_requested;
static volatile uint32_t missed_adc_pairs;
static volatile bool pwm_command_seen;
static volatile uint32_t last_pwm_command_us;
static volatile uint32_t overcurrent_samples;
volatile uint32_t foc_hw_init_errors;

static const uint8_t hall_next[8] = {0U, 5U, 3U, 1U, 6U, 4U, 2U, 0U};
static const uint8_t hall_sector[8] = {0xffU, 0U, 4U, 5U, 2U, 1U, 3U, 0xffU};

void FocHw_Disarm(void)
{
    if ((RCC->APB2ENR & RCC_APB2ENR_TIM1EN) != 0U)
        TIM1->BDTR &= ~TIM_BDTR_MOE;
    if ((RCC->APB1ENR1 & RCC_APB1ENR1_TIM2EN) != 0U)
        TIM2->DIER &= ~TIM_DIER_CC4IE;
    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIOB->BSRR = (uint32_t)GPIO_PIN_13 << 16U; /* DRV EN low */
    driver.armed = false;
    driver.prepared = false;
    pwm_command_seen = false;
    current.offsets_ready = false;
    zero_requested = false;
}

static void Fault_Trip(uint32_t reason)
{
    FocHw_Disarm();
    driver.trip_reason = reason;
}

static bool Spi_Transfer(uint16_t command, uint16_t *response)
{
    uint16_t received = 0U;
    if (!driver.spi_ready || (GPIOB->ODR & GPIO_PIN_13) == 0U) return false;
    GPIOB->BSRR = (uint32_t)GPIO_PIN_4 << 16U;
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(
        &hspi1, (uint8_t *)&command, (uint8_t *)&received, 1U, 10U);
    GPIOB->BSRR = GPIO_PIN_4;
    if (status != HAL_OK) {
        driver.spi_errors++;
        Fault_Trip(FOC_TRIP_SPI);
        return false;
    }
    if (response != NULL) *response = received & 0x07ffU;
    return true;
}

bool FocHw_DrvReadRegister(uint8_t address, uint16_t *value)
{
    if (address > 7U || value == NULL) return false;
    return Spi_Transfer((uint16_t)(0x8000U | ((uint16_t)address << 11)), value);
}

bool FocHw_DrvWriteRegister(uint8_t address, uint16_t value)
{
    if (address > 7U || value > 0x07ffU || driver.armed) return false;
    return Spi_Transfer((uint16_t)(((uint16_t)address << 11) | value), NULL);
}

bool FocHw_GetDriverStatus(FocDriverSample *out)
{
    if (out == NULL) return false;
    if ((GPIOB->ODR & GPIO_PIN_13) != 0U) {
        uint16_t fs1, fs2, control;
        if (!FocHw_DrvReadRegister(DRV_REG_FAULT_STATUS_1, &fs1) ||
            !FocHw_DrvReadRegister(DRV_REG_FAULT_STATUS_2, &fs2) ||
            !FocHw_DrvReadRegister(DRV_REG_DRIVER_CONTROL, &control)) {
            if (driver.armed) Fault_Trip(FOC_TRIP_SPI);
            return false;
        }
        driver.fault_status_1 = fs1;
        driver.fault_status_2 = fs2;
        driver.driver_control = control;
        if ((fs1 != 0U || fs2 != 0U ||
             (GPIOA->IDR & GPIO_PIN_4) == 0U) && driver.prepared)
            Fault_Trip(FOC_TRIP_DRV_STATUS);
    }
    out->fault_status_1 = driver.fault_status_1;
    out->fault_status_2 = driver.fault_status_2;
    out->driver_control = driver.driver_control;
    out->gate_drive_hs = driver.gate_drive_hs;
    out->gate_drive_ls = driver.gate_drive_ls;
    out->spi_errors = driver.spi_errors;
    out->trip_reason = driver.trip_reason;
    out->spi_ready = driver.spi_ready;
    out->prepared = driver.prepared;
    out->armed = driver.armed;
    out->n_fault_high = (GPIOA->IDR & GPIO_PIN_4) != 0U;
    return true;
}

bool FocHw_PrepareGateDriver(void)
{
    uint16_t fs1, fs2, control, readback, hs, ls, csa;
    FocSlowAdcSample slow;
    if (!driver.spi_ready) return false;
    FocHw_Disarm();
    driver.trip_reason = FOC_TRIP_NONE;
    if (!FocHw_ReadSlowAdc(&slow) ||
        slow.vbus_mv < FOC_VBUS_MIN_MV || slow.vbus_mv > FOC_VBUS_MAX_MV) {
        Fault_Trip(FOC_TRIP_VBUS);
        return false;
    }
    GPIOB->BSRR = GPIO_PIN_13; /* wake the DRV, with TIM1 MOE still clear */
    HAL_Delay(2U);

    if (!FocHw_DrvReadRegister(DRV_REG_FAULT_STATUS_1, &fs1) ||
        !FocHw_DrvReadRegister(DRV_REG_FAULT_STATUS_2, &fs2) ||
        !FocHw_DrvReadRegister(DRV_REG_DRIVER_CONTROL, &control) ||
        fs1 == 0x07ffU || fs2 == 0x07ffU || control == 0x07ffU)
        goto spi_fail;

    /* Verify a reversible control-bit write before configuring gate drive. */
    uint16_t test = control ^ DRV_OTW_REPORT_BIT;
    if (!FocHw_DrvWriteRegister(DRV_REG_DRIVER_CONTROL, test) ||
        !FocHw_DrvReadRegister(DRV_REG_DRIVER_CONTROL, &readback) ||
        readback != test ||
        !FocHw_DrvWriteRegister(DRV_REG_DRIVER_CONTROL, control) ||
        !FocHw_DrvReadRegister(DRV_REG_DRIVER_CONTROL, &readback) ||
        readback != control)
        goto spi_fail;

    if (!FocHw_DrvReadRegister(DRV_REG_GATE_DRIVE_HS, &hs) ||
        !FocHw_DrvReadRegister(DRV_REG_GATE_DRIVE_LS, &ls) || hs == 0x07ffU)
        goto spi_fail;
    /* The phase shunts are 2 mOhm. Reject a different CSA mode or gain,
     * since all ADC current scaling and software trips assume 40 mV/A. */
    if (!FocHw_DrvReadRegister(DRV_REG_CSA_CONTROL, &csa) ||
        (csa & DRV_CSA_EXPECTED_MASK) != DRV_CSA_EXPECTED_BITS)
        goto spi_fail;
    uint16_t hs_target = DRV_UNLOCK | DRV_GATE_CURRENT_FIELD;
    uint16_t ls_target = (ls & (uint16_t)~DRV_GATE_CURRENT_MASK) |
                         DRV_GATE_CURRENT_FIELD;
    if (!FocHw_DrvWriteRegister(DRV_REG_GATE_DRIVE_HS,
                                (hs & DRV_GATE_CURRENT_MASK) | DRV_UNLOCK) ||
        !FocHw_DrvWriteRegister(DRV_REG_GATE_DRIVE_HS, hs_target) ||
        !FocHw_DrvWriteRegister(DRV_REG_GATE_DRIVE_LS, ls_target) ||
        !FocHw_DrvReadRegister(DRV_REG_GATE_DRIVE_HS, &readback) ||
        readback != hs_target ||
        !FocHw_DrvReadRegister(DRV_REG_GATE_DRIVE_LS, &readback) ||
        readback != ls_target)
        goto spi_fail;
    driver.gate_drive_hs = hs_target;
    driver.gate_drive_ls = ls_target;

    if (!FocHw_DrvWriteRegister(DRV_REG_DRIVER_CONTROL,
                                control | DRV_CLEAR_FAULT_BIT)) goto spi_fail;
    HAL_Delay(1U);
    if (!FocHw_DrvReadRegister(DRV_REG_FAULT_STATUS_1, &fs1) ||
        !FocHw_DrvReadRegister(DRV_REG_FAULT_STATUS_2, &fs2)) goto spi_fail;
    driver.fault_status_1 = fs1;
    driver.fault_status_2 = fs2;
    driver.driver_control = control;
    if (fs1 != 0U || fs2 != 0U || (GPIOA->IDR & GPIO_PIN_4) == 0U) {
        Fault_Trip(FOC_TRIP_DRV_STATUS);
        return false;
    }

    if (!FocHw_BeginCurrentOffsetCalibration()) {
        Fault_Trip(FOC_TRIP_CURRENT_OFFSET);
        return false;
    }
    uint32_t start = HAL_GetTick();
    while (!current.offsets_ready && HAL_GetTick() - start < 100U) {
        if ((GPIOA->IDR & GPIO_PIN_4) == 0U) {
            Fault_Trip(FOC_TRIP_NFAULT);
            return false;
        }
    }
    if (!current.offsets_ready) {
        Fault_Trip(FOC_TRIP_CURRENT_OFFSET);
        return false;
    }
    driver.prepared = true;
    return true;

spi_fail:
    Fault_Trip(FOC_TRIP_SPI);
    return false;
}

static uint8_t Hall_ReadPins(void)
{
    uint8_t state = 0U;
    if ((GPIOA->IDR & GPIO_PIN_15) != 0U) state |= 1U;
    if ((GPIOB->IDR & GPIO_PIN_3) != 0U) state |= 2U;
    if ((GPIOB->IDR & GPIO_PIN_10) != 0U) state |= 4U;
    return state;
}

/* Peripheral registers are configured by CubeMX. Only start/stop and runtime
 * compare/interrupt controls belong here. FocHw_Init checks the generated
 * configuration before starting any timer, so a stale .ioc fails closed. */
static bool Pwm_ConfigValid(void)
{
    const uint32_t outputs = TIM_CCER_CC1P | TIM_CCER_CC1NP |
                             TIM_CCER_CC2P | TIM_CCER_CC2NP |
                             TIM_CCER_CC3P | TIM_CCER_CC3NP;
    return htim1.Instance == TIM1 && HAL_RCC_GetPCLK2Freq() == 170000000U &&
           TIM1->PSC == 0U && TIM1->ARR == FOC_PWM_PERIOD_TICKS &&
           TIM1->RCR == 1U && (TIM1->CR1 & TIM_CR1_CMS) == TIM_CR1_CMS_0 &&
           (TIM1->CR1 & TIM_CR1_ARPE) != 0U &&
           (TIM1->CCMR1 & TIM_CCMR1_OC1M) == (6U << TIM_CCMR1_OC1M_Pos) &&
           (TIM1->CCMR1 & TIM_CCMR1_OC2M) == (6U << TIM_CCMR1_OC2M_Pos) &&
           (TIM1->CCMR2 & TIM_CCMR2_OC3M) == (6U << TIM_CCMR2_OC3M_Pos) &&
           (TIM1->CCMR2 & TIM_CCMR2_OC4M) == (7U << TIM_CCMR2_OC4M_Pos) &&
           (TIM1->CCMR1 & (TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE)) ==
               (TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE) &&
           (TIM1->CCMR2 & (TIM_CCMR2_OC3PE | TIM_CCMR2_OC4PE)) ==
               (TIM_CCMR2_OC3PE | TIM_CCMR2_OC4PE) &&
           (TIM1->CR2 & TIM_CR2_MMS2) == TIM_TRGO2_OC4REF &&
           TIM1->CCR4 == FOC_ADC_TRIGGER_TICKS &&
           (TIM1->BDTR & TIM_BDTR_DTG) == 85U &&
           (TIM1->BDTR & TIM_BDTR_AOE) == 0U &&
           (TIM1->CCER & outputs) == 0U;
}

static bool Hall_ConfigValid(void)
{
    const uint32_t both_edges = TIM_CCER_CC1P | TIM_CCER_CC1NP |
                                TIM_CCER_CC2P | TIM_CCER_CC2NP |
                                TIM_CCER_CC3P | TIM_CCER_CC3NP;
    return htim2.Instance == TIM2 && HAL_RCC_GetPCLK1Freq() == 170000000U &&
           TIM2->PSC == 169U && TIM2->ARR == 0xffffffffU &&
           (TIM2->SMCR & TIM_SMCR_SMS) == 0U &&
           (TIM2->CCMR1 & TIM_CCMR1_CC1S) == 1U &&
           (TIM2->CCMR1 & TIM_CCMR1_CC2S) == (1U << TIM_CCMR1_CC2S_Pos) &&
           (TIM2->CCMR2 & TIM_CCMR2_CC3S) == 1U &&
           (TIM2->CCMR1 & TIM_CCMR1_IC1F) == (15U << TIM_CCMR1_IC1F_Pos) &&
           (TIM2->CCMR1 & TIM_CCMR1_IC2F) == (15U << TIM_CCMR1_IC2F_Pos) &&
           (TIM2->CCMR2 & TIM_CCMR2_IC3F) == (15U << TIM_CCMR2_IC3F_Pos) &&
           (TIM2->CCER & both_edges) == both_edges;
}

static bool Injected_ConfigValid(ADC_TypeDef *adc, uint32_t count,
                                 uint32_t rank1, uint32_t rank2)
{
    uint32_t jsqr = adc->JSQR;
    return (jsqr & ADC_JSQR_JL) == count - 1U &&
           (jsqr & ADC_JSQR_JEXTSEL) ==
               (ADC_EXTERNALTRIGINJEC_T1_TRGO2 & ADC_JSQR_JEXTSEL) &&
           (jsqr & ADC_JSQR_JEXTEN) ==
               ADC_EXTERNALTRIGINJECCONV_EDGE_RISING &&
           ((jsqr & ADC_JSQR_JSQ1) >> ADC_JSQR_JSQ1_Pos) == rank1 &&
           (count == 1U ||
            ((jsqr & ADC_JSQR_JSQ2) >> ADC_JSQR_JSQ2_Pos) == rank2);
}

static bool Adc_ConfigValid(void)
{
    return hadc1.Instance == ADC1 && hadc2.Instance == ADC2 &&
           hadc1.Init.ClockPrescaler == ADC_CLOCK_SYNC_PCLK_DIV4 &&
           hadc2.Init.ClockPrescaler == ADC_CLOCK_SYNC_PCLK_DIV4 &&
           hadc1.Init.Resolution == ADC_RESOLUTION_12B &&
           hadc2.Init.Resolution == ADC_RESOLUTION_12B &&
           hadc2.Init.ScanConvMode == ADC_SCAN_ENABLE &&
           hadc1.Init.ContinuousConvMode == DISABLE &&
           hadc2.Init.ContinuousConvMode == DISABLE &&
           (ADC1->SQR1 & ADC_SQR1_SQ1) == (11U << ADC_SQR1_SQ1_Pos) &&
           (ADC2->SQR1 & ADC_SQR1_SQ1) == (12U << ADC_SQR1_SQ1_Pos) &&
           ((ADC1->SMPR2 & ADC_SMPR2_SMP11) >> ADC_SMPR2_SMP11_Pos) == 5U &&
           ((ADC2->SMPR2 & ADC_SMPR2_SMP12) >> ADC_SMPR2_SMP12_Pos) == 5U &&
           ((ADC1->SMPR1 & ADC_SMPR1_SMP1) >> ADC_SMPR1_SMP1_Pos) == 2U &&
           ((ADC2->SMPR1 & ADC_SMPR1_SMP2) >> ADC_SMPR1_SMP2_Pos) == 2U &&
           ((ADC2->SMPR1 & ADC_SMPR1_SMP4) >> ADC_SMPR1_SMP4_Pos) == 2U &&
           Injected_ConfigValid(ADC1, 1U, 1U, 0U) &&
           Injected_ConfigValid(ADC2, 2U, 2U, 4U);
}

static bool Spi_ConfigValid(void)
{
    return hspi1.Instance == SPI1 && hspi1.Init.Mode == SPI_MODE_MASTER &&
           hspi1.Init.Direction == SPI_DIRECTION_2LINES &&
           hspi1.Init.DataSize == SPI_DATASIZE_16BIT &&
           hspi1.Init.CLKPolarity == SPI_POLARITY_LOW &&
           hspi1.Init.CLKPhase == SPI_PHASE_2EDGE &&
           hspi1.Init.NSS == SPI_NSS_SOFT &&
           hspi1.Init.BaudRatePrescaler == SPI_BAUDRATEPRESCALER_256 &&
           hspi1.Init.FirstBit == SPI_FIRSTBIT_MSB &&
           hspi1.Init.NSSPMode == SPI_NSS_PULSE_DISABLE &&
           HAL_SPI_GetState(&hspi1) == HAL_SPI_STATE_READY;
}

static bool Pin_ConfigValid(GPIO_TypeDef *port, uint32_t pin,
                            uint32_t mode, uint32_t alternate)
{
    if (((port->MODER >> (pin * 2U)) & 3U) != mode) return false;
    if (mode == 2U &&
        ((port->AFR[pin / 8U] >> ((pin % 8U) * 4U)) & 15U) != alternate)
        return false;
    return true;
}

static bool Gpio_ConfigValid(void)
{
    return Pin_ConfigValid(GPIOB, 13U, 1U, 0U) && /* DRV EN */
           Pin_ConfigValid(GPIOB, 4U, 1U, 0U) &&  /* DRV nCS */
           Pin_ConfigValid(GPIOA, 4U, 0U, 0U) &&  /* DRV nFAULT */
           (EXTI->IMR1 & EXTI_IMR1_IM4) != 0U &&
           (EXTI->FTSR1 & EXTI_FTSR1_FT4) != 0U &&
           (EXTI->RTSR1 & EXTI_RTSR1_RT4) == 0U &&
           (SYSCFG->EXTICR[1] & SYSCFG_EXTICR2_EXTI4) == 0U &&
           Pin_ConfigValid(GPIOA, 8U, 2U, 6U) &&
           Pin_ConfigValid(GPIOA, 9U, 2U, 6U) &&
           Pin_ConfigValid(GPIOA, 10U, 2U, 6U) &&
           Pin_ConfigValid(GPIOC, 13U, 2U, 4U) &&
           Pin_ConfigValid(GPIOB, 0U, 2U, 6U) &&
           Pin_ConfigValid(GPIOB, 1U, 2U, 6U) &&
           Pin_ConfigValid(GPIOA, 15U, 2U, 1U) &&
           Pin_ConfigValid(GPIOB, 3U, 2U, 1U) &&
           Pin_ConfigValid(GPIOB, 10U, 2U, 1U) &&
           Pin_ConfigValid(GPIOA, 5U, 2U, 5U) &&
           Pin_ConfigValid(GPIOA, 6U, 2U, 5U) &&
           Pin_ConfigValid(GPIOB, 5U, 2U, 5U) &&
           Pin_ConfigValid(GPIOA, 0U, 3U, 0U) &&
           Pin_ConfigValid(GPIOA, 1U, 3U, 0U) &&
           Pin_ConfigValid(GPIOA, 7U, 3U, 0U) &&
           Pin_ConfigValid(GPIOB, 2U, 3U, 0U) &&
           Pin_ConfigValid(GPIOB, 12U, 3U, 0U);
}

bool FocHw_Init(void)
{
    /* MX_GPIO_Init must leave EN low. Raise nCS before DRV communication. */
    FocHw_Disarm();
    GPIOB->BSRR = GPIO_PIN_4;
    foc_hw_init_errors = 0U;
    if (HAL_RCC_GetSysClockFreq() != 170000000U ||
        HAL_RCC_GetHCLKFreq() != 170000000U)
        foc_hw_init_errors |= FOC_HW_INIT_CLOCK;
    if (!Gpio_ConfigValid()) foc_hw_init_errors |= FOC_HW_INIT_GPIO;
    if (!Pwm_ConfigValid()) foc_hw_init_errors |= FOC_HW_INIT_PWM;
    if (!Hall_ConfigValid()) foc_hw_init_errors |= FOC_HW_INIT_HALL;
    if (!Adc_ConfigValid()) foc_hw_init_errors |= FOC_HW_INIT_ADC;
    if (!Spi_ConfigValid()) foc_hw_init_errors |= FOC_HW_INIT_SPI;
    if (foc_hw_init_errors != 0U) return false;

    driver.spi_ready = true;
    /* Calibration and conversion start are runtime actions, not CubeMX
     * channel/trigger configuration. MOSFET output stays disabled. */
    if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK ||
        HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED) != HAL_OK ||
        HAL_ADCEx_InjectedStart(&hadc1) != HAL_OK ||
        HAL_ADCEx_InjectedStart(&hadc2) != HAL_OK) {
        foc_hw_init_errors |= FOC_HW_INIT_ADC_START;
        return false;
    }

    hall.state = Hall_ReadPins();
    hall.sector = hall_sector[hall.state];
    hall.valid = hall.sector != 0xffU;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SR = 0U;
    TIM2->CNT = 0U;
    TIM2->CCER |= TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E;
    TIM2->DIER |= TIM_DIER_CC1IE | TIM_DIER_CC2IE | TIM_DIER_CC3IE;
    HAL_NVIC_SetPriority(TIM2_IRQn, 1U, 0U);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);
    TIM2->CR1 |= TIM_CR1_CEN;

    TIM1->CCR1 = FOC_PWM_PERIOD_TICKS / 2U;
    TIM1->CCR2 = FOC_PWM_PERIOD_TICKS / 2U;
    TIM1->CCR3 = FOC_PWM_PERIOD_TICKS / 2U;
    TIM1->CCER |= TIM_CCER_CC1E | TIM_CCER_CC1NE |
                  TIM_CCER_CC2E | TIM_CCER_CC2NE |
                  TIM_CCER_CC3E | TIM_CCER_CC3NE;
    TIM1->BDTR &= ~TIM_BDTR_MOE;
    TIM1->EGR = TIM_EGR_UG;
    ADC1->ISR = ADC_ISR_JEOC | ADC_ISR_JEOS;
    ADC2->ISR = ADC_ISR_JEOC | ADC_ISR_JEOS;
    ADC2->IER |= ADC_IER_JEOSIE;
    HAL_NVIC_SetPriority(ADC1_2_IRQn, 0U, 0U);
    HAL_NVIC_EnableIRQ(ADC1_2_IRQn);
    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_4);
    HAL_NVIC_SetPriority(EXTI4_IRQn, 0U, 0U);
    HAL_NVIC_EnableIRQ(EXTI4_IRQn);
    TIM1->CR1 |= TIM_CR1_CEN; /* ADC trigger runs; MOSFETs remain off */
    return true;
}

/* Legacy HallCal keeps this handler; the FOC main.c supplies its own strong
 * handler so Hall decoding can live there without starting TIM2 here. */
__attribute__((weak)) void TIM2_IRQHandler(void)
{
    uint32_t flags = TIM2->SR & (TIM_SR_CC1IF | TIM_SR_CC2IF | TIM_SR_CC3IF |
                                  TIM_SR_CC1OF | TIM_SR_CC2OF | TIM_SR_CC3OF |
                                  TIM_SR_CC4IF);
    TIM2->SR = ~flags;
    if ((flags & TIM_SR_CC4IF) != 0U && driver.armed &&
        TIM2->CNT - last_pwm_command_us >= FOC_COMMAND_TIMEOUT_US)
        Fault_Trip(FOC_TRIP_COMMAND_TIMEOUT);
    if ((flags & (TIM_SR_CC1IF | TIM_SR_CC2IF | TIM_SR_CC3IF)) == 0U) return;

    uint32_t now = TIM2->CNT;
    uint8_t state = Hall_ReadPins();
    uint8_t old = hall.state;
    if (state == old) return;
    if (hall.last_edge_us != 0U &&
        now - hall.last_edge_us < FOC_HALL_MIN_EDGE_US) return;

    if (state == 0U || state == 7U ||
        ((old ^ state) & ((old ^ state) - 1U)) != 0U) {
        hall.invalid_edges++;
        hall.valid = false;
        hall.state = state;
        hall.sector = hall_sector[state];
        hall.period_us = 0U;
        hall.last_edge_us = now;
        if (driver.armed) Fault_Trip(FOC_TRIP_HALL);
        return;
    }
    bool forward = old < 1U || old > 6U || hall_next[old] == state;
    if (!forward)
        hall.reverse_edges++;
    uint32_t period = now - hall.last_edge_us;
    hall.period_us = hall.last_edge_us != 0U &&
                     period <= FOC_HALL_MAX_PERIOD_US ? period : 0U;
    hall.last_edge_us = now;
    hall.state = state;
    hall.sector = hall_sector[state];
    hall.edges++;
    hall.valid = forward;
}

/* HallCal uses this register-level ADC path; the CubeMX FOC application
 * handles ADC interrupts through HAL and its injected callback instead. */
void FocHw_ADC1_2_IRQHandler(void)
{
    if ((ADC2->ISR & ADC_ISR_JEOS) == 0U) return;
    bool paired = (ADC1->ISR & ADC_ISR_JEOS) != 0U;
    uint16_t u = (uint16_t)ADC1->JDR1;
    uint16_t v = (uint16_t)ADC2->JDR1;
    uint16_t w = (uint16_t)ADC2->JDR2;
    ADC1->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
    ADC2->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
    if (!paired) {
        missed_adc_pairs++;
        return;
    }

    current.sequence++;
    current.timestamp_us = TIM2->CNT;
    current.raw_u = u;
    current.raw_v = v;
    current.raw_w = w;
    if (driver.armed) {
        int32_t du = (int32_t)u - (int32_t)current.zero_u;
        int32_t dv = (int32_t)v - (int32_t)current.zero_v;
        int32_t dw = (int32_t)w - (int32_t)current.zero_w;
        bool overcurrent = du > (int32_t)FOC_CURRENT_TRIP_COUNTS ||
                           du < -(int32_t)FOC_CURRENT_TRIP_COUNTS ||
                           dv > (int32_t)FOC_CURRENT_TRIP_COUNTS ||
                           dv < -(int32_t)FOC_CURRENT_TRIP_COUNTS ||
                           dw > (int32_t)FOC_CURRENT_TRIP_COUNTS ||
                           dw < -(int32_t)FOC_CURRENT_TRIP_COUNTS;
        overcurrent_samples = overcurrent ? overcurrent_samples + 1U : 0U;
        if (overcurrent_samples >= 2U)
            Fault_Trip(FOC_TRIP_PHASE_CURRENT);
        else if (TIM2->CNT - last_pwm_command_us > FOC_COMMAND_TIMEOUT_US)
            Fault_Trip(FOC_TRIP_COMMAND_TIMEOUT);
        if (driver.armed)
            FocCal_AdcSample(u, v, w, current.zero_u, current.zero_v,
                             current.zero_w);
    }
    if (zero_requested && zero_count < FOC_ADC_ZERO_SAMPLES) {
        zero_sum_u += u;
        zero_sum_v += v;
        zero_sum_w += w;
        zero_count++;
        if (zero_count == FOC_ADC_ZERO_SAMPLES) {
            current.zero_u = (uint16_t)(zero_sum_u / FOC_ADC_ZERO_SAMPLES);
            current.zero_v = (uint16_t)(zero_sum_v / FOC_ADC_ZERO_SAMPLES);
            current.zero_w = (uint16_t)(zero_sum_w / FOC_ADC_ZERO_SAMPLES);
            /* The DRV CSA zero point is nominally VREF/2. A rail-biased
             * result indicates that the amplifier is not ready or wired. */
            current.offsets_ready =
                current.zero_u > 1024U && current.zero_u < 3072U &&
                current.zero_v > 1024U && current.zero_v < 3072U &&
                current.zero_w > 1024U && current.zero_w < 3072U;
            zero_requested = false;
        }
    }
}

__attribute__((weak)) void ADC1_2_IRQHandler(void)
{
    FocHw_ADC1_2_IRQHandler();
}

bool FocHw_BeginCurrentOffsetCalibration(void)
{
    /* The CSA may be asleep while DRV EN is low. Call only after the driver
     * is awake and settled, with TIM1 outputs still disabled. */
    if ((TIM1->BDTR & TIM_BDTR_MOE) != 0U ||
        (GPIOB->ODR & GPIO_PIN_13) == 0U ||
        (GPIOA->IDR & GPIO_PIN_4) == 0U) return false;
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    zero_count = 0U;
    zero_sum_u = zero_sum_v = zero_sum_w = 0U;
    current.offsets_ready = false;
    zero_requested = true;
    __set_PRIMASK(key);
    return true;
}

static int32_t CurrentMilliamp(uint16_t raw, uint16_t zero)
{
    /* 3.3 V ADC reference, DRV CSA 20 V/V x 2 mOhm = 40 mV/A. */
    return (int32_t)(((int64_t)(int32_t)(raw - zero) * 3300000LL) /
                     (4095LL * 40LL));
}

bool FocHw_GetCurrent(FocCurrentSample *out)
{
    if (out == NULL) return false;
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    out->sequence = current.sequence;
    out->timestamp_us = current.timestamp_us;
    out->raw_u = current.raw_u;
    out->raw_v = current.raw_v;
    out->raw_w = current.raw_w;
    out->zero_u = current.zero_u;
    out->zero_v = current.zero_v;
    out->zero_w = current.zero_w;
    out->missed_pairs = missed_adc_pairs;
    out->offsets_ready = current.offsets_ready;
    __set_PRIMASK(key);
    if (out->offsets_ready) {
        out->iu_ma = CurrentMilliamp(out->raw_u, out->zero_u);
        out->iv_ma = CurrentMilliamp(out->raw_v, out->zero_v);
        out->iw_ma = CurrentMilliamp(out->raw_w, out->zero_w);
    } else {
        out->iu_ma = out->iv_ma = out->iw_ma = 0;
    }
    return out->sequence != 0U && out->offsets_ready;
}

bool FocHw_GetHall(FocHallSample *out)
{
    if (out == NULL) return false;
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    out->state = hall.state;
    out->sector = hall.sector;
    out->edges = hall.edges;
    out->reverse_edges = hall.reverse_edges;
    out->invalid_edges = hall.invalid_edges;
    out->last_edge_us = hall.last_edge_us;
    out->period_us = hall.period_us;
    out->valid = hall.valid;
    __set_PRIMASK(key);
    if (out->last_edge_us != 0U &&
        FocHw_Micros() - out->last_edge_us > FOC_HALL_MAX_PERIOD_US) {
        out->period_us = 0U;
    }
    return out->valid;
}

uint32_t FocHw_Micros(void)
{
    return TIM2->CNT;
}

static bool Adc_ReadRegular(ADC_HandleTypeDef *adc, uint16_t *value)
{
    if (HAL_ADC_Start(adc) != HAL_OK) return false;
    if (HAL_ADC_PollForConversion(adc, 2U) != HAL_OK) return false;
    *value = (uint16_t)HAL_ADC_GetValue(adc);
    /* HAL_ADC_Stop also stops the injected group, so leave the ADC enabled.
     * The regular group is one-shot and the next HAL_ADC_Start restarts it. */
    return true;
}

bool FocHw_ReadSlowAdc(FocSlowAdcSample *out)
{
    if (out == NULL) return false;
    if (!Adc_ReadRegular(&hadc2, &out->vbus_raw) ||
        !Adc_ReadRegular(&hadc1, &out->ibat_raw)) return false;
    /* 33:1 divider; verify ADC VREF and resistor tolerance on the board. */
    out->vbus_mv = (uint32_t)out->vbus_raw * 3300U * 34U / 4095U;
    if (driver.armed && (out->vbus_mv < FOC_VBUS_MIN_MV ||
                         out->vbus_mv > FOC_VBUS_MAX_MV))
        Fault_Trip(FOC_TRIP_VBUS);
    return true;
}

bool FocHw_SetPwmTicks(uint16_t u, uint16_t v, uint16_t w)
{
    /* Fixed ADC point at 90% ARR needs an all-low window. For now, restrict
     * each high-side compare to <=80% ARR and reject any invalid command. */
    if (u < FOC_PWM_MIN_TICKS || u > FOC_PWM_MAX_TICKS ||
        v < FOC_PWM_MIN_TICKS || v > FOC_PWM_MAX_TICKS ||
        w < FOC_PWM_MIN_TICKS || w > FOC_PWM_MAX_TICKS) {
        Fault_Trip(FOC_TRIP_INVALID_PWM);
        return false;
    }
    TIM1->CCR1 = u;
    TIM1->CCR2 = v;
    TIM1->CCR3 = w;
    last_pwm_command_us = TIM2->CNT;
    pwm_command_seen = true;
    if (driver.armed) {
        TIM2->CCR4 = last_pwm_command_us + FOC_COMMAND_TIMEOUT_US;
        TIM2->SR = ~TIM_SR_CC4IF;
    }
    return true;
}

bool FocHw_Arm(void)
{
    FocDriverSample status;
    FocSlowAdcSample slow;
    if (!driver.prepared || !driver.spi_ready || !current.offsets_ready ||
        !pwm_command_seen || driver.trip_reason != FOC_TRIP_NONE ||
        (GPIOA->IDR & GPIO_PIN_4) == 0U ||
        hall.state == 0U || hall.state == 7U ||
        TIM2->CNT - last_pwm_command_us > FOC_COMMAND_TIMEOUT_US ||
        TIM2->CNT - current.timestamp_us > 200U)
        return false;
    if ((int32_t)current.raw_u - (int32_t)current.zero_u > 250 ||
        (int32_t)current.raw_u - (int32_t)current.zero_u < -250 ||
        (int32_t)current.raw_v - (int32_t)current.zero_v > 250 ||
        (int32_t)current.raw_v - (int32_t)current.zero_v < -250 ||
        (int32_t)current.raw_w - (int32_t)current.zero_w > 250 ||
        (int32_t)current.raw_w - (int32_t)current.zero_w < -250)
        return false;
    if (!FocHw_GetDriverStatus(&status) ||
        status.fault_status_1 != 0U || status.fault_status_2 != 0U ||
        !FocHw_ReadSlowAdc(&slow) ||
        slow.vbus_mv < FOC_VBUS_MIN_MV || slow.vbus_mv > FOC_VBUS_MAX_MV)
        return false;
    if (!driver.prepared || !current.offsets_ready ||
        TIM2->CNT - last_pwm_command_us > FOC_COMMAND_TIMEOUT_US)
        return false;

    uint32_t key = __get_PRIMASK();
    __disable_irq();
    if (!driver.prepared || !current.offsets_ready ||
        driver.trip_reason != FOC_TRIP_NONE ||
        (GPIOA->IDR & GPIO_PIN_4) == 0U ||
        TIM2->CNT - last_pwm_command_us > FOC_COMMAND_TIMEOUT_US) {
        __set_PRIMASK(key);
        return false;
    }
    overcurrent_samples = 0U;
    last_pwm_command_us = TIM2->CNT;
    TIM2->CCR4 = last_pwm_command_us + FOC_COMMAND_TIMEOUT_US;
    TIM2->SR = ~TIM_SR_CC4IF;
    TIM2->DIER |= TIM_DIER_CC4IE;
    driver.armed = true;
    TIM1->BDTR |= TIM_BDTR_MOE;
    __set_PRIMASK(key);
    return true;
}

void EXTI4_IRQHandler(void)
{
    if (__HAL_GPIO_EXTI_GET_IT(GPIO_PIN_4) != 0U) {
        __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_4);
        if (driver.prepared || driver.armed)
            Fault_Trip(FOC_TRIP_NFAULT);
    }
}
