#include "main.h"

#ifndef U_PHASE_TIMER_ONLY
#define U_PHASE_TIMER_ONLY 0
#endif

/* ene1_md U-phase gate-drive scope check.
 * PA8  = INHA = TIM1_CH1  (AF6)
 * PC13 = INLA = TIM1_CH1N (AF4; AF6 selects TIM8_CH4N)
 * DRV8353FS default PWM_MODE is 6x PWM.
 */
#define DRV_NCS_PORT GPIOB
#define DRV_NCS_PIN  GPIO_PIN_4
#define DRV_EN_PORT  GPIOB
#define DRV_EN_PIN   GPIO_PIN_13

#define DRV_REG_FAULT_STATUS_1 0x00U
#define DRV_REG_FAULT_STATUS_2 0x01U
#define DRV_REG_DRIVER_CONTROL 0x02U
#define DRV_REG_GATE_DRIVE_HS   0x03U
#define DRV_REG_GATE_DRIVE_LS   0x04U
#define DRV_GATE_CURRENT_MASK   0x00FFU
#define DRV_UNLOCK             0x0300U
/* DRV8353F IDRIVEP/N codes: 0 = 50/100 mA; 2 = 100/200 mA.
 * Both HS and LS use the same code, on all three phases. */
#ifndef DRV_GATE_DRIVE_CODE
#define DRV_GATE_DRIVE_CODE     0U
#endif
#define DRV_GATE_CURRENT_FIELD ((uint16_t)((DRV_GATE_DRIVE_CODE << 4) | DRV_GATE_DRIVE_CODE))
#define DRV_OTW_REPORT_BIT     (1U << 7)
#define DRV_CLEAR_FAULT_BIT    (1U << 0)

#define PWM_PERIOD_TICKS 800U  /* 16 MHz / 800 = 20 kHz */
#define PWM_PULSE_TICKS  400U  /* 50% nominal duty */
#define PWM_DEADTIME_TICKS 16U /* 1 us at 16 MHz */

typedef struct {
    volatile uint32_t timer_only;
    volatile uint32_t spi_started;
    volatile uint32_t spi_init_ok;
    volatile uint32_t enable_high;
    volatile uint32_t fault_status_1;
    volatile uint32_t fault_status_2;
    volatile uint32_t fault_status_1_after_clear;
    volatile uint32_t fault_status_2_after_clear;
    volatile uint32_t driver_control_before;
    volatile uint32_t driver_control_set;
    volatile uint32_t driver_control_restored;
    volatile uint32_t gate_drive_hs_before;
    volatile uint32_t gate_drive_ls_before;
    volatile uint32_t gate_drive_hs_set;
    volatile uint32_t gate_drive_ls_set;
    volatile uint32_t gate_drive_config_ok;
    volatile uint32_t spi_error_count;
    volatile uint32_t spi_response_invalid;
    volatile uint32_t status_reads_ok;
    volatile uint32_t register_write_readback_ok;
    volatile uint32_t spi_ok;
    volatile uint32_t faults_clear;
    volatile uint32_t pwm_started;
    volatile uint32_t tim1_cr1;
    volatile uint32_t tim1_ccer;
    volatile uint32_t tim1_bdtr;
    volatile uint32_t tim1_psc;
    volatile uint32_t tim1_arr;
    volatile uint32_t tim1_ccr1;
    volatile uint32_t tim1_ccmr1;
    volatile uint32_t tim1_smcr;
    volatile uint32_t gpioa_moder;
    volatile uint32_t gpioa_afrh;
    volatile uint32_t gpioc_moder;
    volatile uint32_t gpioc_afrh;
    volatile uint32_t enable_idr;
} UPhaseDiagnostics;

SPI_HandleTypeDef hspi1;
TIM_HandleTypeDef htim1;
volatile UPhaseDiagnostics u_phase_diag;

static void SystemClock_Config(void);
static void GPIO_SafeInit(void);
static void SPI1_Init(void);
static void TIM1_UPhaseComplementaryPwm_Init(void);
static HAL_StatusTypeDef DRV_Transfer(uint16_t tx, uint16_t *rx);
static HAL_StatusTypeDef DRV_ReadRegister(uint8_t address, uint16_t *value);
static HAL_StatusTypeDef DRV_WriteRegister(uint8_t address, uint16_t value);
static HAL_StatusTypeDef DRV_SetGateCurrent(void);
void UPhasePwm_SpiCheckComplete(void);
void Error_Handler(void);

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    GPIO_SafeInit();
    u_phase_diag.timer_only = U_PHASE_TIMER_ONLY;
    /* MCU-only variant keeps ENABLE Low and does not access the unpowered DRV. */
    if (!U_PHASE_TIMER_ONLY) {
        SPI1_Init();
        u_phase_diag.spi_started = 1U;
        u_phase_diag.spi_init_ok = (HAL_SPI_GetState(&hspi1) == HAL_SPI_STATE_READY);

        /* Wake DRV8353 for SPI, while all six PWM inputs are still held Low. */
        HAL_GPIO_WritePin(DRV_EN_PORT, DRV_EN_PIN, GPIO_PIN_SET);
        u_phase_diag.enable_high = 1U;
        HAL_Delay(2U);

        uint16_t value = 0U;
        const HAL_StatusTypeDef fs1_status =
            DRV_ReadRegister(DRV_REG_FAULT_STATUS_1, &value);
        if (fs1_status == HAL_OK) {
            u_phase_diag.fault_status_1 = value;
        }
        const HAL_StatusTypeDef fs2_status =
            DRV_ReadRegister(DRV_REG_FAULT_STATUS_2, &value);
        if (fs2_status == HAL_OK) {
            u_phase_diag.fault_status_2 = value;
        }
        u_phase_diag.status_reads_ok =
            (fs1_status == HAL_OK) && (fs2_status == HAL_OK);

        uint16_t control = 0U;
        if (DRV_ReadRegister(DRV_REG_DRIVER_CONTROL, &control) == HAL_OK) {
            u_phase_diag.driver_control_before = control;
            /* Never echo an all-ones response into the driver's control register. */
            if (control == 0x07FFU ||
                u_phase_diag.fault_status_1 == 0x07FFU ||
                u_phase_diag.fault_status_2 == 0x07FFU) {
                u_phase_diag.spi_response_invalid = 1U;
                goto spi_check_done;
            }
            if (u_phase_diag.status_reads_ok == 0U) {
                goto spi_check_done;
            }
            /* XOR guarantees a transition even if OTW_REP was already set. */
            const uint16_t test_value = (uint16_t)(control ^ DRV_OTW_REPORT_BIT);
            uint16_t readback = 0U;
            if (DRV_WriteRegister(DRV_REG_DRIVER_CONTROL, test_value) == HAL_OK &&
                DRV_ReadRegister(DRV_REG_DRIVER_CONTROL, &readback) == HAL_OK) {
                u_phase_diag.driver_control_set = readback;
            }
            /* Restore the known original control even when the test mismatched. */
            if (DRV_WriteRegister(DRV_REG_DRIVER_CONTROL, control) == HAL_OK &&
                    DRV_ReadRegister(DRV_REG_DRIVER_CONTROL, &readback) == HAL_OK) {
                    u_phase_diag.driver_control_restored = readback;
                    u_phase_diag.register_write_readback_ok =
                        (u_phase_diag.driver_control_set == test_value) &&
                        (readback == control) &&
                        (u_phase_diag.spi_error_count == 0U);
            }
            if (u_phase_diag.register_write_readback_ok == 0U) {
                goto spi_check_done;
            }

            /* All PWM inputs remain Low until both drive registers verify. */
            if (DRV_SetGateCurrent() != HAL_OK) {
                goto spi_check_done;
            }

            /* Clear latched startup faults before permitting any PWM. */
            const uint16_t clear_command = (uint16_t)(
                (control & (uint16_t)~DRV_CLEAR_FAULT_BIT) | DRV_CLEAR_FAULT_BIT);
            if (DRV_WriteRegister(DRV_REG_DRIVER_CONTROL, clear_command) == HAL_OK) {
                HAL_Delay(1U);
                const HAL_StatusTypeDef clear_fs1_status =
                    DRV_ReadRegister(DRV_REG_FAULT_STATUS_1, &value);
                if (clear_fs1_status == HAL_OK) {
                    u_phase_diag.fault_status_1_after_clear = value;
                }
                const HAL_StatusTypeDef clear_fs2_status =
                    DRV_ReadRegister(DRV_REG_FAULT_STATUS_2, &value);
                if (clear_fs2_status == HAL_OK) {
                    u_phase_diag.fault_status_2_after_clear = value;
                }
                u_phase_diag.faults_clear =
                    (clear_fs1_status == HAL_OK) &&
                    (clear_fs2_status == HAL_OK) &&
                    (u_phase_diag.fault_status_1_after_clear == 0U) &&
                    (u_phase_diag.fault_status_2_after_clear == 0U);
            }
        }

    spi_check_done:
        u_phase_diag.spi_ok =
            (u_phase_diag.spi_init_ok != 0U) &&
            (u_phase_diag.status_reads_ok != 0U) &&
            (u_phase_diag.spi_error_count == 0U) &&
            (u_phase_diag.spi_response_invalid == 0U) &&
            (u_phase_diag.register_write_readback_ok != 0U);

        if ((u_phase_diag.spi_ok == 0U) || (u_phase_diag.faults_clear == 0U) ||
            (u_phase_diag.gate_drive_config_ok == 0U)) {
            HAL_GPIO_WritePin(DRV_EN_PORT, DRV_EN_PIN, GPIO_PIN_RESET);
            u_phase_diag.enable_high = 0U;
        }

        /* GDB breakpoint: inspect u_phase_diag here before PWM can start. */
        UPhasePwm_SpiCheckComplete();

        if ((u_phase_diag.spi_ok == 0U) || (u_phase_diag.faults_clear == 0U) ||
            (u_phase_diag.gate_drive_config_ok == 0U)) {
            HAL_GPIO_WritePin(DRV_EN_PORT, DRV_EN_PIN, GPIO_PIN_RESET);
            for (;;) {
                __NOP();
            }
        }

    }

    TIM1_UPhaseComplementaryPwm_Init();

    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }

    u_phase_diag.tim1_cr1 = TIM1->CR1;
    u_phase_diag.tim1_ccer = TIM1->CCER;
    u_phase_diag.tim1_bdtr = TIM1->BDTR;
    u_phase_diag.tim1_psc = TIM1->PSC;
    u_phase_diag.tim1_arr = TIM1->ARR;
    u_phase_diag.tim1_ccr1 = TIM1->CCR1;
    u_phase_diag.tim1_ccmr1 = TIM1->CCMR1;
    u_phase_diag.tim1_smcr = TIM1->SMCR;
    u_phase_diag.gpioa_moder = GPIOA->MODER;
    u_phase_diag.gpioa_afrh = GPIOA->AFR[1];
    u_phase_diag.gpioc_moder = GPIOC->MODER;
    u_phase_diag.gpioc_afrh = GPIOC->AFR[1];
    u_phase_diag.enable_idr = GPIOB->IDR;
    u_phase_diag.pwm_started = 1U;

    for (;;) {
        __NOP();
    }
}

/* Set a GDB breakpoint here to examine SPI/fault results before PWM starts. */
__attribute__((noinline)) void UPhasePwm_SpiCheckComplete(void)
{
    __asm volatile ("nop");
}

void SysTick_Handler(void)
{
    HAL_IncTick();
}

static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK) {
        Error_Handler();
    }

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSI;
    osc.HSIState = RCC_HSI_ON;
    osc.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    osc.PLL.PLLState = RCC_PLL_OFF;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        Error_Handler();
    }

    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                    RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV1;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_0) != HAL_OK) {
        Error_Handler();
    }
}

static void GPIO_SafeInit(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    HAL_GPIO_WritePin(DRV_NCS_PORT, DRV_NCS_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(DRV_EN_PORT, DRV_EN_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10,
                      GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0 | GPIO_PIN_1, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_PULLDOWN;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Pin = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10;
    HAL_GPIO_Init(GPIOA, &gpio);
    gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1 | DRV_NCS_PIN | DRV_EN_PIN;
    HAL_GPIO_Init(GPIOB, &gpio);
    gpio.Pin = GPIO_PIN_13;
    HAL_GPIO_Init(GPIOC, &gpio);

    /* PA4 is DRV nFAULT. Reset state is analog mode on STM32G4; reading
     * IDR without enabling the digital input returns Low even if R37 pulls
     * the external net High. */
    gpio.Pin = GPIO_PIN_4;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_NOPULL; /* R37 is the external 10 kOhm pull-up. */
    HAL_GPIO_Init(GPIOA, &gpio);
}

static void SPI1_Init(void)
{
    hspi1.Instance = SPI1;
    hspi1.Init.Mode = SPI_MODE_MASTER;
    hspi1.Init.Direction = SPI_DIRECTION_2LINES;
    hspi1.Init.DataSize = SPI_DATASIZE_16BIT;
    hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
    hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
    hspi1.Init.NSS = SPI_NSS_SOFT;
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_128;
    hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi1.Init.CRCPolynomial = 7U;
    hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
    if (HAL_SPI_Init(&hspi1) != HAL_OK) {
        Error_Handler();
    }
}

static void TIM1_UPhaseComplementaryPwm_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    TIM_OC_InitTypeDef channel = {0};
    TIM_BreakDeadTimeConfigTypeDef safety = {0};
    TIM_MasterConfigTypeDef master = {0};

    __HAL_RCC_TIM1_CLK_ENABLE();

    /* Pin-specific AF mapping confirmed against CubeMX and DS12589 table 13. */
    gpio.Pin = GPIO_PIN_8;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLDOWN;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF6_TIM1;
    HAL_GPIO_Init(GPIOA, &gpio);
    gpio.Pin = GPIO_PIN_13;
    gpio.Alternate = GPIO_AF4_TIM1;
    HAL_GPIO_Init(GPIOC, &gpio);

    htim1.Instance = TIM1;
    htim1.Init.Prescaler = 0U;
    htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim1.Init.Period = PWM_PERIOD_TICKS - 1U;
    htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim1.Init.RepetitionCounter = 0U;
    htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_PWM_Init(&htim1) != HAL_OK) {
        Error_Handler();
    }

    channel.OCMode = TIM_OCMODE_PWM1;
    channel.Pulse = PWM_PULSE_TICKS;
    channel.OCPolarity = TIM_OCPOLARITY_HIGH;
    channel.OCNPolarity = TIM_OCNPOLARITY_HIGH;
    channel.OCFastMode = TIM_OCFAST_DISABLE;
    channel.OCIdleState = TIM_OCIDLESTATE_RESET;
    channel.OCNIdleState = TIM_OCNIDLESTATE_RESET;
    if (HAL_TIM_PWM_ConfigChannel(&htim1, &channel, TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }

    safety.OffStateRunMode = TIM_OSSR_DISABLE;
    safety.OffStateIDLEMode = TIM_OSSI_DISABLE;
    safety.LockLevel = TIM_LOCKLEVEL_OFF;
    safety.DeadTime = PWM_DEADTIME_TICKS;
    safety.BreakState = TIM_BREAK_DISABLE;
    safety.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
    safety.BreakFilter = 0U;
    safety.Break2State = TIM_BREAK2_DISABLE;
    safety.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
    safety.Break2Filter = 0U;
    safety.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
    if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &safety) != HAL_OK) {
        Error_Handler();
    }

    master.MasterOutputTrigger = TIM_TRGO_RESET;
    master.MasterOutputTrigger2 = TIM_TRGO2_RESET;
    master.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &master) != HAL_OK) {
        Error_Handler();
    }
}

static HAL_StatusTypeDef DRV_Transfer(uint16_t tx, uint16_t *rx)
{
    uint16_t received = 0U;
    HAL_GPIO_WritePin(DRV_NCS_PORT, DRV_NCS_PIN, GPIO_PIN_RESET);
    const HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(
        &hspi1, (uint8_t *)&tx, (uint8_t *)&received, 1U, 10U);
    HAL_GPIO_WritePin(DRV_NCS_PORT, DRV_NCS_PIN, GPIO_PIN_SET);
    if (status != HAL_OK) {
        u_phase_diag.spi_error_count++;
        return status;
    }
    if (rx != NULL) {
        *rx = (uint16_t)(received & 0x07FFU);
    }
    return HAL_OK;
}

static HAL_StatusTypeDef DRV_ReadRegister(uint8_t address, uint16_t *value)
{
    const uint16_t command =
        (uint16_t)(0x8000U | ((uint16_t)(address & 0x0FU) << 11));
    return DRV_Transfer(command, value);
}

static HAL_StatusTypeDef DRV_WriteRegister(uint8_t address, uint16_t value)
{
    const uint16_t command = (uint16_t)(((uint16_t)(address & 0x0FU) << 11) |
                                        (value & 0x07FFU));
    return DRV_Transfer(command, NULL);
}

static HAL_StatusTypeDef DRV_SetGateCurrent(void)
{
    uint16_t hs = 0U;
    uint16_t ls = 0U;
    uint16_t readback = 0U;
    u_phase_diag.gate_drive_config_ok = 0U;
    if (DRV_ReadRegister(DRV_REG_GATE_DRIVE_HS, &hs) != HAL_OK ||
        DRV_ReadRegister(DRV_REG_GATE_DRIVE_LS, &ls) != HAL_OK) {
        return HAL_ERROR;
    }
    u_phase_diag.gate_drive_hs_before = hs;
    u_phase_diag.gate_drive_ls_before = ls;
    /* 0x7FF is valid for LS at reset, but not an expected HS LOCK state. */
    if (hs == 0x07FFU) {
        u_phase_diag.spi_response_invalid = 1U;
        return HAL_ERROR;
    }

    /* Explicit unlock, then a separate current write, even if already unlocked. */
    if (DRV_WriteRegister(DRV_REG_GATE_DRIVE_HS,
                         (hs & DRV_GATE_CURRENT_MASK) | DRV_UNLOCK) != HAL_OK) {
        return HAL_ERROR;
    }
    const uint16_t hs_target = DRV_UNLOCK | DRV_GATE_CURRENT_FIELD;
    /* Preserve CBC and TDRIVE; default TDRIVE remains 4 us. */
    const uint16_t ls_target =
        (ls & (uint16_t)~DRV_GATE_CURRENT_MASK) | DRV_GATE_CURRENT_FIELD;
    if (DRV_WriteRegister(DRV_REG_GATE_DRIVE_HS, hs_target) != HAL_OK ||
        DRV_WriteRegister(DRV_REG_GATE_DRIVE_LS, ls_target) != HAL_OK ||
        DRV_ReadRegister(DRV_REG_GATE_DRIVE_HS, &readback) != HAL_OK) {
        return HAL_ERROR;
    }
    u_phase_diag.gate_drive_hs_set = readback;
    if (readback != hs_target) {
        return HAL_ERROR;
    }
    if (DRV_ReadRegister(DRV_REG_GATE_DRIVE_LS, &readback) != HAL_OK) {
        return HAL_ERROR;
    }
    u_phase_diag.gate_drive_ls_set = readback;
    if (readback != ls_target) {
        return HAL_ERROR;
    }
    u_phase_diag.gate_drive_config_ok = 1U;
    return HAL_OK;
}

void Error_Handler(void)
{
    HAL_GPIO_WritePin(DRV_EN_PORT, DRV_EN_PIN, GPIO_PIN_RESET);
    __disable_irq();
    for (;;) {
        __NOP();
    }
}
