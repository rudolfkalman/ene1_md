/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* ene1_md U-phase gate-drive scope check.
 * PA8  = INHA = TIM1_CH1  (AF6)
 * PC13 = INLA = TIM1_CH1N (AF4; AF6 selects TIM8_CH4N)
 * DRV8353FS default PWM_MODE is 6x PWM.
 */
#define DRV_NCS_PORT GPIOB
#define DRV_NCS_PIN GPIO_PIN_4
#define DRV_EN_PORT GPIOB
#define DRV_EN_PIN GPIO_PIN_13

#define DRV_REG_FAULT_STATUS_1 0x00U
#define DRV_REG_FAULT_STATUS_2 0x01U
#define DRV_REG_DRIVER_CONTROL 0x02U
#define DRV_REG_GATE_DRIVE_HS 0x03U
#define DRV_REG_GATE_DRIVE_LS 0x04U
#define DRV_GATE_CURRENT_MASK 0x00FFU
#define DRV_UNLOCK 0x0300U
/* DRV8353F: IDRIVEP=0000: 50 mA source; IDRIVEN=0000: 100 mA sink.
 * Minimum programmable drive, for the unloaded ringing comparison.
 * These fields apply to all three phases, separately for HS and LS.
 */
#define DRV_GATE_CURRENT_MIN 0x0000U
#define DRV_OTW_REPORT_BIT (1U << 7)
#define DRV_CLEAR_FAULT_BIT (1U << 0)

#define PWM_PERIOD_TICKS 800U  /* 16 MHz / 800 = 20 kHz */
#define PWM_PULSE_TICKS 400U   /* 50% nominal duty */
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

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
ADC_HandleTypeDef hadc2;

FDCAN_HandleTypeDef hfdcan1;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_FDCAN1_Init(void);
static void MX_ADC1_Init(void);
static void MX_ADC2_Init(void);
static void MX_SPI1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */

volatile UPhaseDiagnostics u_phase_diag;
static void GPIO_SafeInit(void);
static void SPI1_Init(void);
static void TIM1_UPhaseComplementaryPwm_Init(void);
static HAL_StatusTypeDef DRV_Transfer(uint16_t tx, uint16_t *rx);
static HAL_StatusTypeDef DRV_ReadRegister(uint8_t address, uint16_t *value);
static HAL_StatusTypeDef DRV_WriteRegister(uint8_t address, uint16_t value);
static HAL_StatusTypeDef DRV_SetMinimumGateCurrent(void);
void UPhasePwm_SpiCheckComplete(void);
void Error_Handler(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void) {

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick.
   */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_FDCAN1_Init();
  MX_USB_Device_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_SPI1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  HAL_Init();
  SystemClock_Config();
  GPIO_SafeInit();
  u_phase_diag.timer_only = U_PHASE_TIMER_ONLY;
  /* MCU-only variant keeps ENABLE Low and does not access the unpowered DRV. */
  if (!U_PHASE_TIMER_ONLY) {
    SPI1_Init();
    u_phase_diag.spi_started = 1U;
    u_phase_diag.spi_init_ok =
        (HAL_SPI_GetState(&hspi1) == HAL_SPI_STATE_READY);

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
      if (control == 0x07FFU || u_phase_diag.fault_status_1 == 0x07FFU ||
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
            (readback == control) && (u_phase_diag.spi_error_count == 0U);
      }
      if (u_phase_diag.register_write_readback_ok == 0U) {
        goto spi_check_done;
      }

      /* All PWM inputs remain Low until both drive registers verify. */
      if (DRV_SetMinimumGateCurrent() != HAL_OK) {
        goto spi_check_done;
      }

      /* Clear latched startup faults before permitting any PWM. */
      const uint16_t clear_command =
          (uint16_t)((control & (uint16_t)~DRV_CLEAR_FAULT_BIT) |
                     DRV_CLEAR_FAULT_BIT);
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
            (clear_fs1_status == HAL_OK) && (clear_fs2_status == HAL_OK) &&
            (u_phase_diag.fault_status_1_after_clear == 0U) &&
            (u_phase_diag.fault_status_2_after_clear == 0U);
      }
    }

  spi_check_done:
    u_phase_diag.spi_ok = (u_phase_diag.spi_init_ok != 0U) &&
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
/* USER CODE END 2 */

/* Infinite loop */
/* USER CODE BEGIN WHILE */
while (1) {
  /* USER CODE END WHILE */

  /* USER CODE BEGIN 3 */
}
/* USER CODE END 3 */
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void) {
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
   */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
   * in the RCC_OscInitTypeDef structure.
   */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV1;
  RCC_OscInitStruct.PLL.PLLN = 12;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV4;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
   */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK) {
    Error_Handler();
  }
}

/**
 * @brief ADC1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_ADC1_Init(void) {

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
   */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.GainCompensation = 0;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK) {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
   */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK) {
    Error_Handler();
  }

  /** Configure Regular Channel
   */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_2CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK) {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */
}

/**
 * @brief ADC2 Initialization Function
 * @param None
 * @retval None
 */
static void MX_ADC2_Init(void) {

  /* USER CODE BEGIN ADC2_Init 0 */

  /* USER CODE END ADC2_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC2_Init 1 */

  /* USER CODE END ADC2_Init 1 */

  /** Common config
   */
  hadc2.Instance = ADC2;
  hadc2.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc2.Init.Resolution = ADC_RESOLUTION_12B;
  hadc2.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc2.Init.GainCompensation = 0;
  hadc2.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc2.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc2.Init.LowPowerAutoWait = DISABLE;
  hadc2.Init.ContinuousConvMode = DISABLE;
  hadc2.Init.NbrOfConversion = 1;
  hadc2.Init.DiscontinuousConvMode = DISABLE;
  hadc2.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc2.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc2.Init.DMAContinuousRequests = DISABLE;
  hadc2.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc2.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc2) != HAL_OK) {
    Error_Handler();
  }

  /** Configure Regular Channel
   */
  sConfig.Channel = ADC_CHANNEL_2;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_2CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc2, &sConfig) != HAL_OK) {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC2_Init 2 */

  /* USER CODE END ADC2_Init 2 */
}

/**
 * @brief FDCAN1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_FDCAN1_Init(void) {

  /* USER CODE BEGIN FDCAN1_Init 0 */

  /* USER CODE END FDCAN1_Init 0 */

  /* USER CODE BEGIN FDCAN1_Init 1 */

  /* USER CODE END FDCAN1_Init 1 */
  hfdcan1.Instance = FDCAN1;
  hfdcan1.Init.ClockDivider = FDCAN_CLOCK_DIV1;
  hfdcan1.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
  hfdcan1.Init.Mode = FDCAN_MODE_NORMAL;
  hfdcan1.Init.AutoRetransmission = DISABLE;
  hfdcan1.Init.TransmitPause = DISABLE;
  hfdcan1.Init.ProtocolException = DISABLE;
  hfdcan1.Init.NominalPrescaler = 16;
  hfdcan1.Init.NominalSyncJumpWidth = 1;
  hfdcan1.Init.NominalTimeSeg1 = 1;
  hfdcan1.Init.NominalTimeSeg2 = 1;
  hfdcan1.Init.DataPrescaler = 1;
  hfdcan1.Init.DataSyncJumpWidth = 1;
  hfdcan1.Init.DataTimeSeg1 = 1;
  hfdcan1.Init.DataTimeSeg2 = 1;
  hfdcan1.Init.StdFiltersNbr = 0;
  hfdcan1.Init.ExtFiltersNbr = 0;
  hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK) {
    Error_Handler();
  }
  /* USER CODE BEGIN FDCAN1_Init 2 */

  /* USER CODE END FDCAN1_Init 2 */
}

/**
 * @brief SPI1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_SPI1_Init(void) {

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_4BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK) {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */
}

/**
 * @brief TIM1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM1_Init(void) {

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED1;
  htim1.Init.Period = 799;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_OC_Init(&htim1) != HAL_OK) {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK) {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_TIMING;
  sConfigOC.Pulse = 400;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_OC_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) {
    Error_Handler();
  }
  sConfigOC.Pulse = 0;
  if (HAL_TIM_OC_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK) {
    Error_Handler();
  }
  if (HAL_TIM_OC_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK) {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.BreakAFMode = TIM_BREAK_AFMODE_INPUT;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
  sBreakDeadTimeConfig.Break2AFMode = TIM_BREAK_AFMODE_INPUT;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK) {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);
}

/**
 * @brief TIM2 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM2_Init(void) {

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_HallSensor_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.Commutation_Delay = 0;
  if (HAL_TIMEx_HallSensor_Init(&htim2, &sConfig) != HAL_OK) {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_OC2REF;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK) {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
}

/**
 * @brief GPIO Initialization Function
 * @param None
 * @retval None
 */
static void MX_GPIO_Init(void) {
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15 | GPIO_PIN_4,
                    GPIO_PIN_RESET);

  /*Configure GPIO pin : PA4 */
  GPIO_InitStruct.Pin = GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB13 PB14 PB15 PB4 */
  GPIO_InitStruct.Pin = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15 | GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
static void GPIO_SafeInit(void) {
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
}

static void SPI1_Init(void) {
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

static void TIM1_UPhaseComplementaryPwm_Init(void) {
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

static HAL_StatusTypeDef DRV_Transfer(uint16_t tx, uint16_t *rx) {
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

static HAL_StatusTypeDef DRV_ReadRegister(uint8_t address, uint16_t *value) {
  const uint16_t command =
      (uint16_t)(0x8000U | ((uint16_t)(address & 0x0FU) << 11));
  return DRV_Transfer(command, value);
}

static HAL_StatusTypeDef DRV_WriteRegister(uint8_t address, uint16_t value) {
  const uint16_t command =
      (uint16_t)(((uint16_t)(address & 0x0FU) << 11) | (value & 0x07FFU));
  return DRV_Transfer(command, NULL);
}

static HAL_StatusTypeDef DRV_SetMinimumGateCurrent(void) {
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

  /* Explicit unlock, then a separate current write, even if already unlocked.
   */
  if (DRV_WriteRegister(DRV_REG_GATE_DRIVE_HS,
                        (hs & DRV_GATE_CURRENT_MASK) | DRV_UNLOCK) != HAL_OK) {
    return HAL_ERROR;
  }
  const uint16_t hs_target = DRV_UNLOCK | DRV_GATE_CURRENT_MIN;
  /* Preserve CBC and TDRIVE; default TDRIVE remains 4 us. */
  const uint16_t ls_target =
      (ls & (uint16_t)~DRV_GATE_CURRENT_MASK) | DRV_GATE_CURRENT_MIN;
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

void Error_Handler(void) {
  HAL_GPIO_WritePin(DRV_EN_PORT, DRV_EN_PIN, GPIO_PIN_RESET);
  __disable_irq();
  for (;;) {
    __NOP();
  }
}
/* USER CODE END 4 */

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void) {
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1) {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
 * @brief  Reports the name of the source file and the source line number
 *         where the assert_param error has occurred.
 * @param  file: pointer to the source file name
 * @param  line: assert_param error line source number
 * @retval None
 */
void assert_failed(uint8_t *file, uint32_t line) {
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line
     number, ex: printf("Wrong parameters value: file %s on line %d\r\n", file,
     line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
