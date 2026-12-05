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
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <math.h>
#include "foc_fw.h"
#include "pid.h"
#include "usbd_cdc_if.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum {
  DRV_INIT_NOT_RUN = 0,
  DRV_INIT_OK,
  DRV_INIT_SPI_CONFIG,
  DRV_INIT_NO_RESPONSE,
  DRV_INIT_CONTROL_READBACK,
  DRV_INIT_CSA_CONFIG,
  DRV_INIT_GATE_READBACK,
  DRV_INIT_FAULT_STATUS
} DrvInitResult;

typedef struct {
  uint8_t state;
  uint8_t sector; /* Forward order: 1, 5, 4, 6, 2, 3. */
  int8_t direction;
  uint32_t edges;
  uint32_t reverse_edges;
  uint32_t invalid_edges;
  uint32_t last_edge_us;
  uint32_t period_us;
  uint32_t cycle_period_us;
  bool valid;
} HallSample;

typedef enum {
  MOTOR_GATE_WAITING = 0,
  MOTOR_GATE_READY = 1,
  MOTOR_GATE_RUNNING = 2,
  MOTOR_GATE_FAULT = 3
} MotorGateState;

typedef enum {
  MOTOR_FAULT_NONE = 0,
  MOTOR_FAULT_DRV_INIT = 1,
  MOTOR_FAULT_ADC_ZERO = 2,
  MOTOR_FAULT_NFAULT = 3,
  MOTOR_FAULT_DRV_STATUS = 4,
  MOTOR_FAULT_OUTPUT_LOST = 5,
  MOTOR_FAULT_HALL_INVALID = 6,
  MOTOR_FAULT_FOC = 7,
  MOTOR_FAULT_COMMAND_TIMEOUT = 8,
  MOTOR_FAULT_STALL = 9
} MotorFault;

typedef struct {
  uint32_t age_us;
  uint32_t foc_updates;
  uint32_t adc_pairs;
  uint32_t adc1_callbacks;
  uint32_t adc2_callbacks;
  uint32_t pair_misses;
  uint32_t foc_max_us;
  uint32_t tim1_cr1;
  uint32_t tim1_ccmr2;
  uint32_t tim1_sr;
  uint32_t adc1_cr;
  uint32_t adc2_cr;
  uint32_t adc1_isr;
  uint32_t adc2_isr;
  uint32_t adc1_ier;
  uint32_t adc2_ier;
  uint32_t adc1_error;
  uint32_t adc2_error;
} MotorTimeoutDiag;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define DRV_NSCS_GPIO_Port GPIOB
#define DRV_NSCS_Pin GPIO_PIN_4
#define DRV_ENABLE_GPIO_Port GPIOB
#define DRV_ENABLE_Pin GPIO_PIN_13

/* DRV8353 SPI frame: R/W[15], address[14:11], data[10:0]. */
#define DRV_SPI_READ_BIT 0x8000U
#define DRV_SPI_ADDR_SHIFT 11U
#define DRV_SPI_DATA_MASK 0x07FFU
#define DRV_SPI_MAX_REGISTER 7U
#define DRV_SPI_TIMEOUT_MS 10U

#define DRV_REG_FAULT_STATUS_1 0U
#define DRV_REG_FAULT_STATUS_2 1U
#define DRV_REG_DRIVER_CONTROL 2U
#define DRV_REG_GATE_DRIVE_HS 3U
#define DRV_REG_GATE_DRIVE_LS 4U
#define DRV_REG_CSA_CONTROL 6U
#define DRV_GATE_CURRENT_FIELD 0x22U /* 100 mA source, 200 mA sink */
#define DRV_GATE_CURRENT_MASK 0x00FFU
#define DRV_UNLOCK 0x0300U
#define DRV_OTW_REPORT_BIT (1U << 7)
#define DRV_CLEAR_FAULT_BIT (1U << 0)
#define DRV_CSA_EXPECTED_MASK 0x07F8U
#define DRV_CSA_EXPECTED_BITS 0x0280U /* VREF/2, 20 V/V, shunt mode */

#define HALL_MIN_EDGE_US 50U
#define HALL_MAX_PERIOD_US 200000U
#define ADC_ZERO_SAMPLE_COUNT 1024U
#define MOTOR_ARM_WAIT_ZERO (1U << 0)
#define MOTOR_ARM_BAD_ZERO (1U << 1)
#define MOTOR_ARM_DRV (1U << 2)
#define MOTOR_ARM_NFAULT (1U << 3)
#define MOTOR_ARM_HALL (1U << 4)
#define MOTOR_ARM_TIMER (1U << 5)
#define MOTOR_ARM_ADC (1U << 6)
#define MOTOR_ARM_FAULT (1U << 7)
#define MOTOR_ARM_VBUS (1U << 8)
#define MOTOR_ARM_FOC (1U << 9)
#define MOTOR_VBUS_MIN_MV 30000U
#define MOTOR_VBUS_MAX_MV 62000U
#define MOTOR_VBUS_MAX_AGE_MS 50U
#define MOTOR_COMMAND_TIMEOUT_US 200U
#define MOTOR_AUTO_START_DELAY_MS 4000U
#define MOTOR_STARTUP_IQ_MAX_A 15.0f
#define MOTOR_STARTUP_IQ_RAMP_A_PER_S 500.0f
#define MOTOR_NORMAL_IQ_MAX_A 15.0f
#define MOTOR_STALL_TIMEOUT_MS 3000U
#define MOTOR_RECOVERY_IQ_MAX_A 15.0f
#define MOTOR_RECOVERY_IQ_RAMP_A_PER_S 100.0f
#define MOTOR_SPEED_DEFAULT_RPM 800.0f
#define MOTOR_SPEED_RAMP_RPM_PER_S 200.0f
#define MOTOR_SPEED_IQ_RISE_A_PER_S 100.0f
#define MOTOR_SPEED_IQ_FALL_A_PER_S 500.0f
#define MOTOR_SPEED_LOOP_INTERVAL_MS 10U
#define MOTOR_SPEED_HANDOFF_FRACTION 0.75f
#define MOTOR_SPEED_HANDOFF_MIN_RPM 300.0f
#define MOTOR_SPEED_HANDOFF_QUALIFY_MS 200U
#define MOTOR_SPEED_FAST_HANDOFF_QUALIFY_MS 20U
#define MOTOR_SPEED_RECOVERY_ENTER_RPM 200.0f
#define MOTOR_SPEED_RECOVERY_QUALIFY_MS 30U
#define MOTOR_SPEED_INVALID_HOLD_MS 100U
#define MOTOR_SPEED_STALE_MIN_US 30000U
#define MOTOR_OUTPUT_CHANNELS (TIM_CCER_CC1E | TIM_CCER_CC1NE | \
                               TIM_CCER_CC2E | TIM_CCER_CC2NE | \
                               TIM_CCER_CC3E | TIM_CCER_CC3NE)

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
extern USBD_HandleTypeDef hUsbDeviceFS;
volatile uint32_t drv_spi_errors;
volatile uint16_t drv_spi_last_tx;
volatile uint16_t drv_spi_last_rx;
volatile DrvInitResult drv_init_result;
volatile uint16_t drv_fault_status_1;
volatile uint16_t drv_fault_status_2;
volatile uint16_t drv_driver_control;
volatile uint16_t drv_gate_drive_hs;
volatile uint16_t drv_gate_drive_ls;
volatile uint16_t drv_gate_drive_hs_before;
volatile uint16_t drv_gate_drive_ls_before;
volatile uint16_t drv_gate_drive_hs_readback;
volatile uint16_t drv_gate_drive_ls_readback;
volatile uint32_t drv_gate_stage;
volatile uint16_t drv_csa_control;
volatile HallSample hall_diag;
static uint8_t hall_usb_tx[320];
static uint32_t hall_usb_last_ms;
extern volatile float foc_id_a;
extern volatile float foc_iq_a;
extern volatile float foc_id_ref_a;
extern volatile float foc_iq_ref_a;
extern volatile float foc_vd_v;
extern volatile float foc_vq_v;
extern volatile float foc_phase_peak_a;
extern volatile float foc_phase_peak_max_a;
extern volatile uint32_t foc_voltage_limit_hits;
extern volatile uint32_t foc_control_max_us;
extern volatile uint32_t foc_control_overruns;

static const uint8_t hall_next[8] = {0U, 5U, 3U, 1U, 6U, 4U, 2U, 0U};
static const uint8_t hall_prev[8] = {0U, 3U, 6U, 2U, 5U, 1U, 4U, 0U};
static const uint8_t hall_sector[8] = {0xffU, 0U, 4U, 5U,
                                       2U, 1U, 3U, 0xffU};
/* Calibrated electrical angle at the boundary entering each Hall state. */
static const float hall_edge_deg[8] = {
    -1.0f, 212.290f, 84.409f, 148.284f,
    333.201f, 270.174f, 38.953f, -1.0f
};

PI_t motor_speed_pi = {.kp = 0.02f, .ki = 0.01f,
                       .kaw = 0.0f, .integral = 0.0f};
volatile float motor_speed_target_rpm = MOTOR_SPEED_DEFAULT_RPM;
volatile float motor_speed_ref_rpm;
volatile float motor_speed_measured_rpm;
volatile float motor_speed_raw_rpm;

FOC_PI_t foc_pi = {.d = {.kp = MOTOR_LD * CURRENT_WC,
                         .ki = MOTOR_R * CURRENT_WC,
                         .kaw = MOTOR_R / MOTOR_LD,
                         .integral = 0.0f},
                   .q = {.kp = MOTOR_LQ * CURRENT_WC,
                         .ki = MOTOR_R * CURRENT_WC,
                         .kaw = MOTOR_R / MOTOR_LQ,
                         .integral = 0.0f}};

volatile uint16_t adc_zero_u;
volatile uint16_t adc_zero_v;
volatile uint16_t adc_zero_samples;
volatile bool adc_zero_ready;
volatile bool adc_zero_fault;
volatile uint32_t adc_zero_pair_misses;
volatile uint32_t adc1_injected_callbacks;
volatile uint32_t adc2_injected_callbacks;
static uint32_t adc_zero_sum_u;
static uint32_t adc_zero_sum_v;
static uint16_t adc_pair_u;
static uint16_t adc_pair_v;
static uint8_t adc_pair_mask;
volatile uint16_t foc_adc_raw_u;
volatile uint16_t foc_adc_raw_v;
volatile uint32_t foc_adc_pair_sequence;
volatile uint32_t foc_vbus_mv;
volatile uint32_t foc_vbus_last_ms;
volatile uint32_t foc_vbus_errors;
volatile uint8_t foc_command_ready;
volatile uint32_t foc_command_time_us;
volatile uint32_t foc_control_updates;
volatile uint32_t foc_fault_code;
static uint32_t foc_vbus_poll_ms;
static volatile int8_t hall_direction;
static uint32_t hall_cycle_last_state_us[8];
static bool hall_angle_previous_valid;
static uint32_t hall_angle_previous_us;
static uint32_t hall_angle_previous_edges;
static float hall_angle_previous_deg;
static float hall_angle_previous_rate_deg_per_us;
/* Hall-locked phase estimate used by FOC; boundary corrections are bounded. */
static bool hall_control_valid;
static uint32_t hall_control_last_us;
static uint32_t hall_control_edges;
static int8_t hall_control_direction;
static float hall_control_angle_deg;
static float hall_control_rate_deg_per_us;
volatile int32_t hall_control_error_mdeg;
volatile int32_t hall_angle_jump_last_mdeg;
volatile uint32_t hall_angle_jump_max_mdeg;
volatile uint32_t hall_angle_jump_over_10deg;

/* Start with gate outputs disabled. Main requests one automatic start after
 * calibration and the first valid FOC command. A fault cannot rearm. */
volatile uint8_t motor_start_request = 0U;
volatile uint8_t motor_stop_request;
volatile MotorGateState motor_gate_state = MOTOR_GATE_WAITING;
volatile MotorFault motor_fault_reason;
volatile uint32_t motor_arm_blocked;
volatile uint16_t motor_arm_fs1;
volatile uint16_t motor_arm_fs2;
volatile uint32_t motor_arm_after_update;
volatile MotorTimeoutDiag motor_timeout_diag;
static bool motor_arm_request_seen;
static bool motor_auto_start_issued;
static bool motor_speed_active;
static bool motor_speed_feedback_valid;
static bool motor_speed_recovery;
static float motor_startup_iq_a;
static uint32_t motor_speed_torque_started_ms;
static uint32_t motor_speed_last_ms;
static uint32_t motor_speed_good_ms;
static uint32_t motor_speed_bad_ms;
static uint32_t motor_speed_last_reverse_edges;
static uint32_t motor_speed_last_valid_ms;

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
static void Drv_StartupPins(void);
static bool Drv_Init(void);
static uint8_t Hall_ReadPins(void);
void Hall_Reset(void);
static void Hall_Start(void);
bool Hall_Get(HallSample *out);
float Hall_EdgeDeg(uint8_t state);
bool Hall_EstimateAngleRad(float *angle);
static void Hall_UsbLogPoll(void);
static void Motor_ReadVbus(void);
static uint32_t Motor_ArmBlockers(void);
static void Motor_FaultLatch(MotorFault reason);
static bool Motor_Arm(void);
static void Motor_Poll(void);
static void Motor_SpeedPoll(void);
void Drv_SetEnable(bool enable);
bool Drv_ReadRegister(uint8_t address, uint16_t *value);
bool Drv_WriteRegister(uint8_t address, uint16_t value);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void Drv_StartupPins(void) {
  __HAL_RCC_GPIOB_CLK_ENABLE();
  /* Set output levels before switching the pins from input to output. */
  GPIOB->BSRR = ((uint32_t)DRV_ENABLE_Pin << 16U) | DRV_NSCS_Pin;
  GPIO_InitTypeDef gpio = {0};
  gpio.Pin = DRV_ENABLE_Pin | DRV_NSCS_Pin;
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &gpio);
}

void Drv_SetEnable(bool enable) {
  __HAL_RCC_GPIOB_CLK_ENABLE();
  if (!enable && (RCC->APB2ENR & RCC_APB2ENR_TIM1EN) != 0U) {
    TIM1->BDTR &= ~TIM_BDTR_MOE;
  }
  HAL_GPIO_WritePin(DRV_ENABLE_GPIO_Port, DRV_ENABLE_Pin,
                    enable ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static bool Drv_Transfer(uint16_t command, uint16_t *response) {
  uint16_t received = 0U;
  if (hspi1.Instance != SPI1 || hspi1.Init.DataSize != SPI_DATASIZE_16BIT ||
      HAL_GPIO_ReadPin(DRV_ENABLE_GPIO_Port, DRV_ENABLE_Pin) != GPIO_PIN_SET) {
    return false;
  }

  drv_spi_last_tx = command;
  HAL_GPIO_WritePin(DRV_NSCS_GPIO_Port, DRV_NSCS_Pin, GPIO_PIN_RESET);
  HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(
      &hspi1, (uint8_t *)&command, (uint8_t *)&received, 1U,
      DRV_SPI_TIMEOUT_MS);
  HAL_GPIO_WritePin(DRV_NSCS_GPIO_Port, DRV_NSCS_Pin, GPIO_PIN_SET);

  if (status != HAL_OK) {
    drv_spi_errors++;
    Drv_SetEnable(false);
    return false;
  }
  drv_spi_last_rx = received;
  if (response != NULL) {
    *response = received & DRV_SPI_DATA_MASK;
  }
  return true;
}

bool Drv_ReadRegister(uint8_t address, uint16_t *value) {
  if (address > DRV_SPI_MAX_REGISTER || value == NULL) {
    return false;
  }
  uint16_t command = DRV_SPI_READ_BIT |
                     ((uint16_t)address << DRV_SPI_ADDR_SHIFT);
  return Drv_Transfer(command, value);
}

bool Drv_WriteRegister(uint8_t address, uint16_t value) {
  if (address > DRV_SPI_MAX_REGISTER || value > DRV_SPI_DATA_MASK ||
      (TIM1->BDTR & TIM_BDTR_MOE) != 0U) {
    return false;
  }
  uint16_t command = ((uint16_t)address << DRV_SPI_ADDR_SHIFT) | value;
  return Drv_Transfer(command, NULL);
}

static bool Drv_Init(void) {
  uint16_t fs1 = 0U, fs2 = 0U, control = 0U;
  uint16_t hs = 0U, ls = 0U, csa = 0U, readback = 0U;
  DrvInitResult error = DRV_INIT_SPI_CONFIG;

  drv_init_result = DRV_INIT_NOT_RUN;
  Drv_SetEnable(false);
  HAL_GPIO_WritePin(DRV_NSCS_GPIO_Port, DRV_NSCS_Pin, GPIO_PIN_SET);
  if (hspi1.Instance != SPI1 || hspi1.Init.Mode != SPI_MODE_MASTER ||
      hspi1.Init.Direction != SPI_DIRECTION_2LINES ||
      hspi1.Init.DataSize != SPI_DATASIZE_16BIT ||
      hspi1.Init.CLKPolarity != SPI_POLARITY_LOW ||
      hspi1.Init.CLKPhase != SPI_PHASE_2EDGE ||
      hspi1.Init.NSS != SPI_NSS_SOFT ||
      hspi1.Init.BaudRatePrescaler != SPI_BAUDRATEPRESCALER_256 ||
      hspi1.Init.FirstBit != SPI_FIRSTBIT_MSB ||
      hspi1.Init.NSSPMode != SPI_NSS_PULSE_DISABLE ||
      HAL_SPI_GetState(&hspi1) != HAL_SPI_STATE_READY) {
    goto failed;
  }

  /* ENABLE wakes the DRV; TIM1 MOE stays Low throughout configuration. */
  Drv_SetEnable(true);
  HAL_Delay(2U);
  error = DRV_INIT_NO_RESPONSE;
  if (!Drv_ReadRegister(DRV_REG_FAULT_STATUS_1, &fs1) ||
      !Drv_ReadRegister(DRV_REG_FAULT_STATUS_2, &fs2) ||
      !Drv_ReadRegister(DRV_REG_DRIVER_CONTROL, &control) ||
      fs1 == DRV_SPI_DATA_MASK || fs2 == DRV_SPI_DATA_MASK ||
      control == DRV_SPI_DATA_MASK) {
    goto failed;
  }
  drv_fault_status_1 = fs1;
  drv_fault_status_2 = fs2;
  drv_driver_control = control;

  /* Check that SPI writes reach the DRV, then restore the original value. */
  error = DRV_INIT_CONTROL_READBACK;
  uint16_t test = control ^ DRV_OTW_REPORT_BIT;
  if (!Drv_WriteRegister(DRV_REG_DRIVER_CONTROL, test) ||
      !Drv_ReadRegister(DRV_REG_DRIVER_CONTROL, &readback) ||
      readback != test) {
    (void)Drv_WriteRegister(DRV_REG_DRIVER_CONTROL, control);
    goto failed;
  }
  if (!Drv_WriteRegister(DRV_REG_DRIVER_CONTROL, control) ||
      !Drv_ReadRegister(DRV_REG_DRIVER_CONTROL, &readback) ||
      readback != control) {
    goto failed;
  }

  error = DRV_INIT_GATE_READBACK;
  drv_gate_stage = 1U;
  if (!Drv_ReadRegister(DRV_REG_GATE_DRIVE_HS, &hs) ||
      !Drv_ReadRegister(DRV_REG_GATE_DRIVE_LS, &ls) ||
      hs == DRV_SPI_DATA_MASK) {
    goto failed;
  }
  /* LS = 0x7FF is the valid reset value; only HS = 0x7FF is invalid. */
  drv_gate_drive_hs_before = hs;
  drv_gate_drive_ls_before = ls;

  error = DRV_INIT_CSA_CONFIG;
  if (!Drv_ReadRegister(DRV_REG_CSA_CONTROL, &csa) ||
      (csa & DRV_CSA_EXPECTED_MASK) != DRV_CSA_EXPECTED_BITS) {
    goto failed;
  }
  drv_csa_control = csa;

  error = DRV_INIT_GATE_READBACK;
  uint16_t hs_target = DRV_UNLOCK | DRV_GATE_CURRENT_FIELD;
  uint16_t ls_target = (ls & (uint16_t)~DRV_GATE_CURRENT_MASK) |
                       DRV_GATE_CURRENT_FIELD;
  drv_gate_stage = 2U;
  if (!Drv_WriteRegister(DRV_REG_GATE_DRIVE_HS,
                         (hs & DRV_GATE_CURRENT_MASK) | DRV_UNLOCK)) {
    goto failed;
  }
  drv_gate_stage = 3U;
  if (!Drv_WriteRegister(DRV_REG_GATE_DRIVE_HS, hs_target)) goto failed;
  drv_gate_stage = 4U;
  if (!Drv_WriteRegister(DRV_REG_GATE_DRIVE_LS, ls_target)) goto failed;
  drv_gate_stage = 5U;
  if (!Drv_ReadRegister(DRV_REG_GATE_DRIVE_HS, &readback)) goto failed;
  drv_gate_drive_hs_readback = readback;
  if (readback != hs_target) goto failed;
  drv_gate_stage = 6U;
  if (!Drv_ReadRegister(DRV_REG_GATE_DRIVE_LS, &readback)) goto failed;
  drv_gate_drive_ls_readback = readback;
  if (readback != ls_target) goto failed;
  drv_gate_stage = 7U;
  drv_gate_drive_hs = hs_target;
  drv_gate_drive_ls = ls_target;

  error = DRV_INIT_FAULT_STATUS;
  if (!Drv_WriteRegister(DRV_REG_DRIVER_CONTROL,
                         control | DRV_CLEAR_FAULT_BIT)) {
    goto failed;
  }
  HAL_Delay(1U);
  if (!Drv_ReadRegister(DRV_REG_FAULT_STATUS_1, &fs1) ||
      !Drv_ReadRegister(DRV_REG_FAULT_STATUS_2, &fs2)) {
    goto failed;
  }
  drv_fault_status_1 = fs1;
  drv_fault_status_2 = fs2;
  if (fs1 != 0U || fs2 != 0U ||
      HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_4) != GPIO_PIN_SET) {
    goto failed;
  }

  drv_init_result = DRV_INIT_OK;
  return true;

failed:
  drv_init_result = error;
  Drv_SetEnable(false);
  return false;
}

static uint8_t Hall_ReadPins(void) {
  uint8_t state = 0U;
  /* Bit 0 = HU, bit 1 = HW, bit 2 = HV (board wiring). */
  if ((GPIOA->IDR & GPIO_PIN_15) != 0U) state |= 1U;
  if ((GPIOB->IDR & GPIO_PIN_3) != 0U) state |= 2U;
  if ((GPIOB->IDR & GPIO_PIN_10) != 0U) state |= 4U;
  return state;
}

void Hall_Reset(void) {
  uint32_t key = __get_PRIMASK();
  __disable_irq();
  hall_diag.state = Hall_ReadPins();
  hall_diag.sector = hall_sector[hall_diag.state];
  hall_diag.edges = 0U;
  hall_diag.reverse_edges = 0U;
  hall_diag.invalid_edges = 0U;
  hall_diag.last_edge_us = 0U;
  hall_diag.period_us = 0U;
  hall_diag.cycle_period_us = 0U;
  for (uint8_t i = 0U; i < 8U; ++i) hall_cycle_last_state_us[i] = 0U;
  hall_diag.valid = hall_diag.sector != 0xffU;
  hall_direction = 0;
  hall_angle_previous_valid = false;
  hall_control_valid = false;
  hall_control_error_mdeg = 0;
  hall_angle_jump_last_mdeg = 0;
  hall_angle_jump_max_mdeg = 0U;
  hall_angle_jump_over_10deg = 0U;
  __set_PRIMASK(key);
}

static void Hall_Start(void) {
  /* MX_TIM2_Init configured a 1 MHz free-running timer and both-edge
   * input capture on CH1/2/3. Start those captures and their IRQ here. */
  TIM2->EGR = TIM_EGR_UG;
  TIM2->SR = 0U;
  TIM2->CNT = 0U;
  TIM2->CCER |= TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E;
  TIM2->DIER |= TIM_DIER_CC1IE | TIM_DIER_CC2IE | TIM_DIER_CC3IE;
  HAL_NVIC_SetPriority(TIM2_IRQn, 1U, 0U);
  HAL_NVIC_ClearPendingIRQ(TIM2_IRQn);
  HAL_NVIC_EnableIRQ(TIM2_IRQn);
  TIM2->CR1 |= TIM_CR1_CEN;
}

void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc) {
  if (hadc->Instance == ADC1) {
    adc1_injected_callbacks++;
    if ((adc_pair_mask & 1U) != 0U) {
      adc_pair_mask = 0U;
      adc_zero_pair_misses++;
    }
    adc_pair_u = (uint16_t)ADC1->JDR1;
    adc_pair_mask |= 1U;
  } else if (hadc->Instance == ADC2) {
    adc2_injected_callbacks++;
    if ((adc_pair_mask & 2U) != 0U) {
      adc_pair_mask = 0U;
      adc_zero_pair_misses++;
    }
    adc_pair_v = (uint16_t)ADC2->JDR1;
    adc_pair_mask |= 2U;
  } else {
    return;
  }
  if (adc_pair_mask != 3U) return;
  adc_pair_mask = 0U;

  if (!adc_zero_ready) {
    /* Zero current: CSA awake, bridge disabled. Keep U/V in ADC counts. */
    if (adc_zero_fault) return;
    if (drv_init_result != DRV_INIT_OK ||
        (GPIOB->ODR & DRV_ENABLE_Pin) == 0U ||
        (TIM1->BDTR & TIM_BDTR_MOE) != 0U) return;
    adc_zero_sum_u += adc_pair_u;
    adc_zero_sum_v += adc_pair_v;
    if (++adc_zero_samples == ADC_ZERO_SAMPLE_COUNT) {
      adc_zero_u = (uint16_t)(adc_zero_sum_u / ADC_ZERO_SAMPLE_COUNT);
      adc_zero_v = (uint16_t)(adc_zero_sum_v / ADC_ZERO_SAMPLE_COUNT);
      adc_zero_fault = adc_zero_u <= 1024U || adc_zero_u >= 3072U ||
                       adc_zero_v <= 1024U || adc_zero_v >= 3072U;
      adc_zero_ready = !adc_zero_fault;
    }
    return;
  }

  /* Publish only complete U/V pairs. The IRQ calls the FOC step once after
   * both HAL ADC handlers have run. */
  foc_adc_raw_u = adc_pair_u;
  foc_adc_raw_v = adc_pair_v;
  foc_adc_pair_sequence++;
}

bool Hall_Get(HallSample *out) {
  if (out == NULL) return false;
  uint32_t key = __get_PRIMASK();
  __disable_irq();
  out->state = hall_diag.state;
  out->sector = hall_diag.sector;
  out->direction = hall_direction;
  out->edges = hall_diag.edges;
  out->reverse_edges = hall_diag.reverse_edges;
  out->invalid_edges = hall_diag.invalid_edges;
  out->last_edge_us = hall_diag.last_edge_us;
  out->period_us = hall_diag.period_us;
  out->cycle_period_us = hall_diag.cycle_period_us;
  out->valid = hall_diag.valid;
  __set_PRIMASK(key);
  if (out->last_edge_us != 0U &&
      TIM2->CNT - out->last_edge_us > HALL_MAX_PERIOD_US) {
    out->period_us = 0U;
    out->cycle_period_us = 0U;
  }
  return out->valid;
}

float Hall_EdgeDeg(uint8_t state) {
  return state < 8U ? hall_edge_deg[state] : -1.0f;
}

static float Hall_ContinuousAngleDeg(const HallSample *sample, uint32_t now_us,
                                     float raw_deg, float boundary_deg,
                                     float span_deg, float measured_rate,
                                     int8_t direction) {
  if (sample->period_us == 0U || direction == 0) {
    hall_control_valid = false;
    hall_control_error_mdeg = 0;
    return raw_deg;
  }

  uint32_t edge_age = now_us - sample->last_edge_us;
  uint32_t bounded_age = edge_age < sample->period_us ?
                         edge_age : sample->period_us;
  float edge_angle = boundary_deg + (direction > 0 ? 0.0f : span_deg);
  float measured_angle = edge_angle + measured_rate * (float)bounded_age;
  if (!hall_control_valid || hall_control_direction != direction ||
      now_us - hall_control_last_us > HALL_MAX_PERIOD_US) {
    hall_control_error_mdeg = 0;
    hall_control_angle_deg = measured_angle;
    hall_control_rate_deg_per_us = measured_rate;
    hall_control_valid = true;
  } else {
    hall_control_angle_deg += hall_control_rate_deg_per_us *
                              (float)(now_us - hall_control_last_us);
    if (sample->edges != hall_control_edges) {
      float error = measured_angle - hall_control_angle_deg;
      if (error > 180.0f) error -= 360.0f;
      if (error < -180.0f) error += 360.0f;
      hall_control_error_mdeg = (int32_t)(error * 1000.0f);
      float correction = 0.25f * error;
      if (correction > 3.0f) correction = 3.0f;
      if (correction < -3.0f) correction = -3.0f;
      hall_control_angle_deg += correction;
      float rate_error = error;
      if (rate_error > 30.0f) rate_error = 30.0f;
      if (rate_error < -30.0f) rate_error = -30.0f;
      float desired_rate = measured_rate +
                           0.20f * rate_error / (float)sample->period_us;
      hall_control_rate_deg_per_us = 0.75f * hall_control_rate_deg_per_us +
                                     0.25f * desired_rate;
    }
    /* Do not extrapolate indefinitely after a sudden slowdown. */
    if (edge_age > sample->period_us + sample->period_us / 2U)
      hall_control_rate_deg_per_us = 0.0f;
  }
  hall_control_last_us = now_us;
  hall_control_edges = sample->edges;
  hall_control_direction = direction;
  while (hall_control_angle_deg >= 360.0f) hall_control_angle_deg -= 360.0f;
  while (hall_control_angle_deg < 0.0f) hall_control_angle_deg += 360.0f;
  return hall_control_angle_deg;
}

bool Hall_EstimateAngleRad(float *angle) {
  if (angle == NULL) return false;
  HallSample sample;
  if (!Hall_Get(&sample)) return false;
  float boundary = Hall_EdgeDeg(sample.state);
  float next_boundary = Hall_EdgeDeg(hall_next[sample.state]);
  if (boundary < 0.0f || next_boundary < 0.0f) return false;
  float span = next_boundary - boundary;
  if (span <= 0.0f) span += 360.0f;

  /* Use the measured width of each Hall sector. The reverse entering edge
   * is the next forward boundary; this remains continuous at transitions. */
  float degrees = boundary + 0.5f * span;
  float rate_deg_per_us = 0.0f;
  float measured_rate_deg_per_us = 0.0f;
  uint32_t now_us = TIM2->CNT;
  int8_t direction = hall_direction;
  if (sample.period_us != 0U && direction != 0) {
    uint32_t elapsed = now_us - sample.last_edge_us;
    uint8_t previous = direction > 0 ? hall_prev[sample.state]
                                     : hall_next[sample.state];
    float previous_span = Hall_EdgeDeg(hall_next[previous]) -
                          Hall_EdgeDeg(previous);
    if (previous_span <= 0.0f) previous_span += 360.0f;
    rate_deg_per_us = (direction > 0 ? 1.0f : -1.0f) *
                      previous_span / (float)sample.period_us;
    measured_rate_deg_per_us = rate_deg_per_us;
    float progress = previous_span * (float)elapsed /
                     (float)sample.period_us;
    if (progress >= span) {
      progress = span;
      rate_deg_per_us = 0.0f;
    }
    degrees = boundary + (direction > 0 ? progress : span - progress);
  }
  if (degrees >= 360.0f) degrees -= 360.0f;
  /* Observe the step caused by a Hall edge; do not alter the FOC angle. */
  if (hall_angle_previous_valid &&
      sample.edges != hall_angle_previous_edges &&
      sample.edges > 6U && motor_gate_state == MOTOR_GATE_RUNNING) {
    float predicted = hall_angle_previous_deg +
        hall_angle_previous_rate_deg_per_us *
        (float)(now_us - hall_angle_previous_us);
    float jump = degrees - predicted;
    if (jump > 180.0f) jump -= 360.0f;
    if (jump < -180.0f) jump += 360.0f;
    hall_angle_jump_last_mdeg = (int32_t)(jump * 1000.0f);
    uint32_t magnitude = (uint32_t)((jump < 0.0f ? -jump : jump) * 1000.0f);
    if (magnitude > hall_angle_jump_max_mdeg)
      hall_angle_jump_max_mdeg = magnitude;
    if (magnitude > 10000U) hall_angle_jump_over_10deg++;
  }
  hall_angle_previous_us = now_us;
  hall_angle_previous_edges = sample.edges;
  hall_angle_previous_deg = degrees;
  hall_angle_previous_rate_deg_per_us = rate_deg_per_us;
  hall_angle_previous_valid = true;
  float control_degrees = Hall_ContinuousAngleDeg(
      &sample, now_us, degrees, boundary, span, measured_rate_deg_per_us,
      direction);
  *angle = control_degrees * 0.017453292519943295f;
  return true;
}

static void Motor_ReadVbus(void) {
  uint32_t now = HAL_GetTick();
  if (now - foc_vbus_poll_ms < 10U) return;
  foc_vbus_poll_ms = now;
  if (HAL_ADC_Start(&hadc2) != HAL_OK ||
      HAL_ADC_PollForConversion(&hadc2, 2U) != HAL_OK) {
    foc_vbus_errors++;
    return;
  }
  uint32_t raw = HAL_ADC_GetValue(&hadc2);
  /* PB2 divider: ADC input = VBUS/34, nominal VDDA = 3.3 V. */
  foc_vbus_mv = raw * 3300U * 34U / 4095U;
  foc_vbus_last_ms = HAL_GetTick();
}

/* One full electrical revolution averages all six unequal Hall sectors.
 * A stale edge means stopped. */
static float Hall_MechanicalRpm(const HallSample *hall) {
  if (!hall->valid || hall->cycle_period_us == 0U ||
      hall->period_us == 0U || hall->direction == 0)
    return 0.0f;
  uint32_t stale_us = hall->period_us * 3U;
  if (stale_us < MOTOR_SPEED_STALE_MIN_US)
    stale_us = MOTOR_SPEED_STALE_MIN_US;
  if (TIM2->CNT - hall->last_edge_us > stale_us)
    return 0.0f;
  float rpm = 60000000.0f /
              ((float)MOTOR_POLE_PAIRS * (float)hall->cycle_period_us);
  return hall->direction > 0 ? rpm : -rpm;
}

/* 100 Hz outer speed PI. The injected ADC interrupt remains the 20 kHz
 * inner current loop; this function only changes its Iq reference. */
static void Motor_SpeedPoll(void) {
  if (motor_gate_state != MOTOR_GATE_RUNNING) {
    motor_speed_active = false;
    motor_speed_feedback_valid = false;
    motor_speed_recovery = false;
    motor_startup_iq_a = 0.0f;
    motor_speed_torque_started_ms = 0U;
    motor_speed_good_ms = 0U;
    motor_speed_bad_ms = 0U;
    motor_speed_last_reverse_edges = 0U;
    motor_speed_last_valid_ms = 0U;
    motor_speed_pi.integral = 0.0f;
    if (motor_gate_state != MOTOR_GATE_FAULT) {
      motor_speed_ref_rpm = 0.0f;
      motor_speed_measured_rpm = 0.0f;
      motor_speed_raw_rpm = 0.0f;
    }
    return;
  }

  uint32_t now = HAL_GetTick();
  float target = motor_speed_target_rpm;
  if (!isfinite(target) || target < 0.0f) target = 0.0f;
  if (!motor_speed_active) {
    motor_speed_active = true;
    motor_speed_torque_started_ms = now;
    motor_speed_last_ms = now;
    motor_speed_ref_rpm = 0.0f;
    foc_iq_ref_a = 0.0f;
    return;
  }
  uint32_t elapsed_ms = now - motor_speed_last_ms;
  if (elapsed_ms < MOTOR_SPEED_LOOP_INTERVAL_MS) return;
  motor_speed_last_ms = now;
  float dt = 0.001f * (float)elapsed_ms;
  if (dt > 0.05f) dt = 0.05f;

  HallSample hall;
  float raw_rpm = Hall_Get(&hall) ? Hall_MechanicalRpm(&hall) : 0.0f;
  motor_speed_raw_rpm = raw_rpm;
  float current_limit = MOTOR_NORMAL_IQ_MAX_A;
  float filter = dt / (0.05f + dt);
  bool reversed = hall.reverse_edges != motor_speed_last_reverse_edges;
  motor_speed_last_reverse_edges = hall.reverse_edges;

  if (raw_rpm > 0.0f) {
    motor_speed_last_valid_ms = now;
    motor_speed_measured_rpm += filter *
                                (raw_rpm - motor_speed_measured_rpm);
  } else if (now - motor_speed_last_valid_ms > MOTOR_SPEED_INVALID_HOLD_MS) {
    motor_speed_measured_rpm += filter * (0.0f - motor_speed_measured_rpm);
  }

  /* A stopped or reversing rotor has no trustworthy six-edge speed. Hold a
   * bounded torque request until forward Hall speed is stable again. */
  if (motor_speed_feedback_valid) {
    float recovery_rpm = target < MOTOR_SPEED_RECOVERY_ENTER_RPM ?
                         target : MOTOR_SPEED_RECOVERY_ENTER_RPM;
    if (target > 0.0f && (raw_rpm <= 0.0f ||
                          motor_speed_measured_rpm < recovery_rpm)) {
      motor_speed_bad_ms += elapsed_ms;
    } else {
      motor_speed_bad_ms = 0U;
    }
    if (motor_speed_bad_ms >= MOTOR_SPEED_RECOVERY_QUALIFY_MS) {
      motor_speed_feedback_valid = false;
      motor_speed_recovery = true;
      motor_speed_torque_started_ms = now;
      motor_speed_good_ms = 0U;
      motor_speed_bad_ms = 0U;
      motor_speed_ref_rpm = 0.0f;
      motor_speed_pi.integral = 0.0f;
      motor_startup_iq_a = foc_iq_ref_a;
      if (motor_startup_iq_a > MOTOR_RECOVERY_IQ_MAX_A)
        motor_startup_iq_a = MOTOR_RECOVERY_IQ_MAX_A;
    }
  }

  /* Give the rotor bounded startup torque until forward Hall speed remains
   * measurable, then hand the current demand over to the speed PI. */
  if (!motor_speed_feedback_valid) {
    if (target == 0.0f) {
      motor_startup_iq_a = 0.0f;
      foc_iq_ref_a = 0.0f;
      return;
    }
    if (now - motor_speed_torque_started_ms >= MOTOR_STALL_TIMEOUT_MS) {
      foc_iq_ref_a = 0.0f;
      Motor_FaultLatch(MOTOR_FAULT_STALL);
      return;
    }
    float torque_limit = motor_speed_recovery ? MOTOR_RECOVERY_IQ_MAX_A :
                         MOTOR_STARTUP_IQ_MAX_A;
    float torque_ramp = motor_speed_recovery ? MOTOR_RECOVERY_IQ_RAMP_A_PER_S :
                        MOTOR_STARTUP_IQ_RAMP_A_PER_S;
    if (motor_startup_iq_a < torque_limit) {
      motor_startup_iq_a += torque_ramp * dt;
      if (motor_startup_iq_a > torque_limit)
        motor_startup_iq_a = torque_limit;
    } else if (motor_startup_iq_a > torque_limit) {
      motor_startup_iq_a -= MOTOR_SPEED_IQ_FALL_A_PER_S * dt;
      if (motor_startup_iq_a < torque_limit)
        motor_startup_iq_a = torque_limit;
    }
    foc_iq_ref_a = motor_startup_iq_a;
    /* Require sustained forward speed before leaving torque mode. A rotor
     * that already reaches the target can hand over sooner. */
    float feedback_min_rpm = target * MOTOR_SPEED_HANDOFF_FRACTION;
    if (target >= MOTOR_SPEED_HANDOFF_MIN_RPM &&
        feedback_min_rpm < MOTOR_SPEED_HANDOFF_MIN_RPM)
      feedback_min_rpm = MOTOR_SPEED_HANDOFF_MIN_RPM;
    if (raw_rpm >= feedback_min_rpm && !reversed) {
      motor_speed_good_ms += elapsed_ms;
    } else {
      motor_speed_good_ms = 0U;
    }
    uint32_t qualify_ms = raw_rpm >= target ?
                          MOTOR_SPEED_FAST_HANDOFF_QUALIFY_MS :
                          MOTOR_SPEED_HANDOFF_QUALIFY_MS;
    if (motor_speed_good_ms < qualify_ms) return;

    motor_speed_feedback_valid = true;
    motor_speed_recovery = false;
    motor_speed_measured_rpm = raw_rpm;
    motor_speed_ref_rpm = target;
    /* Preserve the torque request at handoff while applying the real speed
     * target immediately. The proportional term then backs off as RPM rises. */
    float handoff_error = target - raw_rpm;
    float handoff_integral = motor_startup_iq_a -
                             motor_speed_pi.kp * handoff_error;
    if (handoff_integral < 0.0f) handoff_integral = 0.0f;
    if (handoff_integral > current_limit)
      handoff_integral = current_limit;
    motor_speed_pi.integral = handoff_integral;
  }

  float step = MOTOR_SPEED_RAMP_RPM_PER_S * dt;
  float delta = target - motor_speed_ref_rpm;
  if (delta > step) delta = step;
  if (delta < -step) delta = -step;
  motor_speed_ref_rpm += delta;

  /* Use fresh Hall speed above target so the 50 ms display filter does not
   * keep demanding acceleration after the rotor passes the setpoint. */
  float control_rpm = motor_speed_measured_rpm;
  if (raw_rpm > target && raw_rpm > control_rpm)
    control_rpm = raw_rpm;
  float error = motor_speed_ref_rpm - control_rpm;
  if (motor_speed_pi.integral > current_limit)
    motor_speed_pi.integral = current_limit;
  float raw_iq = motor_speed_pi.kp * error + motor_speed_pi.integral;
  /* Conditional integration prevents windup at the current limit. */
  if ((raw_iq < current_limit || error < 0.0f) &&
      (raw_iq > 0.0f || error > 0.0f)) {
    motor_speed_pi.integral += motor_speed_pi.ki * error * dt;
    if (motor_speed_pi.integral < 0.0f) motor_speed_pi.integral = 0.0f;
    if (motor_speed_pi.integral > current_limit)
      motor_speed_pi.integral = current_limit;
  }
  float iq = motor_speed_pi.kp * error + motor_speed_pi.integral;
  if (iq < 0.0f) iq = 0.0f;
  if (iq > current_limit) iq = current_limit;
  float previous_iq = foc_iq_ref_a;
  float maximum_rise = MOTOR_SPEED_IQ_RISE_A_PER_S * dt;
  float maximum_fall = MOTOR_SPEED_IQ_FALL_A_PER_S * dt;
  if (iq > previous_iq + maximum_rise) iq = previous_iq + maximum_rise;
  if (iq < previous_iq - maximum_fall) iq = previous_iq - maximum_fall;
  if (iq < 0.0f) iq = 0.0f;
  foc_iq_ref_a = iq;
}

static void Hall_UsbLogPoll(void) {
  uint32_t now = HAL_GetTick();
  uint32_t interval_ms = motor_gate_state == MOTOR_GATE_RUNNING ? 5U : 50U;
  if (now - hall_usb_last_ms < interval_ms) return;

  /* CDC transmits from this buffer asynchronously. Do not overwrite it busy. */
  uint32_t key = __get_PRIMASK();
  __disable_irq();
  bool tx_ready = hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED &&
                  hUsbDeviceFS.pClassData != NULL &&
                  ((USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData)->TxState == 0U;
  float phase_peak_a = 0.0f;
  if (tx_ready) {
    phase_peak_a = foc_phase_peak_a;
    foc_phase_peak_a = 0.0f;
  }
  __set_PRIMASK(key);
  if (!tx_ready) return;

  HallSample hall;
  (void)Hall_Get(&hall);
  int length = snprintf((char *)hall_usb_tx, sizeof(hall_usb_tx),
      "foc=%lu iqref_ma=%ld iq_ma=%ld id_ma=%ld "
      "phase_peak_ma=%ld phase_max_ma=%ld "
      "speed_rpm=%ld speed_raw_rpm=%ld speed_ref_rpm=%ld "
      "speed_fb=%u speed_recovery=%u hall=%u edges=%lu "
      "vbus_mv=%lu vd_mv=%ld vq_mv=%ld vlim_hits=%lu "
      "gate=%u fault=%u foc_fault=%lu\r\n",
      (unsigned long)foc_control_updates,
      (long)(foc_iq_ref_a * 1000.0f), (long)(foc_iq_a * 1000.0f),
      (long)(foc_id_a * 1000.0f), (long)(phase_peak_a * 1000.0f),
      (long)(foc_phase_peak_max_a * 1000.0f),
      (long)motor_speed_measured_rpm, (long)motor_speed_raw_rpm,
      (long)motor_speed_ref_rpm,
      (unsigned int)motor_speed_feedback_valid,
      (unsigned int)motor_speed_recovery, (unsigned int)hall.state,
      (unsigned long)hall.edges, (unsigned long)foc_vbus_mv,
      (long)(foc_vd_v * 1000.0f), (long)(foc_vq_v * 1000.0f),
      (unsigned long)foc_voltage_limit_hits,
      (unsigned int)motor_gate_state, (unsigned int)motor_fault_reason,
      (unsigned long)foc_fault_code);
  if (length > 0 && length < (int)sizeof(hall_usb_tx)) {
    hall_usb_last_ms = now;
    (void)CDC_Transmit_FS(hall_usb_tx, (uint16_t)length);
  }
}

/* Zero means all prerequisites for enabling the six TIM1 outputs are met.
 * This function only reads state, so it is safe to repeat with IRQs masked. */
static uint32_t Motor_ArmBlockers(void) {
  uint32_t blocked = 0U;
  uint8_t hall = Hall_ReadPins();
  if (!adc_zero_ready) blocked |= MOTOR_ARM_WAIT_ZERO;
  if (adc_zero_fault) blocked |= MOTOR_ARM_BAD_ZERO;
  if (drv_init_result != DRV_INIT_OK ||
      (GPIOB->ODR & DRV_ENABLE_Pin) == 0U) blocked |= MOTOR_ARM_DRV;
  if ((GPIOA->IDR & GPIO_PIN_4) == 0U) blocked |= MOTOR_ARM_NFAULT;
  if (hall == 0U || hall == 7U) blocked |= MOTOR_ARM_HALL;
  if ((TIM1->CR1 & TIM_CR1_CEN) == 0U) blocked |= MOTOR_ARM_TIMER;
  if ((ADC1->CR & ADC_CR_ADEN) == 0U ||
      (ADC2->CR & ADC_CR_ADEN) == 0U) blocked |= MOTOR_ARM_ADC;
  if (foc_vbus_mv < MOTOR_VBUS_MIN_MV ||
      foc_vbus_mv > MOTOR_VBUS_MAX_MV ||
      HAL_GetTick() - foc_vbus_last_ms > MOTOR_VBUS_MAX_AGE_MS)
    blocked |= MOTOR_ARM_VBUS;
  if (foc_command_ready == 0U ||
      TIM2->CNT - foc_command_time_us > MOTOR_COMMAND_TIMEOUT_US)
    blocked |= MOTOR_ARM_FOC;
  if (motor_gate_state == MOTOR_GATE_FAULT) blocked |= MOTOR_ARM_FAULT;
  return blocked;
}

/* A fault is latched until reset. No callback or main-loop iteration rearms. */
static void Motor_FaultLatch(MotorFault reason) {
  Drv_SetEnable(false);
  motor_start_request = 0U;
  motor_arm_request_seen = false;
  motor_gate_state = MOTOR_GATE_FAULT;
  motor_fault_reason = reason;
  motor_arm_blocked = Motor_ArmBlockers();
}

static bool Motor_Arm(void) {
  uint16_t fs1 = 0U, fs2 = 0U;
  motor_arm_blocked = Motor_ArmBlockers();
  if (motor_arm_blocked != 0U) return false;

  /* Recheck the driver's latched faults immediately before enabling MOE. */
  if (!Drv_ReadRegister(DRV_REG_FAULT_STATUS_1, &fs1) ||
      !Drv_ReadRegister(DRV_REG_FAULT_STATUS_2, &fs2)) {
    Motor_FaultLatch(MOTOR_FAULT_DRV_STATUS);
    return false;
  }
  motor_arm_fs1 = fs1;
  motor_arm_fs2 = fs2;
  if (fs1 != 0U || fs2 != 0U) {
    Motor_FaultLatch(MOTOR_FAULT_DRV_STATUS);
    return false;
  }

  uint32_t key = __get_PRIMASK();
  __disable_irq();
  motor_arm_blocked = Motor_ArmBlockers();
  if (motor_arm_blocked != 0U) {
    __set_PRIMASK(key);
    return false;
  }

  /* CCR1/2/3 hold the FOC command calculated after the start request.
   * Do not overwrite them here. CH4 remains the injected ADC trigger. */
  TIM1->BDTR &= ~TIM_BDTR_MOE;
  TIM1->EGR = TIM_EGR_UG; /* Transfer the CCR preload before outputs start. */
  TIM1->CCER |= MOTOR_OUTPUT_CHANNELS;
  /* Exclude any debugger halt during startup from runtime timing statistics. */
  foc_control_max_us = 0U;
  foc_control_overruns = 0U;
  foc_voltage_limit_hits = 0U;
  motor_start_request = 0U;
  motor_gate_state = MOTOR_GATE_RUNNING;
  TIM1->BDTR |= TIM_BDTR_MOE; /* Final action: enable CH1/1N, CH2/2N, CH3/3N. */
  __set_PRIMASK(key);
  return true;
}

static void Motor_Poll(void) {
  Motor_ReadVbus();
  if (motor_gate_state == MOTOR_GATE_FAULT) return;

  if (foc_fault_code != 0U) {
    Motor_FaultLatch(MOTOR_FAULT_FOC);
    return;
  }

  if (motor_stop_request != 0U) {
    TIM1->BDTR &= ~TIM_BDTR_MOE;
    motor_start_request = 0U;
    motor_arm_request_seen = false;
    motor_stop_request = 0U;
    motor_gate_state = MOTOR_GATE_WAITING;
  }

  if (drv_init_result != DRV_INIT_OK) {
    Motor_FaultLatch(MOTOR_FAULT_DRV_INIT);
    return;
  }
  if (adc_zero_fault) {
    Motor_FaultLatch(MOTOR_FAULT_ADC_ZERO);
    return;
  }
  if (motor_gate_state == MOTOR_GATE_RUNNING) {
    if ((GPIOA->IDR & GPIO_PIN_4) == 0U) {
      Motor_FaultLatch(MOTOR_FAULT_NFAULT);
    } else if (TIM2->CNT - foc_command_time_us > MOTOR_COMMAND_TIMEOUT_US) {
      uint32_t key = __get_PRIMASK();
      __disable_irq();
      /* An ADC completion may have refreshed the command between the first
       * check and this snapshot. Only latch a still-expired command. */
      uint32_t age = TIM2->CNT - foc_command_time_us;
      if (age <= MOTOR_COMMAND_TIMEOUT_US) {
        __set_PRIMASK(key);
        return;
      }
      motor_timeout_diag.age_us = age;
      motor_timeout_diag.foc_updates = foc_control_updates;
      motor_timeout_diag.adc_pairs = foc_adc_pair_sequence;
      motor_timeout_diag.adc1_callbacks = adc1_injected_callbacks;
      motor_timeout_diag.adc2_callbacks = adc2_injected_callbacks;
      motor_timeout_diag.pair_misses = adc_zero_pair_misses;
      motor_timeout_diag.foc_max_us = foc_control_max_us;
      motor_timeout_diag.tim1_cr1 = TIM1->CR1;
      motor_timeout_diag.tim1_ccmr2 = TIM1->CCMR2;
      motor_timeout_diag.tim1_sr = TIM1->SR;
      motor_timeout_diag.adc1_cr = ADC1->CR;
      motor_timeout_diag.adc2_cr = ADC2->CR;
      motor_timeout_diag.adc1_isr = ADC1->ISR;
      motor_timeout_diag.adc2_isr = ADC2->ISR;
      motor_timeout_diag.adc1_ier = ADC1->IER;
      motor_timeout_diag.adc2_ier = ADC2->IER;
      motor_timeout_diag.adc1_error = hadc1.ErrorCode;
      motor_timeout_diag.adc2_error = hadc2.ErrorCode;
      __set_PRIMASK(key);
      Motor_FaultLatch(MOTOR_FAULT_COMMAND_TIMEOUT);
    } else if (foc_vbus_mv < MOTOR_VBUS_MIN_MV ||
               foc_vbus_mv > MOTOR_VBUS_MAX_MV ||
               HAL_GetTick() - foc_vbus_last_ms > MOTOR_VBUS_MAX_AGE_MS) {
      Motor_FaultLatch(MOTOR_FAULT_FOC);
    } else if ((GPIOB->ODR & DRV_ENABLE_Pin) == 0U ||
               (TIM1->BDTR & TIM_BDTR_MOE) == 0U ||
               (TIM1->CCER & MOTOR_OUTPUT_CHANNELS) != MOTOR_OUTPUT_CHANNELS ||
               (TIM1->CR1 & TIM_CR1_CEN) == 0U) {
      Motor_FaultLatch(MOTOR_FAULT_OUTPUT_LOST);
    } else {
      motor_arm_blocked = 0U;
    }
    return;
  }

  motor_arm_blocked = Motor_ArmBlockers();
  motor_gate_state = motor_arm_blocked == 0U ? MOTOR_GATE_READY
                                               : MOTOR_GATE_WAITING;
  if (motor_start_request == 0U || motor_arm_blocked != 0U) {
    motor_arm_request_seen = false;
  } else if (!motor_arm_request_seen) {
    motor_arm_after_update = foc_control_updates;
    motor_arm_request_seen = true;
  } else if (foc_control_updates != motor_arm_after_update) {
    (void)Motor_Arm();
  }
}

/* TIM2 CH1/2/3 capture edges update Hall state. */
void TIM2_IRQHandler(void) {
  uint32_t flags = TIM2->SR & (TIM_SR_CC1IF | TIM_SR_CC2IF | TIM_SR_CC3IF |
                               TIM_SR_CC1OF | TIM_SR_CC2OF | TIM_SR_CC3OF);
  TIM2->SR = ~flags;
  if ((flags & (TIM_SR_CC1IF | TIM_SR_CC2IF | TIM_SR_CC3IF)) == 0U) return;

  uint32_t now = TIM2->CNT;
  uint8_t state = Hall_ReadPins();
  uint8_t old = hall_diag.state;
  if (state == old) return;
  if (hall_diag.last_edge_us != 0U &&
      now - hall_diag.last_edge_us < HALL_MIN_EDGE_US) return;

  if (state == 0U || state == 7U ||
      ((old ^ state) & ((old ^ state) - 1U)) != 0U) {
    hall_diag.invalid_edges++;
    hall_diag.valid = false;
    hall_direction = 0;
    hall_diag.state = state;
    hall_diag.sector = hall_sector[state];
    hall_diag.period_us = 0U;
    hall_diag.cycle_period_us = 0U;
    for (uint8_t i = 0U; i < 8U; ++i) hall_cycle_last_state_us[i] = 0U;
    hall_diag.last_edge_us = now;
    if ((TIM1->BDTR & TIM_BDTR_MOE) != 0U) {
      Motor_FaultLatch(MOTOR_FAULT_HALL_INVALID);
    }
    return;
  }
  bool forward = old < 1U || old > 6U || hall_next[old] == state;
  if (!forward) hall_diag.reverse_edges++;
  int8_t direction = forward ? 1 : -1;
  if (direction != hall_direction) {
    for (uint8_t i = 0U; i < 8U; ++i) hall_cycle_last_state_us[i] = 0U;
    hall_diag.cycle_period_us = 0U;
  }
  hall_direction = direction;
  uint32_t previous_same = hall_cycle_last_state_us[state];
  hall_cycle_last_state_us[state] = now;
  uint32_t cycle_period = now - previous_same;
  hall_diag.cycle_period_us = previous_same != 0U &&
      cycle_period <= HALL_MAX_PERIOD_US ? cycle_period : 0U;
  uint32_t period = now - hall_diag.last_edge_us;
  hall_diag.period_us = hall_diag.last_edge_us != 0U &&
                         period <= HALL_MAX_PERIOD_US ? period : 0U;
  hall_diag.last_edge_us = now;
  hall_diag.state = state;
  hall_diag.sector = hall_sector[state];
  hall_diag.edges++;
  hall_diag.valid = true;
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  Drv_StartupPins();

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
  (void)Drv_Init();
  Hall_Reset();
  Hall_Start();

  /* Keep the DRV CSA awake while TIM1 gate outputs remain disabled. */
  TIM1->BDTR &= ~TIM_BDTR_MOE;
  if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK ||
      HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED) != HAL_OK ||
      HAL_ADCEx_InjectedStart_IT(&hadc1) != HAL_OK ||
      HAL_ADCEx_InjectedStart_IT(&hadc2) != HAL_OK ||
      HAL_TIM_Base_Start(&htim1) != HAL_OK) {
    Error_Handler();
  }
  uint32_t motor_auto_start_delay_start_ms = HAL_GetTick();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1) {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    Motor_Poll();
    if (!motor_auto_start_issued && motor_gate_state == MOTOR_GATE_READY &&
        HAL_GetTick() - motor_auto_start_delay_start_ms >=
            MOTOR_AUTO_START_DELAY_MS) {
      foc_id_ref_a = 0.0f;
      foc_iq_ref_a = 0.0f;
      motor_start_request = 1U;
      motor_auto_start_issued = true;
    }
    Motor_SpeedPoll();
    Hall_UsbLogPoll();
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_HSI48;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.HSI48State = RCC_HSI48_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV4;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV4;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};
  ADC_InjectionConfTypeDef sConfigInjected = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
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
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_11;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_92CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Injected Channel
  */
  sConfigInjected.InjectedChannel = ADC_CHANNEL_1;
  sConfigInjected.InjectedRank = ADC_INJECTED_RANK_1;
  sConfigInjected.InjectedSamplingTime = ADC_SAMPLETIME_12CYCLES_5;
  sConfigInjected.InjectedSingleDiff = ADC_SINGLE_ENDED;
  sConfigInjected.InjectedOffsetNumber = ADC_OFFSET_NONE;
  sConfigInjected.InjectedOffset = 0;
  sConfigInjected.InjectedNbrOfConversion = 1;
  sConfigInjected.InjectedDiscontinuousConvMode = DISABLE;
  sConfigInjected.AutoInjectedConv = DISABLE;
  sConfigInjected.QueueInjectedContext = DISABLE;
  sConfigInjected.ExternalTrigInjecConv = ADC_EXTERNALTRIGINJEC_T1_TRGO2;
  sConfigInjected.ExternalTrigInjecConvEdge = ADC_EXTERNALTRIGINJECCONV_EDGE_RISING;
  sConfigInjected.InjecOversamplingMode = DISABLE;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc1, &sConfigInjected) != HAL_OK)
  {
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
static void MX_ADC2_Init(void)
{

  /* USER CODE BEGIN ADC2_Init 0 */

  /* USER CODE END ADC2_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};
  ADC_InjectionConfTypeDef sConfigInjected = {0};

  /* USER CODE BEGIN ADC2_Init 1 */

  /* USER CODE END ADC2_Init 1 */

  /** Common config
  */
  hadc2.Instance = ADC2;
  hadc2.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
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
  if (HAL_ADC_Init(&hadc2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_12;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_92CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Injected Channel
  */
  sConfigInjected.InjectedChannel = ADC_CHANNEL_2;
  sConfigInjected.InjectedRank = ADC_INJECTED_RANK_1;
  sConfigInjected.InjectedSamplingTime = ADC_SAMPLETIME_12CYCLES_5;
  sConfigInjected.InjectedSingleDiff = ADC_SINGLE_ENDED;
  sConfigInjected.InjectedOffsetNumber = ADC_OFFSET_NONE;
  sConfigInjected.InjectedOffset = 0;
  sConfigInjected.InjectedNbrOfConversion = 1;
  sConfigInjected.InjectedDiscontinuousConvMode = DISABLE;
  sConfigInjected.AutoInjectedConv = DISABLE;
  sConfigInjected.QueueInjectedContext = DISABLE;
  sConfigInjected.ExternalTrigInjecConv = ADC_EXTERNALTRIGINJEC_T1_TRGO2;
  sConfigInjected.ExternalTrigInjecConvEdge = ADC_EXTERNALTRIGINJECCONV_EDGE_RISING;
  sConfigInjected.InjecOversamplingMode = DISABLE;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc2, &sConfigInjected) != HAL_OK)
  {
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
static void MX_FDCAN1_Init(void)
{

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
  hfdcan1.Init.NominalPrescaler = 10;
  hfdcan1.Init.NominalSyncJumpWidth = 10;
  hfdcan1.Init.NominalTimeSeg1 = 40;
  hfdcan1.Init.NominalTimeSeg2 = 10;
  hfdcan1.Init.DataPrescaler = 1;
  hfdcan1.Init.DataSyncJumpWidth = 1;
  hfdcan1.Init.DataTimeSeg1 = 1;
  hfdcan1.Init.DataTimeSeg2 = 1;
  hfdcan1.Init.StdFiltersNbr = 0;
  hfdcan1.Init.ExtFiltersNbr = 0;
  hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK)
  {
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
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_16BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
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
static void MX_TIM1_Init(void)
{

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
  htim1.Init.Period = 4250;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 1;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_OC4REF;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 2125;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM2;
  sConfigOC.Pulse = 4038;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 85;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.BreakAFMode = TIM_BREAK_AFMODE_INPUT;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
  sBreakDeadTimeConfig.Break2AFMode = TIM_BREAK_AFMODE_INPUT;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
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
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 169;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_IC_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_BOTHEDGE;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 15;
  if (HAL_TIM_IC_ConfigChannel(&htim2, &sConfigIC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_ConfigChannel(&htim2, &sConfigIC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_ConfigChannel(&htim2, &sConfigIC, TIM_CHANNEL_3) != HAL_OK)
  {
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
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_SET);

  /*Configure GPIO pin : PA4 */
  GPIO_InitStruct.Pin = GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB13 PB14 PB15 PB4 */
  GPIO_InitStruct.Pin = GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15|GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  Drv_SetEnable(false);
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
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line
     number, ex: printf("Wrong parameters value: file %s on line %d\r\n", file,
     line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
