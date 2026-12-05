/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32g4xx_it.c
  * @brief   Interrupt Service Routines.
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
#include "stm32g4xx_it.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "foc_fw.h"
#include "pid.h"
#include <math.h>
#include <stdbool.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */

/* USER CODE END TD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define FOC_CSA_AMP_PER_COUNT (3.3f / (4095.0f * 20.0f * 0.002f))
#define FOC_PHASE_TRIP_A 30.0f
#define FOC_VBUS_MIN_MV 30000U
#define FOC_VBUS_MAX_MV 62000U
#define FOC_VBUS_MAX_AGE_MS 50U
#define FOC_CONTROL_MAX_US 100U
#define FOC_FAULT_ADC 1U
#define FOC_FAULT_HALL 2U
#define FOC_FAULT_VBUS 3U
#define FOC_FAULT_REFERENCE 4U
#define FOC_FAULT_OVERCURRENT 5U
#define FOC_FAULT_MODULATION 6U
#define FOC_FAULT_TOO_SLOW 7U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
extern volatile uint16_t adc_zero_u;
extern volatile uint16_t adc_zero_v;
extern volatile bool adc_zero_ready;
extern volatile uint16_t foc_adc_raw_u;
extern volatile uint16_t foc_adc_raw_v;
extern volatile uint32_t foc_adc_pair_sequence;
extern volatile uint32_t foc_vbus_mv;
extern volatile uint32_t foc_vbus_last_ms;
extern volatile uint8_t foc_command_ready;
extern volatile uint32_t foc_command_time_us;
extern volatile uint32_t foc_control_updates;
extern volatile uint32_t foc_fault_code;
extern volatile uint8_t motor_start_request;
extern bool Hall_EstimateAngleRad(float *angle);
/* User-set references and GDB diagnostics. Keep references at zero until
 * the Hall angle, current polarity and phase order have been verified. */
volatile float foc_id_ref_a;
volatile float foc_iq_ref_a;
volatile float foc_id_a;
volatile float foc_iq_a;
volatile float foc_vd_v;
volatile float foc_vq_v;
volatile float foc_angle_rad;
volatile float foc_duty_u;
volatile float foc_duty_v;
volatile float foc_duty_w;
volatile float foc_phase_peak_a;
volatile float foc_phase_peak_max_a;
volatile uint32_t foc_control_duration_us;
volatile uint32_t foc_control_max_us;
volatile uint32_t foc_control_overruns;
volatile uint32_t foc_voltage_limit_hits;
static uint32_t foc_last_pair_sequence;
static uint8_t foc_overcurrent_samples;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */
static void FocControl_Trip(uint32_t reason);
static void FocControl_Step(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void FocControl_Trip(uint32_t reason) {
  TIM1->BDTR &= ~TIM_BDTR_MOE;
  foc_command_ready = 0U;
  if (foc_fault_code == 0U) foc_fault_code = reason;
}

static void FocControl_Step(void) {
  if (foc_fault_code != 0U) return;
  uint32_t sequence = foc_adc_pair_sequence;
  if (!adc_zero_ready || sequence == foc_last_pair_sequence) return;
  foc_last_pair_sequence = sequence;
  uint32_t started_us = TIM2->CNT;

  bool armed = (TIM1->BDTR & TIM_BDTR_MOE) != 0U;
  uint32_t vbus_mv = foc_vbus_mv;
  if (vbus_mv < FOC_VBUS_MIN_MV || vbus_mv > FOC_VBUS_MAX_MV ||
      HAL_GetTick() - foc_vbus_last_ms > FOC_VBUS_MAX_AGE_MS) {
    foc_command_ready = 0U;
    if (armed) FocControl_Trip(FOC_FAULT_VBUS);
    return;
  }

  float angle;
  if (!Hall_EstimateAngleRad(&angle)) {
    foc_command_ready = 0U;
    if (armed) FocControl_Trip(FOC_FAULT_HALL);
    return;
  }

  int32_t raw_u = (int32_t)foc_adc_raw_u;
  int32_t raw_v = (int32_t)foc_adc_raw_v;
  float iu = (float)(raw_u - (int32_t)adc_zero_u) * FOC_CSA_AMP_PER_COUNT;
  float iv = (float)(raw_v - (int32_t)adc_zero_v) * FOC_CSA_AMP_PER_COUNT;
  float iw = -iu - iv;
  if (raw_u < 16 || raw_u > 4079 || raw_v < 16 || raw_v > 4079 ||
      !isfinite(iu) || !isfinite(iv)) {
    foc_command_ready = 0U;
    if (armed) FocControl_Trip(FOC_FAULT_ADC);
    return;
  }
  if (armed) {
    float peak = fabsf(iu);
    if (fabsf(iv) > peak) peak = fabsf(iv);
    if (fabsf(iw) > peak) peak = fabsf(iw);
    if (peak > foc_phase_peak_a) foc_phase_peak_a = peak;
    if (peak > foc_phase_peak_max_a) foc_phase_peak_max_a = peak;
  }
  if (armed && (fabsf(iu) > FOC_PHASE_TRIP_A ||
                fabsf(iv) > FOC_PHASE_TRIP_A ||
                fabsf(iw) > FOC_PHASE_TRIP_A)) {
    if (++foc_overcurrent_samples >= 2U) {
      FocControl_Trip(FOC_FAULT_OVERCURRENT);
      return;
    }
  } else {
    foc_overcurrent_samples = 0U;
  }

  float id_ref = 0.0f, iq_ref = 0.0f;
  if (armed || motor_start_request != 0U) {
    id_ref = foc_id_ref_a;
    iq_ref = foc_iq_ref_a;
    if (!isfinite(id_ref) || !isfinite(iq_ref) ||
        id_ref * id_ref + iq_ref * iq_ref >
            FOC_MAX_CURRENT_REF_A * FOC_MAX_CURRENT_REF_A) {
      foc_command_ready = 0U;
      if (armed || motor_start_request != 0U)
        FocControl_Trip(FOC_FAULT_REFERENCE);
      return;
    }
  } else {
    foc_pi.d.integral = 0.0f;
    foc_pi.q.integral = 0.0f;
  }

  float ialpha, ibeta, id, iq, vd, vq, valpha, vbeta;
  float vdc = (float)vbus_mv * 0.001f;
  float duty[3];
  FocClarke(iu, iv, &ialpha, &ibeta);
  FocPark(ialpha, ibeta, angle, &id, &iq);
  /* Largest linear SVM vector that still keeps every duty in 15..85%
   * for the fixed CH4 low-side current sample point. */
  float voltage_limit_v = vdc * FOC_SVM_MAX_SPAN_FRACTION * 0.5773502692f;
  FocCurrentPI(&foc_pi, id, iq, id_ref, iq_ref,
               voltage_limit_v, FOC_DT, &vd, &vq);
  float limit_near = voltage_limit_v * 0.98f;
  if (vd * vd + vq * vq >= limit_near * limit_near)
    foc_voltage_limit_hits++;
  FocInversePark(vd, vq, angle, &valpha, &vbeta);
  FocSpaceVectorModulation(valpha, vbeta, vdc, duty);
  if (!isfinite(vd) || !isfinite(vq) ||
      !isfinite(duty[0]) || !isfinite(duty[1]) || !isfinite(duty[2]) ||
      duty[0] < FOC_SVM_MIN_DUTY - 0.01f || duty[0] > FOC_SVM_MAX_DUTY + 0.01f ||
      duty[1] < FOC_SVM_MIN_DUTY - 0.01f || duty[1] > FOC_SVM_MAX_DUTY + 0.01f ||
      duty[2] < FOC_SVM_MIN_DUTY - 0.01f || duty[2] > FOC_SVM_MAX_DUTY + 0.01f) {
    FocControl_Trip(FOC_FAULT_MODULATION);
    return;
  }

  uint32_t arr = TIM1->ARR;
  TIM1->CCR1 = (uint32_t)(duty[0] * (float)arr + 0.5f);
  TIM1->CCR2 = (uint32_t)(duty[1] * (float)arr + 0.5f);
  TIM1->CCR3 = (uint32_t)(duty[2] * (float)arr + 0.5f);
  foc_angle_rad = angle;
  foc_id_a = id;
  foc_iq_a = iq;
  foc_vd_v = vd;
  foc_vq_v = vq;
  foc_duty_u = duty[0];
  foc_duty_v = duty[1];
  foc_duty_w = duty[2];
  foc_command_time_us = TIM2->CNT;
  foc_control_updates++;
  foc_command_ready = 1U;

  uint32_t duration = foc_command_time_us - started_us;
  foc_control_duration_us = duration;
  if (duration > foc_control_max_us) foc_control_max_us = duration;
  if (duration > 50U) foc_control_overruns++;
  if (armed && duration > FOC_CONTROL_MAX_US)
    FocControl_Trip(FOC_FAULT_TOO_SLOW);
}

/* USER CODE END 0 */

/* External variables --------------------------------------------------------*/
extern PCD_HandleTypeDef hpcd_USB_FS;
extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
/* USER CODE BEGIN EV */
#if defined(ENE1_HALL_CAL)
extern void FocHw_ADC1_2_IRQHandler(void);
#endif

/* USER CODE END EV */

/******************************************************************************/
/*           Cortex-M4 Processor Interruption and Exception Handlers          */
/******************************************************************************/
/**
  * @brief This function handles Non maskable interrupt.
  */
void NMI_Handler(void)
{
  /* USER CODE BEGIN NonMaskableInt_IRQn 0 */

  /* USER CODE END NonMaskableInt_IRQn 0 */
  /* USER CODE BEGIN NonMaskableInt_IRQn 1 */
   while (1)
  {
  }
  /* USER CODE END NonMaskableInt_IRQn 1 */
}

/**
  * @brief This function handles Hard fault interrupt.
  */
void HardFault_Handler(void)
{
  /* USER CODE BEGIN HardFault_IRQn 0 */

  /* USER CODE END HardFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_HardFault_IRQn 0 */
    /* USER CODE END W1_HardFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Memory management fault.
  */
void MemManage_Handler(void)
{
  /* USER CODE BEGIN MemoryManagement_IRQn 0 */

  /* USER CODE END MemoryManagement_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_MemoryManagement_IRQn 0 */
    /* USER CODE END W1_MemoryManagement_IRQn 0 */
  }
}

/**
  * @brief This function handles Prefetch fault, memory access fault.
  */
void BusFault_Handler(void)
{
  /* USER CODE BEGIN BusFault_IRQn 0 */

  /* USER CODE END BusFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_BusFault_IRQn 0 */
    /* USER CODE END W1_BusFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Undefined instruction or illegal state.
  */
void UsageFault_Handler(void)
{
  /* USER CODE BEGIN UsageFault_IRQn 0 */

  /* USER CODE END UsageFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_UsageFault_IRQn 0 */
    /* USER CODE END W1_UsageFault_IRQn 0 */
  }
}

/**
  * @brief This function handles System service call via SWI instruction.
  */
void SVC_Handler(void)
{
  /* USER CODE BEGIN SVCall_IRQn 0 */

  /* USER CODE END SVCall_IRQn 0 */
  /* USER CODE BEGIN SVCall_IRQn 1 */

  /* USER CODE END SVCall_IRQn 1 */
}

/**
  * @brief This function handles Debug monitor.
  */
void DebugMon_Handler(void)
{
  /* USER CODE BEGIN DebugMonitor_IRQn 0 */

  /* USER CODE END DebugMonitor_IRQn 0 */
  /* USER CODE BEGIN DebugMonitor_IRQn 1 */

  /* USER CODE END DebugMonitor_IRQn 1 */
}

/**
  * @brief This function handles Pendable request for system service.
  */
void PendSV_Handler(void)
{
  /* USER CODE BEGIN PendSV_IRQn 0 */

  /* USER CODE END PendSV_IRQn 0 */
  /* USER CODE BEGIN PendSV_IRQn 1 */

  /* USER CODE END PendSV_IRQn 1 */
}

/**
  * @brief This function handles System tick timer.
  */
void SysTick_Handler(void)
{
  /* USER CODE BEGIN SysTick_IRQn 0 */

  /* USER CODE END SysTick_IRQn 0 */
  HAL_IncTick();
  /* USER CODE BEGIN SysTick_IRQn 1 */

  /* USER CODE END SysTick_IRQn 1 */
}

/******************************************************************************/
/* STM32G4xx Peripheral Interrupt Handlers                                    */
/* Add here the Interrupt Handlers for the used peripherals.                  */
/* For the available peripheral interrupt handler names,                      */
/* please refer to the startup file (startup_stm32g4xx.s).                    */
/******************************************************************************/

/**
  * @brief This function handles ADC1 and ADC2 global interrupt.
  */
void ADC1_2_IRQHandler(void)
{
  /* USER CODE BEGIN ADC1_2_IRQn 0 */
#if defined(ENE1_HALL_CAL)
  FocHw_ADC1_2_IRQHandler();
  return;
#endif
  /* USER CODE END ADC1_2_IRQn 0 */
  HAL_ADC_IRQHandler(&hadc1);
  HAL_ADC_IRQHandler(&hadc2);
  /* USER CODE BEGIN ADC1_2_IRQn 1 */
  /* The callback in main.c publishes a complete ADC1/ADC2 pair. */
  FocControl_Step();

  /* USER CODE END ADC1_2_IRQn 1 */
}

/**
  * @brief This function handles USB low priority interrupt remap.
  */
void USB_LP_IRQHandler(void)
{
  /* USER CODE BEGIN USB_LP_IRQn 0 */

  /* USER CODE END USB_LP_IRQn 0 */
  HAL_PCD_IRQHandler(&hpcd_USB_FS);
  /* USER CODE BEGIN USB_LP_IRQn 1 */

  /* USER CODE END USB_LP_IRQn 1 */
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
