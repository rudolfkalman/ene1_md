#include "main.h"

/* ene1_md PCB nets verified against U2 pads:
 * SPI1: PA5=SCLK (U2 pad 13), PA6=SDO (pad 14), PB5=SDI (pad 42)
 * PB4=nSCS (pad 41), PB13=DRV ENABLE (pad 27)
 * PWM inputs: PA8/PA9/PA10, PB0/PB1, PC13
 */
#define DRV_NCS_PORT GPIOB
#define DRV_NCS_PIN  GPIO_PIN_4
#define DRV_EN_PORT  GPIOB
#define DRV_EN_PIN   GPIO_PIN_13

#define DRV_INHA_PORT GPIOA
#define DRV_INHA_PIN  GPIO_PIN_8
#define DRV_INHB_PORT GPIOA
#define DRV_INHB_PIN  GPIO_PIN_9
#define DRV_INHC_PORT GPIOA
#define DRV_INHC_PIN  GPIO_PIN_10
#define DRV_INLA_PORT GPIOC
#define DRV_INLA_PIN  GPIO_PIN_13
#define DRV_INLB_PORT GPIOB
#define DRV_INLB_PIN  GPIO_PIN_0
#define DRV_INLC_PORT GPIOB
#define DRV_INLC_PIN  GPIO_PIN_1

#define DRV_REG_FAULT_STATUS_1 0x00U
#define DRV_REG_FAULT_STATUS_2 0x01U
#define DRV_REG_DRIVER_CONTROL 0x02U
#define DRV_OTW_REPORT_BIT     (1U << 7)
#define DRV_CLEAR_FAULT_BIT    (1U << 0)

typedef struct {
    volatile uint32_t started;
    volatile uint32_t spi_init_ok;
    volatile uint32_t enable_high;
    volatile uint32_t fault_status_1;
    volatile uint32_t fault_status_2;
    volatile uint32_t fault_status_1_after_clear;
    volatile uint32_t fault_status_2_after_clear;
    volatile uint32_t driver_control_before;
    volatile uint32_t driver_control_set;
    volatile uint32_t driver_control_restored;
    volatile uint32_t spi_error_count;
    volatile uint32_t spi_response_invalid;
    volatile uint32_t register_write_readback_ok;
    volatile uint32_t test_pass;
} DrvSpiDiagnostics;

SPI_HandleTypeDef hspi1;
volatile DrvSpiDiagnostics drv_spi_diag;

static void GPIO_SafeInit(void);
static void SPI1_Init(void);
static HAL_StatusTypeDef DRV_Transfer(uint16_t tx, uint16_t *rx);
static HAL_StatusTypeDef DRV_ReadRegister(uint8_t address, uint16_t *value);
static HAL_StatusTypeDef DRV_WriteRegister(uint8_t address, uint16_t value);
void SPI_TestComplete(void);
void Error_Handler(void);

int main(void)
{
    HAL_Init();
    GPIO_SafeInit();
    SPI1_Init();
    drv_spi_diag.started = 1U;

    if (HAL_SPI_GetState(&hspi1) == HAL_SPI_STATE_READY) {
        drv_spi_diag.spi_init_ok = 1U;
    }

    /* Keep all six PWM inputs low; only test DRV power/SPI with FETs absent. */
    HAL_GPIO_WritePin(DRV_EN_PORT, DRV_EN_PIN, GPIO_PIN_SET);
    drv_spi_diag.enable_high = 1U;
    HAL_Delay(2U); /* DRV8353 tREADY is 1 ms after ENABLE rises. */

    uint16_t value = 0U;
    if (DRV_ReadRegister(DRV_REG_FAULT_STATUS_1, &value) == HAL_OK) {
        drv_spi_diag.fault_status_1 = value;
    }
    if (DRV_ReadRegister(DRV_REG_FAULT_STATUS_2, &value) == HAL_OK) {
        drv_spi_diag.fault_status_2 = value;
    }

    uint16_t control = 0U;
    if (DRV_ReadRegister(DRV_REG_DRIVER_CONTROL, &control) == HAL_OK) {
        drv_spi_diag.driver_control_before = control;

        if (control == 0x07FFU ||
            drv_spi_diag.fault_status_1 == 0x07FFU ||
            drv_spi_diag.fault_status_2 == 0x07FFU) {
            drv_spi_diag.spi_response_invalid = 1U;
            goto spi_check_done;
        }
        if (drv_spi_diag.spi_error_count != 0U) {
            goto spi_check_done;
        }

        /* Toggle only OTW reporting, which does not command any gate output. */
        const uint16_t test_value = (uint16_t)(control ^ DRV_OTW_REPORT_BIT);
        uint16_t readback = 0U;
        if (DRV_WriteRegister(DRV_REG_DRIVER_CONTROL, test_value) == HAL_OK &&
            DRV_ReadRegister(DRV_REG_DRIVER_CONTROL, &readback) == HAL_OK) {
            drv_spi_diag.driver_control_set = readback;

        }
        /* Restore the known original control even when the test mismatched. */
        if (DRV_WriteRegister(DRV_REG_DRIVER_CONTROL, control) == HAL_OK &&
                DRV_ReadRegister(DRV_REG_DRIVER_CONTROL, &readback) == HAL_OK) {
                drv_spi_diag.driver_control_restored = readback;
                drv_spi_diag.register_write_readback_ok =
                    (drv_spi_diag.driver_control_set == test_value) &&
                    (readback == control) &&
                    (drv_spi_diag.spi_error_count == 0U);
        }
        if (drv_spi_diag.register_write_readback_ok == 0U) {
            goto spi_check_done;
        }

        /* Clear latched startup faults while all six PWM inputs remain Low. */
        const uint16_t clear_command = (uint16_t)(
            (control & (uint16_t)~DRV_CLEAR_FAULT_BIT) | DRV_CLEAR_FAULT_BIT);
        if (DRV_WriteRegister(DRV_REG_DRIVER_CONTROL, clear_command) == HAL_OK) {
            HAL_Delay(1U);
            if (DRV_ReadRegister(DRV_REG_FAULT_STATUS_1, &value) == HAL_OK) {
                drv_spi_diag.fault_status_1_after_clear = value;
            }
            if (DRV_ReadRegister(DRV_REG_FAULT_STATUS_2, &value) == HAL_OK) {
                drv_spi_diag.fault_status_2_after_clear = value;
            }
        }
    }

spi_check_done:
    drv_spi_diag.test_pass =
        (drv_spi_diag.spi_init_ok != 0U) &&
        (drv_spi_diag.spi_error_count == 0U) &&
        (drv_spi_diag.spi_response_invalid == 0U) &&
        (drv_spi_diag.register_write_readback_ok != 0U) &&
        (drv_spi_diag.fault_status_1 != 0x07FFU) &&
        (drv_spi_diag.fault_status_2 != 0x07FFU) &&
        (drv_spi_diag.driver_control_before != 0x07FFU);

    if (drv_spi_diag.test_pass == 0U) {
        HAL_GPIO_WritePin(DRV_EN_PORT, DRV_EN_PIN, GPIO_PIN_RESET);
        drv_spi_diag.enable_high = 0U;
    }
    SPI_TestComplete();
    for (;;) {
        __NOP();
    }
}

/* Set a GDB breakpoint here to inspect drv_spi_diag after the test. */
__attribute__((noinline)) void SPI_TestComplete(void)
{
    __asm volatile ("nop");
}

void SysTick_Handler(void)
{
    HAL_IncTick();
}

static void GPIO_SafeInit(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    HAL_GPIO_WritePin(DRV_NCS_PORT, DRV_NCS_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(DRV_EN_PORT, DRV_EN_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(DRV_INHA_PORT,
                      DRV_INHA_PIN | DRV_INHB_PIN | DRV_INHC_PIN,
                      GPIO_PIN_RESET);
    HAL_GPIO_WritePin(DRV_INLA_PORT, DRV_INLA_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(DRV_INLB_PORT,
                      DRV_INLB_PIN | DRV_INLC_PIN,
                      GPIO_PIN_RESET);

    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Pin = DRV_NCS_PIN | DRV_EN_PIN;
    HAL_GPIO_Init(GPIOB, &gpio);

    gpio.Pin = DRV_INHA_PIN | DRV_INHB_PIN | DRV_INHC_PIN;
    HAL_GPIO_Init(GPIOA, &gpio);
    gpio.Pin = DRV_INLA_PIN;
    HAL_GPIO_Init(GPIOC, &gpio);
    gpio.Pin = DRV_INLB_PIN | DRV_INLC_PIN;
    HAL_GPIO_Init(GPIOB, &gpio);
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

static HAL_StatusTypeDef DRV_Transfer(uint16_t tx, uint16_t *rx)
{
    HAL_StatusTypeDef status;
    uint16_t received = 0U;

    HAL_GPIO_WritePin(DRV_NCS_PORT, DRV_NCS_PIN, GPIO_PIN_RESET);
    status = HAL_SPI_TransmitReceive(&hspi1,
                                     (uint8_t *)&tx,
                                     (uint8_t *)&received,
                                     1U,
                                     10U);
    HAL_GPIO_WritePin(DRV_NCS_PORT, DRV_NCS_PIN, GPIO_PIN_SET);

    if (status != HAL_OK) {
        drv_spi_diag.spi_error_count++;
        return status;
    }
    if (rx != NULL) {
        *rx = (uint16_t)(received & 0x07FFU);
    }
    return HAL_OK;
}

static HAL_StatusTypeDef DRV_ReadRegister(uint8_t address, uint16_t *value)
{
    const uint16_t command = (uint16_t)(0x8000U | ((uint16_t)(address & 0x0FU) << 11));
    return DRV_Transfer(command, value);
}

static HAL_StatusTypeDef DRV_WriteRegister(uint8_t address, uint16_t value)
{
    const uint16_t command = (uint16_t)(((uint16_t)(address & 0x0FU) << 11) |
                                        (value & 0x07FFU));
    return DRV_Transfer(command, NULL);
}

void Error_Handler(void)
{
    __disable_irq();
    for (;;) {
        __NOP();
    }
}
