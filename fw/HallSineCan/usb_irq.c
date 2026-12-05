#include "stm32g4xx_hal.h"

extern PCD_HandleTypeDef hpcd_USB_FS;

void USB_LP_IRQHandler(void)
{
    HAL_PCD_IRQHandler(&hpcd_USB_FS);
}
