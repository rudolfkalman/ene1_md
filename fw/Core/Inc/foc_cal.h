#ifndef ENE1_FOC_CAL_H
#define ENE1_FOC_CAL_H

#include <stdint.h>

/* USB CDC commands: S = start one calibration, X = disarm/stop. */
void FocCal_Init(void);
void FocCal_Poll(void);
void FocCal_UsbRx(const uint8_t *data, uint32_t length);
void FocCal_AdcSample(uint16_t u, uint16_t v, uint16_t w,
                      uint16_t zero_u, uint16_t zero_v, uint16_t zero_w);

#endif
