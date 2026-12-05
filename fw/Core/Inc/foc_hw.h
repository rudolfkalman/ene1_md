#ifndef ENE1_FOC_HW_H
#define ENE1_FOC_HW_H

#include <stdbool.h>
#include <stdint.h>

/* Board wiring: MCU U/V/W = DRV A/B/C. Hall bit 0=HU(PA15),
 * bit 1=HW(PB3), bit 2=HV(PB10); 7 electrical cycles/mechanical turn. */
#define FOC_PWM_PERIOD_TICKS 4250U
#define FOC_PWM_HZ 20000U
#define FOC_HALL_POLE_PAIRS 7U

/* Inspect foc_hw_init_errors in GDB when FocHw_Init rejects CubeMX setup. */
enum {
    FOC_HW_INIT_CLOCK = 1U << 0,
    FOC_HW_INIT_GPIO = 1U << 1,
    FOC_HW_INIT_PWM = 1U << 2,
    FOC_HW_INIT_HALL = 1U << 3,
    FOC_HW_INIT_ADC = 1U << 4,
    FOC_HW_INIT_SPI = 1U << 5,
    FOC_HW_INIT_ADC_START = 1U << 6
};
extern volatile uint32_t foc_hw_init_errors;

typedef struct {
    uint32_t sequence;
    uint32_t timestamp_us;
    uint16_t raw_u;
    uint16_t raw_v;
    uint16_t raw_w;
    uint16_t zero_u;
    uint16_t zero_v;
    uint16_t zero_w;
    uint32_t missed_pairs;
    int32_t iu_ma;
    int32_t iv_ma;
    int32_t iw_ma;
    bool offsets_ready;
} FocCurrentSample;

typedef struct {
    uint8_t state;
    uint8_t sector; /* forward order: 1,5,4,6,2,3; 0xff if invalid */
    uint32_t edges;
    uint32_t reverse_edges;
    uint32_t invalid_edges;
    uint32_t last_edge_us;
    uint32_t period_us;
    bool valid;
} FocHallSample;

typedef struct {
    uint16_t vbus_raw;
    uint16_t ibat_raw;
    uint32_t vbus_mv;
} FocSlowAdcSample;

typedef struct {
    uint16_t fault_status_1;
    uint16_t fault_status_2;
    uint16_t driver_control;
    uint16_t gate_drive_hs;
    uint16_t gate_drive_ls;
    uint32_t spi_errors;
    uint32_t trip_reason;
    bool spi_ready;
    bool prepared;
    bool armed;
    bool n_fault_high;
} FocDriverSample;

enum {
    FOC_TRIP_NONE = 0,
    FOC_TRIP_SPI = 1,
    FOC_TRIP_DRV_STATUS = 2,
    FOC_TRIP_NFAULT = 3,
    FOC_TRIP_PHASE_CURRENT = 4,
    FOC_TRIP_COMMAND_TIMEOUT = 5,
    FOC_TRIP_VBUS = 6,
    FOC_TRIP_CURRENT_OFFSET = 7,
    FOC_TRIP_INVALID_PWM = 8,
    FOC_TRIP_HALL = 9
};

bool FocHw_Init(void);
bool FocHw_GetCurrent(FocCurrentSample *out);
bool FocHw_BeginCurrentOffsetCalibration(void);
bool FocHw_GetHall(FocHallSample *out);
bool FocHw_ReadSlowAdc(FocSlowAdcSample *out);
bool FocHw_GetDriverStatus(FocDriverSample *out);
bool FocHw_DrvReadRegister(uint8_t address, uint16_t *value);
bool FocHw_DrvWriteRegister(uint8_t address, uint16_t value);
bool FocHw_PrepareGateDriver(void);
bool FocHw_Arm(void);
uint32_t FocHw_Micros(void);
bool FocHw_SetPwmTicks(uint16_t u, uint16_t v, uint16_t w);
void FocHw_Disarm(void);

/* PrepareGateDriver wakes/configures the DRV with TIM1 MOE clear and calibrates
 * current offsets. Arm requires a fresh PWM command and valid bus voltage.
 * A 2 ms command watchdog, nFAULT, and a software phase-current trip disarm
 * the bridge. Hall electrical offset and the FOC loop remain application work. */

#endif
