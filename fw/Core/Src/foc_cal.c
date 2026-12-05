#include "foc_cal.h"
#include "foc_hw.h"
#include "main.h"
#include "usb_device.h"
#include "usbd_cdc_if.h"
#include "usbd_cdc.h"

#include <math.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

/* Conservative bench values; tune only after checking real current traces. */
#define CAL_ALIGN_A 1.5f
#define CAL_TRIP_A 6.0f
#define CAL_MAX_VOLTAGE_V 2.0f
#define CAL_KP 0.15f
#define CAL_KI 20.0f
#define CAL_RAMP_MS 500U
#define CAL_ALIGN_MS 1500U
#define CAL_TURN_HOLD_MS 500U
#define CAL_CYCLE_US 2000000U /* 0.5 electrical Hz */
#define CAL_MECHANICAL_TURNS 10U
#define CAL_ELECTRICAL_CYCLES (FOC_HALL_POLE_PAIRS * CAL_MECHANICAL_TURNS)
#define CAL_SWEEP_US (CAL_CYCLE_US * CAL_ELECTRICAL_CYCLES)
#define CAL_MIN_HALL_EDGES (CAL_ELECTRICAL_CYCLES * 6U - 2U)
#define CAL_LINE_COUNT 64U
#define CAL_LINE_SIZE 160U
#define CAL_DRV_CSA_REGISTER 6U
#define CAL_DRV_SEN_LVL_MASK 0x0003U /* 0b00 = 0.25 V shunt OCP */

enum { CAL_IDLE, CAL_ALIGN, CAL_FORWARD, CAL_HOLD, CAL_REVERSE, CAL_DONE, CAL_FAULT };
enum { CAL_FAULT_NONE, CAL_FAULT_PREPARE, CAL_FAULT_ARM, CAL_FAULT_CURRENT,
       CAL_FAULT_PWM, CAL_FAULT_HALL, CAL_FAULT_NO_MOTION, CAL_FAULT_USB,
       CAL_FAULT_DRIVER, CAL_FAULT_LOG, CAL_FAULT_STOP,
       CAL_FAULT_MAIN_STALL };

extern USBD_HandleTypeDef hUsbDeviceFS;
static volatile uint8_t start_requested, stop_requested;
static volatile uint8_t active, fault_pending;
static volatile uint8_t state;
static volatile float cos_cmd = 1.0f, sin_cmd, target_a, bus_v = 50.0f;
static volatile uint32_t last_main_update_us;
static volatile float last_id, last_iq;
static volatile uint16_t last_pwm_u, last_pwm_v, last_pwm_w;
static float integral_d, integral_q;
static uint8_t high_current_samples;
static uint32_t state_start_ms, sweep_start_us, last_poll_ms, last_status_ms;
static uint32_t last_hall_edges, last_hall_invalid;
static uint8_t last_hall_state;
static uint32_t forward_edges, reverse_edges;
static uint8_t usb_seen;
static char lines[CAL_LINE_COUNT][CAL_LINE_SIZE];
static uint8_t line_head, line_tail;
static uint8_t usb_tx[CAL_LINE_SIZE];

static void Log(const char *fmt, ...)
{
    uint8_t next = (uint8_t)((line_head + 1U) % CAL_LINE_COUNT);
    if (next == line_tail) {
        fault_pending = CAL_FAULT_LOG;
        FocHw_Disarm();
        active = 0U;
        line_tail = line_head;
        return;
    }
    va_list args;
    va_start(args, fmt);
    int n = vsnprintf(lines[line_head], CAL_LINE_SIZE, fmt, args);
    va_end(args);
    if (n < 0 || n >= (int)CAL_LINE_SIZE) {
        fault_pending = CAL_FAULT_LOG;
        FocHw_Disarm();
        active = 0U;
        return;
    }
    line_head = next;
}

static bool UsbConnected(void)
{
    HAL_NVIC_DisableIRQ(USB_LP_IRQn);
    bool connected = hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED &&
                     hUsbDeviceFS.pClassData != NULL;
    HAL_NVIC_EnableIRQ(USB_LP_IRQn);
    return connected;
}

static void UsbPump(void)
{
    if (!UsbConnected()) {
        usb_seen = 0U;
        return;
    }
    if (!usb_seen) {
        usb_seen = 1U;
        Log("#CAL,version=2,pole_pairs=7,align_A=1.5,vlimit_V=2.0,elec_Hz=0.5,cycles=70,mechanical_turns=10,commands=S:start X:stop\r\n");
    }
    if (line_tail == line_head) return;
    HAL_NVIC_DisableIRQ(USB_LP_IRQn);
    bool ready = hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED &&
                 hUsbDeviceFS.pClassData != NULL &&
                 ((USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData)->TxState == 0U;
    if (ready) {
        size_t n = strlen(lines[line_tail]);
        memcpy(usb_tx, lines[line_tail], n);
        if (CDC_Transmit_FS(usb_tx, (uint16_t)n) == USBD_OK)
            line_tail = (uint8_t)((line_tail + 1U) % CAL_LINE_COUNT);
    }
    HAL_NVIC_EnableIRQ(USB_LP_IRQn);
}

static void Stop(uint8_t fault)
{
    FocHw_Disarm();
    active = 0U;
    target_a = 0.0f;
    state = fault ? CAL_FAULT : CAL_DONE;
    Log("%s,%u,%lu,%lu,%lu\r\n", fault ? "FAIL" : "DONE", fault,
        (unsigned long)HAL_GetTick(), (unsigned long)forward_edges,
        (unsigned long)reverse_edges);
}

void FocCal_Init(void)
{
    state = CAL_IDLE;
    active = 0U;
    fault_pending = 0U;
}

void FocCal_UsbRx(const uint8_t *data, uint32_t length)
{
    for (uint32_t i = 0; i < length; ++i) {
        if (data[i] == 'S' || data[i] == 's') start_requested = 1U;
        if (data[i] == 'X' || data[i] == 'x') stop_requested = 1U;
    }
}

static uint32_t AngleMilliDeg(uint32_t timestamp_us, bool reverse)
{
    uint32_t phase = (timestamp_us - sweep_start_us) % CAL_CYCLE_US;
    uint32_t angle = (uint32_t)((uint64_t)phase * 360000U / CAL_CYCLE_US);
    return reverse && angle != 0U ? 360000U - angle : angle;
}

static void SetAngle(uint32_t angle_mdeg, float current_a)
{
    float radians = (float)angle_mdeg * 0.00001745329252f;
    float c = cosf(radians), s = sinf(radians);
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    cos_cmd = c;
    sin_cmd = s;
    target_a = current_a;
    last_main_update_us = FocHw_Micros();
    __set_PRIMASK(key);
}

void FocCal_AdcSample(uint16_t u, uint16_t v, uint16_t w,
                      uint16_t zero_u, uint16_t zero_v, uint16_t zero_w)
{
    if (!active) return;
    if (FocHw_Micros() - last_main_update_us > 5000U) {
        fault_pending = CAL_FAULT_MAIN_STALL;
        FocHw_Disarm();
        active = 0U;
        return;
    }
    /* DRV8353 CSA: 20 V/V with 2 mOhm phase shunts = 40 mV/A. */
    const float adc_to_a = 3.3f / (4095.0f * 0.040f);
    float iu = ((int32_t)u - (int32_t)zero_u) * adc_to_a;
    float iv = ((int32_t)v - (int32_t)zero_v) * adc_to_a;
    float iw = ((int32_t)w - (int32_t)zero_w) * adc_to_a;
    if (fabsf(iu) > CAL_TRIP_A || fabsf(iv) > CAL_TRIP_A ||
        fabsf(iw) > CAL_TRIP_A)
        ++high_current_samples;
    else
        high_current_samples = 0U;
    if (high_current_samples >= 2U) {
        fault_pending = CAL_FAULT_CURRENT;
        FocHw_Disarm();
        active = 0U;
        return;
    }

    float c = cos_cmd, s = sin_cmd;
    float i_alpha = iu;
    float i_beta = (iu + 2.0f * iv) * 0.57735026919f;
    float id = i_alpha * c + i_beta * s;
    float iq = -i_alpha * s + i_beta * c;
    last_id = id;
    last_iq = iq;
    float ed = target_a - id, eq = -iq;
    integral_d = fmaxf(-CAL_MAX_VOLTAGE_V, fminf(CAL_MAX_VOLTAGE_V,
                  integral_d + CAL_KI * ed / FOC_PWM_HZ));
    integral_q = fmaxf(-CAL_MAX_VOLTAGE_V, fminf(CAL_MAX_VOLTAGE_V,
                  integral_q + CAL_KI * eq / FOC_PWM_HZ));
    float vd = CAL_KP * ed + integral_d;
    float vq = CAL_KP * eq + integral_q;
    float magnitude = sqrtf(vd * vd + vq * vq);
    if (magnitude > CAL_MAX_VOLTAGE_V) {
        float scale = CAL_MAX_VOLTAGE_V / magnitude;
        vd *= scale;
        vq *= scale;
    }
    float alpha = vd * c - vq * s;
    float beta = vd * s + vq * c;
    float pu = alpha;
    float pv = -0.5f * alpha + 0.86602540378f * beta;
    float pw = -0.5f * alpha - 0.86602540378f * beta;
    float hi = fmaxf(pu, fmaxf(pv, pw));
    float lo = fminf(pu, fminf(pv, pw));
    float common = -0.5f * (hi + lo);
    float scale = (float)FOC_PWM_PERIOD_TICKS / bus_v;
    uint16_t cu = (uint16_t)(0.5f * FOC_PWM_PERIOD_TICKS + (pu + common) * scale);
    uint16_t cv = (uint16_t)(0.5f * FOC_PWM_PERIOD_TICKS + (pv + common) * scale);
    uint16_t cw = (uint16_t)(0.5f * FOC_PWM_PERIOD_TICKS + (pw + common) * scale);
    last_pwm_u = cu;
    last_pwm_v = cv;
    last_pwm_w = cw;
    if (!FocHw_SetPwmTicks(cu, cv, cw)) {
        fault_pending = CAL_FAULT_PWM;
        active = 0U;
    }
}

static void Start(void)
{
    if (!UsbConnected()) return;
    FocHw_Disarm();
    integral_d = integral_q = 0.0f;
    high_current_samples = 0U;
    forward_edges = reverse_edges = 0U;
    fault_pending = 0U;
    FocSlowAdcSample slow;
    if (!FocHw_PrepareGateDriver() || !FocHw_ReadSlowAdc(&slow)) {
        Stop(CAL_FAULT_PREPARE);
        return;
    }
    uint16_t csa, readback;
    if (!FocHw_DrvReadRegister(CAL_DRV_CSA_REGISTER, &csa) ||
        !FocHw_DrvWriteRegister(CAL_DRV_CSA_REGISTER,
                                csa & (uint16_t)~CAL_DRV_SEN_LVL_MASK) ||
        !FocHw_DrvReadRegister(CAL_DRV_CSA_REGISTER, &readback) ||
        readback != (csa & (uint16_t)~CAL_DRV_SEN_LVL_MASK)) {
        Stop(CAL_FAULT_PREPARE);
        return;
    }
    bus_v = (float)slow.vbus_mv * 0.001f;
    if (!FocHw_SetPwmTicks(FOC_PWM_PERIOD_TICKS / 2U,
                           FOC_PWM_PERIOD_TICKS / 2U,
                           FOC_PWM_PERIOD_TICKS / 2U) || !FocHw_Arm()) {
        Stop(CAL_FAULT_ARM);
        return;
    }
    FocHallSample hall;
    (void)FocHw_GetHall(&hall);
    last_hall_edges = hall.edges;
    last_hall_invalid = hall.invalid_edges;
    last_hall_state = hall.state;
    state_start_ms = HAL_GetTick();
    last_status_ms = state_start_ms;
    SetAngle(0U, 0.0f);
    active = 1U;
    state = CAL_ALIGN;
    Log("STATE,ALIGN,%lu,0\r\n", (unsigned long)state_start_ms);
}

void FocCal_Poll(void)
{
    UsbPump();
    if (stop_requested) {
        stop_requested = 0U;
        start_requested = 0U;
        if (active) Stop(CAL_FAULT_STOP);
    }
    if (fault_pending) {
        uint8_t reason = fault_pending;
        fault_pending = 0U;
        if (state != CAL_FAULT) Stop(reason);
    }
    if (start_requested) {
        start_requested = 0U;
        if (!active) Start();
    }
    uint32_t ms = HAL_GetTick();
    if (ms == last_poll_ms) return;
    last_poll_ms = ms;
    if (!active) return;
    if (!UsbConnected()) { Stop(CAL_FAULT_USB); return; }
    FocDriverSample drv;
    if (!FocHw_GetDriverStatus(&drv) || drv.trip_reason != FOC_TRIP_NONE ||
        !drv.armed || !drv.n_fault_high) { Stop(CAL_FAULT_DRIVER); return; }

    FocHallSample hall;
    (void)FocHw_GetHall(&hall);
    if (hall.invalid_edges != last_hall_invalid || hall.state == 0U ||
        hall.state == 7U || hall.edges - last_hall_edges > 1U) {
        Stop(CAL_FAULT_HALL);
        return;
    }
    if (hall.edges != last_hall_edges) {
        if (state == CAL_FORWARD || state == CAL_REVERSE) {
            bool reverse = state == CAL_REVERSE;
            uint32_t angle = AngleMilliDeg(hall.last_edge_us, reverse);
            FocCurrentSample sample;
            (void)FocHw_GetCurrent(&sample);
            Log("EDGE,%c,%lu,%lu,%u,%u,%lu,%ld,%ld,%ld\r\n",
                reverse ? 'R' : 'F', (unsigned long)hall.last_edge_us,
                (unsigned long)angle, last_hall_state, hall.state,
                (unsigned long)hall.edges, (long)sample.iu_ma,
                (long)sample.iv_ma, (long)sample.iw_ma);
            if (reverse) ++reverse_edges; else ++forward_edges;
        }
        last_hall_edges = hall.edges;
        last_hall_state = hall.state;
    }

    uint32_t elapsed = ms - state_start_ms;
    if (state == CAL_ALIGN) {
        float target = CAL_ALIGN_A * fminf((float)elapsed / CAL_RAMP_MS, 1.0f);
        SetAngle(0U, target);
        if (elapsed >= CAL_ALIGN_MS) {
            state = CAL_FORWARD;
            sweep_start_us = FocHw_Micros();
            state_start_ms = ms;
            Log("STATE,FORWARD,%lu,0\r\n", (unsigned long)ms);
        }
    } else if (state == CAL_FORWARD || state == CAL_REVERSE) {
        uint32_t sweep_elapsed = FocHw_Micros() - sweep_start_us;
        if (sweep_elapsed >= CAL_SWEEP_US) {
            SetAngle(0U, CAL_ALIGN_A);
            if (state == CAL_FORWARD) {
                if (forward_edges < CAL_MIN_HALL_EDGES) { Stop(CAL_FAULT_NO_MOTION); return; }
                state = CAL_HOLD;
                state_start_ms = ms;
                Log("STATE,HOLD,%lu,0\r\n", (unsigned long)ms);
            } else {
                if (reverse_edges < CAL_MIN_HALL_EDGES) Stop(CAL_FAULT_NO_MOTION);
                else Stop(CAL_FAULT_NONE);
            }
        } else {
            SetAngle(AngleMilliDeg(FocHw_Micros(), state == CAL_REVERSE), CAL_ALIGN_A);
        }
    } else if (state == CAL_HOLD) {
        SetAngle(0U, CAL_ALIGN_A);
        if (elapsed >= CAL_TURN_HOLD_MS) {
            state = CAL_REVERSE;
            sweep_start_us = FocHw_Micros();
            state_start_ms = ms;
            Log("STATE,REVERSE,%lu,0\r\n", (unsigned long)ms);
        }
    }

    if (ms - last_status_ms >= 100U && active) {
        last_status_ms = ms;
        FocCurrentSample sample;
        FocSlowAdcSample slow;
        (void)FocHw_GetCurrent(&sample);
        if (!FocHw_ReadSlowAdc(&slow)) { Stop(CAL_FAULT_DRIVER); return; }
        bus_v = (float)slow.vbus_mv * 0.001f;
        Log("STATUS,%lu,%u,%lu,%ld,%ld,%ld,%ld,%ld,%lu,%u,%u,%u\r\n",
            (unsigned long)ms, state, (unsigned long)slow.vbus_mv,
            (long)sample.iu_ma, (long)sample.iv_ma, (long)sample.iw_ma,
            (long)(last_id * 1000.0f), (long)(last_iq * 1000.0f),
            (unsigned long)hall.edges, last_pwm_u, last_pwm_v, last_pwm_w);
    }
}
