/* Read the three motor Hall signals with every power-stage output disabled.
 * This image is for discovering the actual harness order before commutation.
 */
#define main u_phase_scope_main_unused
#include "../UPhasePwmCheck/main.c"
#undef main

#define HALL_DEBOUNCE_MS 2U
#define HALL_STOP_MS 500U

typedef struct {
    volatile uint32_t ready;
    volatile uint32_t raw;              /* bit0=PA15, bit1=PB3, bit2=PB10 */
    volatile uint32_t stable;
    volatile uint32_t seen_mask;        /* bit N means Hall state N was seen */
    volatile uint32_t transitions;
    volatile uint32_t hu_rising_edges;  /* one rise per electrical revolution */
    volatile int32_t net_sectors;        /* signed 60-degree Hall steps */
    volatile uint32_t reverse_steps;
    volatile uint32_t sequence_errors;
    volatile uint32_t multibit_changes;
    volatile uint32_t last_interval_ms;
    volatile uint32_t electrical_mhz;   /* estimate from one 60-degree sector */
    volatile uint32_t last_edge_ms;
    volatile uint32_t history_count;
    volatile uint8_t history[16];       /* oldest entries may be overwritten */
} HallDiag;
volatile HallDiag hall_diag;

__attribute__((noinline)) void Hall_ReadyToObserve(void)
{
    __asm volatile ("nop");
}

static uint32_t Hall_Read(void)
{
    uint32_t state = 0U;
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15) == GPIO_PIN_SET) state |= 1U;
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_3) == GPIO_PIN_SET) state |= 2U;
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10) == GPIO_PIN_SET) state |= 4U;
    return state;
}

/* Observed Hall cycle in one physical rotation direction. The opposite
 * direction traverses the same table backwards. */
static int32_t Hall_Index(uint32_t state)
{
    static const int8_t index[8] = {-1, 0, 2, 1, 4, 5, 3, -1};
    return index[state & 7U];
}

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    GPIO_SafeInit(); /* DRV ENABLE Low; all six PWM inputs Low. */

    GPIO_InitTypeDef input = {0};
    input.Mode = GPIO_MODE_INPUT;
    input.Pull = GPIO_NOPULL; /* R43/R44/R45 pull up to 3V3 on the PCB. */
    input.Pin = GPIO_PIN_15;
    HAL_GPIO_Init(GPIOA, &input);
    input.Pin = GPIO_PIN_3 | GPIO_PIN_10;
    HAL_GPIO_Init(GPIOB, &input);

    uint32_t now = HAL_GetTick();
    uint32_t candidate = Hall_Read();
    uint32_t candidate_since = now;
    uint32_t stable = candidate;
    hall_diag.raw = candidate;
    hall_diag.stable = stable;
    hall_diag.seen_mask = 1U << stable;
    hall_diag.history[0] = (uint8_t)stable;
    hall_diag.history_count = 1U;
    hall_diag.ready = 1U;
    Hall_ReadyToObserve();

    for (;;) {
        now = HAL_GetTick();
        uint32_t raw = Hall_Read();
        hall_diag.raw = raw;
        if (raw != candidate) {
            candidate = raw;
            candidate_since = now;
        }
        if (candidate != stable && now - candidate_since >= HALL_DEBOUNCE_MS) {
            uint32_t changed = stable ^ candidate;
            if ((changed & (changed - 1U)) != 0U)
                hall_diag.multibit_changes++;
            int32_t old_index = Hall_Index(stable);
            int32_t new_index = Hall_Index(candidate);
            if (old_index >= 0 && new_index >= 0) {
                if (new_index == (old_index + 1) % 6)
                    hall_diag.net_sectors++;
                else if (new_index == (old_index + 5) % 6) {
                    hall_diag.net_sectors--;
                    hall_diag.reverse_steps++;
                } else
                    hall_diag.sequence_errors++;
            }
            if (stable >= 1U && stable <= 6U &&
                candidate >= 1U && candidate <= 6U &&
                changed == 1U && (candidate & 1U) != 0U)
                hall_diag.hu_rising_edges++;
            stable = candidate;
            hall_diag.stable = stable;
            hall_diag.seen_mask |= 1U << stable;
            hall_diag.history[hall_diag.history_count & 15U] = (uint8_t)stable;
            hall_diag.history_count++;
            hall_diag.transitions++;
            if (hall_diag.last_edge_ms != 0U) {
                uint32_t interval = now - hall_diag.last_edge_ms;
                hall_diag.last_interval_ms = interval;
                /* Six Hall edges per electrical turn; this is only a
                 * per-edge estimate and assumes valid evenly spaced Hall. */
                hall_diag.electrical_mhz = interval != 0U
                    ? 1000000U / (6U * interval) : 0U;
            }
            hall_diag.last_edge_ms = now;
        }
        if (hall_diag.last_edge_ms != 0U &&
            now - hall_diag.last_edge_ms >= HALL_STOP_MS)
            hall_diag.electrical_mhz = 0U;
    }
}
