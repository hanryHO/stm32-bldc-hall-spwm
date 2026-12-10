/**
 * @file    bldc_6step.c
 * @brief   Hall 센서 동기 정현파(SPWM) BLDC 구동
 *          STOP -> ALIGN -> RAMP -> RUN
 *          각도: uint16_t 0~65535 = 전기각 0~360도
 */

#include "bldc_6step.h"
#include "main.h"

extern TIM_HandleTypeDef htim1;

#define SPWM_CENTER             ((PWM_MAX + 1U) / 2U)
#define SPWM_MOD_MAX            1650U

#define SPWM_ALIGN_TIME_MS      600U
#define SPWM_RAMP_TIME_MS       3000U

/* 1ms당 전기각 증가량 */
#define SPWM_START_STEP         260U
#define SPWM_END_STEP           2400U
#define SPWM_MIN_STEP           160U
#define SPWM_MAX_STEP           4200U

#define SPWM_MAX_CATCHUP_MS     10U

#define ANGLE_60DEG             10923U
#define ANGLE_120DEG            21845U
#define ANGLE_240DEG            43691U

/* Hall 엣지(섹터 경계) 대비 진각, 시험으로 맞춘 값 (+30도) */
#define HALL_ANGLE_OFFSET       5461U

#define HALL_TIMEOUT_MS         200U    /* stall 판정 */
#define HALL_ERROR_LIMIT        2U      /* 무효 Hall 연속 횟수 */

#define HALL_INVALID            0xFFU
#define SECTOR_COUNT            6U

_Static_assert(SPWM_MOD_MAX < SPWM_CENTER, "SPWM_MOD_MAX must be smaller than SPWM_CENTER");

typedef enum
{
    SPWM_STATE_STOP = 0,
    SPWM_STATE_ALIGN,
    SPWM_STATE_RAMP,
    SPWM_STATE_RUN
} SPWM_StateTypeDef;

static volatile SPWM_StateTypeDef g_state = SPWM_STATE_STOP;
static volatile uint16_t g_modulation = 0U;
static volatile uint16_t g_angle = 0U;
static volatile uint16_t g_angle_step = SPWM_START_STEP;
static volatile uint16_t g_advance = 0U;            /* 마지막 Hall 동기 이후 진행 각도 */
static volatile uint8_t  g_last_sector = HALL_INVALID;
static volatile uint8_t  g_hall_err_count = 0U;
static volatile uint32_t g_last_hall_tick = 0U;     /* ms */
static volatile uint32_t g_last_hall_cycle = 0U;    /* DWT cycle */

static uint32_t g_state_tick = 0U;
static uint32_t g_last_update_tick = 0U;

/* Hall(H3 H2 H1) -> 섹터 */
static const uint8_t g_hall_to_sector[8] =
{
    HALL_INVALID,   /* 000 */
    2U,             /* 001 */
    4U,             /* 010 */
    3U,             /* 011 */
    0U,             /* 100 */
    1U,             /* 101 */
    5U,             /* 110 */
    HALL_INVALID    /* 111 */
};

/* sin, Q15, 256 points */
static const int16_t g_sine_table[256] =
{
         0,    804,   1608,   2410,   3212,   4011,   4808,   5602,
      6393,   7179,   7962,   8739,   9512,  10278,  11039,  11793,
     12539,  13279,  14010,  14732,  15446,  16151,  16846,  17530,
     18204,  18868,  19519,  20159,  20787,  21403,  22005,  22594,
     23170,  23731,  24279,  24811,  25329,  25832,  26319,  26790,
     27245,  27683,  28105,  28510,  28898,  29268,  29621,  29956,
     30273,  30571,  30852,  31113,  31356,  31580,  31785,  31971,
     32137,  32285,  32412,  32521,  32609,  32678,  32728,  32757,
     32767,  32757,  32728,  32678,  32609,  32521,  32412,  32285,
     32137,  31971,  31785,  31580,  31356,  31113,  30852,  30571,
     30273,  29956,  29621,  29268,  28898,  28510,  28105,  27683,
     27245,  26790,  26319,  25832,  25329,  24811,  24279,  23731,
     23170,  22594,  22005,  21403,  20787,  20159,  19519,  18868,
     18204,  17530,  16846,  16151,  15446,  14732,  14010,  13279,
     12539,  11793,  11039,  10278,   9512,   8739,   7962,   7179,
      6393,   5602,   4808,   4011,   3212,   2410,   1608,    804,
         0,   -804,  -1608,  -2410,  -3212,  -4011,  -4808,  -5602,
     -6393,  -7179,  -7962,  -8739,  -9512, -10278, -11039, -11793,
    -12539, -13279, -14010, -14732, -15446, -16151, -16846, -17530,
    -18204, -18868, -19519, -20159, -20787, -21403, -22005, -22594,
    -23170, -23731, -24279, -24811, -25329, -25832, -26319, -26790,
    -27245, -27683, -28105, -28510, -28898, -29268, -29621, -29956,
    -30273, -30571, -30852, -31113, -31356, -31580, -31785, -31971,
    -32137, -32285, -32412, -32521, -32609, -32678, -32728, -32757,
    -32767, -32757, -32728, -32678, -32609, -32521, -32412, -32285,
    -32137, -31971, -31785, -31580, -31356, -31113, -30852, -30571,
    -30273, -29956, -29621, -29268, -28898, -28510, -28105, -27683,
    -27245, -26790, -26319, -25832, -25329, -24811, -24279, -23731,
    -23170, -22594, -22005, -21403, -20787, -20159, -19519, -18868,
    -18204, -17530, -16846, -16151, -15446, -14732, -14010, -13279,
    -12539, -11793, -11039, -10278,  -9512,  -8739,  -7962,  -7179,
     -6393,  -5602,  -4808,  -4011,  -3212,  -2410,  -1608,   -804
};

static inline uint32_t enter_critical(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

static inline void exit_critical(uint32_t primask)
{
    __set_PRIMASK(primask);
}

static void cycle_counter_init(void)
{
    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U)
    {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CYCCNT = 0U;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    }
}

static uint16_t duty_to_modulation(uint16_t duty)
{
    if (duty > PWM_MAX)
    {
        duty = PWM_MAX;
    }

    return (uint16_t)(((uint32_t)duty * SPWM_MOD_MAX) / PWM_MAX);
}

static uint16_t clamp_step(uint32_t step)
{
    if (step < SPWM_MIN_STEP)
    {
        return SPWM_MIN_STEP;
    }

    if (step > SPWM_MAX_STEP)
    {
        return SPWM_MAX_STEP;
    }

    return (uint16_t)step;
}

static uint16_t sector_to_angle(uint8_t sector)
{
    return (uint16_t)((uint32_t)sector * ANGLE_60DEG + HALL_ANGLE_OFFSET);
}

/* Hall 엣지 간격 -> 1ms당 각도 증가량 */
static uint16_t period_to_step(uint32_t period_cycles)
{
    uint32_t cycles_per_us = SystemCoreClock / 1000000U;
    uint32_t period_us = period_cycles / cycles_per_us;

    if (period_us == 0U)
    {
        return SPWM_MAX_STEP;
    }

    return clamp_step(((uint32_t)ANGLE_60DEG * 1000U) / period_us);
}

static uint16_t ramp_step(uint32_t elapsed_ms)
{
    uint32_t step;

    if (elapsed_ms >= SPWM_RAMP_TIME_MS)
    {
        return SPWM_END_STEP;
    }

    step = SPWM_START_STEP;
    step += ((uint32_t)(SPWM_END_STEP - SPWM_START_STEP) * elapsed_ms) / SPWM_RAMP_TIME_MS;

    return clamp_step(step);
}

static uint16_t spwm_compare(uint16_t angle)
{
    int32_t value = (int32_t)SPWM_CENTER;
    int16_t sin_q15 = g_sine_table[(uint8_t)(angle >> 8)];

    value += ((int32_t)g_modulation * (int32_t)sin_q15) / 32768;

    if (value < 1)
    {
        return 1U;
    }

    if (value > (int32_t)(PWM_MAX - 1U))
    {
        return (uint16_t)(PWM_MAX - 1U);
    }

    return (uint16_t)value;
}

static uint8_t read_hall(void)
{
    uint8_t h1 = (uint8_t)HAL_GPIO_ReadPin(HALL_H1_GPIO_Port, HALL_H1_Pin);
    uint8_t h2 = (uint8_t)HAL_GPIO_ReadPin(HALL_H2_GPIO_Port, HALL_H2_Pin);
    uint8_t h3 = (uint8_t)HAL_GPIO_ReadPin(HALL_H3_GPIO_Port, HALL_H3_Pin);

    return (uint8_t)((h3 << 2) | (h2 << 1) | h1);
}

static void all_phases_off(void)
{
    HAL_GPIO_WritePin(EN_U_GPIO_Port, EN_U_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(EN_V_GPIO_Port, EN_V_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(EN_W_GPIO_Port, EN_W_Pin, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0U);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0U);
}

static void all_phases_on(void)
{
    HAL_GPIO_WritePin(EN_U_GPIO_Port, EN_U_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(EN_V_GPIO_Port, EN_V_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(EN_W_GPIO_Port, EN_W_Pin, GPIO_PIN_SET);
}

static void apply_spwm(uint16_t angle)
{
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, spwm_compare(angle));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, spwm_compare((uint16_t)(angle + ANGLE_120DEG)));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, spwm_compare((uint16_t)(angle + ANGLE_240DEG)));
    all_phases_on();
}

static void stop_locked(void)
{
    HAL_NVIC_DisableIRQ(EXTI3_IRQn);
    HAL_NVIC_DisableIRQ(EXTI15_10_IRQn);
    g_state = SPWM_STATE_STOP;
    g_last_sector = HALL_INVALID;
    g_hall_err_count = 0U;
    all_phases_off();
}

static uint8_t check_hall_valid(uint8_t sector)
{
    if (sector != HALL_INVALID)
    {
        g_hall_err_count = 0U;
        return 0U;
    }

    g_hall_err_count++;
    if (g_hall_err_count >= HALL_ERROR_LIMIT)
    {
        stop_locked();
        return 1U;
    }

    return 0U;
}

static void sync_hall(uint8_t sector, uint32_t now_ms, uint32_t now_cycle)
{
    uint8_t next_sector;

    if (sector == g_last_sector)
    {
        return;
    }

    /* 정방향 인접 섹터일 때만 속도 갱신 */
    next_sector = (uint8_t)((g_last_sector + 1U) % SECTOR_COUNT);
    if ((g_last_sector != HALL_INVALID) &&
        (sector == next_sector) &&
        ((uint32_t)(now_ms - g_last_hall_tick) < HALL_TIMEOUT_MS))
    {
        g_angle_step = period_to_step(now_cycle - g_last_hall_cycle);
    }

    g_last_sector = sector;
    g_last_hall_tick = now_ms;
    g_last_hall_cycle = now_cycle;
    g_angle = sector_to_angle(sector);
    g_advance = 0U;
}

void BLDC_Init(void)
{
    uint32_t primask = enter_critical();

    cycle_counter_init();
    stop_locked();
    g_modulation = duty_to_modulation(PWM_DEFAULT);

    exit_critical(primask);

    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
}

uint8_t BLDC_Start(void)
{
    uint32_t primask;
    uint32_t now;
    uint8_t sector;

    primask = enter_critical();

    if (g_state != SPWM_STATE_STOP)
    {
        exit_critical(primask);
        return 1U;
    }

    sector = g_hall_to_sector[read_hall()];
    if (sector == HALL_INVALID)
    {
        stop_locked();
        exit_critical(primask);
        return 0U;
    }

    now = HAL_GetTick();

    g_angle = sector_to_angle(sector);
    g_angle_step = SPWM_START_STEP;
    g_advance = 0U;
    g_last_sector = sector;
    g_hall_err_count = 0U;

    g_state_tick = now;
    g_last_update_tick = now;
    g_last_hall_tick = now;
    g_last_hall_cycle = DWT->CYCCNT;

    g_state = SPWM_STATE_ALIGN;
    apply_spwm(g_angle);

    /* 정지 중 쌓인 pending 제거 */
    __HAL_GPIO_EXTI_CLEAR_IT(HALL_H1_Pin | HALL_H2_Pin | HALL_H3_Pin);
    HAL_NVIC_ClearPendingIRQ(EXTI3_IRQn);
    HAL_NVIC_ClearPendingIRQ(EXTI15_10_IRQn);
    HAL_NVIC_EnableIRQ(EXTI3_IRQn);
    HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

    exit_critical(primask);
    return 1U;
}

void BLDC_Service(void)
{
    uint32_t primask;
    uint32_t now;
    uint32_t elapsed_ms;
    uint32_t ramp_elapsed;
    uint32_t advance;

    if (g_state == SPWM_STATE_STOP)
    {
        return;
    }

    primask = enter_critical();

    now = HAL_GetTick();
    elapsed_ms = now - g_last_update_tick;

    if ((g_state == SPWM_STATE_STOP) || (elapsed_ms == 0U))
    {
        exit_critical(primask);
        return;
    }

    g_last_update_tick = now;
    if (elapsed_ms > SPWM_MAX_CATCHUP_MS)
    {
        elapsed_ms = SPWM_MAX_CATCHUP_MS;
    }

    if (check_hall_valid(g_hall_to_sector[read_hall()]) != 0U)
    {
        exit_critical(primask);
        return;
    }

    switch (g_state)
    {
    case SPWM_STATE_ALIGN:
        if ((uint32_t)(now - g_state_tick) >= SPWM_ALIGN_TIME_MS)
        {
            g_state = SPWM_STATE_RAMP;
            g_state_tick = now;
        }
        break;

    case SPWM_STATE_RAMP:
        ramp_elapsed = now - g_state_tick;
        g_angle_step = ramp_step(ramp_elapsed);
        g_angle = (uint16_t)(g_angle + (uint16_t)(g_angle_step * elapsed_ms));
        apply_spwm(g_angle);

        if (ramp_elapsed >= SPWM_RAMP_TIME_MS)
        {
            g_state = SPWM_STATE_RUN;
            g_advance = 0U;
        }
        break;

    case SPWM_STATE_RUN:
        /* stall */
        if ((uint32_t)(now - g_last_hall_tick) >= HALL_TIMEOUT_MS)
        {
            stop_locked();
            break;
        }

        /* 다음 Hall 엣지 위치(+60도)를 넘지 않도록 제한 */
        advance = (uint32_t)g_angle_step * elapsed_ms;
        if (((uint32_t)g_advance + advance) > ANGLE_60DEG)
        {
            advance = (g_advance < ANGLE_60DEG) ? (ANGLE_60DEG - g_advance) : 0U;
        }

        g_advance = (uint16_t)(g_advance + advance);
        g_angle = (uint16_t)(g_angle + advance);
        apply_spwm(g_angle);
        break;

    default:
        break;
    }

    exit_critical(primask);
}

void BLDC_Stop(void)
{
    uint32_t primask = enter_critical();
    stop_locked();
    exit_critical(primask);
}

void BLDC_SetDuty(uint16_t duty)
{
    uint32_t primask = enter_critical();

    g_modulation = duty_to_modulation(duty);
    if (g_state != SPWM_STATE_STOP)
    {
        apply_spwm(g_angle);
    }

    exit_critical(primask);
}

void BLDC_Commutate(void)
{
    uint32_t primask;
    uint8_t sector;

    primask = enter_critical();

    if (g_state != SPWM_STATE_STOP)
    {
        sector = g_hall_to_sector[read_hall()];

        if (sector != HALL_INVALID)
        {
            g_hall_err_count = 0U;
            sync_hall(sector, HAL_GetTick(), DWT->CYCCNT);
            apply_spwm(g_angle);
        }
        else
        {
            (void)check_hall_valid(sector);
        }
    }

    exit_critical(primask);
}

uint8_t BLDC_IsRunning(void)
{
    return (g_state != SPWM_STATE_STOP) ? 1U : 0U;
}
