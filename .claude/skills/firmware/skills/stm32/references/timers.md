# Timers

Main source:
[AN4013, timer overview](https://www.st.com/resource/en/application_note/an4013-introduction-to-timers-for-stm32-mcus-stmicroelectronics.pdf).
Registers: the TIM chapters of RM0383 or RM0368.

## Which timer

| Timer | Width | Channels | Encoder mode | Note |
|---|---|---|---|---|
| TIM1 | 16 bit | 4 | yes | advanced: complementary outputs, dead time, break input |
| TIM2, TIM5 | 32 bit | 4 | yes | long counts, microsecond clock |
| TIM3, TIM4 | 16 bit | 4 | yes | general purpose |
| TIM9 | 16 bit | 2 | no | |
| TIM10, TIM11 | 16 bit | 1 | no | |

Counter rate = timer clock / (PSC + 1). Period = (ARR + 1) / counter rate. All channels of a timer share PSC and
ARR, so they share one frequency. Timer clock rules are in [project](project.md#clock-tree).

## PWM

CubeMX: channel "PWM Generation CHx". For 20 kHz from 96 MHz: PSC 0, ARR 4799.

**Warning: a PWM output holds its duty when commands stop or the program hangs.** The motor keeps running. Pair
PWM with a command timeout, a watchdog and a driver enable pulled off by a resistor
([reliability](reliability.md)).

```c
#include "main.h"
#include <stdbool.h>

typedef struct { TIM_HandleTypeDef *tim; uint32_t channel; } pwm_t;

void pwm_set(const pwm_t *self, float duty)                 /* 0.0 to 1.0 */
{
    if (!(duty > 0.0f)) duty = 0.0f;                        /* also catches NaN */
    if (duty > 1.0f) duty = 1.0f;
    uint32_t top = __HAL_TIM_GET_AUTORELOAD(self->tim) + 1u;
    __HAL_TIM_SET_COMPARE(self->tim, self->channel, (uint32_t)(duty * (float)top));
}

bool pwm_start(const pwm_t *self)
{
    pwm_set(self, 0.0f);                                    /* zero duty before enabling */
    return HAL_TIM_PWM_Start(self->tim, self->channel) == HAL_OK;
}
```

A hobby servo usually wants 50 Hz with a 1 to 2 ms pulse (check its datasheet): count at 1 MHz (PSC 95 at 96 MHz),
ARR 19999, compare value in microseconds. TIM1 complementary outputs start with `HAL_TIMEx_PWMN_Start`.

## Encoder mode

CubeMX: Combined Channels "Encoder Mode", mode "TI1 and TI2" (4 counts per line), ARR at maximum, and an input
filter if the signal is noisy. It uses CH1 and CH2. Open collector encoders need pull-ups.

```c
#include "main.h"

typedef struct {
    TIM_HandleTypeDef *tim;                                 /* 16 bit, ARR = 0xFFFF */
    uint16_t last_count;
    int32_t position;
} encoder_t;

void encoder_start(encoder_t *self)
{
    HAL_TIM_Encoder_Start(self->tim, TIM_CHANNEL_ALL);
    self->last_count = (uint16_t)__HAL_TIM_GET_COUNTER(self->tim);
}

int32_t encoder_update(encoder_t *self)                     /* call before 32767 counts pass */
{
    uint16_t now = (uint16_t)__HAL_TIM_GET_COUNTER(self->tim);
    self->position += (int16_t)(uint16_t)(now - self->last_count);  /* correct across wrap */
    self->last_count = now;
    return self->position;
}
```

## Input capture

Measures the time between edges. CubeMX: TIM2 channel 1 "Input Capture direct mode", PSC for 1 MHz, ARR
0xFFFFFFFF, rising edge, timer interrupt on.

```c
#include "main.h"

extern TIM_HandleTypeDef htim2;                             /* 32 bit, 1 MHz */

typedef struct {
    TIM_HandleTypeDef *tim;
    uint32_t last;
    volatile uint32_t period_us;
    volatile uint32_t edge_ms;                              /* time of the last edge */
} capture_t;

static capture_t speed = {.tim = &htim2};

void capture_start(capture_t *self)
{
    HAL_TIM_IC_Start_IT(self->tim, TIM_CHANNEL_1);
}

void capture_on_edge(capture_t *self, TIM_HandleTypeDef *htim)
{
    if (htim != self->tim || htim->Channel != HAL_TIM_ACTIVE_CHANNEL_1) return;
    uint32_t now = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
    self->period_us = now - self->last;
    self->last = now;
    self->edge_ms = HAL_GetTick();
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    capture_on_edge(&speed, htim);
}
```

A stopped shaft produces no edges, so treat an old `edge_ms` as speed zero. Discard the first period.

## Time base

CubeMX: internal clock, PSC and ARR for the rate, update interrupt on.

```c
#include "main.h"
#include <stdbool.h>

extern TIM_HandleTypeDef htim10;

typedef struct { TIM_HandleTypeDef *tim; volatile bool due; } tick_t;

static tick_t control_tick = {.tim = &htim10};

void tick_start(tick_t *self) { HAL_TIM_Base_Start_IT(self->tim); }

void tick_on_period(tick_t *self, const TIM_HandleTypeDef *htim)
{
    if (htim == self->tim) self->due = true;
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    tick_on_period(&control_tick, htim);
}
```

A project has one `HAL_TIM_PeriodElapsedCallback`. If CubeMX uses a timer as the HAL time base, it already defines
it in `main.c`: add the branch inside its `USER CODE` block.
