# Reliability

Required board behaviour is in [firmware:structure](../../structure/SKILL.md). This page shows how to build it with
HAL. Main source:
[HAL IWDG driver](https://github.com/STMicroelectronics/stm32f4xx-hal-driver/blob/master/Src/stm32f4xx_hal_iwdg.c).

## Non-blocking loop and command timeout

Compare elapsed time with unsigned subtraction, which stays correct when `HAL_GetTick` wraps after 49.7 days.

```c
#include "main.h"
#include <stdbool.h>

typedef struct {
    void (*apply)(void *ctx, float value);
    void (*off)(void *ctx);                                 /* safe state */
    void *ctx;
} output_t;

typedef struct {
    const output_t *out;                                    /* a host test passes a fake */
    uint32_t period_ms, timeout_ms;                         /* choose per actuator */
    uint32_t last_control_ms, last_command_ms;
    bool have_command;
    float target;
} drive_t;

void drive_command(drive_t *self, float value, uint32_t now_ms)     /* after range checks */
{
    self->target = value;
    self->last_command_ms = now_ms;
    self->have_command = true;
}

void drive_poll(drive_t *self, uint32_t now_ms)             /* now_ms = HAL_GetTick() */
{
    if (now_ms - self->last_control_ms < self->period_ms) return;
    self->last_control_ms = now_ms;

    if (self->have_command && now_ms - self->last_command_ms > self->timeout_ms) {
        self->have_command = false;
    }
    if (self->have_command) self->out->apply(self->out->ctx, self->target);
    else self->out->off(self->out->ctx);
}
```

Call `drive_command` from the main loop, or protect its fields as shown under critical sections.

## Safe state

**Warning: a fault handler that only loops leaves timers running.** PWM continues and the motor keeps turning.
Switch outputs off first, by register writes that work with interrupts disabled.

```c
#include "main.h"

typedef struct {
    TIM_TypeDef *tim;
    volatile uint32_t *ccr;                                 /* the channel's compare register */
    GPIO_TypeDef *en_port;
    uint16_t en_pin;                                        /* high = driver on */
} motor_out_t;

static const motor_out_t motor = {TIM3, &TIM3->CCR1, GPIOB, GPIO_PIN_12};

void motor_out_off(const motor_out_t *self)
{
    *self->ccr = 0;
    self->tim->EGR = TIM_EGR_UG;                            /* load now despite preload */
    self->en_port->BSRR = (uint32_t)self->en_pin << 16;     /* enable pin low */
}

void board_safe_state(void)                                 /* shell for fault paths */
{
    motor_out_off(&motor);
}
```

Call `board_safe_state` from `Error_Handler` (between its `USER CODE` markers) and from every fault handler:

```c
#include "main.h"

void board_safe_state(void);

void fatal(void)
{
    __disable_irq();
    board_safe_state();
    for (;;) {                                              /* a running watchdog resets the chip */
    }
}
```

`Error_Handler` suits failures that make the board useless, such as a broken clock setup. A missing sensor or bus is
retried from the main loop while the actuator stays in its safe state.

## Independent watchdog

IWDG runs from its own LSI oscillator, which ranges from 17 to 47 kHz (32 kHz typical). Timeout =
(reload + 1) x prescaler / LSI. Prescaler 64 with reload 249 gives 0.5 s typical, 0.34 s at the shortest and 0.94 s
at the longest.

```c
#include "main.h"
#include <stdbool.h>

typedef struct { IWDG_HandleTypeDef *iwdg; bool caused_last_reset; } watchdog_t;

void watchdog_init(watchdog_t *self, IWDG_HandleTypeDef *iwdg)  /* after MX_IWDG_Init */
{
    self->iwdg = iwdg;
    self->caused_last_reset = __HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) != 0;
    __HAL_RCC_CLEAR_RESET_FLAGS();
    __HAL_DBGMCU_FREEZE_IWDG();                             /* holds still at breakpoints */
}

void watchdog_feed(const watchdog_t *self)
{
    HAL_IWDG_Refresh(self->iwdg);
}
```

Feed it in one place, at the end of a main loop pass that did its work. A refresh from a timer interrupt keeps
feeding while the main loop hangs. Once started, IWDG runs until reset. The window watchdog (WWDG) runs from the
bus clock and also rejects refreshes that come too early.

## volatile and critical sections

`volatile` makes the compiler reread a value. It gives no atomicity: an interrupt can split `count++`, a 64-bit
value or a struct. Aligned 8, 16 and 32-bit loads and stores are single operations. For anything larger, copy inside
a short critical section that restores the previous state.

```c
#include "main.h"

typedef struct { int32_t position; uint32_t stamp_ms; } sample_t;

typedef struct { volatile sample_t latest; } sample_box_t;  /* written by an interrupt */

void sample_box_put(sample_box_t *self, int32_t position, uint32_t stamp_ms)    /* from the ISR */
{
    self->latest.position = position;
    self->latest.stamp_ms = stamp_ms;
}

sample_t sample_box_get(const sample_box_t *self)           /* from the main loop */
{
    sample_t copy;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    copy.position = self->latest.position;
    copy.stamp_ms = self->latest.stamp_ms;
    __set_PRIMASK(primask);
    return copy;
}
```

## Habits

| Habit | Reason |
|---|---|
| a finite timeout on every HAL call and `while` | `HAL_MAX_DELAY` on a dead device hangs the board |
| interrupts copy data and set a flag | keeps other interrupts on time |
| static buffers | memory use is known at build time |
| check length, range and NaN before an output | one bad frame reaches the motor |
| report the reset cause | silent resets become visible |
| `snprintf` for formatting | bounded writes |
