# Control loops: fixed rate, encoder, PID and safe stop

Sources: PID, windup and derivative filtering from
[Åström and Murray, Feedback Systems, chapter 10](https://www.cds.caltech.edu/~murray/books/AM08/pdf/am08-pid_04Mar10.pdf).
Encoder mode from
[AN4013](https://www.st.com/resource/en/application_note/an4013-introduction-to-timers-for-stm32-mcus-stmicroelectronics.pdf).
Timer setup is in [timers](timers.md), and the file split in [testable-logic](testable-logic.md).

**Warning: a closed loop with a wrong encoder sign drives at full output, away from its target.** A wheel runs away
or a joint hits its end. Do the [tuning steps](#tuning-with-a-person-at-the-hardware) in order, with the output
limit low.

## Fixed rate

A hardware timer's update interrupt counts periods, and the main loop runs the control step when the count moves.
The step receives `periods x period` as its `dt`, so a late pass stays correct and is counted.

CubeMX for 100 Hz on TIM10, update interrupt on. Timer clock rules are in [project](project.md#clock-tree).

| Timer clock | PSC | ARR |
|---|---|---|
| 96 MHz (F411) | 9599 | 99 |
| 84 MHz (F401) | 8399 | 99 |

Choose a rate several times faster than the mechanism responds. 100 Hz is a starting choice for a wheel or joint
speed loop: confirm it from a logged step response of your own motor.

## Units

| Value | Unit |
|---|---|
| setpoint, measured speed | rad/s at the output shaft |
| output | duty, -1 to 1 |
| `kp` | duty per rad/s |
| `ki` | duty per rad (per rad/s per second) |
| `kd` | duty per rad/s² |
| `tf`, `dt` | s |

`counts_per_rev` = encoder lines x 4 (both edges of both channels) x gear ratio. One count in one period is the
smallest speed step: `2π / (counts_per_rev x dt)`. If that step is large compared with the speeds used, lower the
rate or average over several periods.

## PID

Portable C. The derivative acts on the measurement, so a setpoint step leaves it smooth, and it passes
through a first order filter (`tf`). The integrator holds while the output is at its limit and the error pushes
further (conditional integration, a simple form of the anti-windup in the source). `ki` is applied before summing,
so a gain change takes effect smoothly.

File `pid.h`:

```c
#pragma once

#include <stdbool.h>

typedef struct {
    float kp, ki, kd;
    float tf;                   /* derivative filter time constant, s */
    float limit;                /* output stays in -limit to limit */
} pid_gains_t;

typedef struct {
    pid_gains_t gains;
    float integral;             /* in output units */
    float derivative;           /* filtered rate of the measurement */
    float last_measured;
    bool primed;
} pid_loop_t;

void pid_loop_reset(pid_loop_t *self);
float pid_loop_step(pid_loop_t *self, float setpoint, float measured, float dt);
```

File `pid.c`:

```c
#include "pid.h"

void pid_loop_reset(pid_loop_t *self)
{
    self->integral = 0.0f;
    self->derivative = 0.0f;
    self->primed = false;
}

float pid_loop_step(pid_loop_t *self, float setpoint, float measured, float dt)
{
    const pid_gains_t *g = &self->gains;
    if (!(dt > 0.0f)) return 0.0f;

    float error = setpoint - measured;
    if (self->primed) {
        float rate = (measured - self->last_measured) / dt;
        self->derivative += (dt / (g->tf + dt)) * (rate - self->derivative);
    }
    self->last_measured = measured;
    self->primed = true;

    float integral = self->integral + g->ki * error * dt;
    float output = g->kp * error + integral - g->kd * self->derivative;

    if (output > g->limit) {
        output = g->limit;
        if (error > 0.0f) integral = self->integral;
    } else if (output < -g->limit) {
        output = -g->limit;
        if (error < 0.0f) integral = self->integral;
    }
    self->integral = integral;
    return output;
}
```

## Speed loop with safe stop

Also portable. It stops on a stale command and latches a fault when the output is high while the encoder stays still
(stalled motor or broken encoder wire). Gains, limits and times come from the board's
[configuration header](../../../../code/skills/structure/references/firmware.md#configuration).

File `speed_loop.h`:

```c
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "pid.h"

typedef struct {
    float counts_per_rev;
    uint32_t command_timeout_ms;
    float stall_output;             /* duty above which the shaft must move */
    float stall_time_s;
} speed_settings_t;

typedef struct {
    pid_loop_t pid;
    speed_settings_t set;
    float target;                   /* rad/s */
    float speed;                    /* rad/s, measured */
    float still_s;
    uint32_t commanded_ms;
    bool have_command;
    bool stalled;                   /* stays set until speed_loop_clear */
} speed_loop_t;

bool speed_loop_command(speed_loop_t *self, float target, uint32_t now_ms);
float speed_loop_step(speed_loop_t *self, int32_t delta_counts, float dt, uint32_t now_ms);  /* duty */
void speed_loop_clear(speed_loop_t *self);
```

File `speed_loop.c`:

```c
#include "speed_loop.h"

#define TWO_PI 6.2831853f

bool speed_loop_command(speed_loop_t *self, float target, uint32_t now_ms)
{
    if (!(target > -1000.0f && target < 1000.0f)) return false;     /* refuses NaN too */
    self->target = target;
    self->commanded_ms = now_ms;
    self->have_command = true;
    return true;
}

void speed_loop_clear(speed_loop_t *self)
{
    self->stalled = false;
    self->have_command = false;
    self->still_s = 0.0f;
    pid_loop_reset(&self->pid);
}

float speed_loop_step(speed_loop_t *self, int32_t delta_counts, float dt, uint32_t now_ms)
{
    self->speed = (float)delta_counts * TWO_PI / (self->set.counts_per_rev * dt);

    if (self->have_command && now_ms - self->commanded_ms > self->set.command_timeout_ms) {
        self->have_command = false;
    }
    if (!self->have_command || self->stalled) {
        pid_loop_reset(&self->pid);                 /* a new command starts from zero */
        self->still_s = 0.0f;
        return 0.0f;
    }
    float output = pid_loop_step(&self->pid, self->target, self->speed, dt);

    bool pushing = output > self->set.stall_output || output < -self->set.stall_output;
    self->still_s = (pushing && delta_counts == 0) ? self->still_s + dt : 0.0f;
    if (self->still_s > self->set.stall_time_s) {
        self->stalled = true;
        return 0.0f;
    }
    return output;
}
```

A zero output means the driver's safe state. Whether that is coasting or braking depends on the motor driver: read
its datasheet, and hold a loaded joint with a mechanical brake or a gear that resists back-driving.

## HAL adapter

```c
#include "main.h"
#include "speed_loop.h"

typedef struct {
    speed_loop_t loop;
    TIM_HandleTypeDef *tick, *encoder, *pwm;        /* encoder: 16 bit, ARR 0xFFFF */
    uint32_t channel;
    GPIO_TypeDef *dir_port;
    uint16_t dir_pin;
    float period_s;
    volatile uint32_t ticks;                        /* counted by the interrupt */
    uint32_t done, overruns;
    uint16_t last_count;
} motor_loop_t;

static void motor_loop_apply(const motor_loop_t *self, float duty)
{
    uint32_t top = __HAL_TIM_GET_AUTORELOAD(self->pwm) + 1u;
    HAL_GPIO_WritePin(self->dir_port, self->dir_pin, duty < 0.0f ? GPIO_PIN_RESET : GPIO_PIN_SET);
    __HAL_TIM_SET_COMPARE(self->pwm, self->channel, (uint32_t)((duty < 0.0f ? -duty : duty) * (float)top));
}

HAL_StatusTypeDef motor_loop_start(motor_loop_t *self)
{
    motor_loop_apply(self, 0.0f);
    HAL_StatusTypeDef status = HAL_TIM_Encoder_Start(self->encoder, TIM_CHANNEL_ALL);
    if (status != HAL_OK) return status;
    self->last_count = (uint16_t)__HAL_TIM_GET_COUNTER(self->encoder);
    status = HAL_TIM_PWM_Start(self->pwm, self->channel);
    if (status != HAL_OK) return status;
    return HAL_TIM_Base_Start_IT(self->tick);
}

void motor_loop_on_period(motor_loop_t *self, const TIM_HandleTypeDef *htim)  /* PeriodElapsed callback */
{
    if (htim == self->tick) self->ticks++;
}

void motor_loop_poll(motor_loop_t *self)            /* main loop */
{
    uint32_t ticks = self->ticks;
    uint32_t periods = ticks - self->done;
    if (periods == 0) return;
    self->done = ticks;
    if (periods > 1) self->overruns++;

    uint16_t count = (uint16_t)__HAL_TIM_GET_COUNTER(self->encoder);
    int32_t delta = (int16_t)(uint16_t)(count - self->last_count);
    self->last_count = count;
    motor_loop_apply(self, speed_loop_step(&self->loop, delta, (float)periods * self->period_s, HAL_GetTick()));
}
```

A hung main loop leaves the last duty on the pin. Pair the loop with the watchdog and a driver enable pulled off by
a resistor ([reliability](reliability.md)).

## Tuning with a person at the hardware

**Warning: tuning moves the motor with untried gains.** It can oscillate hard or run to full speed. Lift the wheels
off the ground or unload the joint, keep the power stop in reach and keep people and cables clear. A person runs
every step and reports the log.

1. Set `limit` low (such as 0.2) and all gains to zero.
2. With power to the motor off, turn the shaft forward by hand: `speed` reads positive and about the expected value.
3. Apply a small fixed duty, bypassing the PID: the shaft turns forward and `speed` is positive. Fix wiring or the
   sign setting until steps 2 and 3 agree.
4. Raise `kp` in small steps with small speed commands. Stop at the first steady oscillation and go back to about
   half of that value.
5. Raise `ki` until the steady error closes in an acceptable time. Overshoot means `ki` is too high.
6. Keep `kd` at zero for a speed loop unless the log shows a need. When used, start with
   `tf = (kd / kp) / N`, with `N` from 2 to 20.
7. Raise `limit` to the working value and repeat the steps up and down, including a reversal.
8. Stop sending commands: the output reaches zero within the timeout.
9. Block the shaft briefly at low limit, or unplug the encoder: the stall fault latches.

Log time, target, speed, output and `overruns` at each step. Save the accepted gains in the configuration header and
its YAML file.

## Status

The C code compiles for F401 and F411. The control behaviour is untested on hardware.
