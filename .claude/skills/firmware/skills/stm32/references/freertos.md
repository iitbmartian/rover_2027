# FreeRTOS with CMSIS-RTOS2

Sources:
[UM1722, RTOS on STM32Cube](https://www.st.com/resource/en/user_manual/um1722-developing-applications-on-stm32cube-with-rtos-stmicroelectronics.pdf),
[Mastering the FreeRTOS Kernel](https://github.com/FreeRTOS/FreeRTOS-Kernel-Book),
[CMSIS-RTOS2 API](https://arm-software.github.io/CMSIS_6/latest/RTOS2/functionOverview.html),
[ST's kernel and `cmsis_os2.c`](https://github.com/STMicroelectronics/stm32-mw-freertos),
[UM1718, CubeMX](https://www.st.com/resource/en/user_manual/um1718-stm32cubemx-for-stm32-configuration-and-initialization-c-code-generation-stmicroelectronics.pdf).
The kernel version in a project is `tskKERNEL_VERSION_NUMBER` in its `task.h`: check behaviour against that copy.

## When to use it

| Board work | Choose |
|---|---|
| one control rate plus message handling in short steps | main loop ([reliability](reliability.md)) |
| a slow or blocking job (long I2C read, logging, a library that waits) beside a fixed rate | tasks |
| several rates with different urgency | tasks, or timer flags if every step is short |

An RTOS adds a stack for each task, shared data between tasks and priority rules. Adding it changes the project's
structure: ask the person first.

## CubeMX setup

1. Middleware, FreeRTOS, interface CMSIS_V2. The menu labels vary with the CubeMX version (unconfirmed here: see
   UM1718 for the installed version).
2. System Core, SYS, Timebase Source: a spare timer such as TIM11. UM1718 section "Setting HAL timebase source"
   strongly recommends this with an RTOS, which takes over SysTick.
3. Keep priority grouping at 4 preemption bits. `HAL_Init` sets this, and the kernel's assert expects it.
4. Switch on `configCHECK_FOR_STACK_OVERFLOW` (2) and keep `configASSERT` defined.
5. If tasks use `printf` or other C library calls with state, see CubeMX's `USE_NEWLIB_REENTRANT` setting
   (unconfirmed: check the CubeMX version's warning text and the newlib documentation).

In a hand-edited project, UM1722 says to remove `SVC_Handler` and `PendSV_Handler` from `stm32f4xx_it.c`, because the
kernel provides them.

## Interrupt priorities

STM32F4 has 4 priority bits (`__NVIC_PRIO_BITS`): 0 to 15, and a **smaller number is more urgent**. UM1722's example
sets `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY` to 5. Read the value in your `FreeRTOSConfig.h`.

| Interrupt priority (limit 5) | May call the kernel | Delayed by kernel critical sections |
|---|---|---|
| 0 to 4 | no | no |
| 5 to 15 | yes, `FromISR` functions only | yes |

- Set every interrupt that calls the kernel to 5 or a larger number. The reset default is 0, which is outside the
  allowed range.
- ST's CMSIS-RTOS2 layer detects an interrupt and calls the `FromISR` form itself for the calls allowed there, such
  as `osThreadFlagsSet`, and `osMessageQueuePut` or `Get` with timeout 0. Calls such as `osMutexAcquire` and
  `osDelay` return `osErrorISR`.
- Native FreeRTOS code in an interrupt uses the `FromISR` names.
- Enable an interrupt that signals a task only after that task and its queue exist.

## Tasks, queues and notifications

| Need | Use |
|---|---|
| wake one task from an interrupt | thread flags (task notifications): small and fast |
| pass values, newest or all, between tasks or from an interrupt | message queue, which copies the item |
| one device shared by several tasks | one task that owns it and takes a queue, or a mutex |

A notification has one receiving task. Each module is a struct holding its handles, and the thread function is a
shell that calls it.

```c
#include "cmsis_os2.h"
#include "main.h"

typedef struct { float target; uint32_t stamp_ms; } command_t;

typedef struct {
    osMessageQueueId_t commands;                /* length 1: the newest command */
    osThreadId_t thread;
    uint32_t period_ticks, timeout_ms;
    void (*apply)(void *ctx, float target);
    void *ctx;
    command_t current;
    uint8_t have_command;
} control_task_t;

void control_task_run(control_task_t *self)
{
    uint32_t wake = osKernelGetTickCount();
    for (;;) {
        wake += self->period_ticks;             /* fixed rate: next time from the last */
        if (osDelayUntil(wake) != osOK) wake = osKernelGetTickCount();   /* late: start again from now */

        if (osMessageQueueGet(self->commands, &self->current, NULL, 0) == osOK) self->have_command = 1;
        if (self->have_command && HAL_GetTick() - self->current.stamp_ms > self->timeout_ms) {
            self->have_command = 0;
        }
        self->apply(self->ctx, self->have_command ? self->current.target : 0.0f);
    }
}

static void control_thread(void *argument) { control_task_run(argument); }

int control_task_start(control_task_t *self)
{
    static const osThreadAttr_t attr = {.name = "control", .stack_size = 1024, .priority = osPriorityHigh};
    self->commands = osMessageQueueNew(1, sizeof(command_t), NULL);
    if (self->commands == NULL) return 0;
    self->thread = osThreadNew(control_thread, self, &attr);
    return self->thread != NULL;
}

void control_task_command(control_task_t *self, float target)    /* from one sender task */
{
    command_t command = {target, HAL_GetTick()};
    if (osMessageQueuePut(self->commands, &command, 0, 0) != osOK) {
        command_t old;
        (void)osMessageQueueGet(self->commands, &old, NULL, 0);
        (void)osMessageQueuePut(self->commands, &command, 0, 0);
    }
}
```

An interrupt that wakes a task:

```c
#include "cmsis_os2.h"
#include "main.h"

#define RX_FLAG 0x01u

typedef struct { osThreadId_t thread; uint16_t pin; void (*drain)(void *ctx); void *ctx; } rx_task_t;

void rx_task_on_exti(const rx_task_t *self, uint16_t pin)    /* EXTI priority 5 or larger number */
{
    if (pin == self->pin && self->thread != NULL) (void)osThreadFlagsSet(self->thread, RX_FLAG);
}

void rx_task_run(const rx_task_t *self)
{
    for (;;) {
        (void)osThreadFlagsWait(RX_FLAG, osFlagsWaitAny, 100);   /* timeout: read anyway */
        self->drain(self->ctx);
    }
}
```

## Mutexes

A FreeRTOS mutex gives the holder basic priority inheritance, which bounds priority inversion. A binary semaphore
has none. Take it with a finite timeout, hold it briefly, and take two mutexes in the same order everywhere.
Mutexes belong to tasks only.

```c
#include "cmsis_os2.h"
#include "main.h"

typedef struct { I2C_HandleTypeDef *i2c; osMutexId_t lock; } shared_i2c_t;

int shared_i2c_init(shared_i2c_t *self, I2C_HandleTypeDef *i2c)
{
    static const osMutexAttr_t attr = {.name = "i2c", .attr_bits = osMutexPrioInherit};
    self->i2c = i2c;
    self->lock = osMutexNew(&attr);
    return self->lock != NULL;
}

HAL_StatusTypeDef shared_i2c_read(shared_i2c_t *self, uint16_t address, uint8_t reg, uint8_t *data, uint16_t length)
{
    if (osMutexAcquire(self->lock, 20) != osOK) return HAL_BUSY;
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(self->i2c, address, reg, I2C_MEMADD_SIZE_8BIT, data, length, 10);
    (void)osMutexRelease(self->lock);
    return status;
}
```

## Watchdog with tasks

**Warning: a watchdog fed by one healthy task keeps a board alive while its control task is stuck.** The motor
holds its last output. Feed only when every watched task has checked in during the window.

```c
#include "cmsis_os2.h"
#include "main.h"

#define ALIVE_CONTROL 0x01u
#define ALIVE_BUS 0x02u

typedef struct { osEventFlagsId_t alive; uint32_t all, window_ticks; IWDG_HandleTypeDef *iwdg; } supervisor_t;

void supervisor_check_in(const supervisor_t *self, uint32_t bit)    /* after a task's real work */
{
    (void)osEventFlagsSet(self->alive, bit);
}

void supervisor_run(const supervisor_t *self)
{
    for (;;) {
        uint32_t seen = osEventFlagsWait(self->alive, self->all, osFlagsWaitAll, self->window_ticks);
        if ((seen & osFlagsError) == 0u) (void)HAL_IWDG_Refresh(self->iwdg);
    }
}
```

The IWDG timeout is longer than the window ([watchdog](reliability.md#independent-watchdog)). Each watched task
wakes at least once a window, with a timeout on its waits.

## Stack sizing

- `stack_size` in `osThreadAttr_t` is in **bytes**. Native `xTaskCreate` and CubeMX's task table count in words
  (4 bytes) (the CubeMX unit is unconfirmed: read the generated `.stack_size` expression).
- Start generous. Run every code path, including errors and logging, then read `osThreadGetStackSpace` (bytes still
  unused since start) and keep a clear margin.
- `printf` with floats and large local arrays need the most. Make large buffers `static`.
- Interrupts use the main stack, sized in the linker script.
- Overflow check method 2 catches most overflows, and the book states that it can miss some.

```c
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"

void board_safe_state(void);

void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
    (void)task;
    (void)name;                 /* read it in the debugger */
    __disable_irq();
    board_safe_state();
    for (;;) {                  /* the watchdog resets the chip */
    }
}
```

CubeMX may generate this hook already: fill that one.

## Common faults

| Symptom | Likely cause | Fix |
|---|---|---|
| stops in `configASSERT` inside an interrupt, or crashes at random | interrupt priority above the syscall limit | priority 5 or a larger number |
| crash on the first interrupt after start | ISR used a queue or thread that is still to be created | enable the interrupt afterwards |
| `HAL_Delay` hangs in an interrupt | the HAL tick interrupt is less urgent | move the wait to a task |
| HardFault after adding a task or `printf` | stack overflow | check the high water mark |
| `osThreadNew` returns NULL | heap too small | raise `configTOTAL_HEAP_SIZE`, or give static memory |
| low priority task is starved | a higher task polls without blocking | block on a flag, queue or delay |
| `osDelay(1000)` lasts other than 1 s | arguments are ticks | convert with `osKernelGetTickFreq()` |
| scheduler start fails | handler names or memory | the book, chapter 13 |

Read a HardFault as in [debugging](debugging.md#reading-a-hardfault).

## Status

The C code compiles for F401 and F411 against ST's kernel and CMSIS-RTOS2 layer with a hand-written
`FreeRTOSConfig.h`. It is untested on hardware.
