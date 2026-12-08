---
name: stm32
description: >-
  STM32F401 and STM32F411 Black Pill knowledge for CubeMX and HAL code: pins, clocks, GPIO, interrupts, timers, PWM,
  encoders, PID loops, ADC, DMA, UART, I2C, SPI, USB, external CAN, FreeRTOS, flash settings, testable logic,
  watchdogs and debugging. Use when STM32 code is written or
  explained, a peripheral is configured, or a board hangs, faults, resets, refuses to flash or reads wrong values.
---

# STM32F401 and F411 with HAL

**The STM32F401 and STM32F411 have no CAN peripheral.** A CAN node on a Black Pill needs an external CAN controller
on SPI (such as the MCP2515) plus a CAN transceiver, or a different STM32 with bxCAN or FDCAN. The datasheets list
no CAN interface, and the device headers define no CAN registers. See [external CAN](references/can-controller.md).

How code must be laid out and behave is in [firmware:structure](../structure/SKILL.md). To change a board under
`firmware/stm32`, follow [firmware:stm32-change](../stm32-change/SKILL.md). This skill supplies the chip knowledge.

## Code shape

Board code is object-oriented, following
[code:principles, OOP](../../../code/skills/principles/references/oop.md#c-firmware): a struct for each device or
module, and functions that take it first. `main`, interrupt handlers and HAL callbacks are thin shells that call
those functions. Moving a CubeMX project to C++ changes its build: ask the person first.

## Steps

1. Read the chip marking or the `.ioc` to learn which part it is: F401CC, F401CE or F411CE.
2. Open the reference for the task:

| Task | Reference |
|---|---|
| chip limits, pinout, crystal, boot, DFU, SWD | [board](references/board.md) |
| CubeMX, clock tree, `USER CODE`, building | [project](references/project.md) |
| pins, EXTI, NVIC priorities, debouncing | [gpio-interrupts](references/gpio-interrupts.md) |
| PWM, encoder, input capture, time base | [timers](references/timers.md) |
| analog inputs, DMA | [adc-dma](references/adc-dma.md) |
| UART, I2C, SPI, USB CDC | [buses](references/buses.md) |
| CAN through an MCP2515 | [can-controller](references/can-controller.md) |
| loop, watchdog, safe state, shared data | [reliability](references/reliability.md) |
| flashing, breakpoints, HardFault, symptoms | [debugging](references/debugging.md) |
| portable logic, `board.yaml`, CI board checks | [testable-logic](references/testable-logic.md) |
| fixed rate loop, encoder speed, PID, tuning | [control-loops](references/control-loops.md) |
| tasks, queues, interrupt priorities, stacks | [freertos](references/freertos.md) |
| saving calibration in flash or EEPROM | [flash-settings](references/flash-settings.md) |

3. Take pins, handles and timer numbers from the project's `.ioc` and generated code. Names such as `htim3` and the
   pins in the examples are placeholders.
4. For a signature or limit beyond these pages, read the HAL header in the project's `Drivers/` folder, then the
   datasheet or reference manual.

## Hardware

A person flashes, powers and tests the boards.

## Check

- The code builds for the exact part, or is reported as not built.
- Each HAL call that returns `HAL_StatusTypeDef` has its failure handled where the failure matters.
- Hardware behaviour is reported as untested until a person reports the result.
- Review with [firmware:review](../review/SKILL.md).

## Sources

[HAL driver](https://github.com/STMicroelectronics/stm32f4xx-hal-driver),
[device headers](https://github.com/STMicroelectronics/cmsis-device-f4),
[F411 datasheet](https://www.st.com/resource/en/datasheet/stm32f411ce.pdf),
[F401xB/C datasheet](https://www.st.com/resource/en/datasheet/stm32f401cc.pdf),
[F401xD/E datasheet](https://www.st.com/resource/en/datasheet/stm32f401ce.pdf),
[RM0383 (F411)](https://www.st.com/resource/en/reference_manual/rm0383-stm32f411xce-advanced-armbased-32bit-mcus-stmicroelectronics.pdf),
[RM0368 (F401)](https://www.st.com/resource/en/reference_manual/rm0368-stm32f401xbc-and-stm32f401xde-advanced-armbased-32bit-mcus-stmicroelectronics.pdf).

The C examples compile with `arm-none-eabi-gcc` against the HAL for F401xC, F401xE and F411xE, and the FreeRTOS
ones against ST's kernel and CMSIS-RTOS2 layer. The USB example is
checked against stand-in USB headers. All of them are untested on hardware.
