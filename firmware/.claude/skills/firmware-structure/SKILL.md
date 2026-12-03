---
name: firmware-structure
description: Rules for how microcontroller code in firmware/ is organised and behaves, for STM32 and ESP32 boards. Use this whenever board code is written, changed, moved in or reviewed, or when the user asks where something belongs in firmware/.
---

# firmware-structure

## Where things go
- One folder per board under `firmware/stm32/` or `firmware/esp32/`, named after the board's job, not the chip alone.
- Boards that differ only in an id share one project, with the id chosen at build time.
- Logic that needs no hardware (parsing a frame, limits, timeouts) goes in its own `.c/.h` or `.cpp/.h`, so it can
  be tested on a laptop. The hardware code calls it.
- Numbers that someone may change (ids, periods, timeouts, pins, limits) are in one header per board, named, with
  the unit in the name or a comment. No bare numbers in the logic.

## How a board behaves
- **Commands stop, motors stop.** Every actuator has a command timeout, checked in the main loop.
- Nothing moves at power up or reset. No test spins.
- A lost bus, link or sensor is retried; a failed start is retried too.
- The main loop never waits: no `HAL_Delay`/`delay` after start up, no `while` without a time limit.
- Interrupts set a flag or copy data, and leave. Shared variables are `volatile` and read as a whole.
- Values are checked before they reach a motor: length of the frame, range, direction.
- Every reading sent has a stated scale and byte order. Never send only the low byte of a larger value.

## STM32 with CubeMX
- Own code goes only between `USER CODE BEGIN` and `USER CODE END`, or in own files, so regenerating keeps it.
- Change pins and timers in the `.ioc`, then regenerate. Never edit generated settings by hand alone.

## Never
- Wi-Fi passwords, keys or personal details in code or git.
- Flashing or powering hardware on your own: a person does that.
