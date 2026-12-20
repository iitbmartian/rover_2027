# firmware skills

STM32 and ESP32 board code, its CAN frames, and the ODrive S1 motor controller. A person flashes, powers and tests every board.

Back to the [skill index](../../../CLAUDE.md#skills).

| Skill | Instructions |
|---|---|
| [firmware:structure](#firmwarestructure) | [SKILL.md](skills/structure/SKILL.md) |
| [firmware:review](#firmwarereview) | [SKILL.md](skills/review/SKILL.md) |
| [firmware:can-protocol](#firmwarecan-protocol) | [SKILL.md](skills/can-protocol/SKILL.md) |
| [firmware:stm32-change](#firmwarestm32-change) | [SKILL.md](skills/stm32-change/SKILL.md) |
| [firmware:esp32-change](#firmwareesp32-change) | [SKILL.md](skills/esp32-change/SKILL.md) |
| [firmware:stm32](#firmwarestm32) | [SKILL.md](skills/stm32/SKILL.md) |
| [firmware:esp32](#firmwareesp32) | [SKILL.md](skills/esp32/SKILL.md) |
| [firmware:odrive-s1](#firmwareodrive-s1) | [SKILL.md](skills/odrive-s1/SKILL.md) |

## firmware:structure

Sets layout and safe behaviour for board code: command timeouts, safe states, CubeMX and secrets.

**When:** Board code is written or moved, or "where under `firmware/`".

**Steps**

1. Read [code:structure, firmware](../code/skills/structure/references/firmware.md).
2. Name each number with its unit in the settings header.
3. Give every actuator a command timeout and a still start.
4. Review with `firmware:review`.

**The person:** Flashes, powers and tests the boards.

**Outputs:** Board code that stops its actuators when commands stop.

## firmware:review

Finds faults in STM32 or ESP32 code, with file and line. Read only.

**When:** Before board code is trusted on the rover.

**Steps**

1. Run the scan and `cppcheck`.
2. Check CAN use with `firmware:can-protocol`.
3. Read the main loop, interrupts and command handlers against the fault table.
4. Report severity, `file:line`, effect, how to show it and a fix.

**The person:** Asks for fixes after the report, and confirms what needs hardware.

**Outputs:** A findings table, each marked as read, run or in need of hardware.

| File | Open it |
|---|---|
| [scan.py](skills/review/scripts/scan.py) | first, for passwords written in code and for delays |

## firmware:can-protocol

Keeps CAN ids, frame layouts, scales and periods equal in firmware and ROS YAML.

**When:** A frame, node id or heartbeat changes, or board data is ignored or wrong.

**Steps**

1. List ids with `can_ids.py`.
2. Compare each frame's bytes, scale, period and behaviour when it stops.
3. Table the differences and change both sides together.
4. Test with firmware bytes and a fake board on `vcan0`.

**The person:** Confirms frames from a real board with `candump`.

**Outputs:** A difference table, matching code and YAML, and a test.

| File | Open it |
|---|---|
| [can_ids.py](skills/can-protocol/scripts/can_ids.py) | to compare each project's ids with `configs/can/boards.yaml` |

## firmware:stm32-change

Changes STM32 board code safely and hands over a bench test.

**When:** A fix, addition or port under `firmware/stm32`.

**Steps**

1. Plan with `plan:work` when behaviour, pins, ids or timings change.
2. Make the smallest change in own files or `USER CODE` blocks.
3. Check with `cppcheck`, the scan and a build of every affected project.
4. Run `firmware:review`, then `execute:review`.

**The person:** Approves the plan, flashes the board and reports the bench test.

**Outputs:** The change, its build result and a bench test that starts with the warning.

## firmware:esp32-change

Changes ESP32 board code safely and hands over a bench test.

**When:** A fix or addition under `firmware/esp32`.

**Steps**

1. Plan with `plan:work` when behaviour, pins or messages change.
2. Write down the messages and change both ends together.
3. Keep the loop running through link loss, and keep secrets in `secrets.h`.
4. Check with the scan, `cppcheck` and a build, then run both reviews.

**The person:** Approves the plan, flashes the board and reports the bench test.

**Outputs:** The change, its build result and a bench test that starts with the warning.

## firmware:stm32

Chip knowledge for STM32F401 and F411 Black Pill boards with CubeMX and HAL. These chips need an external controller
for CAN.

**When:** STM32 code is written or explained, a peripheral is configured, or a board misbehaves.

**Steps**

1. Identify the part from the chip or the `.ioc`.
2. Open the reference for the task.
3. Take pins and handles from the project's own files.
4. Build for the exact part and review.

**The person:** Flashes, powers and tests; is asked before a project moves to C++.

**Outputs:** Code built for the part, or reported as unbuilt.

| File | Open it |
|---|---|
| [board.md](skills/stm32/references/board.md) | for chip limits, pinout, boot, DFU and SWD |
| [project.md](skills/stm32/references/project.md) | for CubeMX, clocks, `USER CODE` and building |
| [gpio-interrupts.md](skills/stm32/references/gpio-interrupts.md) | for pins, EXTI, priorities and debouncing |
| [timers.md](skills/stm32/references/timers.md) | for PWM, encoders, input capture and time base |
| [adc-dma.md](skills/stm32/references/adc-dma.md) | for analog inputs and DMA |
| [buses.md](skills/stm32/references/buses.md) | for UART, I2C, SPI and USB CDC |
| [can-controller.md](skills/stm32/references/can-controller.md) | for CAN through an MCP2515 |
| [reliability.md](skills/stm32/references/reliability.md) | for the loop, watchdog, safe state and shared data |
| [debugging.md](skills/stm32/references/debugging.md) | for flashing, breakpoints, HardFault and symptoms |

## firmware:esp32

Offline knowledge for the classic ESP32 on the Arduino core 3.3.x with arduino-cli or PlatformIO.

**When:** ESP32 code is written, explained or debugged, or a pin, API or panic message is in question.

**Steps**

1. Read the project's pinned core, board and library versions.
2. Check every pin.
3. Write from the matching reference.
4. Build; report uncompiled code as such.

**The person:** Flashes, powers and tests.

**Outputs:** Code for the pinned version, with hardware behaviour reported as untested.

| File | Open it |
|---|---|
| [project-build.md](skills/esp32/references/project-build.md) | for a new project, build, upload, versions and partitions |
| [pins.md](skills/esp32/references/pins.md) | for pin choice, interrupts, ADC, PWM and timers |
| [buses.md](skills/esp32/references/buses.md) | for UART, I2C, SPI and CAN (TWAI) |
| [concurrency.md](skills/esp32/references/concurrency.md) | for tasks, queues, ISRs, watchdogs and timing |
| [wireless.md](skills/esp32/references/wireless.md) | for Wi-Fi, UDP, TCP, OTA, ESP-NOW and BLE |
| [storage-power.md](skills/esp32/references/storage-power.md) | for saved settings, files, sleep and brownout |
| [libraries.md](skills/esp32/references/libraries.md) | before adding a sensor, servo or motor library |
| [debugging.md](skills/esp32/references/debugging.md) | for a crash, reset, hang, build or upload failure |

## firmware:odrive-s1

ODrive S1 knowledge for firmware and Python package 0.6.11: wiring, setup, CANSimple, control, homing and errors.

**When:** An ODrive is wired, configured, commanded over CAN or USB, refuses closed loop or reports an error.

**Steps**

1. Read the firmware version, motor, encoder and gear ratio.
2. Open the reference for the task.
3. Set limits, calibrate, save, then try velocity mode before position mode.
4. Test host code against a fake axis.

**The person:** Wires, powers, calibrates and runs the axis, with the joint supported.

**Outputs:** Settings or code for the version in use, with hardware behaviour reported as untested.

| File | Open it |
|---|---|
| [hardware.md](skills/odrive-s1/references/hardware.md) | for ratings, power, connectors, CAN wiring and encoders |
| [setup.md](skills/odrive-s1/references/setup.md) | for the Python package, configuration, calibration and backup |
| [can.md](skills/odrive-s1/references/can.md) | for frames, node ids, bus load and the watchdog |
| [control.md](skills/odrive-s1/references/control.md) | for modes, gear ratio, zero, homing, limits and tuning |
| [debugging.md](skills/odrive-s1/references/debugging.md) | for error bits, procedure results and symptoms |
