---
name: esp32
description: >-
  Offline knowledge for writing and debugging classic ESP32 (WROOM, DevKit) code on the Arduino core with
  arduino-cli or PlatformIO: pins, ADC, PWM, timers, UART, I2C, SPI, CAN (TWAI), FreeRTOS, Wi-Fi, ESP-NOW, OTA,
  storage, sleep, libraries, build errors, crashes and resets. Use when ESP32 code is written, explained or
  debugged, or an ESP32 API, pin or panic message is in question.
---

# ESP32 with the Arduino core

## Version

The references describe the classic ESP32 on Arduino-ESP32 **core 3.3.x** (built on ESP-IDF 5.5). Notes marked
"2.x" give the older form. Core 4.0 (ESP-IDF 6.1) is also released and reworks the Bluetooth libraries, so check
its release notes before moving a project to it.

Read the project's pinned version first (`sketch.yaml` or `platformio.ini`), and write for that version. Much code
found online is 2.x.

## Pick the reference

| Task | Read |
|---|---|
| new project, build, upload, versions, partitions | [project-build](references/project-build.md) |
| pin choice, GPIO, interrupts, ADC, DAC, touch, PWM, timers | [pins](references/pins.md) |
| UART, I2C, SPI, CAN | [buses](references/buses.md) |
| tasks, queues, mutexes, ISRs, watchdogs, timing | [concurrency](references/concurrency.md) |
| Wi-Fi, UDP, TCP, OTA, ESP-NOW, BLE | [wireless](references/wireless.md) |
| saved settings, files, sleep, brownout | [storage-power](references/storage-power.md) |
| sensor, servo or motor library | [libraries](references/libraries.md) |
| crash, reset, hang, build or upload failure | [debugging](references/debugging.md) |

## Rules kept elsewhere

| Subject | Home |
|---|---|
| timeouts, safe states, secrets, who touches hardware | [firmware:structure](../structure/SKILL.md) |
| folders, hardware-free logic, settings header | [code:structure, firmware](../../../code/skills/structure/references/firmware.md) |
| steps for a change and the bench test hand-over | [firmware:esp32-change](../esp32-change/SKILL.md) |
| CAN ids, frame layouts and scales | [firmware:can-protocol](../can-protocol/SKILL.md) |
| reviewing for faults | [firmware:review](../review/SKILL.md) |

## Code shape

Follow [code:principles, object-oriented design](../../../code/skills/principles/references/oop.md). In sketches:

- Each device, bus, task and sensor is a class. Values that travel together are a struct.
- The constructor stores settings, and `begin()` touches hardware: global objects are built before the core starts.
- `setup()`, `loop()`, ISRs, task entry functions and library callbacks hand over to an object.

## Steps

1. Find the core version, board and library versions in the project.
2. Check every pin against [pins](references/pins.md) before using it.
3. Write the code from the matching reference.
4. Build with `arduino-cli compile` or `pio run`. A person flashes, powers and tests.

## Check

- The build ran, or the report says the code is uncompiled.
- Behaviour on hardware is reported as untested until a person reports the result.
- An API absent from the references is checked in the installed core's headers
  (`<Arduino15>/packages/esp32/hardware/esp32/<version>/`), which are available offline.
