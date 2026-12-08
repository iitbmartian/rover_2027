---
name: structure
description: >-
  Layout and safety rules for board code: timeouts, safe states, CubeMX regeneration, secrets. Use when board
  code is written or moved, or "where under firmware/".
---

# Board code: layout and behaviour

## Where things go

Folders, hardware-free logic, the configuration header and CubeMX file ownership are in
[code:structure, firmware](../../../code/skills/structure/references/firmware.md). Read it first.

Board values follow the
[configuration form](../../../code/skills/structure/references/firmware.md#configuration). Update the header and the
board's YAML file together.

## Behaviour

**Warning: a board that keeps its last output keeps the motor running.** The rover or a joint moves after the
commands stop. Give every actuator a command timeout, checked in the main loop, that stops it.

| Situation | Required behaviour |
|---|---|
| power up, reset | every actuator stays still, with test spins left out of start up |
| commands stop | the command timeout puts the actuator in its safe state |
| bus, link or sensor lost, or its start fails | the board retries |
| main loop | runs freely: `HAL_Delay`/`delay` only during start up, a time limit on every `while` |
| interrupt | sets a flag or copies data, then returns |
| variable shared with an interrupt | `volatile`, read as a whole |
| value on its way to a motor | frame length, range and direction are checked first |
| reading sent out | stated scale and byte order, every byte of a wide value sent |

## CubeMX

Own code goes between `USER CODE BEGIN` and `USER CODE END`, or in own files, so regenerating keeps it. Change
pins and timers in the `.ioc`, then regenerate, so that the `.ioc` and the generated settings agree.

## Secrets and hardware

- Keep Wi-Fi passwords, keys and personal details outside the code and git.
- A person flashes, powers and tests the boards.

## Check

Review the result with [firmware:review](../review/SKILL.md).
