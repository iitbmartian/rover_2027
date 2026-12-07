---
name: stm32-change
description: >-
  Changes STM32 board code safely and hands over a bench test. Use to fix, add or port code for a wheel, wrist,
  base or gripper board under firmware/stm32.
---

# Change STM32 code

Follow [firmware:structure](../structure/SKILL.md). When behaviour, pins, ids or timings change, plan with
[plan:work](../../../plan/skills/work/SKILL.md) and wait for approval.

1. Say what is wrong or wanted, and how it will be seen on the bus or the board.
2. Make the smallest change, in own files or inside `USER CODE` blocks. If CAN is touched, follow
   [firmware:can-protocol](../can-protocol/SKILL.md).
3. Put new logic in files that run without hardware, and test it on the laptop, test first, with the
   [board tests](../../../../../src/tests/ros2/firmware/README.md) ([test:write](../../../test/skills/write/SKILL.md)).
4. <a id="check-the-change"></a>Check:
   - `cppcheck` on the own sources
   - `python3 .claude/skills/firmware/skills/review/scripts/scan.py <folder>`
   - a build of every project that shares a changed file (`arm-none-eabi-gcc` through the project's makefile, or
     STM32CubeIDE). Without a compiler, report the change as not built.
5. Sibling projects (one per wheel, for example): list the same change for each, or merge them into one project.
6. Take the change round the loop, then hand over a bench test.

## Loop

1. Build check: step 4 passes.
2. [firmware:review](../review/SKILL.md). Fix findings in this change, and report the others to the person.
3. [execute:review](../../../execute/skills/review/SKILL.md), by a fresh reviewer.
4. Bench test, run by a person.

A fix returns to 1, within the [loop limit](../../../repo/skills/start/references/loop.md#limit). A project that is
still to be built is built by the person before flashing. Then record lasting facts in the board's README or `docs/`.

## Hand over

A person flashes, powers and tests. Start the bench test with the warning:

> **Warning: new firmware can drive a motor unexpectedly.** The rover or a joint can move and cause injury or damage.
> Lift the wheels off the ground, unload other actuators and keep the power stop in reach.

Then give: how to flash, what to see in `candump`, and how to stop. Report hardware behaviour as untested until the
person reports the result. Commit and push when the person asks.
