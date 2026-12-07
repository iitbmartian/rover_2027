---
name: esp32-change
description: >-
  Changes ESP32 code under firmware/esp32 safely (Wi-Fi, sensors, servos, biobox) and hands over a bench test.
  Use to fix, add or write ESP32 board code.
---

# Change ESP32 code

Follow [firmware:structure](../structure/SKILL.md). When behaviour, pins or messages change, plan with
[plan:work](../../../plan/skills/work/SKILL.md) and wait for approval.

## Messages

Write down the messages between the board and the computer (names, units, rate) before changing them. Change both
ends together.

## Link loss and timing

- The link will drop. Reconnect without blocking, and put actuators in a safe state when commands stop.
- Time work in `loop()` with `millis()` timers, so that it returns without waiting.
- Feed the watchdog from real progress. A timer would keep feeding it while the program is stuck.
- Read the Wi-Fi name and password from `secrets.h`, which git ignores (confirm with `git check-ignore`). Keep
  `secrets.example.h` up to date.

## Check

- `python3 .claude/skills/firmware/skills/review/scripts/scan.py <folder>`
- `cppcheck` on the own sources
- a build with `arduino-cli` or PlatformIO, library versions pinned in the project. If nothing could be built, say so.
- the messages, tested on the laptop against a stand-in for the board

The [board tests](../../../../../src/tests/ros2/firmware/README.md) check the messages and the build. Write them first
([test:write](../../../test/skills/write/SKILL.md)).

## Loop

1. Build check: the Check list passes. ROS code at the computer end also takes
   [execute:verify](../../../execute/skills/verify/SKILL.md).
2. [firmware:review](../review/SKILL.md). Fix findings in this change, and report the others to the person.
3. [execute:review](../../../execute/skills/review/SKILL.md), by a fresh reviewer.
4. Bench test, run by a person.

A fix returns to 1, within the [loop limit](../../../repo/skills/start/references/loop.md#limit). A project that is
still to be built is built by the person before flashing. Then record lasting facts in the board's README or `docs/`.

## Hand over

A person flashes, powers and tests. Start the bench test with the warning:

> **Warning: new firmware can move a servo or motor unexpectedly.** It can pinch fingers or damage the mechanism.
> Keep hands and loose parts clear, and keep the power switch in reach.

Then give: how to flash, what to see on the serial port, and what happens when Wi-Fi is cut. Report hardware
behaviour as untested until the person reports the result. Commit and push when the person asks.
