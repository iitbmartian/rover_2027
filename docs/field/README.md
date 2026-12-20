# Field and bench tests

One tracked file per session beside this page, named `YYYY-MM-DD-<subject>.md`. The
[field:session](../../.claude/skills/field/skills/session/SKILL.md) skill writes the run sheet and the record.

## What a record holds

| Part | Content |
|---|---|
| Header | date, place, operator, others present, goal |
| Version | commit, uncommitted changes, firmware on each board |
| Setup | hardware connected, supports, supply, parameter files, limits |
| Hazards and stop | how motor power is cut, what the software stop reaches |
| Steps | action, expected result, reported result: pass, fail or not run |
| Calibration | value and unit, how measured, file and key |
| Captures | bags, CAN logs, video: name and where kept |
| Faults | impact, timeline, evidence, cause, next action |
| Untested lines | closed and still open |

Bags, logs and video stay outside git.

## Where the rover's facts are

| Fact | Home |
|---|---|
| checks before every rover test, steering zero, open hardware questions | [board firmware](../hardware/board-firmware.md#before-every-rover-test) |
| arm motor map and signs, gear ratios, arm zero offsets and limits | [boards.yaml](../../configs/arm/boards.yaml), `axes` of the same file for the ODrives |
| steering zeros, wheel signs | [sensors.yaml](../../configs/joints/mobility/calibration/sensors.yaml) (`magnet_zero`, `magnet_sign`, `quad_sign`) and [wheels.yaml](../../configs/joints/mobility/wheels.yaml) (`cmd_sign`, `read_sign`) |
| drive motor constants | [rover_motors.yaml](../../src/description/rover_description/config/rover_motors.yaml) |
| software brake and its reach | [rover_drive_control](../../src/controls/mobility/rover_drive_control/README.md#brake) |
| launch files | [rover_bringup](../../src/bringup/rover_bringup/README.md) |
