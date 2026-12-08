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
| checks before every rover test, steering zero, open hardware questions | [electronics interface](../../src/hardware/drive/rover_actuators/docs/INTERFACE.md) |
| untested on hardware: boards and arm | [rover_actuators](../../src/hardware/drive/rover_actuators/README.md#not-tested-on-hardware) |
| untested on hardware: bus, and CAN interface setup | [rover_can](../../src/hardware/bus/rover_can/README.md#not-tested-on-hardware) |
| motor and servo directions, gear ratios, arm zero offsets and limits | [directions.yaml](../../src/hardware/drive/rover_actuators/config/directions.yaml), [arm.yaml](../../src/hardware/drive/rover_actuators/config/arm.yaml) |
| sensor directions, steering offsets | [directions.yaml](../../src/hardware/drive/rover_sensors/config/directions.yaml), [real_drive.yaml](../../src/hardware/drive/rover_sensors/config/real_drive.yaml) |
| drive motor constants | [rover_motors.yaml](../../src/interfaces/rover_description/config/rover_motors.yaml) |
| software e-stop and its reach | [rover_drive_control](../../src/controls/mobility/rover_drive_control/README.md#e-stop) |
| launch files | [rover_bringup](../../src/bringup/rover_bringup/README.md) |
