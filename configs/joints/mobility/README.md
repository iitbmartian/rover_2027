# Wheel hardware values

Every value of the wheel joints is in this folder. Board settings stay in `configs/can/` and the
drive control settings in `configs/mobility/`.

| File | Holds | Written by |
|---|---|---|
| `wheels.yaml` | the node `wheel_joints`: topics, pacing, timeouts, the signs and scales of each joint, and per joint kind `steer` and `drive` the board motor, encoder counts per motor turn and gear ratio (a wheel that differs has `joints.<wheel>_<steer\|drive>.<key>`) | by hand |
| `calibration/sensors.yaml` | per wheel and motor: zero, signs, gear coupling, play, magnet harmonics, gyro scale, status | `rover calibrate sensors` |
| `calibration/filter.yaml` | the noise of the steering filter per wheel | `rover calibrate filter` |
| `calibration/runs.yaml` | how the two windows run: hold times, sweeps, record folder | by hand |

Counts per joint turn = counts per motor turn x gear ratio, unless a person wrote a
`counts_per_turn` for that wheel in `sensors.yaml` (0 means none). The drive has the 28 x 377.22 of
the wheel firmware. All values are live parameters of `wheel_joints`.

The simulator's motor model `rover_motors.yaml` keeps its own gear ratios; the test
`test_wheel_settings.py` fails when they and `wheels.yaml` differ by more than 0.1 %.

## Calibrating

`rover calibrate sensors` and `rover calibrate filter` read all three calibration files and write the first two, with
the comments kept ([steps](../../../src/hardware/joints/rover_joints/README.md#calibrate-a-wheel)). In `runs.yaml` the
filter `speeds` are shares of the filter `duty` (the Bench takes a duty, not a speed), so `[0.5, 0.75, 1.0]` with
`duty: 0.4` runs at 0.2, 0.3 and 0.4. The steering `duty` must be large enough to turn the wheel.

`limit_guard: true` in `wheels.yaml` cuts the steering duty into a pressed end stop. It needs each switch wired to its own
direction (`limit1` blocks the negative duty, `limit2` the positive): check it with the wheels lifted before the first
drive.
