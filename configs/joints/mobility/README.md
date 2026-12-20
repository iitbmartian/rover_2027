# Wheel hardware values

Every value of the wheel joints is in this folder. Board settings stay in `configs/can/` and the
drive control settings in `configs/mobility/`.

| File | Holds | Written by |
|---|---|---|
| `wheels.yaml` | the node `wheel_joints`: topics, pacing, timeouts, the signs and scales of each joint, and per joint kind `steer` and `drive` the board motor, encoder counts per motor turn and gear ratio (a wheel that differs has `joints.<wheel>_<steer\|drive>.<key>`) | by hand |
| `calibration/sensors.yaml` | per wheel and motor: zero, signs, measured counts per turn, gear coupling, play, magnet harmonics, gyro scale, status | `rover calibrate sensors` |
| `calibration/filter.yaml` | the noise of the steering filter per wheel | `rover calibrate filter` |
| `calibration/runs.yaml` | how the two windows run: hold times, sweeps, record folder | by hand |

Counts per joint turn = counts per motor turn x gear ratio, unless `sensors.yaml` holds a measured
`counts_per_turn` for that wheel (0 means none). All values are live parameters of `wheel_joints`.

The simulator's motor model `rover_motors.yaml` keeps its own gear ratios; the test
`test_wheel_settings.py` fails when they and `wheels.yaml` differ by more than 0.1 %.
