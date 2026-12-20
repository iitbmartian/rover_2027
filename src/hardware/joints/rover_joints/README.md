# rover_joints

The joints of the real rover's wheels: it turns what the four wheel boards report (counts, magnet angle, gyro, limit
switches) into the eight joints `fl_steer` to `br_drive`, and turns the efforts of the drive into duties for the boards.
It also holds the two calibration windows. It sits in `hardware/joints`, below `rover_drive_control` and above
`rover_can_boards`. The drive stack sees no board. A simulator takes the place of this package with its own adapter
(see [targets](../../../../docs/structure/targets.md)).

| Node or command | Does |
|---|---|
| `wheel_joints` | efforts in, duties out; board states in, `mobility/joint_states` and `mobility/joint_health` out |
| `calibrate_sensors` | the sensor window, started by `rover calibrate sensors` |
| `calibrate_filter` | the filter window, started by `rover calibrate filter` |

Topics, types and QoS are in [`contract.yaml`](contract.yaml). All values are in
[`configs/joints/mobility`](../../../../configs/joints/mobility/README.md).

## Run

```bash
ros2 launch rover_bringup hardware.launch.py     # with the buses, the boards and the Bench
ros2 launch rover_joints joints.launch.py        # wheel_joints alone, when the board nodes run already
```

It loads `wheels.yaml`, `sensors.yaml` and `filter.yaml` of `configs/joints/mobility`, then the files of `params:=`.

## What `wheel_joints` does

- Counts per turn are `encoder_counts_per_motor_turn x gear_ratio`, unless `sensors.yaml` holds a measured value.
- Speeds come from the unwrapped counts (`common/count_unwrap.py`), never from the board's own speed.
- The drive speed of the two boards that report it is an average weighted by the board time that passed, not by the
  number of frames (`wheels/drive/speed_average.py`).
- A position is never averaged: the steering angle is one filtered value per wheel (`wheels/steering/steer_filter.py`:
  magnet, encoder and gyro in a two-state Kalman filter with a play band).
- The steering angle is continuous (`continuous_angle.py`): it goes past 180 deg as 190 deg and does not wrap to
  -170 deg. A wrapped angle makes the controller turn the other way and drive the wheel into its end stop. A short
  dropout of the board or the magnet keeps the turn. A start of the node cannot know the turn and takes the angle
  within 180 deg of the front.
- `joint_states` goes out only when all four steering joints are usable, so the controller never steers on three
  wheels and a guess.
- `joint_health` goes out every cycle, with a row per joint and the reasons a joint is not usable, in a fixed order
  (`rover_drive_joints/health/joint_reasons.py`). A pressed end stop is named before the calibration warnings.
- A steering zero that was not measured is reported as unverified, because a wheel far from straight and a wrong zero
  look the same.

### End stops

The STM32 firmware already cuts the steering motor in the direction of a pressed limit switch. `LimitGuard`
(`wheels/steering/limit_guard.py`) does the same in ROS and nothing more: with `limit_guard: true` in `wheels.yaml`, a
pressed `limit1` cuts the negative steering duty and a pressed `limit2` the positive one, and the joint health row says
so. It does not stop the wheel, move it back or latch.

**This depends on each switch being wired to its own direction.** Check it once with the wheels lifted: press each switch
by hand while a small steering effort runs, and see the duty cut in `joint_health` on the matching side. If a wheel is
wired the other way, set `limit_guard: false` for it until it is rewired.

## Calibrate a wheel

Both windows run the motor through the Bench action `bench/run` (never around the command mux), so the brake, the
timeouts and the board's own limits stay in force. Lift the wheel, start `hardware.launch.py` and the
brake (`ros2 launch rover_teleop teleop.launch.py input:=none`), and keep a hand near the power cut.

```bash
rover calibrate sensors --wheel fr    # steps, in this order
rover calibrate filter --wheel fr
```

**Sensor window.** Pick the wheel, then work down the steps. The steering zero comes first, and the signs, the sweep and
the harmonics stay locked until it is done. A step shows the old and the new value; Save writes `sensors.yaml` (comments
and order kept) and pushes the values to the running `wheel_joints`.

1. Zero: point the wheel straight ahead, press Take. Check it with a straight edge, then drive a metre.
2. Signs: the steering and the drive turn a little each way; the sign of each sensor and motor is read from the counts.
3. Steering sweep: the steering goes end to end and back with the drive still. It gives the magnet's error (harmonics),
   the play (backlash), the gear coupling and the scale of the rate sensor.
4. Drive counts per turn: mark the wheel, turn it by hand for the turns shown, press Done.

**Filter window.** Steps: at rest (`rest_seconds` of the noise of the encoder, the magnet and the rate), moving, fit. The moving recording runs (back and forth at each speed share of `duty` in `runs.yaml`). Fit searches the process noise on a grid
and replays the filter with the encoder left out, so the encoder judges the angle. Five sliders replay a recording
live; Load recordings opens recordings of an earlier session. Save writes `filter.yaml` and pushes it live.

Without a display or ROS the sessions, steps, saving and fits still run in tests on synthetic recordings (known noise and
known magnet error).

## Where things are

| To change | Look in |
|---|---|
| clocks, unwrap, rates and gates shared by the wheel code | `common/` |
| the node, one wheel's estimation, the board links | `wheels/` |
| the drive speed | `wheels/drive/` |
| the steering filter, play, agreement check, continuous angle, end stops | `wheels/steering/` |
| live parameters and their checks | `wheels/parameters/` |
| the calibration numbers and the magnet harmonics | `calibration/` |
| the fits of the sensor window and of the filter window | `calibration/fits/`, `calibration/filter/` |
| recording, saving and running a wheel by hand | `calibration/samples/`, `calibration/session/` |
| the window base, its widgets, the ROS side and the two windows | `window/` |

## Test

```bash
rover test unit rover_joints
rover test ros2 rover_drive_control rover_fakes
```

Suites: `src/tests/unit/hardware/joints/rover_joints` (pure Python, windows offscreen where Qt exists, else skipped) and
`src/tests/ros2/controls/mobility/rover_drive_control` (`wheel_joints` with the fake boards) and
`src/tests/ros2/support/rover_fakes`.
