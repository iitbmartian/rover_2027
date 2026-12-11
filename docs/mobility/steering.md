# Steering

`swerve_kinematics` turns a body command (`vx` forward, `vy` left, yaw rate) into a steering angle and a speed for each
of the four wheels, 100 times a second. It owns the steering modes. The maths is in `rover_drive_kinematics` and has no ROS.

![Each period: the gate, the command, the ramps, the body motion of the mode, the velocity of each wheel, the angle and the speed, then the publish.](diagrams/steering-step.svg)

1. While the e-stop is on, and after its release until a new zero command arrives, the wanted motion is zero.
   A zero in the first `release_settle` (0.2 s) after the release does not count: a teleop that has not heard the release
   still sends the zero of the stop.
2. A command older than `command_timeout` (0.5 s) counts as zero.
3. Speed ramps from standstill to `max_speed` in `speed_ramp_time` (1.2 s), yaw in `steer_ramp_time` (0.8 s) lock to lock.
4. The mode picks the body motion, below.
5. A wheel's velocity is the body velocity plus the yaw rate times the wheel's position. A wheel asked for less than
   `hold_epsilon` (1 mm/s) holds its angle and does not snap.
6. The wheel turns toward its angle at `max_wheel_turn_rate` (1.0 rad/s, the axis turns 1.63 at most), within the
   steering limit (90 deg).
7. The wheel speed is the part of the wanted velocity along where the wheel points now, divided by the wheel radius.
   A wheel still turning therefore pushes less, and the controller scales its target the same way.

## Modes

| Mode | Body motion |
|---|---|
| `ackermann` | `vx` and a yaw rate capped so the turn radius stays above `min_turn_radius` (0.8 m) |
| `crab` | `vx` and `vy`, no yaw. The length is clamped to `max_speed`, so a diagonal keeps its direction |
| `spot` | yaw only, up to `max_spin_rate` |
| `explicit` | one shared angle for all wheels, moved by the steering rate on `mobility/steer_rate_cmd`; entering it sweeps the wheels to straight |

The modes and what each axis means are defined once, in `configs/mobility/nodes/steering.yaml`. A mode is changed with the
service `mobility/set_steer_mode`, which refuses a name that is not offered and says why.

## Which way a wheel points

![In crab, a command with little forward counts as exactly sideways. The wheel can point along the wanted direction or against it and drive backwards. An angle past the steering limit counts only when nothing else is reachable. The nearest candidate wins.](diagrams/steer-fold.svg)

A wheel steers 90 deg either way, so every direction has two choices: the wheel points along it, or points against it
and drives backwards. The solver picks the one nearest to where the wheel is. An angle past the limit counts only when
no other is reachable.

A stick is never exactly sideways. After a full left in crab, a full right with a little forward on the stick puts
the reversed angle just past the limit. The wheel then turns 180 deg the long way, about 6 s, and the rover goes forward
on the way. `crab_lateral_snap` (0.1) prevents it. A crab command with less forward than 0.1 of its sideways
speed (about 6 deg from sideways) counts as exactly sideways, and its forward part is dropped. A command further from
sideways follows the stick. A larger value covers more of the stick. The replay and how to confirm it on the rover:
[drive_parameters](../hardware/drive_parameters.md#9-crab-full-stick-from-one-side-to-the-other).

## Start

The steering setpoints start from the measured angles once, so the wheels do not snap at start. This needs the angle of
all four wheels, and until then the setpoints start at 0 rad. Setpoints are published all the time. A wheel board that is
missing does not stop them: the controller handles that.

| Key | Value | Meaning |
|---|---|---|
| `update_rate` | 100 Hz | setpoints per second |
| `command_timeout` | 0.5 s | silence that counts as zero |
| `release_settle` | 0.2 s | a zero this soon after a release does not count |
| `speed_ramp_time`, `steer_ramp_time` | 1.2 s, 0.8 s | standstill to full speed, yaw lock to lock |
| `max_wheel_turn_rate` | 1.0 rad/s | how fast a steering setpoint moves |
| `crab_lateral_snap` | 0.1 | forward below this part of sideways is sideways |
| `seed_from_feedback` | true | start from the measured angles |

Package files and tests: [rover_drive_kinematics](../../src/controls/mobility/rover_drive_kinematics/README.md),
[rover_drive_control](../../src/controls/mobility/rover_drive_control/README.md).
