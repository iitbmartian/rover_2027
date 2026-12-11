# Operator input

A stick or a key becomes `cmd_vel_teleop`, the lowest hop of the drive. `twist_mux` then passes it to
`swerve_kinematics` as `cmd_vel`. The joystick and the keyboard feed the same node, one at a time.

![A joy message is squared, passed through a deadband and expo, and checked against the dead man, a fresh joy message and the e-stop. The shaped value times the full value of the role is limited in rate and sent as cmd_vel_teleop.](diagrams/joystick-shaping.svg)

1. `square_stick` stretches a round stick into a square, so a full diagonal is full speed and full turn, as two keys.
2. `AxisShaper` removes the deadband (0.08 of full stick) and rescales the rest, then blends in expo (0.3, a cubic part).
   Small movements near the centre give small commands.
3. The command is zero while `joy` is older than `joy_timeout` (0.5 s), the dead man is not held (when one is required)
   or the e-stop is on. Letting go brakes at `stop_decel` (4 m/s2), harder than easing the stick back.
4. The shaped value times the role's full value gives the command: `max_speed` for speed, `max_yaw_rate` for yaw,
   `max_spin_rate` for spin. All come from `configs/mobility/limits.yaml`. `speed_scale` multiplies speed, yaw and spin.
5. A slew limiter keeps the change within `accel` 1.0 and `decel` 2.0 m/s2, and yaw within 2.0 rad/s2.

## What a full stick gives

The joystick drives the full range: a full stick is `max_speed` and `speed_scale` is 1.0. The scale buttons (RB, LB) are
switched off with `button_scale_up` and `button_scale_down` set to -1 in `devices/xbox.yaml`. Setting them to 5 and 4
gives them back, and `speed_scale` then starts as the context file says.

The keyboard keeps its scale keys, `+` and `-`, in steps of `speed_scale_step` (0.1).

Stick to speed, effort and the first part of the stick that a free wheel does not answer: the
[stick, speed and effort table](../hardware/drive_parameters.md#10-from-the-stick-to-the-wheel).

## Modes and what the stick means

`mobility/steer_modes` says what each axis means in the mode in use. The teleop holds no list of modes.

| Mode | Forward axis | Sideways axis | Turn axis |
|---|---|---|---|
| `ackermann` | speed | none | yaw (flips while reversing, as a car steers) |
| `crab` | speed | speed | none |
| `spot` | none | none | spin |
| `explicit` | speed | none | steering rate of all wheels |

The Back button steps to the next mode, the keys `1` to `4` pick one on the keyboard.

## The e-stop

A press only asks `rover_safety` through `safety/estop_request`. While the stop is on, the teleop sends zero all the time.
After a release the drive waits for a zero command, so a stick held through the stop does not drive. What follows the stop
is on the [stops](stops.md) page.

Controls, files and tests: [rover_teleop](../../src/controls/teleop/rover_teleop/README.md).
