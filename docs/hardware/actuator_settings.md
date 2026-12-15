# Actuator settings: stop guard and directions

Behaviour settings of the nodes of [rover_actuators](../../src/hardware/rover_actuators/README.md), set in its
`config/` folder. The page [actuators](actuators.md) describes the nodes.

## Stop guard of the arm

`wrist_actuator`, `base_actuator`, `gripper_actuator`, `shoulder_actuator` and `elbow_actuator` check every command
before a frame is made (`CommandGuard`, `NodeGuard`). All settings are in `config/arm.yaml`, in the section of each
class (`odrive_actuator` for both ODrives: the launch gives it to each under its own name), and a check is off at 0.

| Setting | Default | Does |
|---|---|---|
| `obey_brake` | `true` | while `safety/brake` is engaged every command is answered with a stop: motor power zero for the wrist, base and gripper motor (the gripper servo stays where it was), velocity zero on both ODrive axes (the motors stay powered, so the arm holds). `false`: the brake is not heard |
| `require_zero_after_stop` | `true` | after the start of the node, a brake or (ODrives) a lost board, a command that is not zero is refused (`refused`) until a zero command comes. A held stick does not start the arm by itself after a restart or a release: `arm_joint_control` of [rover_arm_control](../../src/controls/arm/rover_arm_control/README.md#safety) sends that zero once the operator's arm input is at rest. A zero command is always obeyed. A position command is never zero: a zero velocity command has to come first. `false`: sent at once |
| `pause_as_zero` | `0` s | above 0, two commands more than that many seconds apart also end the wait for a zero. `0`: off, so a pause never counts as a zero. The arm keeps it off, because a stick held through a quiet spell is still held |
| `max_command_age` | `0.5` s | a non zero command whose stamp is older is refused and counted in `refused`. No stamp (0) is accepted, a zero command is always obeyed. `0`: off |
| `command_depth` | `1` | only the newest command is kept: a node that was frozen takes one command, not ten old ones |
| `<board>.max_velocity` (`odrive_actuator`) | `0` | of each axis (`shoulder` or `elbow`, read by that board's node), rad/s at the joint: a velocity (or the feed forward of a position command) above it either way is refused. `0`: no limit |
| `<board>.min_position`, `<board>.max_position` (`odrive_actuator`) | `0` | of each axis, rad: a position outside is refused. No limit for an axis unless `max_position` is above `min_position` |

Every setting above is read with no default in the code: the settings files give it, and a node that lacks one
stops and names it. `brake_topic` (`safety/brake`) is in the same sections. The guard keeps the last brake state
it heard, and before the first message the brake counts as released. So the arm moves while the `brake` node is
down.

The wheel actuator nodes (`fr_actuator`, ...) have the same guard, with their settings in the `wheel_actuator` section
of `config/wheels.yaml`, and there `obey_brake` is `false`: it hears no brake and makes no subscription. The wheels hold still against a
brake by braking with the motors: `drive_actuator` follows `safety/brake` and `can/health`, passes the braking
effort of the controller while `brake_hold` is `true`, and the wheel node sends that duty on. On the real rover
`brake_hold` is `false` in `wheel_controller` and `drive_actuator` (`configs/mobility/targets/real_drive.yaml`):
a brake gives every motor zero duty, and only the motor driver's own braking at zero duty resists rolling. With `obey_brake`
`true` the node would replace it by a zero duty for every board, and the rover could roll. In `wheels.yaml` `require_zero_after_stop` is `false` and
`max_command_age` is `0`, so the wheels take the newest command at once.

## Directions and swaps

Every two way choice about what is sent is a `true` or `false` in `config/directions.yaml`; what is read has its
own file, `rover_sensors/config/directions.yaml`, and the two sides are set independently. Change the file and
restart.

| Node | Setting | `true` |
|---|---|---|
| `wrist_actuator` | `vel_l.invert`, `vel_r.invert` | that command's motor turns the other way |
| `base_actuator` | `velocity.invert`, `velocity_2.invert` | the same |
| `wrist_actuator`, `base_actuator` | `swap_motors` | each command goes to the other motor's bytes; its `invert` goes with it |
| `gripper_actuator` | `motor.invert` (is `true`: the firmware calls byte 0 forward) | a positive command sends direction byte 0 |
| `gripper_actuator` | `servo.invert` | -1 sends `command.servo.max_value`, 1 `min_value` |
| `odrive_actuator` (both ODrive nodes; each reads its own board's) | `shoulder.invert`, `elbow.invert` | that axis turns the other way |

The old settings (`joints.<joint>.cmd_sign`, `command.<motor>.positive_direction`, `directions` of the ODrives,
a servo `min_value` above `max_value`) stop the node with a message. Which wheel is which board is its
`node_id`, and the wheel motor directions are set in the board's firmware (`configs/boards/`).

### Wheel signs

The drive stack's convention: a drive joint is positive when it moves the rover forward (the side the arm faces),
and a steering joint is positive anticlockwise, seen from above. Each wheel is brought to it in two places, set
independently:

| Side | File | Setting | Effect |
|---|---|---|---|
| sent | `rover_actuators/config/directions.yaml` | `<wheel>_actuator`: `drive.invert`, `steer.invert` | `true`: that motor gets the opposite duty |
| read | `rover_sensors/config/directions.yaml` | `drive_sensor`: `joints.<wheel>_<drive or steer>.sign` | `-1.0`: the speed and wheel angle, or the steering angle and rate, are reversed |

Both apply on top of the signs in the board firmware (`configs/boards/`) and need only a restart. Fix the
reading sign first: with a wrong reading, the control loop pushes the wheel the wrong way however the duty is set.

Values found on the rover (drive / steer):

| Wheel | `invert` (sent) | `sign` (read) |
|---|---|---|
| fr | false / true | -1 / -1 |
| fl | true / true | 1 / -1 |
| br | false / false | -1 / 1 |
| bl | true / false | 1 / 1 |

**Warning, steering.** A wheel board stops the motor at a limit switch and blocks that direction only. A motor
or sensor wired the wrong way drives the wheel into that switch. After any change: wheels off the ground,
hardware e-stop in reach, turn one wheel by hand and check that its angle counts up to the left, then give one
small steering command and check that the wheel stops at the target.
