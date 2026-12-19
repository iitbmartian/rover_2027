# rover_drive_control

The drive stack of the four wheel steer rover. The same nodes run on every target; only the
adapter and its settings file differ.

```
cmd_vel, steer_rate_cmd -> swerve_kinematics -> wheel_controller (8 PIDs) -> effort_cmd -> adapter -> motors
                                                      ^------------- wheel_feedback ----------'
```

Ownership: the board nodes of [rover_can_boards](../../../hardware/can/rover_can_boards/README.md) only decode and
encode with the protocol's own scaling. `wheel_boards` owns the mobility physics and safety of the wheel boards: deadband,
maximum duty, start and stop effort, send pacing, the effort timeout, the health gate, which motor steers and which
drives, and the sign of each wheel's duty (`cmd_sign`). `configs/can/boards.yaml` holds board facts only.

## Usage

    ros2 launch rover_bringup mobility.launch.py domain:=real input:=joy    # the controls of the real rover; hardware.launch.py starts its boards
    ros2 launch rover_fakes mock.launch.py input:=keyboard                           # the mock target, no hardware
    ros2 topic echo hw/fr/controls_command                                            # the duties sent to a wheel board (real rover)
    ros2 topic echo hw/fr/health                                                      # whether a wheel board is ready
    ros2 topic echo mobility/state                                                    # the drive state and its reason

## What all

| Node | Does |
|---|---|
| `swerve_kinematics` | body motion, steering mode and steering rate to wheel angles and speeds |
| `wheel_controller` | the eight loops, brake and stale input checks, `mobility/state` |
| `wheel_odometry` | body motion from the wheels, for checks and tests; publishes `odom` to `base_footprint` where no state estimator runs |
| `wheel_boards` | efforts to the duties of the wheel boards (`hw/<w>/command`, deadband, max duty, hysteresis, pacing, brake, board health), and board states to `mobility/wheel_feedback` and `mobility/joint_states`; its values are the `wheel_boards` block of the target's file |
| `model_joints` | `joint_states` under the robot model's names; started by `rover_bringup` on every target, here with `model:=true` |
| `mobility_health` | for debugging: whether data comes from every wheel and commands go to every wheel, on `mobility/health`; started with `health:=true` |

Below this package, the real rover runs the board nodes of `rover_can_boards`, and the simulators run the board emulators of `rover_gazebo`, `rover_unity` and `rover_fakes`, all on `hw/<wheel>/*`. This package's nodes alone:
`ros2 launch rover_drive_control mobility_nodes.launch.py` (`nodes:=` picks some, `model:=true` adds `model_joints`, `health:=true` adds `mobility_health`). A whole target is started by
`rover_bringup mobility.launch.py`.

## Where things are

| Folder or file | Holds |
|---|---|
| `steering/` | kinematics node, the mode registry and mode switch, command gate and timeouts, explicit mode's steering rate |
| `loops/` | controller node, the eight loops, safety states, loop inputs |
| `pid/` | one loop and its gains |
| `outputs/` | effort, remote loop settings and enable, diagnostics, drive state |
| `odometry/` | odometry node and pose integration |
| `boards/` | `wheel_boards` node, `WheelMap` (which motor steers and drives), `SendPacer`, `WheelTrack`, `RateWindow`, `BoardGate` |
| `estimation/` | plain classes `WheelTrack` runs on the raw sensor frames of the wheel boards: `BoardClock` (sample time from the 6 bit board time), `CountUnwrap` (continuous counts), `SteerFilter` (the steering angle Kalman filter, in rad, ported from the board's `steer_filter.c`), `DriveCounter` (wheel angle and speed) |
| `model/` | model joint node and its name map |
| `health/` | health node, diagnostic rows and their publishing; `health/rules/` holds the arrival log, the drive and wheel health rules, the verdict and the limits |
| `settings.py` | required parameters, and where each node's file and the names are (`PackageFiles`) |
| `config/` | `model.yaml` and `names.yaml`; the tuned `steering.yaml`, `loops.yaml`, `odometry.yaml`, `health.yaml` are in `configs/mobility/nodes/` |

| Topic | Type | Direction | Holds |
|---|---|---|---|
| `mobility/effort_cmd` | `sensor_msgs/JointState` | in | effort -1 to 1 of each of the eight joints, from `wheel_controller` |
| `hw/<w>/state` | `rover_msgs/Stm32BoardState` | in | per wheel `fr`, `fl`, `br`, `bl`: `motor1.angle` (steering, rad), `motor2.velocity` (wheel, rad/s), the sample time |
| `hw/<w>/health` | `rover_msgs/BoardHeartbeat` | in | a wheel counts and is commanded only while its newest report is ready |
| `hw/<w>/command` | `rover_msgs/Stm32BoardCommand` | out | duty of `motor1` (steering) and `motor2` (drive), signed and scaled; the board node encodes it as it is. On the real rover `real_drive.yaml` names it `hw/<w>/controls_command`, an input of the board node's command mux |
| `mobility/wheel_feedback`, `mobility/joint_states` | `WheelFeedback`, `JointState` | out | the board states of the four wheels |

## Steering modes

`cmd_vel` means body motion in every mode; in `explicit` mode `linear.x` drives and `mobility/steer_rate_cmd` (`Float64`, rad/s, left positive) turns all four wheels. Each counts as zero after `command_timeout`.

The modes are defined once, in `configs/mobility/nodes/steering.yaml` (`modes`, `mode_map`, and `mode` for the one at start). No other
package carries a list of modes.

| Name | Type | Use |
|---|---|---|
| `mobility/set_steer_mode` | `rover_msgs/srv/SetSteerMode` | service of `swerve_kinematics`: `mode` in, `success` and `message` out. An unknown name is refused with the reason and the mode stays |
| `mobility/steer_mode` | `std_msgs/String`, latched | the mode in use, at start and at every change; `wheel_controller`, Unity and diagnostics follow it |
| `mobility/steer_modes` | `rover_msgs/msg/SteerModes`, latched | the modes in operator order, and per mode what linear x, linear y and angular z mean: `speed`, `yaw`, `spin`, `aim` (a steering rate) or `none` |

A front end learns the modes from `mobility/steer_modes` and asks for one through the service, as `rover_teleop` does.

## Drive state

`wheel_controller` publishes `rover_msgs/DriveStatus` on `mobility/state` (latched, at every change and at
`state_rate`): the state, the brake, the steering mode in use and the reason. While wheels have old feedback the reason
names them, as `fl: no feedback for 0.4 s`. Each state is the message constant of its name in capitals, as `brake_cut`
is `BRAKE_CUT`.

<p align="center"><img src="diagrams/drive_state.svg" alt="The brake, feedback age and setpoint age decide the drive state"></p>

## Safety

The drive runs whenever the brake is released and its inputs are fresh. It holds the wheels still on a brake, judges
feedback per wheel (a stale wheel gets zero effort and a warning that the log repeats at most every
`stale_log_period`, the others keep driving; a wheel that never reported is not logged), waits for a zero command after
a release and holds the wheels when the setpoints go stale. The rules, the `remote: true` behaviour and the
states are in [docs/SAFETY.md](docs/SAFETY.md). The brake is software only.

## Brake and operator input

The `brake` node is in [rover_safety](../../safety/rover_safety/README.md): it serves `safety/brake_request`
(`std_srvs/srv/SetBool`, true stops, false releases) and publishes `safety/brake`. It starts released, and only a
person engages it. The drive keeps the last `safety/brake` state it heard. A silent `cmd_vel` (`command_timeout`)
counts as zero: [docs/SAFETY.md](docs/SAFETY.md#timeouts). The keyboard and joystick front ends are in
[rover_teleop](../../teleop/rover_teleop/README.md).

## Health

`mobility_health` listens only, so it runs beside any target and publishes `mobility/health` (a `DiagnosticArray`: the
drive first, then one status per wheel). States, levels and timeouts: [docs/HEALTH.md](docs/HEALTH.md).

```bash
ros2 launch rover_drive_control mobility_nodes.launch.py nodes:=mobility_health   # beside a running stack
ros2 launch rover_drive_control mobility_nodes.launch.py health:=true             # with the drive nodes
```

## Live parameters

Every value of `wheel_boards` changes while it runs (`ros2 param set /wheel_boards <name> <value>`). A change is
checked whole first; a NaN, an infinite or negative number, `max_duty` above 1, a `deadband` at or above `max_duty`,
a `start_effort` below `stop_effort`, a pacing that does not fit `update_rate`, a topic without `{w}` or an unknown
name is refused with its reason and changes nothing.

| Kind | Parameters | What happens |
|---|---|---|
| Live | `max_duty`, `deadband`, `joints.<joint>.deadband`, `start_effort`, `stop_effort`, `update_rate`, `min_send_interval`, `repeat_after`, `effort_timeout`, `feedback_max_wait`, `max_stamp_offset`, `drive_rate_window`, `steer_filter.*`, `steer_filter.<wheel>.r_magnet`, `steer_filter.<wheel>.r_rate`, `source_timeout`, `health_timeout`, `restart_delay`, `steer_end_stop`, `calibration.*`, `run.*` | applies at once; the brake, the hysteresis and the pacing keep their state |
| Restart | `feedback_source`, `send_on_arrival`, `brake_hold`, `require_health`, `feedback_on_complete`, `publish_on_new_data`, `state_depth`, `command_depth`, `topics.*`, `wheel.*`, `joints.<joint>.cmd_sign` | the node rebuilds its parts |

A restart runs once, `restart_delay` (0.5 s) after the first change; changes inside that window share it. The node sends
every wheel board a zero duty on the topics in use (the old topics when a topic changed), rebuilds its subscriptions,
publishers, board gate and timers from the new values, and sends zero duties until a `mobility/effort_cmd` with every
effort at or below `stop_effort` arrives. A rebuild that fails is logged, the old parts keep running, zeros go on and
the wait stays. An engaged brake stays engaged.

## Run one wheel motor alone

`wheel_boards` serves `mobility/run_motor` (`rover_msgs/srv/RunMotor`): one motor of one wheel moves, the others are
held at zero and drive efforts are ignored. It is refused without `confirm`, with the brake engaged, while the rover is
driven, with a board that is not ready, above `run.max_duty` (0.7) or `run.max_duration` (30 s), or read after its `expires`. It ends by time,
`stop: true`, a limit switch being pressed, the brake or a lost board, and then holds zeros until a zero effort. The
samples go to `run.record_folder` as `<time>_<wheel>_motor<n>.csv` with a `.yaml` summary.

**Warning: the motor moves.** Lift the wheels off the ground and keep the power stop in reach.

```bash
ros2 service call /mobility/run_motor rover_msgs/srv/RunMotor "{wheel: fl, motor: 1, duty: 0.1, duration: 2.0, confirm: true}"
```

## Calibrate a wheel

`configs/mobility/calibration.yaml` holds each motor's zero, signs, counts per turn and current scale, with a
`status` (verified or unverified), a date and a method. `wheel_boards` applies them on the real rover. An unverified
wheel drives, and `mobility/diagnostics` warns. A wheel whose magnet and quadrature move differently has no steering
angle until it is calibrated again or `wheel_boards` restarts.

With `wheel_boards` running, one value at a time, written only after your yes:

```bash
rover calibrate wheel fl steer sign                # runs the motor briefly, then asks which way it moved
rover calibrate wheel fl steer zero                # wheel straight and still; after the sign
rover calibrate wheel fl drive turns --turns 10    # turn the wheel by hand
rover calibrate wheel fl steer offset              # turn the steering by hand; after the sign
rover calibrate wheel fl steer backlash            # runs the motor forward, back and forward
rover calibrate wheel fl steer harmonics           # turns the steering from end to end, three times
rover calibrate wheel fl steer current --dry-run   # show the value, write nothing
```

The fitted signs and counts per turn leave out the target's `read_sign` and `read_scale`, which `wheel_boards`
applies on top. Restart `wheel_boards` to use the file. `offset` records `magnet_to_quad_offset`, the degrees the magnet turned further than the quadrature over that motion.
It is a record only: the steering filter does not use it.

`backlash` (degrees, steering only, 0 until measured) is the play of the gear train. After a turn around the filter
leaves the encoder out until the motor has turned that far, then anchors it to the magnet again. This takes the
magnet to sit on the output and the encoder on the motor, which nobody has confirmed: if it is wrong, the fit comes out
near 0. The drive has no magnet, and motor control does not compensate the play.

`harmonics` (steering only, AS5600 counts, 0 until measured) is the error of the magnet that repeats with every turn,
such as that of a magnet off its centre. The steering runs to both ends as `configs/mobility/harmonics.yaml` says: `duty`,
`passes` and `pass_seconds`, the same for every wheel unless the wheel has its own. `--duty` replaces the duty once. A
run ends at a limit switch, when the motor stops turning or after `pass_seconds`, and Ctrl-C stops the motor. On a busy computer `wheel_boards` can be late: a run it reads after 20 s is refused. The fit compares
the magnet with the quadrature count, and the angle at `magnet_zero` stays the same. The
report (a CSV per degree, a text and a graph) goes to `run.record_folder`. A fit is refused when fewer than 200
degrees were seen, when the sensors do not follow each other or when the error does not repeat.

The boards' own 130 degree steering stop takes the zero of a `verified` calibration from `wheel_boards`, and
`ros2 param set /wheel_boards steer_end_stop false` switches it off
([the frame](../../../../docs/hardware/board-firmware.md)).

## Settings

Every value is in a YAML file, and a node started without its file stops and names the missing parameter. The tuned
files are in [configs/mobility/nodes/](../../../../configs/mobility/README.md), read through `ConfigFiles`. A target's
file, such as `rover_fakes/config/mock_drive.yaml`, is loaded after these. Speeds and angle limits are in
`configs/mobility/limits.yaml`. Topic names are in `config/names.yaml` and `contract.yaml`.

## Debugging

| Symptom | Look at |
|---|---|
| a wheel gets no command | `hw/<w>/health` not ready (`require_health`), the brake engaged, or `effort_timeout` passed with no `mobility/effort_cmd` |
| a wheel turns the wrong way | `joints.<joint>.cmd_sign` in the `wheel_boards` block of the target's file; the board's motor inversion is `calibration.invert` in `configs/can/boards.yaml`; a sensor that counts backwards is `magnet_sign` or `quad_sign` of `configs/mobility/calibration.yaml` |
| a small effort does nothing | `deadband` and `start_effort` of the `wheel_boards` block: below them the duty is zero |
| `mobility/state` names a wheel with no feedback | `hw/<w>/state` is silent: `ros2 topic echo hw/<w>/state`, then the board node's `<w>_board/dump` ([rover_can_boards](../../../hardware/can/rover_can_boards/README.md#debugging)) |
| commands arrive late or in bursts | `min_send_interval`, `repeat_after` and `update_rate` of the `wheel_boards` block |

## Test

```bash
rover test rover_drive_control
```

Suites: `src/tests/unit/controls/mobility/rover_drive_control` (steering modes, loops, stale wheels, drive state,
health rules, launch file) and `src/tests/ros2/controls/mobility/rover_drive_control` (nodes, processes, stale inputs,
mode service, health). The state diagram is drawn from `diagrams/drive_state.flow.yaml`.
