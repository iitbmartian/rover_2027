# rover_drive_control

The drive stack of the four wheel steer rover. The same nodes run on every target; only the
adapter and its settings file differ.

```
cmd_vel, steer_rate_cmd -> swerve_kinematics -> wheel_controller (8 PIDs) -> effort_cmd -> adapter -> motors
                                                      ^------------- wheel_feedback ----------'
```

Ownership: the board nodes of [rover_can_boards](../../../hardware/can_bus/rover_can_boards/README.md) only decode and
encode with the protocol's own scaling. `wheel_boards` owns the mobility physics and safety of the wheel boards: deadband,
maximum duty, start and stop effort, send pacing, the effort timeout, the health gate, which motor steers and which
drives, and the sign of each wheel's duty (`cmd_sign`). `configs/can/boards.yaml` holds board facts only.

## Usage

    ros2 launch rover_bringup mobility.launch.py domain:=real can:=true input:=joy    # the real rover: drive stack, CAN, board nodes
    ros2 launch rover_fakes mock.launch.py input:=keyboard                           # the mock target, no hardware
    ros2 topic echo hw/fr/command                                                     # the duties sent to a wheel board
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
| `model/` | model joint node and its name map |
| `health/` | health node, diagnostic rows and their publishing; `health/rules/` holds the arrival log, the drive and wheel health rules, the verdict and the limits |
| `settings.py` | required parameters, and where each node's file and the names are (`PackageFiles`) |
| `config/` | `model.yaml` and `names.yaml`; the tuned `steering.yaml`, `loops.yaml`, `odometry.yaml`, `health.yaml` are in `configs/mobility/nodes/` |

| Topic | Type | Direction | Holds |
|---|---|---|---|
| `mobility/effort_cmd` | `sensor_msgs/JointState` | in | effort -1 to 1 of each of the eight joints, from `wheel_controller` |
| `hw/<w>/state` | `rover_msgs/Stm32BoardState` | in | per wheel `fr`, `fl`, `br`, `bl`: `motor1.angle` (steering, rad), `motor2.velocity` (wheel, rad/s), the sample time |
| `hw/<w>/health` | `rover_msgs/BoardHeartbeat` | in | a wheel counts and is commanded only while its newest report is ready |
| `hw/<w>/command` | `rover_msgs/Stm32BoardCommand` | out | duty of `motor1` (steering) and `motor2` (drive), signed and scaled; the board node encodes it as it is |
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

## Settings

Every value is in a YAML file, and a node started without its file stops and names the missing parameter. The tuned
files are in [configs/mobility/nodes/](../../../../configs/mobility/README.md), read through `ConfigFiles`. A target's
file, such as `rover_fakes/config/mock_drive.yaml`, is loaded after these. Speeds and angle limits are in
`configs/mobility/limits.yaml`. Topic names are in `config/names.yaml` and `contract.yaml`.

## Debugging

| Symptom | Look at |
|---|---|
| a wheel gets no command | `hw/<w>/health` not ready (`require_health`), the brake engaged, or `effort_timeout` passed with no `mobility/effort_cmd` |
| a wheel turns the wrong way | `joints.<joint>.cmd_sign` in the `wheel_boards` block of the target's file; the board's own inversion is `calibration.invert` in `configs/can/boards.yaml`, applied on the board |
| a small effort does nothing | `deadband` and `start_effort` of the `wheel_boards` block: below them the duty is zero |
| `mobility/state` names a wheel with no feedback | `hw/<w>/state` is silent: `ros2 topic echo hw/<w>/state`, then the board node's `<w>_board/dump` ([rover_can_boards](../../../hardware/can_bus/rover_can_boards/README.md#debugging)) |
| commands arrive late or in bursts | `min_send_interval`, `repeat_after` and `update_rate` of the `wheel_boards` block |

## Test

```bash
rover test rover_drive_control
```

Suites: `src/tests/unit/controls/mobility/rover_drive_control` (steering modes, loops, stale wheels, drive state,
health rules, launch file) and `src/tests/ros2/controls/mobility/rover_drive_control` (nodes, processes, stale inputs,
mode service, health). The state diagram is drawn from `diagrams/drive_state.flow.yaml`.
