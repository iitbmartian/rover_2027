# rover_drive_control

The drive stack of the four wheel steer rover. The same nodes run on every target; only the
adapter and its settings file differ.

```
cmd_vel, steer_rate_cmd -> swerve_kinematics -> wheel_controller (8 PIDs) -> effort_cmd -> adapter -> motors
                                                      ^------------- wheel_feedback ----------'
```

| Node | Does |
|---|---|
| `swerve_kinematics` | body motion, steering mode and steering rate to wheel angles and speeds |
| `wheel_controller` | the eight loops, e-stop and stale input checks, `mobility/state` |
| `wheel_odometry` | body motion from the wheels, for checks and tests; publishes `odom` to `base_footprint` where no state estimator runs |
| `model_joints` | `joint_states` under the robot model's names; started by `rover_bringup` on every target, here with `model:=true` |
| `mobility_health` | for debugging: whether data comes from every wheel and commands go to every wheel, on `mobility/health`; started with `health:=true` |
| `autotune` | the PID auto tuner: moves the wheels through `wheel_controller`, fits a model per loop, computes gains, applies and checks them, then ends; started with `autotune:=true` in place of `swerve_kinematics` |

The adapters of every target are in `rover_actuators`, `rover_gazebo`, `rover_unity` and `rover_fakes`. This package's nodes alone:
`ros2 launch rover_drive_control mobility_nodes.launch.py` (`nodes:=` picks some, `model:=true` adds `model_joints`, `health:=true` adds `mobility_health`). A whole target is started by
`rover_bringup mobility.launch.py`.

## Where things are

| Folder or file | Holds |
|---|---|
| `steering/` | kinematics node, the mode registry and mode switch, command gate and timeouts, explicit mode's steering rate |
| `loops/` | controller node, the eight loops, safety states, loop inputs |
| `pid/` | one loop and its gains, with its options (2-DOF reference, friction push, Smith predictor), all off by default |
| `dynamic/` | the dynamic mode: `load/` slope and observer, `safety/` guard, `slip/`, `node/` its topics |
| `outputs/` | effort, remote loop settings and enable, diagnostics, drive state |
| `tuning/` | the auto tuner: `autotune_node.py`, `model/` (excitation, fit), `gate/` (gain rules and checks), `checks/` (margins, closed loop), `run/` (one run, apply, verify, report) |
| `odometry/` | odometry node and pose integration |
| `model/` | model joint node and its name map |
| `health/` | health node, diagnostic rows and their publishing; `health/rules/` holds the arrival log, the drive and wheel health rules, the verdict and the limits |
| `settings.py` | required parameters, and where each node's file and the names are (`PackageFiles`) |
| `config/` | `model.yaml` and `names.yaml`; the tuned `steering.yaml`, `loops.yaml`, `odometry.yaml`, `health.yaml` are in `configs/mobility/nodes/` |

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

## Control modes

`control_mode` in `configs/mobility/nodes/loops.yaml` picks how `wheel_controller` runs its loops, read at start:

| Mode | Loops |
|---|---|
| `classic` (default) | the eight PIDs |
| `dynamic` | the same PIDs with the add-ons `configs/mobility/nodes/dynamic.yaml` turns on: the slope term (IMU), the steering observers, the slip detector, and the safety guard with the park supervisor |

`mobility.launch.py control_mode:=dynamic` sets it for one start. `dynamic` needs `remote: false` and the IMU on
`imu/data`. It publishes `mobility/guard` (the guard's alarm), `mobility/slip` and `mobility/slope`; the guard's
values per joint are in `mobility/diagnostics` and in each wheel's row of `mobility/health`. The real rover stays
on `classic` until the bench signs off the values marked "estimate".

`gain_changes: true` lets a gain change while running, checked like a start value and applied without a jump.

### Park retreat

With the guard on, a parked hold on a slope that overheats raises an alarm (`mobility/guard`). With `park.retrace: true`
(the default in `dynamic.yaml`) and when the hold pushes the way the rover came up, the rover then backs down the path it
just drove: `park.speed` 0.1 m/s, at most `park.max_distance` 2 m and `park.max_time` 20 s, and it stops earlier on gentler
ground or a wheel overload. **Nothing checks what is behind the rover.** Set `park.retrace: false` to leave the alarm only.
Any drive command from the operator or planner ends the retreat. An e-stop or any braking state ends it too: the
supervisor is reset (`DynamicLoops.reset()`), so after a release nothing moves until a new parked alarm. Not yet tried on
the rover.

## Drive state

`wheel_controller` publishes `rover_msgs/DriveState` on `mobility/state` (latched, at every change and at
`state_rate`): the state, the e-stop, the steering mode in use and the reason. While wheels have old feedback the reason
names them, as `fl: no feedback for 0.4 s`.

![The e-stop, feedback age and setpoint age decide the drive state](diagrams/drive_state.svg)

## Safety

The drive runs whenever the e-stop is released and its inputs are fresh. It holds the wheels still on an e-stop, judges
feedback per wheel (a stale wheel gets zero effort and a warning that the log repeats at most every `stale_log_period`,
the others keep driving; a wheel that never reported is not logged), waits for a zero command
after a release and holds the wheels when the setpoints go stale. The rules, the `remote: true` behaviour and the
states are in [docs/SAFETY.md](docs/SAFETY.md). The e-stop is software only.

## E-stop and operator input

The `estop` node is in [rover_safety](../../safety/rover_safety/README.md): it serves `safety/estop_request`
(`std_srvs/srv/SetBool`, true stops, false releases) and publishes `safety/estop`, which the drive follows. It starts
released. The keyboard and joystick front ends are in [rover_teleop](../../teleop/rover_teleop/README.md).

A silent `safety/estop` (`estop_timeout`, 1.5 s) and a silent `cmd_vel` (`command_timeout`) count as a stop and as zero: [docs/SAFETY.md](docs/SAFETY.md#timeouts).

## Auto tuner

`autotune` excites the wheels, fits a model per loop, computes gains with SIMC, checks them on the model, applies them
through `wheel_controller` (which needs `gain_changes: true`; the launch sets it), verifies them on the rover and rolls back
what is worse. `wheel_controller` keeps all its safety logic: an e-stop, stale feedback, saturation, a large tracking error
or `max_duration` aborts the run and restores the old gains. It publishes the wheel setpoints in place of
`swerve_kinematics`, so the two never run together. It needs numpy and scipy, and ends after one run.

```bash
ros2 launch rover_bringup mobility.launch.py autotune:=true                       # a target's file may set apply: false
```

Wheels off the ground for steering, on the ground for the drive. The real rover's file sets `apply: false` (report only):
read [drive_parameters.md](../../../../docs/hardware/drive_parameters.md) section 0 before a run there.

| Name | Type | Use |
|---|---|---|
| `mobility/autotune/status` | `rover_msgs/msg/AutotuneStatus` | publishes the phase, every line of the run, the joint it is about and a warning flag |
| `mobility/wheel_setpoints` | `sensor_msgs/msg/JointState` | publishes the excitation setpoints in place of `swerve_kinematics` |
| `mobility/wheel_feedback`, `mobility/effort_cmd`, `mobility/state`, `safety/estop` | as `wheel_controller` | subscribes, to fit, to judge and to abort |

Parameters are in `configs/mobility/nodes/autotune.yaml` (the keys are explained in
[drive_parameters.md](../../../../docs/hardware/drive_parameters.md) section 4): `apply`, `verify`, `loops`, `max_duration`,
the excitation sizes and the gate limits per loop, and `output_dir` (default `~/.ros/mobility_autotune`).

Outputs, in `output_dir`: a report `<time>.json` (gains before and after, fit and verdict per joint, events), the raw
samples `<time>.npz`, and `<time>.yaml`, a candidate gains file of the accepted joints to copy into `loops.yaml` or a
target's file by hand. A refused joint keeps its gains.

Offline: `src/tests/tools/drive_harness/tuner_batch.py` runs the tuner on random plants.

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

## Test

```bash
rover test rover_drive_control
```

Suites: `src/tests/unit/controls/mobility/rover_drive_control` (steering modes, loops, stale wheels, drive state,
health rules, launch file) and `src/tests/ros2/controls/mobility/rover_drive_control` (nodes, processes, stale inputs,
mode service, health). The state diagram is drawn from `diagrams/drive_state.flow.yaml`.
