# configs/mobility

The settings a person tunes for the whole drive stack, as ROS parameter files. [rover_configs](../../src/config/rover_configs/README.md)
finds them through `ConfigFiles`; nothing composes them. Every parameter, with its unit and node, is listed in
[docs/mobility/parameters.md](../../docs/mobility/parameters.md). Present: `limits.yaml`, `names.yaml`, `mux.yaml`,
`estop_timeout.yaml`, `board_health.yaml`, `nodes/*.yaml` and `targets/real_drive.yaml`.

## Layout

| File | Holds | Tuned by |
|---|---|---|
| `limits.yaml` | speeds, yaw rates, turn radius, steering range | control engineers |
| `names.yaml` | the exact names of the drive stack, applied as remaps by `mobility.launch.py` (the placeholders of each node stay in `rover_drive_control/config/names.yaml`) | nobody; per machine |
| `mux.yaml` | `twist_mux` sources, priorities, timeouts | control engineers, operators |
| `estop_timeout.yaml` | the one owner of `estop_timeout`: `wheel_controller`, `swerve_kinematics` and `drive_actuator` load it (the arm nodes keep a copy in `rover_actuators/config/arm.yaml`) | control engineers, operators |
| `board_health.yaml` | the one owner of `require_health` and `health_timeout` of `drive_actuator` and `drive_sensor` (`wheel_actuator` keeps a copy of `health_timeout` in `rover_actuators/config/wheels.yaml`, a test keeps them equal) | electronics |
| `nodes/loops.yaml` | `wheel_controller`: gains, timeouts, `control_mode`, `gain_changes` | control engineers |
| `nodes/dynamic.yaml` | `wheel_controller` in `control_mode: dynamic`: slope term, observers, slip, guard, park retreat ([docs](../../docs/mobility/dynamic-mode.md)) | control engineers |
| `nodes/autotune.yaml` | `autotune`, the PID auto tuner ([docs](../../docs/mobility/auto-tuner.md)) | control engineers |
| `nodes/steering.yaml` | `swerve_kinematics`, steering `modes` and `mode_map` | control engineers, operators |
| `nodes/odometry.yaml` | `wheel_odometry` | control engineers |
| `nodes/health.yaml` | `mobility_health` | control engineers, electronics |
| `targets/real_drive.yaml` ([how its gains were set, and what to recalculate](targets/README.md)) | the real rover in one file: `wheel_controller` overrides, `drive_actuator`, `drive_sensor`, `wheel_odometry` | control engineers, electronics |

The node files are read by `PackageFiles` of `rover_drive_control` (its `TUNED_FILES` table names the file of each node).
A node loads them in this order: the limits file, `estop_timeout.yaml` (nodes that follow the e-stop with a timeout), its node file, `nodes/dynamic.yaml` (`wheel_controller` only, through `EXTRA_FILES`), the target's file, then the files of the launch.

## Read a file

```python
from rover_configs import ConfigFiles

ConfigFiles().path("mobility/limits.yaml")   # the installed share, else configs/ of the checkout
```

A path that leaves configs/ raises `ValueError`; a missing file raises `FileNotFoundError` naming the file and the
folders searched. The `configs_check` rule covers CAN and boards only and ignores this folder.

## Shared limits

`limits.yaml` is the one home of the speed limits. Calibrating the motors changed two of them
(`max_speed` 1.0 to 0.6 m/s, `max_wheel_turn_rate` of `nodes/steering.yaml` 2.0 to 1.0 rad/s), so every reader slows down:

| Reader | Takes | Effect of 0.6 m/s |
|---|---|---|
| `rover_teleop` (every front end) | `max_speed` as full stick, times `speed_scale` | full stick is 0.6 m/s, half stick 0.3 |
| `swerve_kinematics`, `SwerveLimits` | `max_speed` clamps the solved wheel speeds; `speed_ramp_time` 1.2 s gives about 0.5 m/s2 | no mode drives faster than 0.6 m/s |
| `rover_nav2` (`rover_values.py`, `capped`) | no tuned speed goes above `max_speed`, `max_yaw_rate` or `max_spin_rate` | its tuned 0.5 m/s (0.25 in `nav2_params_sim.yaml`) stay, nothing is raised |
| a target's file | may only lower a limit; `mobility.launch.py` refuses a higher one | `mock_drive.yaml`, `gazebo_drive.yaml`, `unity_drive.yaml`, `real_drive.yaml` are checked by `test_limits_parity.py` |

The drive motors reach 0.79 m/s with no load and 0.64 at rated load, so 0.6 is the rated speed. `test_speed_limit_readers.py`
pins the value, its relation to the motor data and the readers above. `SwerveLimits.max_wheel_turn_rate` keeps a code default of
2.0 rad/s that `steering.yaml` overrides to 1.0; the file wins in every launch.
