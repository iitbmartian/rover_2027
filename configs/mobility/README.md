# configs/mobility

The settings a person tunes for the whole drive stack, as ROS parameter files. [rover_configs](../../src/config/rover_configs/README.md)
finds them through `ConfigFiles`; nothing composes them. The files move here from their packages in steps of
[the mobility plan](../../docs/plans/2026-12-09-mobility-structure.md). Present: `limits.yaml`, `names.yaml`, `mux.yaml`,
`estop_timeout.yaml`, `board_health.yaml`, `nodes/*.yaml` and `targets/real_drive.yaml`.

## Layout

| File | Holds | Tuned by |
|---|---|---|
| `limits.yaml` | speeds, yaw rates, turn radius, steering range | control engineers |
| `names.yaml` | the exact names of the drive stack, applied as remaps by `mobility.launch.py` (the placeholders of each node stay in `rover_drive_control/config/names.yaml`) | nobody; per machine |
| `mux.yaml` | `twist_mux` sources, priorities, timeouts | control engineers, operators |
| `estop_timeout.yaml` | the one owner of `estop_timeout`: `wheel_controller`, `swerve_kinematics` and `drive_actuator` load it (the arm nodes keep a copy in `rover_actuators/config/arm.yaml`) | control engineers, operators |
| `board_health.yaml` | the one owner of `require_health` and `health_timeout` of `drive_actuator` and `drive_sensor` (`wheel_actuator` keeps a copy of `health_timeout` in `rover_actuators/config/wheels.yaml`, a test keeps them equal) | electronics |
| `nodes/loops.yaml` | `wheel_controller` | control engineers |
| `nodes/steering.yaml` | `swerve_kinematics`, steering `modes` and `mode_map` | control engineers, operators |
| `nodes/odometry.yaml` | `wheel_odometry` | control engineers |
| `nodes/health.yaml` | `mobility_health` | control engineers, electronics |
| `targets/real_drive.yaml` ([how its gains were set, and what to recalculate](targets/README.md)) | the real rover in one file: `wheel_controller` overrides, `drive_actuator`, `drive_sensor`, `wheel_odometry` | control engineers, electronics |

The node files are read by `PackageFiles` of `rover_drive_control` (its `TUNED_FILES` table names the file of each node).
A node loads them in this order: the limits file, `estop_timeout.yaml` (nodes that follow the e-stop with a timeout), its node file, the target's file, then the files of the launch.

## Read a file

```python
from rover_configs import ConfigFiles

ConfigFiles().path("mobility/limits.yaml")   # the installed share, else configs/ of the checkout
```

A path that leaves configs/ raises `ValueError`; a missing file raises `FileNotFoundError` naming the file and the
folders searched. The `configs_check` rule covers CAN and boards only and ignores this folder.
