# configs/mobility

The settings a person tunes for the whole drive stack, as ROS parameter files. [rover_configs](../../src/config/rover_configs/README.md)
finds them through `ConfigFiles`; nothing composes them. The files move here from their packages in steps of
[the mobility plan](../../docs/plans/2026-12-09-mobility-structure.md). Present: `names.yaml`, `mux.yaml` and
`nodes/*.yaml`; still to come: `limits.yaml`, `board_health.yaml` and `targets/real_drive.yaml`.

## Layout

| File | Holds | Tuned by |
|---|---|---|
| `limits.yaml` | speeds, yaw rates, turn radius, steering range (now `rover_description/config/rover_limits.yaml`) | control engineers |
| `names.yaml` | the exact names of the drive stack, applied as remaps by `mobility.launch.py` (the placeholders of each node stay in `rover_drive_control/config/names.yaml`) | nobody; per machine |
| `mux.yaml` | `twist_mux` sources, priorities, timeouts | control engineers, operators |
| `board_health.yaml` | the one owner of `require_health` and `health_timeout` on the real rover | electronics |
| `nodes/loops.yaml` | `wheel_controller` | control engineers |
| `nodes/steering.yaml` | `swerve_kinematics`, steering `modes` and `mode_map` | control engineers, operators |
| `nodes/odometry.yaml` | `wheel_odometry` | control engineers |
| `nodes/health.yaml` | `mobility_health` | control engineers, electronics |

The node files are read by `PackageFiles` of `rover_drive_control` (its `TUNED_FILES` table names the file of each node).
A node loads them in this order: the limits file, its node file, the target's file, then the files of the launch.
| `targets/real_drive.yaml` | `wheel_controller` overrides, `drive_actuator`, `drive_sensor`, `wheel_odometry` on the real rover | control engineers, electronics |

## Read a file

```python
from rover_configs import ConfigFiles

ConfigFiles().path("mobility/limits.yaml")   # the installed share, else configs/ of the checkout
```

A path that leaves configs/ raises `ValueError`; a missing file raises `FileNotFoundError` naming the file and the
folders searched. The `configs_check` rule covers CAN and boards only and ignores this folder.
