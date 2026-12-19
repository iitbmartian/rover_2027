# configs/mobility

The settings a person tunes for the whole drive stack, as ROS parameter files. [rover_configs](../../src/config/rover_configs/README.md)
finds them through `ConfigFiles`; nothing composes them.

## Layout

| File | Holds | Tuned by |
|---|---|---|
| `limits.yaml` | speeds, yaw rates, turn radius, steering range | control engineers |
| `names.yaml` | the exact names of the drive stack, applied as remaps by `mobility.launch.py` | nobody; per machine |
| `mux.yaml` | `twist_mux` sources, priorities, timeouts | control engineers, operators |
| `nodes/loops.yaml` | `wheel_controller` | control engineers |
| `nodes/steering.yaml` | `swerve_kinematics`, steering `modes` and `mode_map` | control engineers, operators |
| `nodes/odometry.yaml` | `wheel_odometry` | control engineers |
| `nodes/health.yaml` | `mobility_health` | control engineers, electronics |
| `nodes/model.yaml` | `model_joints`: the suspension joints of the robot model | nobody; wiring |
| `nodes/names.yaml` | the exact name behind each placeholder of a drive node | nobody; wiring |
| `calibration/wheels.yaml` | the wheel sensors of the real rover: zeros, signs, counts per turn, current scales, each motor verified or not | written by `rover calibrate wheel` |
| `calibration/runs.yaml` | how `rover calibrate wheel` runs a motor: duty, time, and how `harmonics` turns each steering | whoever calibrates |
| `targets/real_drive.yaml` | the real rover in one file: `wheel_controller` overrides, `wheel_boards` (effort to duty, pacing, health gate, wheel feedback, signs), `wheel_odometry` | control engineers, electronics |

The node files are read by `PackageFiles` of `rover_drive_control` (its `NODE_FILES` table names the file of each node).
A node loads them in this order: the limits file, its node file, the target's file, then the files of the launch.

## Read a file

```python
from rover_configs import ConfigFiles

ConfigFiles().path("mobility/limits.yaml")   # the installed share, else configs/ of the checkout
```

A path that leaves configs/ raises `ValueError`; a missing file raises `FileNotFoundError` naming the file and the
folders searched. The `configs_check` rule covers CAN and boards only and ignores this folder.
