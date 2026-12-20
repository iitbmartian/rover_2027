# configs/mobility

The settings a person tunes for the whole drive stack, as ROS parameter files. [rover_configs](../../src/config/rover_configs/README.md)
finds them through `ConfigFiles`; nothing composes them. Present: `limits.yaml`, `names.yaml`, `mux.yaml`, `nodes/*.yaml` and `parameters/*.yaml`.

## Layout

| File | Holds | Tuned by |
|---|---|---|
| `limits.yaml` | speeds, yaw rates, turn radius, steering range | control engineers |
| `names.yaml` | the exact names of the drive stack, applied as remaps by `mobility.launch.py` (the placeholders of each node stay in `rover_drive_control/config/names.yaml`) | nobody; per machine |
| `mux.yaml` | `twist_mux` sources, priorities, timeouts | control engineers, operators |
| `nodes/loops.yaml` | `wheel_controller` | control engineers |
| `nodes/steering.yaml` | `swerve_kinematics`, steering `modes` and `mode_map` | control engineers, operators |
| `nodes/odometry.yaml` | `wheel_odometry` | control engineers |
| `parameters/hardware.yaml` | the real rover: the `wheel_controller` gains and `feedback_timeout` that differ there, and `wheel_odometry` | control engineers, electronics |
| `parameters/gazebo.yaml`, `parameters/unity.yaml` | the gains, odometry settings and top speed of the simulator, as `mobility.launch.py parameters:=gazebo` or `unity` loads them | control engineers |
| `parameters/unity_effort.yaml`, `parameters/unity_lockstep.yaml` | the two development modes of Unity, given as `extra_params:=` | control engineers |

The node files are read by `PackageFiles` of `rover_drive_control` (its `TUNED_FILES` table names the file of each node).
A node loads them in this order: the limits file, its node file, the `parameters` file, `extra_params`, then the files of the launch.

## Read a file

```python
from rover_configs import ConfigFiles

ConfigFiles().path("mobility/limits.yaml")   # the installed share, else configs/ of the checkout
```

A path that leaves configs/ raises `ValueError`; a missing file raises `FileNotFoundError` naming the file and the
folders searched. The `configs_check` rule covers CAN and boards only and ignores this folder.
