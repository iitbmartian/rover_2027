# steering

Turns `cmd_vel` and the steering mode into wheel setpoints. Part of [rover_drive_control](../../README.md).

| Node | File | Job |
|---|---|---|
| `swerve_kinematics` | `swerve_kinematics_node.py` | subscribes the commands, serves `mobility/set_steer_mode`, publishes setpoints at `update_rate` |

| File | Holds |
|---|---|
| `steering_session.py` | the commands, the gate and the solver between steps, no ROS |
| `command_gate.py` | `TimedCommand` (age of a command) and `CommandGate` (closed during an e-stop and until a zero command after it) |
| `steer_mode_registry.py` | the modes on offer and the role of each axis |
| `mode_switch.py` | the one place a mode changes, with the answer |
| `explicit_aim.py` | the steering rate of explicit mode |

| Topic | Direction | Type |
|---|---|---|
| `cmd_vel` | in | `geometry_msgs/TwistStamped` |
| `mobility/steer_rate_cmd` | in | `std_msgs/Float64` |
| `safety/estop`, `mobility/wheel_feedback` | in | `Bool`, `WheelFeedback` |
| `mobility/wheel_setpoints` | out | `sensor_msgs/JointState` |
| `mobility/steer_mode`, `mobility/steer_modes` | out, latched | `String`, `SteerModes` |
| `mobility/steer_aim`, `mobility/diagnostics` | out | `Float64`, `DiagnosticArray` |
| `mobility/set_steer_mode` | service | `SetSteerMode` |

Parameters: `configs/mobility/nodes/steering.yaml`, `limits.yaml`, `estop_timeout.yaml`
([parameters](../../../../../../docs/mobility/parameters.md#steeringyaml-swerve_kinematics)). The solver is in
[rover_drive_kinematics](../../../rover_drive_kinematics/README.md).

Test: `src/tests/unit/controls/mobility/rover_drive_control` (`test_steering_session.py`, `test_steer_modes.py`) and
`src/tests/ros2/controls/mobility/rover_drive_control` (`test_steer_mode_service.py`, `test_silent_command.py`).
