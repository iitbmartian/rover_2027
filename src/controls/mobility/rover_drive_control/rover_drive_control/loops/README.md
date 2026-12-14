# loops

The eight wheel loops, the drive state and the choice between the classic and the dynamic mode. Part of
[rover_drive_control](../../README.md).

| Node | File | Job |
|---|---|---|
| `wheel_controller` | `wheel_controller_node.py` | judges the state, runs the loops, sends the effort and the state; with `control_mode: dynamic` runs them through [`../dynamic`](../dynamic/README.md) |

| File | Holds |
|---|---|
| `wheel_controller.py` | the four steering loops and four drive loops by joint name, with the dynamic mode's duty inputs, no ROS |
| `drive_state.py` | `DriveStateMachine` and the reasons of each state |
| `loop_inputs.py` | latest setpoints and feedback, their age and the time step |
| `loop_gains.py` | the gains as the parameters stand, for the start and for a change; scales `ki` where an observer runs |
| `stale_feedback.py`, `stale_log.py` | the wheels with old feedback, and how often a loss is logged |
| `remote_reset.py` | when loops that run elsewhere must reset |

The PID is in [`../pid`](../pid/README.md), the publishers in [`../outputs`](../outputs/README.md).

| Topic | Direction | Type |
|---|---|---|
| `mobility/wheel_setpoints` | in | `sensor_msgs/JointState` |
| `mobility/wheel_feedback` | in | `rover_msgs/WheelFeedback` |
| `safety/estop`, `mobility/steer_mode` | in | `Bool`, `String` |
| `imu/data` | in, `control_mode: dynamic` only | `sensor_msgs/Imu` |
| `mobility/effort_cmd` | out | `sensor_msgs/JointState` |
| `mobility/state` | out, latched | `rover_msgs/DriveState` |
| `mobility/diagnostics` | out | `DiagnosticArray` |
| `mobility/guard`, `mobility/slip`, `mobility/slope` | out, `control_mode: dynamic` only | `DriveGuard`, `DriveSlip`, `SlopeEstimate` |
| `mobility/controller_config`, `mobility/controller_enable` | out, `remote: true` only | `String`, `Bool` |

Parameters: `configs/mobility/nodes/loops.yaml`, `dynamic.yaml`, `estop_timeout.yaml`
([parameters](../../../../../../docs/mobility/parameters.md#loopsyaml-wheel_controller)). `control_mode` and `gain_changes` are read
at start. States and timeouts: [safety-and-estop](../../../../../../docs/mobility/safety-and-estop.md). The dynamic mode:
[dynamic-mode](../../../../../../docs/mobility/dynamic-mode.md).

Test: `src/tests/unit/controls/mobility/rover_drive_control` (`test_drive_state.py`, `test_pid_and_controller.py`,
`test_stale_wheels.py`, `test_remote_reset.py`, `test_park_reset.py`, `test_real_drive_gains.py`) and
`src/tests/ros2/controls/mobility/rover_drive_control` (`test_nodes.py`, `test_stale_inputs.py`, `test_dynamic_mode.py`).
