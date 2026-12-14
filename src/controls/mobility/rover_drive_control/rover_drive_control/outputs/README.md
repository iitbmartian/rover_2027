# outputs

What `wheel_controller` publishes. No ROS node. Part of [rover_drive_control](../../README.md).

| File | Holds | Topic, type |
|---|---|---|
| `effort_output.py` | the effort of the eight joints, a joint left out is zero | `mobility/effort_cmd`, `sensor_msgs/JointState` |
| `state_output.py` | the drive state, latched, with the reason and the wheels with old feedback | `mobility/state`, `rover_msgs/DriveState` |
| `loop_diagnostics.py` | the controller status and one status per joint; with the dynamic mode the guard values of each joint | `mobility/diagnostics`, `DiagnosticArray` |
| `remote_output.py` | the gains as JSON and the enable of loops that run elsewhere, `remote: true` only | `mobility/controller_config` (latched), `mobility/controller_enable` |

The messages of the dynamic mode (`mobility/guard`, `mobility/slip`, `mobility/slope`) are built by
[`../dynamic/node`](../dynamic/README.md).

Test: `src/tests/ros2/controls/mobility/rover_drive_control` (`test_nodes.py`, `test_dynamic_mode.py`).
