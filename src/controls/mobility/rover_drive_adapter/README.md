# rover_drive_adapter

What the drive adapters of every target (real, Gazebo, Unity, fake) share, so they behave the same. It is a Python
library with no node of its own to launch and no `contract.yaml`: each target's adapter node imports it, and that
package's `contract.yaml` lists the topics. It sits in `controls/mobility` beside `rover_drive_control`, which talks to
every adapter through `mobility/effort_cmd` (in) and `mobility/wheel_feedback`, `mobility/joint_states` (out).

| Target | Adapter node | Package |
|---|---|---|
| real rover | `drive_actuator` (command half) and `drive_sensor` (feedback half), run as one process by `rover_bringup` | `rover_actuators`, `rover_sensors` |
| Gazebo | `gazebo_adapter.py` | `rover_gazebo` |
| Unity | `unity_adapter.py` | `rover_unity` |
| mock | `mock_adapter` | `rover_fakes` |

A simulator adapter has both halves in one node, `adapter_node.py` (`AdapterNode`). The real rover runs the halves as
two nodes, `command.EffortIntake` and `feedback.FeedbackNode`.

| To change | Look in |
|---|---|
| the joint names and their order | [`rover_drive_joints`](../rover_drive_joints/README.md) |
| how wheel feedback and `JointState` are built and read | [`rover_drive_joints`](../rover_drive_joints/README.md) (`messages/`) |
| the motor and joint friction model and their parameters | [`rover_motor_model`](../../../simulation/rover_motor_model/README.md) |
| the effort watchdog, deadband and duty hysteresis | `command/` |
| the joint mapping, source timeout and feedback publishing | `feedback/` |
| a simulator adapter with both halves in one node | `rover_drive_adapter/adapter_node.py` |

The folders `joints/`, `messages/` and `motor/` hold eight one line files that re-export the modules that moved to
`rover_drive_joints` and `rover_motor_model`. They exist so `rover_actuators` and `rover_sensors` keep working
untouched, and step 2W of [the mobility plan](../../../../docs/plans/2026-12-09-mobility-structure.md) deletes them
together with `test_old_paths.py`. New code imports from the two new packages.

Settings belong to the target's package: `config/gazebo_drive.yaml` of `rover_gazebo` and `config/unity_drive.yaml` of `rover_unity`,
`config/real_drive.yaml` of `rover_actuators` and `rover_sensors`, `config/mock.yaml` of `rover_fakes`. Every adapter
launch file takes `params`, `late_params`, `names` and `use_sim_time` of `NodeSettings` in `rover_node_kit`
(`AdapterLaunch` there builds it).

## Run

```bash
rover build rover_drive_adapter
rover test rover_drive_adapter
```

## Test

Suites: `src/tests/unit/controls/mobility/rover_drive_adapter` (duty shaping, joint mapping, feedback ingest, and the
temporary `test_old_paths.py` for the shims) and `src/tests/ros2/controls/mobility/rover_drive_adapter` (duty
settings of a running node).
