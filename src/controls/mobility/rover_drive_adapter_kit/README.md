# rover_drive_adapter_kit

What the drive adapters of every target (real, Gazebo, Unity, mock) share, so they behave the same. It is a Python
library with no node of its own to launch and no `contract.yaml`: the nodes import it, and their package's
`contract.yaml` lists the topics. It sits in `controls/mobility` beside `rover_drive_control`.

Every target has one node that closes the loop between the drive and its wheels: `mobility/effort_cmd` in,
`mobility/joint_states` and `mobility/joint_health` out. The node is an `AdapterNode`, made of `command.EffortIntake`
(the effort watchdog, deadband, `max_duty` and duty hysteresis, `cmd_sign`) and `feedback.FeedbackNode` (the joint
states and the joint health, sent only when all four steering joints are fresh). Nothing in the drive stack
knows which target is below it.

| Target | The adapter | Package |
|---|---|---|
| real rover | `wheel_joints`, which turns the raw board values into joints | `rover_joints` |
| Gazebo | `gazebo_adapter.py`, a `SimulatorAdapter` | `rover_gazebo` |
| Unity | `unity_adapter.py`, a `SimulatorAdapter` | `rover_unity` |
| mock | `mock_adapter`, an `AdapterNode` over a motor model | `rover_fakes` |

`simulator.SimulatorAdapter` is the node base of a simulator's adapter: it reads the simulator's joints through
`JointMap` and `JointIngest` (names, sign, scale and offset of each joint), and fills the feedback state. It has no
board, no counts, no calibration and no filter: those exist only in `rover_joints`.

| To change | Look in |
|---|---|
| the joint names and their order | [`rover_drive_joints`](../rover_drive_joints/README.md) |
| how `JointState` and the joint health are built and read | [`rover_drive_joints`](../rover_drive_joints/README.md) (`messages/`, `health/`) |
| the motor and joint friction model and their parameters | [`rover_motor_model`](../../../simulation/rover_motor_model/README.md) |
| the effort watchdog, deadband and duty hysteresis | `command/` |
| the joint states and the joint health publishing | `feedback/` |
| a simulator's joint mapping | `simulator/` |
| the adapter with both halves in one node | `rover_drive_adapter_kit/adapter_node.py` |

Settings belong to the target's package: `config/gazebo_drive.yaml` of `rover_gazebo`, `config/unity_drive.yaml` of
`rover_unity`, `config/mock_drive.yaml` of `rover_fakes`, and `configs/joints/mobility/` for the real rover. Every
simulator launch file takes `params`, `late_params`, `names` and `use_sim_time` of `NodeSettings` in `rover_node_kit`
(`AdapterLaunch` there builds it).

## Run

```bash
rover build rover_drive_adapter_kit
rover test rover_drive_adapter_kit
```

## Test

Suites: `src/tests/unit/controls/mobility/rover_drive_adapter_kit` (duty shaping, joint mapping, feedback ingest) and
`src/tests/ros2/controls/mobility/rover_drive_adapter_kit` (duty settings of a running node, the adapter base).
