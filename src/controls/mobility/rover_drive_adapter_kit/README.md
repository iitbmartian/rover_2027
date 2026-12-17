# rover_drive_adapter_kit

What the drive adapter and the board emulators of every target (real, Gazebo, Unity, fake) share, so they behave the
same. It is a Python library with no node of its own to launch and no `contract.yaml`: the nodes import it, and
their package's `contract.yaml` lists the topics. It sits in `controls/mobility` beside `rover_drive_control`.

`wheel_boards` of `rover_drive_control` is the adapter, the same on every target: `mobility/effort_cmd` in,
`hw/<w>/command` out, `hw/<w>/state` and `hw/<w>/health` in, `mobility/wheel_feedback` and `mobility/joint_states`
out. It is an `AdapterNode` (`command.EffortIntake` and `feedback.FeedbackNode`). What answers on the board topics
differs:

| Target | Answers on `hw/<w>/*` | Package |
|---|---|---|
| real rover | the board nodes `<w>_board` | `rover_can_boards` |
| Gazebo | `gazebo_adapter.py`, a `WheelBoardEmulator` | `rover_gazebo` |
| Unity | `unity_adapter.py`, a `WheelBoardEmulator` | `rover_unity` |
| mock | `mock_adapter`, a `WheelBoardEmulator` | `rover_fakes` |

`emulation.WheelBoardEmulator` is the node base of a simulator's adapter: it reads the board commands (duty of
motor1 steering and motor2 drive, zero after `command_timeout`), reads the simulator's joints through `JointMap` and
`JointIngest`, and publishes one `Stm32BoardState` per wheel (`motor1.angle` steering rad, `motor2.velocity` wheel
rad/s, stamped with the sample) and `BoardHeartbeat` (ready).

| To change | Look in |
|---|---|
| the joint names and their order | [`rover_drive_joints`](../rover_drive_joints/README.md) |
| how wheel feedback and `JointState` are built and read | [`rover_drive_joints`](../rover_drive_joints/README.md) (`messages/`) |
| the motor and joint friction model and their parameters | [`rover_motor_model`](../../../simulation/rover_motor_model/README.md) |
| the effort watchdog, deadband and duty hysteresis | `command/` |
| the wheel feedback publishing | `feedback/` |
| the board emulator of a simulator, its joint mapping | `emulation/` |
| the adapter with both halves in one node | `rover_drive_adapter_kit/adapter_node.py` |

Settings belong to the target's package: `config/gazebo_drive.yaml` of `rover_gazebo` and `config/unity_drive.yaml` of `rover_unity`,
`configs/mobility/targets/real_drive.yaml` for the real rover, `config/mock_drive.yaml` of `rover_fakes`. Each file holds the target's `wheel_boards` block and, for a simulator, the block of its emulator. Every emulator
launch file takes `params`, `late_params`, `names` and `use_sim_time` of `NodeSettings` in `rover_node_kit`
(`AdapterLaunch` there builds it).

## Run

```bash
rover build rover_drive_adapter_kit
rover test rover_drive_adapter_kit
```

## Test

Suites: `src/tests/unit/controls/mobility/rover_drive_adapter_kit` (duty shaping, joint mapping, feedback ingest) and
`src/tests/ros2/controls/mobility/rover_drive_adapter_kit` (duty settings of a running node, `WheelBoardEmulator`).
