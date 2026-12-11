# Mobility overview

The drive of the four wheel steer rover: from a stick or a navigation goal to the wheel boards and back to odometry.
Each page answers one question and links the code that owns the answer.

![The mobility nodes: twist_mux passes cmd_vel to swerve_kinematics, which publishes wheel setpoints to wheel_controller. The controller publishes efforts to the command half of the adapter. The feedback half of the adapter publishes wheel feedback to the controller and to wheel_odometry. mobility_health listens to the controller state.](diagrams/nodes.svg)

| Node | Owns | Package |
|---|---|---|
| `twist_mux` | which command source wins: teleop 100, navigation 10, and the e-stop lock | `rover_bringup`, `configs/mobility/mux.yaml` |
| `swerve_kinematics` | body motion to a steering angle and a speed per wheel | `rover_drive_control` |
| `wheel_controller` | eight loops from setpoints and feedback to effort, and the drive state | `rover_drive_control` |
| adapter, command half | effort to the actuators of one target | `rover_actuators` (real), `rover_gazebo`, `rover_unity`, `rover_fakes` |
| adapter, feedback half | measurements to `mobility/wheel_feedback` | `rover_sensors` (real), the simulators |
| `wheel_odometry` | pose from the wheels | `rover_drive_control` |
| `mobility_health` | a view of every wheel for debugging, `mobility/health` | `rover_drive_control` |

The nodes run unchanged on every target. Only the adapter and its settings file differ.

## Pages

| Page | Question it answers |
|---|---|
| [operator-input](operator-input.md) | how does a stick become `cmd_vel_teleop`, and what does a full stick give? |
| [steering](steering.md) | how does a body command become wheel angles and speeds, and why does a wheel turn the way it does? |
| [wheel-loops](wheel-loops.md) | what does one control step do, what is in a PID, and what does the integral limit do? |
| [adapter](adapter.md) | how does an effort become a duty, and how does a board frame become feedback? |
| [dynamic](dynamic.md) | what does `control_mode: dynamic` add around the loops? |
| [autotune](autotune.md) | what does an autotune run do, and when does it stop? |
| [stops](stops.md) | what follows the e-stop, and which timeouts stop the wheels? |
| [troubleshooting](troubleshooting.md) | a wheel does not move: what to check, in order |

## Packages

| Package | Holds |
|---|---|
| [rover_drive_kinematics](../../src/controls/mobility/rover_drive_kinematics/README.md) | the steering maths, no ROS |
| [rover_drive_joints](../../src/controls/mobility/rover_drive_joints/README.md) | the joint names and the message helpers |
| [rover_drive_control](../../src/controls/mobility/rover_drive_control/README.md) | the nodes, the loops, the dynamic mode, the tuner |
| [rover_drive_adapter_kit](../../src/controls/mobility/rover_drive_adapter_kit/README.md) | the shared half of every adapter |
| [rover_teleop](../../src/controls/teleop/rover_teleop/README.md) | stick and key input |
| [rover_safety](../../src/controls/safety/rover_safety/README.md) | the e-stop node |

## Where a value lives

| Value | File |
|---|---|
| speeds, yaw rates, turn radius, steering limit | `configs/mobility/limits.yaml` |
| steering modes, ramps, turn rate, crab snap | `configs/mobility/nodes/steering.yaml` |
| timeouts, gains of both loop kinds, `control_mode` | `configs/mobility/nodes/loops.yaml` |
| gains and adapter values of the real rover | `configs/mobility/targets/real_drive.yaml` |
| e-stop timeout | `configs/mobility/estop_timeout.yaml` |
| board health | `configs/mobility/board_health.yaml` |
| dynamic mode parts and values | `configs/mobility/nodes/dynamic.yaml` |
| stick shaping and ramps | `src/controls/teleop/rover_teleop/config/` |

Where the numbers come from and how to recalculate them: [drive_parameters](../hardware/drive_parameters.md).

## Other drawings of the drive

- [Drive path and overview](../structure/diagrams/README.md): every package, and the topic and message type of each hop.
- [Drive state](../../src/controls/mobility/rover_drive_control/README.md#drive-state): how the state is chosen.
- [E-stop latch](../../src/controls/safety/rover_safety/README.md): how the stop and its release are held.
- [CAN data path](../can/architecture.md): from a command to the wire.

## Redraw

```bash
python3 .claude/skills/write/skills/flowchart/scripts/draw.py docs/mobility/diagrams/*.flow.yaml
python3 .claude/skills/write/skills/flowchart/scripts/draw.py --check
```
