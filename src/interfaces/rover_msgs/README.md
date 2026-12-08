# rover_msgs

Messages, services and actions shared between packages. Other packages depend on this one and on nothing else
from the repo, so a change here reaches everyone.

| Message | Purpose |
|---|---|
| `WheelFeedback`, `WheelModuleState` | Wheel angles, speeds, validity and health from a drive adapter |
| `WheelNoiseMode` | Test control: makes a wheel relay publish Gaussian noise instead of the measurement |
| `DriveCommand` | Raw commands of the four wheel boards, from the real drive adapter to `rover_actuators` |
| `WheelEncoders` | Raw readings of one wheel board, published by `rover_actuators` |
| `WheelBoardState`, `WheelLimitEvent` | Wheel board readings in physical units and steering limit changes, for `rover_sensors` |
| `DriveState` | What the drive is doing and why, for `mobility/state` |
| `WristCommand`, `WristReadings` | Speeds (-1 to 1) of the two wrist motors, and the raw wrist readings |
| `ArmCommand` | Shoulder and elbow command, position or velocity |
| `BaseCommand`, `BaseReadings` | Command (-1 to 1) of the two link base motors, and its raw readings |
| `OdriveStatus` | State of one ODrive axis from its heartbeat, and whether it is ready for commands |
| `GripperCommand`, `GripperReadings` | Command (-1 to 1) of the gripper motor and servo, and its raw readings |
| `CanFrame` | One CAN frame, received from or to be sent on the bus by `rover_can` |
| `CanHealth`, `BoardHealth`, `CanTypeStats` | Health and traffic of the CAN bus and its boards, from `can_manager` |

| Service | Purpose |
|---|---|
| `CanBoards` | Stops or starts boards on the CAN bus (the driver's gate), served by `rover_can`'s `can_bus` |
| `CanControl` | Start, stop, restart or ask about the CAN bus or single boards (`can_manager`) |

There are no actions yet.

## Rules

- One definition per file, CamelCase names, snake_case fields, units and signs in comments.
- State and telemetry messages carry a header.
- Append fields at the end. A breaking change is a new message name.
- From Python, pass floats to float fields.
- New files are found by a glob, so adding a message needs no CMake change.

```bash
colcon build --packages-select rover_msgs
colcon test --packages-select rover_msgs
```
