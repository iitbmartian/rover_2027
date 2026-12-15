# rover_msgs

Messages and services shared between packages (it sits in the `interfaces` group). Other packages depend on this one and on nothing else
from the repo, so a change here reaches everyone.

| Message | Purpose |
|---|---|
| `WheelFeedback`, `WheelModuleState` | Wheel angles, speeds, validity and health from a drive adapter |
| `WheelNoiseMode` | Test control: makes a wheel relay publish Gaussian noise instead of the measurement |
| `WheelBoardState`, `WheelLimitEvent` | Wheel board readings in physical units and steering limit changes, for `rover_sensors` |
| `DriveStatus` | What the drive is doing and why: state, brake, steering mode and the wheels with old feedback, for `mobility/state` |
| `Stm32BoardState`, `Stm32MotorState`, `Stm32BoardSensors` | One STM32 board's report on `hw/<board>/state`: two motors (angle, velocity, current, two limit switches) and the board-level magnetic encoder, IMU and I2C status. Blank: NaN for floats, -1 for integers |
| `Stm32BoardCommand`, `Stm32MotorCommand` | What one STM32 board is to do on `hw/<board>/command`: a duty (-1 to 1) per motor and a check request |
| `OdriveAxisState`, `OdriveAxisCommand` | One ODrive axis's heartbeat and encoder estimates on `hw/<board>/state`, and its CANSimple command on `hw/<board>/command` |
| `BoardHeartbeat` | One board's heartbeat and readiness on `hw/<board>/health`, from its node in `rover_can_boards` |
| `ArmStatus` | What the arm controls do and why, for `arm/state` |
| `SteerModes`, `SteerModeRoles` | The steering modes the drive offers and what each asks of the operator, for `mobility/steer_modes` |
| `WristCommand`, `WristReadings` | Speeds (-1 to 1) of the two wrist motors, and the raw wrist readings |
| `ArmCommand` | Shoulder and elbow command, position or velocity |
| `BaseCommand`, `BaseReadings` | Command (-1 to 1) of the two link base motors, and its raw readings |
| `OdriveStatus` | State of one ODrive axis from its heartbeat, and whether it is ready for commands |
| `ArmJog` | The operator's arm intent, one value (-1 to 1) per arm axis, for `arm/jog` |
| `ArmModes` | The arm modes on offer, such as joint and ik, for `arm/modes` |
| `CanFrame` | One CAN frame, received from or to be sent on the bus by `rover_can_bus` |
| `CanHealth`, `BoardHealth`, `CanTypeStats` | Health and traffic of the CAN bus and its boards, from `can_manager` |
| `BatteryReadings` | One sample of the Daly BMS in physical units: pack voltage, current, charge, cells and temperatures, for `health/battery` |
| `PowerBoxReadings` | One sample of the power box: rail voltages and currents, temperature, humidity, buzzer state and link quality, for `health/power_box` |
| `ComputerReadings` | One sample of a computer: temperatures, throttle and under-voltage flags, frequency, load, memory, disk and supply voltages, for `health/computers/<name>` |

| Service | Purpose |
|---|---|
| `CanBoards` | Stops or starts boards on the CAN bus (the driver's gate), served by `rover_can_bus`'s `can_bus` |
| `CanControl` | Start, stop, restart or ask about the CAN bus or single boards: `can_manager` for its bus, `can_supervisor` for every bus (`bus` names one) |
| `SetSteerMode` | Changes the steering mode, served by `swerve_kinematics` as `mobility/set_steer_mode` |
| `SetArmMode` | Changes the arm mode, served by `arm_mode` of `rover_arm_control` as `arm/set_mode` |

There are no actions yet. The brake service `safety/brake_request` uses `std_srvs/srv/SetBool`, so it has no file here.

## Rules

- One definition per file, CamelCase names, snake_case fields, units and signs in comments.
- State and telemetry messages carry a header.
- Append fields at the end. A breaking change is a new message name.
- From Python, pass floats to float fields.
- New files are found by a glob, so adding or removing a message needs no CMake change. A removed message leaves no deprecated copy.

## Test

```bash
rover build rover_msgs
rover test rover_msgs
```

Suites: `src/tests/unit/interfaces/rover_msgs` (messages and the steer mode service) and
`src/tests/ros2/interfaces/rover_msgs`. The rule `message_check` compares the files with `origin/main`.
