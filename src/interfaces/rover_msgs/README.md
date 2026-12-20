# rover_msgs

Messages and services shared between packages (it sits in the `interfaces` group). Other packages depend on this one and on nothing else
from the repo, so a change here reaches everyone.

| Message | Purpose |
|---|---|
| `WheelNoiseMode` | Test control: makes a wheel relay publish Gaussian noise instead of the measurement |
| `DriveStatus` | What the drive is doing and why: state, brake, steering mode and the wheels with old feedback, for `mobility/state` |
| `Stm32BoardState`, `Stm32ServoBoardState`, `Stm32MotorState` | One STM32 board's report on `hw/<board>/state`: two motors for the class `stm32` (wheels, wrist, link base), one for `stm32_servo` (the gripper). A motor has the current in amps, two limit switches and the raw sensor frame (encoder count, magnet angle, gyro rate, board time). Blank: NaN for floats, -1 for integers |
| `Stm32BoardCommand`, `Stm32ServoBoardCommand`, `Stm32MotorCommand` | What one STM32 board is to do on `hw/<board>/command`: a duty (-1 to 1) per motor, and for the gripper one motor and the servo position |
| `OdriveBoardState`, `OdriveBoardCommand` | One ODrive axis's heartbeat, position and speed on `hw/<board>/state`, and its CANSimple command on `hw/<board>/command`: axis state, control mode, speed, position, gains and limits |
| `BoardHeartbeat` | One board's heartbeat and readiness on `hw/<board>/health`, from its node in `rover_can_boards` |
| `ArmStatus` | What the arm controls do and why, for `arm/state` |
| `SteerModes`, `SteerModeRoles` | The steering modes the drive offers and what each asks of the operator, for `mobility/steer_modes` |
| `ArmJog` | The operator's arm intent, one value (-1 to 1) per arm axis, for `arm/jog` |
| `ArmModes` | The arm modes on offer, such as joint and ik, for `arm/modes` |
| `CanFrame` | One CAN frame, received from or to be sent on the bus by `rover_can_bus` |
| `CanHealth`, `BoardHealth`, `CanTypeStats` | Health and traffic of the CAN bus and its boards, from `can_manager` |
| `CanBusStats`, `CanBoardStats` | Counts and timings of one bus and of each of its boards, on `can/<bus>/bus_stats`, from the driver |
| `PowerBoxStatus` | One sample of the power box: the current, the battery voltage, the temperature and the humidity, for `health/power_box` |
| `ComputerReadings` | One sample of a computer: temperatures, throttle and under-voltage flags, frequency, load, memory, disk and supply voltages, for `health/computers/<name>` |

| Service | Purpose |
|---|---|
| `CanBoards` | Stops or starts boards on the CAN bus (the driver's gate), served by `rover_can_bus`'s `can_bus` |
| `CanControl` | Start, stop, restart or ask about the CAN bus or single boards: `can_manager` for its bus, `can_supervisor` for every bus (`bus` names one) |
| `SetSteerMode` | Changes the steering mode, served by `swerve_kinematics` as `mobility/set_steer_mode` |
| `SetArmMode` | Changes the arm mode, served by `arm_mode` of `rover_arm_control` as `arm/set_mode` |
| `ArmSetZero` | Tells the shoulder or the elbow the angle it stands at, served by `arm_joints` of `rover_joints` as `arm/set_zero` |

| Action | Purpose |
|---|---|
| `BenchRun` | Runs one board by hand for a time with raw values, served by the `bench` node of `rover_bench` as `bench/run`; a cancel stops it |
| `ArmMove` | Moves the tool of the arm to a position, served by `arm_ik` of `rover_arm_control` as `arm/move`. It can also only check the move |
| `ArmJointRun` | Runs one arm joint alone, by speed or to an angle, served by `arm_joint_control` as `arm/run_joint` |

The brake service `safety/brake_request` uses `std_srvs/srv/SetBool`, so it has no file here.

## Rules

- One definition per file, CamelCase names, snake_case fields, units and signs in comments.
- State and telemetry messages carry a header.
- A change to a message, a field added, removed, renamed or retyped, moves every user of it in the same change.
- From Python, pass floats to float fields.
- New files are found by a glob, so adding or removing a message needs no CMake change. Delete a message that nothing uses.

## Test

```bash
rover build rover_msgs
rover test rover_msgs
```

Suites: `src/tests/unit/interfaces/rover_msgs` (messages and the steer mode service) and
`src/tests/ros2/interfaces/rover_msgs`.
