# What mobility is made of

Mobility is the group of packages in `src/controls/mobility`, plus the e-stop package it follows and the configuration it reads.
It turns a body velocity command into an effort for each of the eight drive joints (four steering, four wheel) and reports
the state of that drive. The rover has four wheel steering, so each wheel has a steering joint and a drive joint.

![The operator and navigation feed twist_mux, the mobility nodes feed the drive adapter, and the adapter returns the feedback](diagrams/system-overview.svg)

*Mobility between the command sources above and the drive adapter below. The adapter is the next box and has its own documents.*

## What mobility covers

| Part | Package | Kind |
|---|---|---|
| Steering and wheel control, odometry, model joints, health, the dynamic mode and the auto tuner | `rover_drive_control` | six nodes |
| Wheel geometry and steering maths | `rover_drive_kinematics` | library |
| Joint names and the feedback codecs | `rover_drive_joints` | library |
| What every drive adapter shares | `rover_drive_adapter_kit` | library |
| The software e-stop | `rover_safety` | one node |
| Tuned values | `configs/mobility/` | parameter files |
| Messages | `rover_msgs` | `DriveState`, `SteerModes`, `SteerModeRoles`, `WheelFeedback`, `WheelModuleState`, `SetSteerMode`, `DriveGuard`, `DriveSlip`, `WheelSlip`, `SlopeEstimate`, `AutotuneStatus` |

The package map with owners is in the [group README](../../src/controls/mobility/README.md#package-map).

## Where the logic lives

The nodes are thin. Each node file converts messages and calls plain classes that hold the logic.

| Job | Plain classes | Node |
|---|---|---|
| Steering angles and wheel speeds from a body motion | `rover_drive_kinematics/swerve` | `swerve_kinematics` |
| Command age, e-stop gate, mode change | `rover_drive_control/steering` | `swerve_kinematics` |
| The eight loops and the drive state | `rover_drive_control/loops`, `pid` | `wheel_controller` |
| Body motion from the wheels, pose | `rover_drive_kinematics/forward`, `rover_drive_control/odometry` | `wheel_odometry` |
| Health rules | `rover_drive_control/health/rules` | `mobility_health` |
| Dynamic mode: slope, observers, slip, guard, park supervisor | `rover_drive_control/dynamic` | `wheel_controller` |
| PID and its options | `rover_drive_control/pid` | `wheel_controller` |
| Tuning run, fit, gains, checks | `rover_drive_control/tuning` | `autotune` |

## Dependencies

![rover_drive_control depends on kinematics and joints, the adapters depend on the adapter kit, nothing depends back](diagrams/package-dependencies.svg)

*Package dependencies from the `package.xml` files. No cycle exists.*

`rover_drive_kinematics`, `rover_drive_joints` and `rover_drive_adapter_kit` may be used by every group. `dep_lint.py`
holds that rule. Groups otherwise reach each other through topics only.

Beyond ROS packages, `rover_drive_control` needs `python3-numpy` and `python3-scipy` (the tuner), `tf2_ros_py` (the IMU frame of
the dynamic mode) and `rover_description` (motor data and wheel geometry).

## Two ways to run the loops

| Mode | What runs | Page |
|---|---|---|
| `classic` (default) | the eight PIDs | [nodes](nodes.md#wheel_controller) |
| `dynamic` | the PIDs with a slope term, observers, a slip detector, a safety guard and a park supervisor | [dynamic-mode](dynamic-mode.md), [park-retreat-and-guard](park-retreat-and-guard.md) |

The auto tuner ([auto-tuner](auto-tuner.md)) runs in place of `swerve_kinematics` for one run and tunes the classic loops.

## What mobility does not cover

| Subject | Where it is |
|---|---|
| CAN frames, ids, bus timing, wheel boards | [rover_can](../../src/hardware/can_bus/rover_can/README.md), [rover_actuators](../../src/hardware/rover_actuators/README.md), [rover_sensors](../../src/hardware/rover_sensors/README.md), [docs/can](../can/README.md) |
| Joystick and keyboard mapping | [rover_teleop](../../src/controls/teleop/rover_teleop/README.md) |
| Simulators | [rover_gazebo](../../src/simulation/rover_gazebo/README.md), [rover_unity](../../src/simulation/rover_unity/README.md) |
| The motor model used by simulators | [rover_motor_model](../../src/simulation/rover_motor_model/README.md) |
