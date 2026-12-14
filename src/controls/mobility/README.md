# Mobility

Everything that makes the rover drive: the steering and wheel control nodes, the dynamic control mode and the PID auto tuner, the
maths and message codecs they share, and the adapter kit that every drive target builds on. The e-stop, the operator input and the
hardware live next door and are linked below. Reference pages with every topic, parameter and timing are in
[docs/mobility](../../../docs/mobility/README.md).

## Layout

```
src/controls/mobility/
  rover_drive_control/        nodes: swerve_kinematics, wheel_controller, wheel_odometry, model_joints, mobility_health, autotune
    rover_drive_control/        steering/  loops/  pid/  dynamic/  outputs/  tuning/  odometry/  model/  health/
    config/  launch/  docs/     wiring files, mobility_nodes.launch.py, HEALTH.md and SAFETY.md
  rover_drive_kinematics/     library: wheel geometry and steering maths, no ROS
  rover_drive_joints/         library: joint names and the feedback codecs
  rover_drive_adapter_kit/    library: what every drive adapter shares
configs/mobility/             tuned parameter files of the whole drive stack
```

## Package map

| Package or node | Group | Job | Owner (`CODEOWNERS`) |
|---|---|---|---|
| [`rover_drive_control`](rover_drive_control/README.md) | `controls/mobility` | the drive stack, six nodes | `@ApratimAnand336` `@emphiasarmlorn` |
| `swerve_kinematics` | `rover_drive_control` | `cmd_vel` and the steering mode to wheel setpoints, serves `mobility/set_steer_mode` | same |
| `wheel_controller` | `rover_drive_control` | eight PID loops, classic or dynamic, safety state, `mobility/effort_cmd`, `mobility/state` | same |
| `wheel_odometry` | `rover_drive_control` | body motion and pose from the wheels | same |
| `model_joints` | `rover_drive_control` | `joint_states` under the names of the robot model | same |
| `mobility_health` | `rover_drive_control` | whether data and commands flow for every wheel | same |
| `autotune` | `rover_drive_control` | one PID tuning run through `wheel_controller`, in place of `swerve_kinematics` | same |
| [`rover_drive_kinematics`](rover_drive_kinematics/README.md) | `controls/mobility` | steering and body motion maths | same |
| [`rover_drive_joints`](rover_drive_joints/README.md) | `controls/mobility` | joint names, `WheelFeedback` and `JointState` codecs | same |
| [`rover_drive_adapter_kit`](rover_drive_adapter_kit/README.md) | `controls/mobility` | effort shaping and feedback publishing shared by the adapters | same |
| [`rover_safety`](../safety/rover_safety/README.md) | `controls/safety` | the `estop` node, owner of `safety/estop` | same |
| [`rover_motor_model`](../../simulation/rover_motor_model/README.md) | `simulation` | motor and joint model of the simulators | same |
| [`rover_description`](../../description/rover_description/README.md) | `description` | `rover_motors.yaml` and the wheel geometry the guard and the tuner read | `@ramsinghal08` `@ApratimAnand336` |
| [`rover_teleop`](../teleop/rover_teleop/README.md) | `controls/teleop` | operator input to `cmd_vel_teleop`, steering rate and mode | `@ramsinghal08` |
| [`rover_joy`](../../hardware/input/rover_joy/README.md) | `hardware/input` | the joystick device, `joy` | `@ramsinghal08` |
| [`rover_actuators`](../../hardware/rover_actuators/README.md), [`rover_sensors`](../../hardware/rover_sensors/README.md) | `hardware` | the real rover adapter, `drive_actuator` and `drive_sensor` | `@ramsinghal08` |
| [`rover_can`](../../hardware/can_bus/rover_can/README.md) | `hardware/can_bus` | CAN transport under the real adapter | `@ramsinghal08` `@RitvikNainawatee1` |
| [`rover_gazebo`](../../simulation/rover_gazebo/README.md), [`rover_unity`](../../simulation/rover_unity/README.md), [`rover_fakes`](../../tests/support/rover_fakes/README.md) | `simulation`, `tests/support` | adapters of the other targets | `@Pradyun-307`, `@ApratimAnand336`, none |
| [`rover_msgs`](../../interfaces/rover_msgs/README.md) | `interfaces` | `DriveState`, `SteerModes`, `WheelFeedback`, `SetSteerMode`, `DriveGuard`, `DriveSlip`, `SlopeEstimate`, `AutotuneStatus` | `@ramsinghal08` `@madhav48` |
| [`rover_bringup`](../../bringup/rover_bringup/README.md) | `bringup` | `mobility.launch.py` | `@ramsinghal08` `@madhav48` |
| [`configs/mobility`](../../../configs/mobility/README.md) | repository root | tuned parameter files | the default line: `@ramsinghal08` |

## System overview

![Operator input and navigation feed twist_mux, the mobility nodes feed the drive adapter, and the adapter returns the feedback](../../../docs/mobility/diagrams/system-overview.svg)

*Mobility between the command sources and the drive adapter of the target. The adapter is the next box.*

## Data flow

![cmd_vel from twist_mux through swerve_kinematics and wheel_controller to the adapter, and the readers of the feedback](../../../docs/mobility/diagrams/data-flow.svg)

*From a command source to the adapter, as topics. Steps, timings and the feedback loop are in [data-flow](../../../docs/mobility/data-flow.md).*

| Topic | Type | From to |
|---|---|---|
| `cmd_vel` | `TwistStamped` | `twist_mux` to `swerve_kinematics` |
| `mobility/wheel_setpoints` | `JointState` | `swerve_kinematics` (or `autotune`) to `wheel_controller` |
| `mobility/effort_cmd` | `JointState` | `wheel_controller` to the adapter |
| `mobility/wheel_feedback` | `WheelFeedback` | the adapter to the drive nodes |
| `mobility/state` | `DriveState` | `wheel_controller` to readers |
| `safety/estop` | `Bool` | `estop` to the mux, the drive nodes and the adapter |

## Steering modes

`swerve_kinematics` solves `ackermann`, `crab`, `spot` and `explicit`. The modes and the meaning of each axis are set in
`configs/mobility/nodes/steering.yaml` and announced on the latched topic `mobility/steer_modes`. Speeds stop at `max_speed`
(0.6 m/s, `configs/mobility/limits.yaml`).

![A request is refused for an unknown name, answered at once for the mode in use, or sets the mode and publishes it](../../../docs/mobility/diagrams/steer-mode-service.svg)

*The `mobility/set_steer_mode` service. Modes and limits are in [steering-modes](../../../docs/mobility/steering-modes.md).*

## E-stop and brake

The e-stop is a message, not a power cut. A stop request locks `twist_mux`, closes the command gate of `swerve_kinematics` and
makes `wheel_controller` brake, or cut the effort when no wheel reports.

![A stop request locks the mux and the kinematics, and the controller brakes or cuts the effort. A release is refused inside the hold-off](../../../docs/mobility/diagrams/estop-brake.svg)

*From a stop request to a release. Details and the stale data rules are in [safety-and-estop](../../../docs/mobility/safety-and-estop.md).*

## Dynamic mode and auto tuner

`control_mode: dynamic` in `configs/mobility/nodes/loops.yaml` (or `control_mode:=dynamic` at launch) runs the eight loops with
a slope term, disturbance observers, a slip detector and a safety guard with a park supervisor. The guard flags a parked hold on a
slope that overheats and, with `park.retrace: true`, the rover backs down the path it just drove. **Nothing checks what is behind
the rover.** An e-stop or any braking state ends the retreat. The real rover stays on `classic`.

![One tick of the dynamic mode: the park supervisor, the slope term, the observers, the safety guard and the eight PIDs](../../../docs/mobility/diagrams/dynamic-loop.svg)

*One tick of the loops in dynamic mode. Parts and parameters are in [dynamic-mode](../../../docs/mobility/dynamic-mode.md), the guard
and the retreat in [park-retreat-and-guard](../../../docs/mobility/park-retreat-and-guard.md).*

`autotune:=true` starts the PID auto tuner in place of `swerve_kinematics`. It excites the wheels, fits a model per loop, applies
gains that pass its checks, verifies them and rolls back what is worse, then ends. Phases, aborts and outputs are in
[auto-tuner](../../../docs/mobility/auto-tuner.md).

## Start order

![Start order of the parts of mobility.launch.py](../../../docs/mobility/diagrams/startup-order.svg)

*The order in which `rover_bringup` `mobility.launch.py` lists its parts. It starts `mobility_health` by default. Arguments and
examples are in [startup-and-launch](../../../docs/mobility/startup-and-launch.md).*

## Run

```bash
rover build rover_drive_control
ros2 launch rover_bringup mobility.launch.py domain:=gazebo include_sim:=true input:=keyboard
ros2 launch rover_bringup mobility.launch.py domain:=gazebo include_sim:=true control_mode:=dynamic
ros2 launch rover_bringup mobility.launch.py domain:=gazebo include_sim:=true autotune:=true
ros2 launch rover_drive_control mobility_nodes.launch.py nodes:=mobility_health   # beside a running stack
```

## Test

```bash
rover test rover_drive_control rover_drive_kinematics rover_drive_joints rover_drive_adapter_kit rover_safety
```

The suites are in `src/tests/{unit,ros2}/controls/mobility/<package>` and `src/tests/ros2/system/mobility`. Offline batches for the
guard and the tuner are in `src/tests/tools/drive_harness`. [testing](../../../docs/mobility/testing.md) lists what each one covers.

## More

| Page | Subject |
|---|---|
| [overview](../../../docs/mobility/overview.md) | scope and package dependencies |
| [nodes](../../../docs/mobility/nodes.md) | every node: inputs, outputs, timers, failure behaviour |
| [topics-and-messages](../../../docs/mobility/topics-and-messages.md) | every topic with type, QoS and rate |
| [parameters](../../../docs/mobility/parameters.md) | every parameter file with units |
| [dynamic-mode](../../../docs/mobility/dynamic-mode.md) | slope term, observers, slip, `dynamic.yaml` |
| [park-retreat-and-guard](../../../docs/mobility/park-retreat-and-guard.md) | the guard, the park supervisor and the retreat |
| [auto-tuner](../../../docs/mobility/auto-tuner.md) | the tuning run and `autotune.yaml` |
| [health](../../../docs/mobility/health.md) | the `mobility/health` report |
| [troubleshooting](../../../docs/mobility/troubleshooting.md) | symptom, likely cause, check |
| [glossary](../../../docs/mobility/glossary.md) | terms |
| [motors](../../../docs/hardware/motors.md), [drive_parameters](../../../docs/hardware/drive_parameters.md) | motor data and how the gains were set |
