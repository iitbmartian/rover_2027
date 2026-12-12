# Mobility

Documentation of the software that makes the rover drive: the steering and wheel control nodes and what they read and
write. The entry point for code is [src/controls/mobility](../../src/controls/mobility/README.md). The pages here keep to the
ROS boundary of mobility: topics, services, parameters and timing. The CAN bus, the wheel boards, the simulators and the
operator input have their own documents, linked below.

```
docs/mobility/
  README.md              this index
  overview.md            scope, neighbours, folder layout, dependencies
  data-flow.md           operator input to the adapter and back
  nodes.md               every node: job, inputs, outputs, timers, failure behaviour
  topics-and-messages.md every topic and service with type, QoS and rate
  parameters.md          every parameter file in configs/mobility, with units
  steering-modes.md      the four modes and the mode service
  safety-and-estop.md    e-stop, brake, timeouts and stale data
  health.md              the mobility_health report
  dynamic-mode.md        control_mode dynamic: slope term, observers, slip, parameters
  park-retreat-and-guard.md  the safety guard, the park supervisor and the park retreat
  auto-tuner.md          the autotune node: phases, aborts, outputs, parameters
  startup-and-launch.md  launch files, arguments and start order
  testing.md             suites, commands and what each checks
  troubleshooting.md     symptom, likely cause, check
  glossary.md            terms used in these pages
  diagrams/              *.flow.yaml sources and the *.svg drawn from them
```

| Question | Page |
|---|---|
| What is in mobility and how do the packages depend on each other? | [overview](overview.md) |
| How does a stick movement reach a wheel? | [data-flow](data-flow.md) |
| What does node X read, write and do when its input stops? | [nodes](nodes.md) |
| Which topic carries what, at which rate and QoS? | [topics-and-messages](topics-and-messages.md) |
| Where is a number set, and in which unit? | [parameters](parameters.md) |
| How do I change the steering mode? | [steering-modes](steering-modes.md) |
| What happens on an e-stop or when data goes stale? | [safety-and-estop](safety-and-estop.md) |
| What does `mobility/health` say? | [health](health.md) |
| How does the dynamic mode change the loops, and how do I turn it on? | [dynamic-mode](dynamic-mode.md) |
| What does the guard do, and when does the rover back down a slope on its own? | [park-retreat-and-guard](park-retreat-and-guard.md) |
| How do I tune the PID gains with the auto tuner? | [auto-tuner](auto-tuner.md) |
| How do I start the stack? | [startup-and-launch](startup-and-launch.md) |
| How do I run the tests? | [testing](testing.md) |
| It does not move. Where do I look? | [troubleshooting](troubleshooting.md) |

## Neighbours

Each neighbour documents itself. These pages name the topic that connects to it and stop there.

| Neighbour | Connects through | Documented in |
|---|---|---|
| Operator input | `cmd_vel_teleop`, `mobility/steer_rate_cmd`, `mobility/set_steer_mode` | [rover_teleop](../../src/controls/teleop/rover_teleop/README.md), [rover_joy](../../src/hardware/input/rover_joy/README.md) |
| Navigation | `cmd_vel_nav` | [rover_nav2](../../src/autonomy/rover_nav2/README.md) |
| E-stop owner | `safety/estop`, `safety/estop_request` | [rover_safety](../../src/controls/safety/rover_safety/README.md) |
| Real rover adapter | `mobility/effort_cmd`, `mobility/wheel_feedback` | [rover_actuators](../../src/hardware/rover_actuators/README.md), [rover_sensors](../../src/hardware/rover_sensors/README.md), [rover_can](../../src/hardware/can_bus/rover_can/README.md), [docs/can](../can/README.md) |
| Simulator and fake adapters | the same two topics | [rover_gazebo](../../src/simulation/rover_gazebo/README.md), [rover_unity](../../src/simulation/rover_unity/README.md), [rover_fakes](../../src/tests/support/rover_fakes/README.md) |
| State estimation | `mobility/joint_states`, `mobility/wheel_odom` | [rover_ekf](../../src/autonomy/rover_ekf/README.md) |
| Launch | `mobility.launch.py` | [rover_bringup](../../src/bringup/rover_bringup/README.md) |
| Motor data and gain background | `rover_motors.yaml`, the gains of `loops.yaml` | [motors](../hardware/motors.md), [drive_parameters](../hardware/drive_parameters.md), [targets/README](../../configs/mobility/targets/README.md) |

The code rules for all packages are in [docs/structure](../structure/README.md).
