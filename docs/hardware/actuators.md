# Actuators: how rover_actuators drives each board

Detail behind the [package README](../../src/hardware/rover_actuators/README.md). Frames and the electronics side
are in [INTERFACE](../../src/hardware/rover_actuators/docs/INTERFACE.md); ids and layouts are in
[configs](../../configs/README.md). The controller of each board is the one in
[hardware](README.md#microcontroller-boards): wheels, wrist, link base and gripper are STM32 Black Pill boards, the
shoulder and elbow are ODrives.

## Controller of each board

| Board | Class | Controller | Node | Source folder |
|---|---|---|---|---|
| fr, fl, br, bl | `wheel` | STM32 Black Pill (F411 for fr, others unknown) | `wheel_actuator`, four boards in one node | `stm32_blackpill/wheel/` |
| wrist | `wrist` | STM32 Black Pill | `wrist_actuator` | `stm32_blackpill/motor_pair/` |
| base (link base) | `base` | STM32 Black Pill | `base_actuator` | `stm32_blackpill/motor_pair/` |
| gripper | `gripper` | STM32 Black Pill | `gripper_actuator` | `stm32_blackpill/gripper/` |
| shoulder, elbow | `odrive` | ODrive (CANSimple), not an STM32 Black Pill board | `odrive_actuator` | `odrive/` |

The classes are those of [nodes.yaml](../../configs/can/nodes.yaml); no board there is an ESP32.

## Wheels

`wheel_actuator` sends; `wheel_sensor` of `rover_sensors` reads what the boards say. It is the generic
`BoardActuatorNode` with `WheelShape`, serving four boards: a tx topic, a status and heartbeat numbers for each.

- `hw/drive/duty` (`JointState`, `effort` is duty -1 to 1) becomes one 5 byte `motors` frame per board: drive
  duty, steering duty and a sequence number 1 to 255 (0 is the safe frame). A command with a missing joint or a
  value that is not finite or out of range sends nothing; the driver then sends its safe frame.
- Each board is sent two random numbers every `heartbeat.period`, one drawn pair plus 0 (fr) to 3 (bl). The
  heartbeat goes on while duty is held back or stopped. `can_manager` judges the reply (the sum).
- A board that `can/health` calls unhealthy, lost or stopped is sent no duty, and each command is counted in its
  `refused`. A report older than `health_timeout` holds nothing back. `diagnostics` has one status
  `wheel_actuator: <w>` per board, WARN while commands are refused or after `command_timeout` without one.
- The stop guard of the arm nodes is part of this node too ([settings](actuator_settings.md)), and is switched off
  here (`obey_estop: false` in `wheels.yaml`): the wheels hold still against an e-stop by braking with the motors,
  `drive_actuator` passes the braking effort, and the node sends that duty on. With `obey_estop: true` an engaged
  or silent e-stop gives every board a zero duty frame, held back boards included. A silent e-stop is judged by
  `drive_actuator`, by `estop_timeout` of `configs/mobility/estop_timeout.yaml`.

### Drive adapter

On the real rover the adapter is two nodes: `drive_actuator` turns `mobility/effort_cmd` into `hw/drive/duty`, and
`drive_sensor` of `rover_sensors` turns the boards' wheel states into `mobility/wheel_feedback`. Neither opens the
bus. What the real and simulated adapters share (`EffortIntake`, `AdapterNode`, `FeedbackNode`, `DutyShaper`) is in
[rover_drive_adapter_kit](../../src/controls/mobility/rover_drive_adapter_kit/README.md), the joint names and message codecs in
[rover_drive_joints](../../src/controls/mobility/rover_drive_joints/README.md) and the simulated motor model in
[rover_motor_model](../../src/simulation/rover_motor_model/README.md).
`mobility.launch.py domain:=real` runs both nodes in one process, `drive_adapter` of `rover_bringup` (a crash ends
both, and the driver's safe frames stop the wheels). `ros2 run` of `drive_actuator` starts one alone, given
`can_topics.yaml` of `rover_can` and `configs/mobility/targets/real_drive.yaml` with `--params-file`. It uses rclpy's events executor.

`drive_actuator` sends zero on silence, on exit and while a wheel board is not healthy, passes the braking effort
on e-stop, and publishes the applied effort on `mobility/applied_effort`, which is what the feedback carries.
When it sends (`configs/mobility/targets/real_drive.yaml`):

| Event | `hw/drive/duty` goes out |
|---|---|
| a new effort | at once; two sends are at least `min_send_interval` (8 ms) apart, so a flood of efforts gives at most 125 commands a second, each with the newest effort |
| an e-stop engages | at once, whatever the spacing |
| no new effort for `repeat_after` (20 ms) | the last effort again, then at `update_rate` (100 Hz); zeros once `effort_timeout` passed |
| `send_on_arrival: false` | only at `update_rate`: an effort waits up to 10 ms |

`backend: dryrun` only logs the commands. On the command line name the node,
`-p drive_actuator:backend:=dryrun`: a plain `-p backend:=dryrun` loses to the `drive_actuator` block of the
settings file. The bench stand-in for the wheel boards is `fake_wheels` of `rover_fakes`; the other targets'
adapters use the same names: [rover_gazebo](../../src/simulation/rover_gazebo/README.md),
[rover_unity](../../src/simulation/rover_unity/README.md) and
[rover_fakes](../../src/tests/support/rover_fakes/README.md).

```bash
ros2 launch rover_bringup mobility.launch.py domain:=real input:=joy
ros2 launch rover_fakes bench.launch.py        # beside mobility.launch.py, no boards
ros2 service call /safety/estop_request std_srvs/srv/SetBool "{data: false}"   # releases (the node starts released)
```

## Arm boards

- Wrist and link base (`stm32_blackpill/motor_pair/`): a command of -1 to 1 becomes direction and PWM,
  `|command| * command.pwm_max`, and the direction byte says the sign. A command outside -1..1 or not finite sends
  nothing and counts as `refused`.
- Gripper (`stm32_blackpill/gripper/`): one motor and one servo. It is sent its start message every `start.period`
  until it streams (judged from `gripper_readings`; until then its heartbeat is paused). When `gripper_commands`
  stop, its motor is stopped and the servo held (`hold`).
- Shoulder and elbow ODrives (`odrive/`): the start sequence (closed loop, then position control) is sent until a
  status confirms it; positions go through gear ratio, offset and direction, with the velocity feed forward. A
  status counts from its `header.stamp`. `active_axes` and `devices` stand in the `arm.yaml` of both packages and
  must agree: `odrive_actuator` warns once about an active axis it has had no status for after 5 s, and about a
  status of an axis it does not know.
- Each board gets two random numbers every `heartbeat.period` and replies with their sum; only `can_manager`
  judges the replies. Each node of the wrist, base and gripper shows `heartbeat` (`sending`, `paused` or `off`).

## Values from configs, none in the code

Node ids, frame types, lengths, offsets, scales, heartbeat, `pwm_max`, servo bytes, ODrive node ids, gear ratios,
zero offsets, states and `heartbeat_timeout` have no default in the C++. `rover_configs` writes them from
`configs/can/classes/<class>.yaml`, `configs/can/nodes.yaml` and `configs/boards/` into
`share/rover_configs/ros/<node>.yaml`, which the launch file gives each node. A node started without one stops at
once with `parameter <name> is unset: it comes from configs/can/classes/<class>.yaml ...`. Tests set them or use
the generated files. Behaviour settings (timeouts, depths, directions) keep their defaults in `config/`.

## Changing a frame layout

Edit the class file in `configs/can/classes/`, build `rover_configs` and restart: the launch file gives each node
its layouts. A bad value stops the node with the parameter's name. Settings are read at start only.

## Add a board or a board class

A new board of class `wheel` or `odrive`, whose node serves every board of the class, is an entry in
`configs/can/nodes.yaml` and `configs/boards/<board>.yaml`: no code. The classes `wrist`, `base` and `gripper` have
one board each in `rover_configs` (`NodeParameters._single`); a second one needs a node name there, and no change
here. For a new class, for example a drill on an STM32 Black Pill, in the order of `code:characterize` and
`test:write`:

1. Add the board to `configs/can/nodes.yaml` (`bus: can1`) and its frames to `configs/can/classes/<class>.yaml`.
2. Write the failing tests: logic in `src/tests/unit/hardware/rover_actuators/test_<class>.cpp`, the node in
   `src/tests/ros2/hardware/rover_actuators/test_<class>_node.py`.
3. Add a shape under `include/rover_actuators/stm32_blackpill/<class>/<class>_shape.hpp`: a class that says which
   message it takes and which boards it serves, and turns a command into `Frames` (a frame and its board index)
   with `put_motor` or `FrameSpec` of `shared/motor_command.hpp`, refusing what is not finite or out of range.
   One board: `single_board` and `alone`; four: `WheelShape`. Its contract is at the top of
   `stm32_blackpill/board_actuator_node.hpp`.
4. Add `src/stm32_blackpill/<class>_actuator_node.cpp`: a class of a few lines derived from
   `BoardActuatorNode<YourShape>`. The CMake globs build `<class>_actuator_node` with no list to edit.
5. Add the node's section to `config/arm.yaml` (and `directions.yaml`), the topics to `contract.yaml`, a row to the
   README and the frames to `docs/INTERFACE.md`; add the class to `BOARD_NODES` of `rover_configs` and its
   parameters to `NodeParameters`.
6. The reading side goes to `rover_sensors` the same way.
