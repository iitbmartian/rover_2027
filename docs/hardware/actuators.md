# Actuators: how rover_actuators drives each board

Detail behind the [package README](../../src/hardware/rover_actuators/README.md). Frames and the electronics side
are in [INTERFACE](../../src/hardware/rover_actuators/docs/INTERFACE.md); ids and layouts are in
[configs](../../configs/README.md). The controller of each board is the one in
[hardware](README.md#microcontroller-boards): wheels, wrist and link base are STM32 Black Pill boards, the
shoulder and elbow are ODrives. The wheel boards run through the board nodes of
[rover_can_boards](../../src/hardware/can_bus/rover_can_boards/README.md); `rover_actuators` serves the arm boards.

## Controller of each board

| Board | Class | Controller | Node | Source folder |
|---|---|---|---|---|
| wrist | `wrist` | STM32 Black Pill | `wrist_actuator` | `stm32_blackpill/motor_pair/` |
| base (link base) | `base` | STM32 Black Pill | `base_actuator` | `stm32_blackpill/motor_pair/` |
| shoulder, elbow | `odrive` | ODrive (CANSimple), not an STM32 Black Pill board | `shoulder_actuator` (axis 1), `elbow_actuator` (axis 2) | `odrive/` |

The classes are those of [boards.yaml](../../configs/can/boards.yaml); no board there is an ESP32. Every board has
its own process of one executable, `board_actuator_node`, named `<board>_actuator`; the class of the board picks
what it does. Its settings are the block of its class (`wrist_actuator`, `odrive_actuator`, ...) in `config/`, which
the launch gives it under its own name.

## Wheels

The four wheel boards (`wheel` class, STM32 Black Pill, F411 for fr, others unknown) are served by
`rover_can_boards`. Each has a board node `<w>_board` in `rover_can_boards`, which sends the heartbeat requests, decodes the frames into
`hw/<w>/state`, publishes `hw/<w>/health` and, with `accept_commands: true` (the wheel class), encodes
`hw/<w>/command` into the 5 byte `motors` frame: drive duty, steering duty and a sequence number 1 to 255 (0 is
the safe frame). While `safety/brake` is engaged the node sends the safe frame (zero duty).

`wheel_boards` of [rover_drive_control](../../src/controls/mobility/rover_drive_control/README.md) sits on top. It
owns the effort to duty step (deadband, `max_duty`, start and stop effort, pacing), which motor steers and which
drives, the signs, the effort timeout and the health gate. A wheel whose `hw/<w>/health` is not ready is skipped. Its values are the `wheel_boards` block of `configs/mobility/targets/real_drive.yaml`.
It turns the board states into `mobility/wheel_feedback` and `mobility/joint_states`. What the real and simulated
adapters share (`EffortIntake`, `AdapterNode`, `FeedbackNode`, `DutyShaper`) is in
[rover_drive_adapter_kit](../../src/controls/mobility/rover_drive_adapter_kit/README.md), the joint names and message codecs in
[rover_drive_joints](../../src/controls/mobility/rover_drive_joints/README.md) and the simulated motor model in
[rover_motor_model](../../src/simulation/rover_motor_model/README.md).

`mobility.launch.py domain:=real can:=true` starts `wheel_boards` and `hardware.launch.py` of `rover_bringup` (the
CAN drivers, managers and the board nodes). When it sends (`wheel_boards` block):

| Event | `hw/<w>/command` goes out |
|---|---|
| a new effort | at once; two sends are at least `min_send_interval` (8 ms) apart, so a flood of efforts gives at most 125 commands a second, each with the newest effort |
| a brake engages | at once, whatever the spacing |
| no new effort for `repeat_after` (20 ms) | the last effort again, then at `update_rate` (100 Hz); zeros once `effort_timeout` passed |
| `send_on_arrival: false` | only at `update_rate`: an effort waits up to 10 ms |

The bench stand-in for the wheel boards is `fake_wheels` of `rover_fakes`: four fake boards on `can/<w>/rx` and
`can/<w>/tx`, so the real board nodes and `wheel_boards` run on a bench. The other targets'
adapters use the same board topics: [rover_gazebo](../../src/simulation/rover_gazebo/README.md),
[rover_unity](../../src/simulation/rover_unity/README.md) and
[rover_fakes](../../src/tests/support/rover_fakes/README.md).

```bash
ros2 launch rover_bringup mobility.launch.py domain:=real can:=true input:=joy
ros2 launch rover_fakes bench.launch.py        # beside mobility.launch.py, fake wheel boards on a virtual bus
ros2 service call /safety/brake_request std_srvs/srv/SetBool "{data: false}"   # releases (the node starts released)
```

## Arm boards

- Wrist and link base (`stm32_blackpill/motor_pair/`): a command of -1 to 1 becomes direction and PWM,
  `|command| * command.pwm_max`, and the direction byte says the sign. A command outside -1..1 or not finite sends
  nothing and counts as `refused`.
- Shoulder and elbow ODrives (`odrive/`): the start sequence (closed loop, then position control) is sent until a
  status confirms it; positions go through gear ratio, offset and direction, with the velocity feed forward. A
  status counts from its `header.stamp`. Each ODrive has its own node: `shoulder_actuator` and `elbow_actuator` both
  read `arm_position_commands` and take their own axis (`axis`, 1 or 2, from the order of `boards.yaml`), and each
  reads the status of its own board on `hw/arm/<board>/odrive_status`. Each axis is judged alone: one not ready or
  out of limit leaves the other moving.
- The heartbeat is sent by `can_bus`, not by these nodes, and only `can_manager` judges the replies.

## Values from configs, none in the code

Node ids, frame types, lengths, offsets, scales, `pwm_max`, servo bytes, ODrive node ids, gear ratios,
zero offsets, states and `heartbeat_timeout` have no default in the C++. `rover_configs` writes them from
`configs/can/boards.yaml` and `configs/arm/boards.yaml` into
`share/rover_configs/ros/<node>.yaml`, which the launch file gives each node. A node started without one stops at
once with `parameter <name> is unset: it comes from configs/can/boards.yaml ...`. Tests set them or use
the generated files. Behaviour settings (timeouts, depths, directions) keep their defaults in `config/`.

## Changing a frame layout

Edit the class in `configs/can/boards.yaml`, build `rover_configs` and restart: the launch file gives each node
its layouts. A bad value stops the node with the parameter's name. Settings are read at start only.

## Add a board or a board class

A new board of a known class is an entry in `configs/can/boards.yaml`: no code.
The arm launch starts its two nodes, `<board>_sensor` and `<board>_actuator`. For a new class, for example a drill on an STM32 Black Pill, in the order of `code:characterize` and
`test:write`:

1. Add the board (`bus: can1`) and its class with its frames to `configs/can/boards.yaml`.
2. Write the failing tests: logic in `src/tests/unit/hardware/rover_actuators/test_<class>.cpp`, the node in
   `src/tests/ros2/hardware/rover_actuators/test_<class>_node.py`.
3. Add a shape under `include/rover_actuators/stm32_blackpill/<class>/<class>_shape.hpp`: a class that says which
   message it takes and which boards it serves, and turns a command into `Frames` (a frame and its board index)
   with `put_motor` or `FrameSpec` of `shared/motor_command.hpp`, refusing what is not finite or out of range.
   One board: `single_board` and `alone`. Its contract is at the top of
   `stm32_blackpill/board_actuator_node.hpp`.
4. Add `src/stm32_blackpill/<class>_actuator_node.cpp`: a class of a few lines derived from
   `BoardActuatorNode<YourShape>`. The CMake globs build `<class>_actuator_node` with no list to edit.
5. Add the node's section to `config/arm.yaml` (and `directions.yaml`), the topics to `contract.yaml`, a row to the
   README and the frames to `docs/INTERFACE.md`; add the class to `SETTINGS` of `rover_configs` `board_nodes.py` and
   its parameters to `NodeParameters`.
6. The reading side goes to `rover_sensors` the same way.
