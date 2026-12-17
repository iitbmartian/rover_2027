# Actuators: how each board is driven

Detail behind the [package README](../../src/hardware/can_bus/rover_can_boards/README.md). Frames and the electronics
side are in [INTERFACE](../../src/hardware/can_bus/rover_can_boards/docs/INTERFACE.md); ids and layouts are in
[configs](../../configs/README.md). The controller of each board is the one in
[hardware](README.md#microcontroller-boards): wheels, wrist and link base are STM32 Black Pill boards, the
shoulder and elbow are ODrives. Every board runs through its board node in
[rover_can_boards](../../src/hardware/can_bus/rover_can_boards/README.md).

## Controller of each board

| Board | Class | Controller | Node |
|---|---|---|---|
| wrist | `wrist` | STM32 Black Pill | `wrist_board` (`rover_can_boards`) |
| base (link base) | `base` | STM32 Black Pill | `base_board` (`rover_can_boards`) |
| shoulder, elbow | `odrive` | ODrive (CANSimple), not an STM32 Black Pill board | `shoulder_board`, `elbow_board` (`rover_can_boards`, program `odrive_axis_node`) |

The classes are those of [boards.yaml](../../configs/can/boards.yaml); no board there is an ESP32. Every board has its
own process, `<board>_board`; the message pair of its class (`stm32` or `odrive`) picks the program.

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

- Wrist and link base: `arm_boards` of [rover_arm_control](../../src/controls/arm/rover_arm_control/README.md) maps
  each arm motor to a board motor with its sign (`configs/arm/boards.yaml`), holds the zero lock and the command age,
  and sends `hw/wrist/command` and `hw/base/command` (`Stm32BoardCommand`). The board node encodes a duty of -1 to 1
  as direction byte and PWM (`full: 255` in `configs/can/boards.yaml`) and sends the safe frame (both PWM zero) while
  `safety/brake` is engaged.
- Shoulder and elbow ODrives: `arm_boards` sends each axis the start sequence (closed loop, then position control)
  until its `hw/<board>/state` confirms it, then velocities through the gear ratio, offset and direction of
  `configs/arm/boards.yaml`, as `OdriveAxisCommand` on `hw/<board>/command`. A state counts from its stamp. Each axis
  is judged alone: one not ready or out of limit leaves the other moving. The board node only encodes the command
  into CANSimple frames and decodes the heartbeat.
- The heartbeat is sent by the board nodes of `rover_can_boards`.

## Values from configs, none in the code

Node ids, frame types, lengths, offsets and scales have no default in the C++. `rover_configs` writes them from
`configs/can/boards.yaml` into `share/rover_configs/ros/<node>.yaml`, which the launch file gives each board node. A
node started without one stops at once, naming the parameter and its file. The arm's gear ratios, zero offsets,
limits and ODrive numbers are in `configs/arm/boards.yaml`, read by `arm_boards`.

## Changing a frame layout

Edit the class in `configs/can/boards.yaml`, build `rover_configs` and restart: the launch file gives each node
its layouts. A bad value stops the node with the parameter's name.

## Add a board or a board class

A new board of a known class is an entry in `configs/can/boards.yaml`: no code. The board node of
`rover_can_boards` starts with `hardware.launch.py`, and the arm's `arm_boards` takes the board's motors in
`configs/arm/boards.yaml`. A new STM32 class, for example a drill, is a class with its frames in
`configs/can/boards.yaml` (messages `stm32`) and a control node that sends `Stm32BoardCommand`: no new board node is
needed. A new ODrive board is an entry of class `odrive` there plus its
axis in `configs/arm/boards.yaml`.
