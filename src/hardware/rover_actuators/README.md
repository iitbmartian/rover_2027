# rover_actuators

Everything the rover moves: wheels, steering, the arm joints (wrist, shoulder, elbow, link base) and the gripper.
Each node takes a command topic and writes the CAN frames of its board to `can/<board>/tx`. The package reads
nothing from a bus: what the boards say is read by [`rover_sensors`](../rover_sensors/README.md), and `can_manager`
of `rover_can`, which owns the bus, judges the heartbeat replies.

Every board of `configs/can/nodes.yaml` has its own process, `<board>_actuator`, and all of them are one program,
`board_actuator_node` (plugin `rover_actuators::BoardActuatorNode`), which picks what the board is sent by parameter
`class`. The STM32 Black Pill boards share `ShapeActuator` and a small shape for each class (wheel, wrist, base,
gripper), with a tx topic and a heartbeat for the board. An ODrive node serves one axis, `OdriveActuator`, in its own
folder; the stop guard, heartbeat and frame settings are shared. Ids, frame layouts, heartbeat and gear ratios are not in the C++: `rover_configs` writes them from
`configs/` and the launch file gives each node its file.

![A command goes through the guard and the range check into a frame on can/board/tx; a stopped guard sends a stop frame, a bad value is refused and counted, and the heartbeat goes out beside it. rover_can writes the bus, can0 for the wheels and can1 for the arm boards.](diagrams/actuator_path.svg)

## Boards and nodes

| Board | Controller | Node | Input topic | Output | Bus |
|---|---|---|---|---|---|
| fr, fl, br, bl | STM32 Black Pill | `fr_actuator` ... `bl_actuator` | `hw/drive/<w>/duty`, `can/health` | `can/<w>/tx`, `diagnostics` | `can0` |
| none, the drive adapter | none | `drive_actuator` (Python) | `mobility/effort_cmd`, `safety/brake`, `can/health` | `hw/drive/{fr,fl,br,bl}/duty`, `mobility/applied_effort` | none |
| wrist | STM32 Black Pill | `wrist_actuator` | `wrist_commands` | `can/wrist/tx`, `diagnostics` | `can1` |
| link base | STM32 Black Pill | `base_actuator` | `base_commands` | `can/base/tx`, `diagnostics` | `can1` |
| gripper | STM32 Black Pill | `gripper_actuator` | `gripper_commands`, `gripper_readings` | `can/gripper/tx`, `diagnostics` | `can1` |
| shoulder, elbow | ODrive | `shoulder_actuator`, `elbow_actuator` | `arm_position_commands` (its own axis), `hw/arm/<b>/odrive_status` | `can/<b>/tx`, `diagnostics` | `can1` |

Types and QoS are in [`contract.yaml`](contract.yaml). Which bus carries a board is `configs/can/nodes.yaml`.

## Where things are

| To change | Look in |
|---|---|
| what a wrist or link base command becomes (two motors) | `stm32_blackpill/motor_pair/` |
| the gripper frame, the servo hold, the start message | `stm32_blackpill/gripper/` |
| how a wheel duty becomes a motors frame, a board held back | `stm32_blackpill/wheel/` |
| which class gets which shape, the one node | `src/board_actuator_node.cpp` |
| what every STM32 board node does (guard, tx topic, refusals) | `stm32_blackpill/shape_actuator.hpp` |
| how an effort becomes duty, the four duty topics, pacing, the wheel health stop | `rover_actuators/stm32_blackpill/` (Python) |
| the ODrive start sequence, readiness, position and velocity frames of one axis | `odrive/` |
| brake, zero first, stale commands; the heartbeat of each board; frame settings | `shared/` |
| frame layouts and node ids | `configs/can/classes/`, `configs/can/nodes.yaml` |
| behaviour settings of a node | `config/wheels.yaml`, `arm.yaml`, `directions.yaml`; the drive settings are in `configs/mobility/targets/real_drive.yaml` |

```text
include/rover_actuators/  stm32_blackpill/ (shape_actuator.hpp, wheel/, motor_pair/, gripper/)  odrive/  shared/
src/                      board_actuator_node.cpp  stm32_blackpill/ (class folders)  odrive/  shared/
rover_actuators/          stm32_blackpill/  Python: drive_actuator_node.py, wheel_duties.py, send_pacer.py, board_stop.py
```

`src/board_actuator_node.cpp` is the one component and executable; logic files end in `_logic.cpp` and go into the
core library. File names stay unique in the package.

## Run

```bash
rover build rover_actuators
ros2 launch rover_actuators actuators.launch.py          # one node per board, boards:=fr,wrist for some
ros2 launch rover_can can.launch.py                      # the drivers, managers and the supervisor, the other half
```

Launch arguments: `boards` (empty starts every board), `respawn` (`true`), `topics` (`rover_can` `config/can_topics.yaml`),
`wheel_params`, `arm_params` and `actuator_directions` (files of this package's `config/`). The arm nodes and
`drive_actuator` follow `safety/brake` (`obey_brake`): the arm nodes send stop frames while it is engaged. They keep
the last state heard, so the arm moves while the `brake` node is down. After
the start, a release or (ODrives) a lost axis, an arm node refuses every command that is not zero until a zero
command comes: `pause_as_zero` is `0` in `config/arm.yaml`, so a pause in the commands does not count.

The wheel nodes hear no brake (`obey_brake: false` in `config/wheels.yaml`): the wheels hold still by braking with
the motors, and each wheel node sends the braking effort that `drive_actuator` passes. See [actuator settings](../../../docs/hardware/actuator_settings.md).

The CAN interface has to be up first, see `rover_can`. Do not start `rover_can`'s own launch file as well, and do
not run it next to the electronics `can_controller` and `mobility_can` nodes. A restarted driver sends zero to the
motors and waits for a new command. Every node reports in `diagnostics`, one status `<node>: <board>` per board
with `board`, `refused` (commands not sent because a value was not finite or out of range) and what else it counts.

## Latest command wins

Every command path keeps the newest command only. The `hw/drive/<w>/duty` topics (`duty_depth` in `configs/mobility/targets/real_drive.yaml`), the command
topics of the actuator nodes (`command_depth`) and the `can/<board>/tx` publishers (`tx_depth`) have a history of 1,
and the ODrives and the gripper, which are sent one-off events, 4. A duty command becomes one frame for its board, so a
board is never queued more than its newest `motors` frame. `drive_actuator` checks all eight duties before it sends
any of the four topics, so no wheel is driven while another one's duty is refused. `drive_actuator` holds back at most one effort (`SendPacer`)
and sends the newest. The heartbeat logic is unchanged: `drive_actuator` gives zero duty until `can/health` shows
every wheel board healthy, and a wheel node sends its board no duty while `can/health` calls it silent, and counts
the command. What the firmware does with commands: [INTERFACE](docs/INTERFACE.md#what-the-board-firmware-does-with-commands).

## Settings

A board node reads its settings through `RequiredParams` (`shared/required_params.hpp`, which `rover_sensors` uses
too) with no default in the code, and a missing one stops it, naming the parameter and its files. Topic names
repeat `can_topics.yaml` of `rover_can`, and a test proves them equal; `{device}` in a topic is the board's name.
`rover_configs` writes `class`, `device`, `node_id` and `id_shift` into each node's file: `class` picks what the board
is sent (a class the node does not serve stops it), `id_shift` sets the largest frame type and node id. The settings
files keep one block per class (`wheel_actuator`, `odrive_actuator`, ...), which the launch gives every board node of
the class. An ODrive node also gets `axis` (1: `pos1` and `vel1` of `ArmCommand`, 2: `pos2` and `vel2`), `gear_ratio`
and `zero_offset_turns`, and reads `<board>.invert` (`directions.yaml`) and the limits `<board>.max_velocity`,
`<board>.min_position` and `<board>.max_position` (`arm.yaml`) of its own board.

## Add an actuator kind

A board of an existing class is an entry in `configs/can/nodes.yaml`, with no code. A new class is a shape, one line
in `src/board_actuator_node.cpp` and its settings: [steps](../../../docs/hardware/actuators.md#add-a-board-or-a-board-class).

## Detail

| Topic | Page |
|---|---|
| controller of each board, wheels, drive adapter, arm boards, where the values come from | [actuators](../../../docs/hardware/actuators.md) |
| stop guard settings, directions and swaps | [actuator settings](../../../docs/hardware/actuator_settings.md) |
| frames, what the firmware still has to change, checks before a rover test | [INTERFACE](docs/INTERFACE.md) |
| ids and frame layouts | [configs](../../../configs/README.md), [CAN](../../../docs/can/README.md) |

## Test

```bash
rover test unit rover_actuators     # logic: guard, frames, ODrive sequence, pacing
rover test ros2 rover_actuators     # nodes with fake boards, launch, safety
```
Tests that need a bus use `vcan0` and are skipped without it.
