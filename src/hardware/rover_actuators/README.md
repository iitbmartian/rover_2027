# rover_actuators

Everything the rover moves: wheels, steering, the arm joints (wrist, shoulder, elbow, link base) and the gripper.
Each node takes a command topic and writes the CAN frames of its board to `can/<board>/tx`. The package reads
nothing from a bus: what the boards say is read by [`rover_sensors`](../rover_sensors/README.md), and `can_manager`
of `rover_can`, which owns the bus, judges the heartbeat replies.

The code is organised by controller. The STM32 Black Pill boards share one generic node, `BoardActuatorNode`, and a
small shape for each board class; the ODrives have their own folder; the stop guard, heartbeat and frame settings
are shared. Ids, frame layouts, heartbeat and gear ratios are not in the C++: `rover_configs` writes them from
`configs/` and the launch file gives each node its file.

![A command goes through the guard and the range check into a frame on can/board/tx; a stopped guard sends a stop frame, a bad value is refused and counted, and the heartbeat goes out beside it. rover_can writes the bus, can0 for the wheels and can1 for the arm boards.](diagrams/actuator_path.svg)

## Boards and nodes

| Board | Controller | Node | Input topic | Output | Bus |
|---|---|---|---|---|---|
| fr, fl, br, bl | STM32 Black Pill | `wheel_actuator` | `hw/drive/duty`, `can/health` | `can/{fr,fl,br,bl}/tx`, `diagnostics` | `can0` |
| none, the drive adapter | none | `drive_actuator` (Python) | `mobility/effort_cmd`, `safety/estop`, `can/health` | `hw/drive/duty`, `mobility/applied_effort` | none |
| wrist | STM32 Black Pill | `wrist_actuator` | `wrist_commands` | `can/wrist/tx`, `diagnostics` | `can1` |
| link base | STM32 Black Pill | `base_actuator` | `base_commands` | `can/base/tx`, `diagnostics` | `can1` |
| gripper | STM32 Black Pill | `gripper_actuator` | `gripper_commands`, `gripper_readings` | `can/gripper/tx`, `diagnostics` | `can1` |
| shoulder, elbow | ODrive | `odrive_actuator` | `arm_position_commands`, `odrive_status` | `can/{shoulder,elbow}/tx`, `diagnostics` | `can1` |

Types and QoS are in [`contract.yaml`](contract.yaml). Which bus carries a board is `configs/can/nodes.yaml`.
`wheel_actuator` serves four boards from one `JointState`, so it is a node of its own beside the generic one.

## Where things are

| To change | Look in |
|---|---|
| what a wrist or link base command becomes (two motors) | `stm32_blackpill/motor_pair/` |
| the gripper frame, the servo hold, the start message | `stm32_blackpill/gripper/` |
| how a wheel duty becomes a motors frame, the wheel heartbeat | `stm32_blackpill/wheel/`, `wheel_actuator_node.cpp` |
| what every single board node does (guard, tx topic, refusals) | `stm32_blackpill/board_actuator_node.hpp` |
| how an effort becomes duty, pacing, the wheel health stop | `rover_actuators/stm32_blackpill/` (Python) |
| the ODrive start sequence, readiness, position and velocity frames | `odrive/` |
| e-stop, zero first, stale commands; a board's heartbeat; frame settings | `shared/` |
| frame layouts and node ids | `configs/can/classes/`, `configs/can/nodes.yaml` |
| behaviour settings of a node | `config/wheels.yaml`, `arm.yaml`, `directions.yaml`, `real_drive.yaml` |

```text
include/rover_actuators/  stm32_blackpill/ (board_actuator_node.hpp, wheel/, motor_pair/, gripper/)  odrive/  shared/
src/                      stm32_blackpill/ (<name>_actuator_node.cpp, same class folders)  odrive/  shared/
rover_actuators/          stm32_blackpill/  Python: drive_actuator_node.py, send_pacer.py, board_stop.py
```

A node source in `src/<controller>/` becomes the component and the executable `<name>_node` of the same name; logic
files end in `_logic.cpp`. File names stay unique in the package, since class and target names come from them.

## Run

```bash
rover build rover_actuators
ros2 launch rover_actuators actuators.launch.py          # every actuator node, boards:=wrist,gripper for some
ros2 launch rover_bringup can_hardware.launch.py        # the driver, every board node and can_manager
```

Launch arguments: `boards` (empty starts every board), `respawn` (`true`), `topics` (`rover_can` `config/can_topics.yaml`),
`wheel_params`, `arm_params` and `actuator_directions` (files of this package's `config/`). The arm nodes and
`drive_actuator` follow `safety/estop` (`obey_estop`, `estop_timeout`): they send stop frames while it is on, and the
arm moves only with the `estop` node of `rover_safety` running. The e-stop starts released.

The CAN interface has to be up first, see `rover_can`. Do not start `rover_can`'s own launch file as well, and do
not run it next to the electronics `can_controller` and `mobility_can` nodes. A restarted driver sends zero to the
motors and waits for a new command. Every node reports in `diagnostics`, one status `<node>: <board>` per board
with `board`, `refused` (commands not sent because a value was not finite or out of range) and what else it counts.

## Latest command wins

Every command path keeps the newest command only. `hw/drive/duty` (`duty_depth` in `real_drive.yaml`), the command
topics of the actuator nodes (`command_depth`) and the `can/<board>/tx` publishers (`tx_depth`) have a history of 1,
and the ODrives and the gripper, which are sent one-off events, 4. A duty command becomes one frame per board, so a
board is never queued more than its newest `motors` frame. `drive_actuator` holds back at most one effort (`SendPacer`)
and sends the newest. The heartbeat logic is unchanged: `drive_actuator` gives zero duty until `can/health` shows
every wheel board healthy, which needs its heartbeat replies after a restart. What the board firmware does with the
commands it receives: [INTERFACE](docs/INTERFACE.md#what-the-board-firmware-does-with-commands).

## Add an actuator kind

A board of class `wheel` or `odrive` is an entry in `configs/can/nodes.yaml`, with no code. A new class is a shape,
a node file of a few lines and its settings: the steps are in
[actuators](../../../docs/hardware/actuators.md#add-a-board-or-a-board-class).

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
