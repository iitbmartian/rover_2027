# rover_sensors

Everything the rover reads: the frames of the CAN boards turned into reading topics. It is the sibling of
[`rover_actuators`](../rover_actuators/README.md), which sends to the boards, and uses the same folders by controller
type. `rover_can` owns the bus, and its `can_manager` judges the heartbeat replies. Sensor drivers of their own (IMU,
GPS and others) get a folder of their own when they come. The package depends on `rover_actuators` for one header,
`RequiredParams`, the reader of board parameters that both packages use: a value with no default in the code, and a
message that names the parameter and its files when one is missing.

<p align="center"><img src="diagrams/sensor_path.svg" alt="From a CAN frame to a reading topic: the sensor node of a board and its decoder, and the ODrive check"></p>

## Boards and controllers

The controller of each board is the one the [hardware page](../../../docs/hardware/README.md) and the
[firmware README](../../../firmware/README.md) state.

| Board | Controller | Class | Node | Bus |
|---|---|---|---|---|
| `fr`, `fl`, `br`, `bl` | STM32 Black Pill, MCP2515 | `wheel` | `fr_sensor`, `fl_sensor`, `br_sensor`, `bl_sensor` | `can0` |
| `wrist` | STM32 Black Pill, MCP2515 | `wrist` | `wrist_sensor` | `can1` |
| `base` | STM32 Black Pill, MCP2515 | `base` | `base_sensor` | `can1` |
| `gripper` | STM32 Black Pill, MCP2515 | `gripper` | `gripper_sensor` | `can1` |
| `shoulder`, `elbow` | ODrive (CANSimple) | `odrive` | `shoulder_sensor`, `elbow_sensor` | `can1` |

Every board has its own node, `<board>_sensor`, and every one runs the same program, `board_sensor_node` (plugin
`rover_sensors::BoardSensorNode`). The node reads the board of its parameter `device` and picks a decoder by the board
class that `configs/can/nodes.yaml` gives it (parameter `class`). Frame layouts, scales and ids come only from `configs/can/`, through the parameter
file `rover_configs` writes for the node; a missing one stops the node and names it. Nodes, topics and settings are in
[INTERFACE](docs/INTERFACE.md), topics also in `contract.yaml`.

## Where things are

| To change | Look in |
|---|---|
| how a wheel frame becomes `WheelBoardState`, the READY rule | `stm32_blackpill/wheel/` (C++) |
| how states become wheel feedback | `rover_sensors/stm32_blackpill/` (Python, `drive_sensor`) |
| wrist and link base readings, the limit switches | `stm32_blackpill/arm/` |
| the gripper readings and the streaming check | `stm32_blackpill/arm/gripper_decoder.hpp` |
| which decoder a board class gets | `stm32_blackpill/board_sensor_node.hpp` |
| ODrive readiness from heartbeats, its decoder | `odrive/` |
| a board's rx topic, frame counts, diagnostics | `shared/board_reader.hpp` |
| reading a frame layout from parameters | `shared/frame_params.hpp` |
| settings | `config/` |

```text
include/rover_sensors/<controller>/   headers of the logic and the decoders
src/board_sensor_node.cpp             the one plugin, a few lines
src/<controller>/                     <name>_logic.cpp (logic)
rover_sensors/stm32_blackpill/        Python: drive_sensor_node.py, board_gate.py, wheel_track.py, rate_window.py
include/ and src/ hold the folders stm32_blackpill/ (wheel/, arm/), odrive/ and shared/
```

The `CMakeLists.txt` globs find every `*_logic.cpp` and `*_node.cpp` below `src/`, at any depth. The plugin of a node
is `rover_sensors::<Name>Node` for `<name>_node.cpp`.

## Add a board class

For a new class, add `configs/can/classes/<class>.yaml` and a node line in `can/nodes.yaml`, a decoder beside the
others (`stm32_blackpill/` or the folder of its controller) and a line in `BoardSensorNode::make_decoder`. The program
`board_sensor_node` serves the new class as it is. For `rover_configs`, add the class to `NodeParameters` and the
board nodes, and give the class a block `<class>_sensor` in `config/` and in `rover_can` `config/can_topics.yaml`.

## Run

```bash
rover build rover_sensors
ros2 launch rover_sensors sensors.launch.py                       # a sensor node per board, boards:=wrist,fr for some
ros2 launch rover_can can.launch.py                               # the drivers, managers and the supervisor, the other half
```

Launch arguments: `boards` (empty starts every board), `respawn` (`true`), `topics` (`rover_can`
`config/can_topics.yaml`), `wheel_sensor_params`, `arm_sensor_params` and `sensor_directions` (files of this package's
`config/`). The CAN interface has to be up first, see `rover_can`.

## Topics

| Node | Reads | Publishes |
|---|---|---|
| `fr_sensor` ... `bl_sensor` | `can/<wheel>/rx` | `hw/drive/<wheel>/wheel_state`, `hw/drive/<wheel>/limit`, `diagnostics` |
| `drive_sensor` (real drive adapter) | `hw/drive/{fr,fl,br,bl}/wheel_state`, `mobility/applied_effort`, `can/<bus>/health` | `mobility/wheel_feedback`, `mobility/joint_states` |
| `wrist_sensor` | `can/wrist/rx` | `wrist_readings`, `diagnostics` |
| `base_sensor` | `can/base/rx` | `base_readings`, `ls_base`, `diagnostics` |
| `gripper_sensor` | `can/gripper/rx` | `gripper_readings`, `diagnostics` |
| `shoulder_sensor`, `elbow_sensor` | `can/<board>/rx` | `hw/arm/<board>/odrive_status`, `diagnostics` |

Topic names are templates in `rover_can` `config/can_topics.yaml`, `{device}` the board. Types and QoS are in
`contract.yaml`. Settings are in `config/` (`wheels.yaml`, `arm.yaml`, `directions.yaml`); the drive
settings are in `configs/mobility/targets/real_drive.yaml`; ids and frame layouts are in `configs/can/`.

## Test

```bash
rover test unit rover_sensors     # logic: frame decoding, readiness, wheel tracking
rover test ros2 rover_sensors     # nodes with fake boards, launch and contract
```

Suites: `src/tests/unit/hardware/rover_sensors` and `src/tests/ros2/hardware/rover_sensors`. The path from a frame to a
reading is drawn from `diagrams/sensor_path.flow.yaml`.
