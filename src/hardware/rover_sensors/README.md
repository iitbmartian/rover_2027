# rover_sensors

Everything the arm reads: the frames of the arm's CAN boards turned into reading topics. The wheel boards are read by the board nodes of [`rover_can_boards`](../can_bus/rover_can_boards/README.md). It is the sibling of
[`rover_actuators`](../rover_actuators/README.md), which sends to the boards, and uses the same folders by controller
type. `rover_can_bus` owns the bus, and its `can_manager` judges the heartbeat replies. Sensor drivers of their own (IMU,
GPS and others) get a folder of their own when they come. The package depends on `rover_actuators` for one header,
`RequiredParams`, the reader of board parameters that both packages use: a value with no default in the code, and a
message that names the parameter and its files when one is missing.

<p align="center"><img src="diagrams/sensor_path.svg" alt="From a CAN frame to a reading topic: the sensor node of a board and its decoder, and the ODrive check"></p>

## Boards and controllers

The controller of each board is the one the [hardware page](../../../docs/hardware/README.md) and the
[firmware README](../../../firmware/README.md) state.

| Board | Controller | Class | Node | Bus |
|---|---|---|---|---|
| `wrist` | STM32 Black Pill, MCP2515 | `wrist` | `wrist_sensor` | `can1` |
| `base` | STM32 Black Pill, MCP2515 | `base` | `base_sensor` | `can1` |
| `shoulder`, `elbow` | ODrive (CANSimple) | `odrive` | `shoulder_sensor`, `elbow_sensor` | `can1` |

Every board has its own node, `<board>_sensor`, and every one runs the same program, `board_sensor_node` (plugin
`rover_sensors::BoardSensorNode`). The node reads the board of its parameter `device` and picks a decoder by the board
class that `configs/can/boards.yaml` gives it (parameter `class`). Frame layouts, scales and ids come only from `configs/can/`, through the parameter
file `rover_configs` writes for the node; a missing one stops the node and names it. Nodes, topics and settings are in
[INTERFACE](docs/INTERFACE.md), topics also in `contract.yaml`.

## Where things are

| To change | Look in |
|---|---|
| wrist and link base readings, the limit switches | `stm32_blackpill/arm/` |
| which decoder a board class gets | `stm32_blackpill/board_sensor_node.hpp` |
| ODrive readiness from heartbeats, its decoder | `odrive/` |
| a board's rx topic, frame counts, diagnostics | `shared/board_reader.hpp` |
| reading a frame layout from parameters | `shared/frame_params.hpp` |
| settings | `config/` |

```text
include/rover_sensors/<controller>/   headers of the logic and the decoders
src/board_sensor_node.cpp             the one plugin, a few lines
src/<controller>/                     <name>_logic.cpp (logic)
include/ and src/ hold the folders stm32_blackpill/ (arm/), odrive/ and shared/
```

The `CMakeLists.txt` globs find every `*_logic.cpp` and `*_node.cpp` below `src/`, at any depth. The plugin of a node
is `rover_sensors::<Name>Node` for `<name>_node.cpp`.

## Add a board class

For a new class, add `configs/can/boards.yaml` and a node line in `can/boards.yaml`, a decoder beside the
others (`stm32_blackpill/` or the folder of its controller) and a line in `BoardSensorNode::make_decoder`. The program
`board_sensor_node` serves the new class as it is. For `rover_configs`, add the class to `NodeParameters` and the
board nodes, and give the class a block `<class>_sensor` in `config/` and in `configs/can/names.yaml`.

## Run

```bash
rover build rover_sensors
ros2 launch rover_sensors sensors.launch.py                       # a sensor node per board, boards:=wrist,fr for some
ros2 launch rover_can_bus can.launch.py                               # the drivers, managers and the supervisor, the other half
```

Launch arguments: `boards` (empty starts every board), `respawn` (`true`), `topics` (`rover_can_bus`
`configs/can/names.yaml`), `arm_sensor_params` and `sensor_directions` (files of this package's
`config/`). The CAN interface has to be up first, see `rover_can_bus`.

## Topics

| Node | Reads | Publishes |
|---|---|---|
| `wrist_sensor` | `can/wrist/rx` | `wrist_readings`, `diagnostics` |
| `base_sensor` | `can/base/rx` | `base_readings`, `ls_base`, `diagnostics` |
| `shoulder_sensor`, `elbow_sensor` | `can/<board>/rx` | `hw/arm/<board>/odrive_status`, `diagnostics` |

Topic names are templates in `configs/can/names.yaml`, `{device}` the board. Types and QoS are in
`contract.yaml`. Settings are in `config/` (`arm.yaml`, `directions.yaml`); ids and frame layouts are in `configs/can/`.

## Test

```bash
rover test unit rover_sensors     # logic: frame decoding, readiness
rover test ros2 rover_sensors     # nodes with fake boards, launch and contract
```

Suites: `src/tests/unit/hardware/rover_sensors` and `src/tests/ros2/hardware/rover_sensors`. The path from a frame to a
reading is drawn from `diagrams/sensor_path.flow.yaml`.
