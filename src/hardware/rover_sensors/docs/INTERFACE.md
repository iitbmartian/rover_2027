# rover_sensors interface

What each node reads, what it publishes and how its settings are laid out. The topic list with QoS is
`contract.yaml`; names are set in `configs/can/names.yaml`, where `{device}` stands for the board.

## Nodes

| Controller | Node | Input topic | Output | Board | Bus |
|---|---|---|---|---|---|
| STM32 Black Pill | `wrist_sensor` | `can/wrist/rx` | `wrist_readings`, `diagnostics` | wrist | `can1` |
| STM32 Black Pill | `base_sensor` | `can/base/rx` | `base_readings`, `ls_base`, `diagnostics` | link base | `can1` |
| ODrive | `shoulder_sensor`, `elbow_sensor` | `can/<board>/rx` | `hw/arm/<board>/odrive_status` (per heartbeat, and once when a ready axis goes silent), `diagnostics` | one ODrive each | `can1` |

Every board node is one class, `BoardSensorNode`, the one plugin `rover_sensors::BoardSensorNode` and program
`board_sensor_node`. The launch starts it once per board of `configs/can/boards.yaml` and names it `<board>_sensor`, the
name of the parameter file `rover_configs` writes for it. The board is the parameter `device`. Its class (`wrist`,
`base`, `odrive`) is the parameter `class`, which selects the decoder. Any other class stops the
node with a message that names it. A new class adds a decoder and a line in `BoardSensorNode::make_decoder`.

Sensor nodes send nothing to a bus. The arm sensor nodes start with `sensors.launch.py`. The wheel boards are read by the board nodes of `rover_can_boards`, started by `hardware.launch.py` (or `mobility.launch.py domain:=real can:=true`).

## Values

No frame type, length, offset, scale, board name or node id is written in the C++ code. Each comes from the parameter
file that `rover_configs` writes for the node from `configs/can/`. A node that misses one stops at start with
`parameter <name> is unset`. What stays in the node files of this package is behaviour: history depths,
diagnostics rates, the ODrive check period and the wiring in `config/directions.yaml`.

| Parameter | From | Every node |
|---|---|---|
| `class`, `device`, `node_id`, `id_shift` | `rover_configs` | yes |
| frame layouts of the class | `rover_configs` | yes |
| `axis` (1 or 2) | `rover_configs` | ODrive only, read by its actuator node, checked here when given |
| topic names | `configs/can/names.yaml`, block of the class | yes |
| behaviour | `config/arm.yaml`, block `<class>_sensor` | yes |

The launch gives each node the block of its class (`wrist_sensor`, `base_sensor`,
`odrive_sensor`) under its own name. The setting `active_axes` of the nodes that served
several boards are refused by name: with one ODrive attached, the launch is given that board alone.

## Boards

- Settings are in `config/arm.yaml`; the sending side's are in `rover_actuators`. The byte
  codec is `rover_can_bus`'s `rover_can_bus_codec`.
- `diagnostics` has one status `<board>_sensor: <board>`: `board`, `decoded`, `ignored` (short or unreadable
  frames, WARN while new ones come), `refused` (always 0). A board whose decoding throws is no longer read and
  reports ERROR; the other boards' nodes go on.

## Directions and swaps

Every two way choice about what is read is in `config/directions.yaml` (what is sent: the file of the same name in
`rover_actuators`). Change the file and restart; as it is, it changes nothing.

| Node | Setting | `true` / `false` |
|---|---|---|
| `base_sensor` | `swap_limit_switches` | `true`: left and right exchanged in `ls_base` |
| `base_sensor` | `limit_pressed_is_one` | `false`: a pressed switch reads 0 |

Directions of the wheel motors and sensors are set in the wheel firmware (`configs/can/boards.yaml`) and the wheel signs in the `wheel_boards` block of `configs/mobility/targets/real_drive.yaml`.
