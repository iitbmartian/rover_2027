# rover_can_boards

One node per CAN board. In this stage a board node asks its board for a heartbeat, reads the
replies from rover_can_bus's driver and publishes whether the board is ready; the data frames
follow with the frame codec. Heartbeat and health live here and not in rover_can_bus, which keeps
the health of the bus (frames per board, silent and lost boards, load).

## Usage

    ros2 launch rover_can_boards boards.launch.py boards:=fr,wrist params:=<file>   # the board nodes
    ros2 launch rover_bringup hardware.launch.py boards:=fr params:=<file>          # buses and nodes
    ros2 topic echo hw/fr/health                                                    # the verdict of a board
    ros2 run rover_can_boards stm32_board_node --ros-args -r __node:=fr_board --params-file <file>

The launch takes the boards, the program of each (by the message pair of its class) and the parameter
file `<board>_board.yaml` from rover_configs, which writes them out of `configs/can/boards.yaml`.
`params:=` adds parameter files with a block `<board>_board`, `overrides:=` is one file of blocks
under node names, loaded last by every node. A wheel's `config_hash` comes from the launch.

## What all

One template, `BoardNode`, two programs: `stm32_board_node` and `odrive_axis_node`. Node name
`<board>_board`, one process per board.

| Topic | Type | Direction | Holds |
|---|---|---|---|
| `can/<board>/rx` | `rover_msgs/CanFrame` | in | the frames of the board; the node reads its heartbeat reply |
| `can/<board>/tx` | `rover_msgs/CanFrame` | out | the heartbeat request, every `heartbeat.period` (the board's commands have other publishers until they move here) |
| `hw/<board>/health` | `rover_msgs/BoardHeartbeat` | out | latched; ready and why not, delay, wrong replies, status bits; at each reply, at each change and every `health_period` |
| `diagnostics` | `diagnostic_msgs/DiagnosticArray` | out | one status `<board>_board: <board>` at `diagnostics_rate` |

| Parameters | Meaning |
|---|---|
| `board`, `node_id`, `rx_topic`, `tx_topic`, `health_topic`, `diagnostics_topic` | who the node is and its topics (`defaults.topics` of `configs/can/boards.yaml`, the same names the drivers, the supervisor and the old board nodes get) |
| `rx_depth`, `tx_depth`, `diagnostics_rate`, `health_period` | queue depths, diagnostics rate in Hz, seconds between two health reports |
| `heartbeat.reply`, `heartbeat.timeout` | the rx frame of the heartbeat and the seconds a right reply keeps the board alive |
| `heartbeat.request`, `heartbeat.period`, `heartbeat.value_max` | for a board that is asked: the tx frame, the seconds between requests, the largest number |
| `rx.<reply>.type`, `.length`, `.fields`, `.field.<name>.offset`, `.type` | the layout of the reply (a field `sum` when the board answers a request) |
| `tx.<request>.type`, `.length`, `.field.first` and `.field.second` `.offset`, `.type` | the layout of the request |
| `status.field`, `status.names` | the reply field with the status bits, and the name of bit 0, 1, ... |
| `ready.conditions`, `ready.<name>.field` and `.equals`, or `.status` and `.clear`, and `.reason` | the conditions of readiness, in order; the first that fails is the reason. A field rule without `.equals` (a hash the launch could not compute) is not checked |

Each value is set in a file, never in the code; a missing one stops the node and names it.

## Debugging

| Symptom | Look at |
|---|---|
| node stops with `parameter ... is not set` | the parameter file of the node: `ros2 launch ... params:=<file>` |
| `ready` false, reason `no heartbeat reply yet` | `ros2 topic echo can/<board>/rx`: does the driver run (`rover can status`), is the board powered, are node id and reply type right |
| reason `wrong heartbeat reply` | `candump <interface>,<request id>:7FF,<reply id>:7FF`: compare the reply sum with the request's two numbers; a late reply of more than one request is wrong |
| reason `restarted`, `protocol version N`, `flashed with another configuration` | the status bits and the config hash of the reply, and the board's firmware |
| the supervisor shows a board unhealthy | `hw/<board>/health` carries the reason |

The theory is in [docs/can](../../../../docs/can/README.md).

## Where things are

| What | Where |
|---|---|
| heartbeat numbers and verdict, no ROS | `include/rover_can_boards/heartbeat/`, `src/heartbeat/` |
| node, parameters, diagnostics | `include/rover_can_boards/board/`, `src/board/` |
| the two programs | `src/stm32/stm32_board_node.cpp`, `src/odrive/odrive_axis_node.cpp` |
| launch | `launch/boards.launch.py` |
| topics | `contract.yaml` |

## Tests

| Suite | Proves |
|---|---|
| `src/tests/unit/hardware/can_bus/rover_can_boards/` | the numbers of a request, the sum and its width, the verdicts on recorded requests and replies, late by one, ready and status |
| `src/tests/ros2/hardware/can_bus/rover_can_boards/` | a node against the cases of `support/board_cases/heartbeats.yaml`: requests on vcan0 through the driver, verdicts on replies, the launch and the contract |
| `src/tests/ros2/bringup/rover_bringup/test_hardware_launch.py` | `hardware.launch.py`: one board starts its own bus only |
