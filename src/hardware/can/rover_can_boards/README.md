# rover_can_boards

One node per CAN board. A board node asks its board for a heartbeat, reads the replies from
rover_can_bus's driver and publishes whether the board is ready. It decodes the data frames of its
board into the state on `hw/<board>/state` and encodes `hw/<board>/command` into frames. It applies the
scaling of the frame protocol only. Signs, limits, pacing and joint names belong to the control
packages. Heartbeat and health live here and not in rover_can_bus, which keeps the health of
the bus (frames per board, silent and lost boards, load).

The board node takes one command, `hw/<board>/command`, and knows no brake. The command comes from the board's command
mux, `<board>_command_mux`, which `boards.launch.py` starts beside the board node:

| Rank | Input | What the mux sends on `hw/<board>/command` |
|---|---|---|
| 1 | `safety/brake` engaged | the stop of the board, at once and for each command that arrives |
| 2 | `hw/<board>/bench_command` younger than `bench_hold` (0.5 s) | the Bench's command; the controls are dropped |
| 3 | `hw/<board>/controls_command` | the controls' command |

The stop of an STM32 board is duty 0 for each of its motors; the servo of the gripper board gets no position, so it holds. An ODrive axis gets velocity 0, and only when a velocity was the
last thing it was told: after a mode change a velocity would move it. A release sends nothing, so the next command
moves the board again.

The board node passes a command that is not zero only while the board is ready, whoever sends it, the Bench too. A
silent board, one flashed with another configuration and one that just restarted get their stop instead, and the
dump and the diagnostics say why. A zero command always passes.

The mux says who drives on `hw/<board>/command_source`, a latched `std_msgs/String`: `brake`, `bench`, `controls`, or
`none` before the first command. The Bench is the node of
`rover_bench`. Simulators start neither: they take `hw/<board>/command` directly.

Who owns what: the board node decodes and encodes only. `wheel_joints` of rover_joints owns the mobility
physics and safety of the wheels, `arm_joints` of rover_joints the ODrives' (gears,
signs, zeros, gains, start sequence), and `arm_boards` of rover_arm_control the arm's other boards (motor map, signs, zero lock). `configs/can/boards.yaml` holds board facts only and is the one place for each board's topic
names. [boards](../../../../docs/hardware/boards.md) describes each board class and how to add a board or a class.

## Usage

    ros2 launch rover_can_boards boards.launch.py boards:=fr,wrist params:=<file>   # board nodes and muxes
    ros2 launch rover_bringup hardware.launch.py boards:=fr params:=<file>          # buses and nodes
    ros2 topic echo hw/fr/health                                                    # the verdict of a board
    ros2 topic echo hw/fr/state                                                     # what the board reports
    ros2 run rover_can_boards stm32_board_node --ros-args -r __node:=fr_board --params-file <file>

The launch takes the boards, the program of each (by the message pair of its class) and the parameter
file `<board>_board.yaml` from rover_configs, which writes them out of `configs/can/boards.yaml`.
`params:=` adds parameter files with a block `<board>_board`, `overrides:=` is one file of blocks
under node names, loaded last by every node. A wheel's `config_hash` comes from the launch.

## What all

One template, `BoardNode<Fields>`, three programs: `stm32_board_node` (two motors), `stm32_servo_board_node` (one motor and a servo, the gripper) and `odrive_axis_node`. Node name
`<board>_board`, one process per board.

| Topic | Type | Direction | Holds |
|---|---|---|---|
| `can/<board>/rx` | `rover_msgs/CanFrame` | in | the frames of the board; the node reads its heartbeat reply |
| `can/<board>/tx` | `rover_msgs/CanFrame` | out | the heartbeat request, every `heartbeat.period`; the frames of a command and the safe frames, for a board that takes commands |
| `hw/<board>/state` | `Stm32BoardState`, `Stm32ServoBoardState` or `OdriveBoardState` | out | the newest value of every field, once per cycle of the board (see below); a value the board does not send is NaN or -1 |
| `hw/<board>/command` | `Stm32BoardCommand`, `Stm32ServoBoardCommand` or `OdriveBoardCommand` | in | read only while `accept_commands` is true; each command is encoded and sent at once; a value that is NaN or -1 is not set |
| `hw/<board>/health` | `rover_msgs/BoardHeartbeat` | out | latched; ready and why not, delay, wrong replies, status bits; at each reply, at each change and every `health_period` |
| `diagnostics` | `diagnostic_msgs/DiagnosticArray` | out | one status `<board>_board: <board>` at `diagnostics_rate`; keys `heartbeat.*`, `rx.*`, `tx.*` and the units, listed below |

One state per cycle: the rx frames with the same `period` form a group, such as `motor1_sensors` and
`motor2_sensors` of a wheel board every 10 ms. The state is published once every frame of the group arrived. A
frame of the group arriving again first, or a frame of another group, publishes what is held before it, so a lost
frame costs one cycle. A frame alone in its period publishes at once. The state carries no frame names; the trace and the dump show them.

The diagnostics keys: `heartbeat.*` holds the verdict, its reason, the status bits set, the protocol version, the
config hash, the requests, replies, wrong replies, delay and age; `rx.*` the frames seen, decoded and refused, and
the states published; `tx.*`
the frames and commands sent and refused, the stop frames, the restarts and whether commands wait for a zero command;
`<side>.unit.<frame>.<field>` the unit of each field.

| Service | Type | Holds |
|---|---|---|
| `<board>_board/dump` | `std_srvs/Trigger` | the node's settings, heartbeat verdict and timings, counters, last refusals and recent events as text; answers in any state |

| Parameters | Meaning |
|---|---|
| `board`, `node_id`, `rx_topic`, `tx_topic`, `health_topic`, `diagnostics_topic` | who the node is and its topics (`defaults.topics` of `configs/can/boards.yaml`, the same names the drivers and the supervisor get) |
| `state_topic`, `command_topic` | the topics of the state and the command |
| `rx_depth`, `tx_depth`, `state_depth`, `command_depth`, `diagnostics_rate`, `health_period`, `restart_delay` | queue depths, diagnostics rate in Hz, seconds between two health reports, seconds from the first change of a restart parameter to the restart |
| `dump_service`, `event_log_size` | the name of the dump service and how many events it keeps |
| `trace.direction`, `trace.throttle` | `rx`, `tx`, `both` or `none`: the frames logged with their fields under the node's `rx` and `tx` loggers; seconds between two lines of one direction, 0 logs every frame |
| `accept_commands` | false: the node does not read the command topic; true: it encodes every command |
| `rx_frames`, `tx_frames` | the names of the data frames: those the board sends and those it is sent, the heartbeat frames of a board that is asked left out |
| `rx.<frame>.fields`, `.field.<name>.offset`, `.type`, `.zero`, `.scale`, `.invalid`, `.range`, `.unit` | a data frame the board sends: `<name>` is a field of the state message; value = (raw - zero) * scale, for a current the zero and scale of its sensor (`configs/can/current_sensors.yaml`), the raw `invalid` gives NaN, `range` gives `<name>_range` |
| `rx.<frame>.period` | seconds between two frames from the board, from boards.yaml; frames with the same period are published as one state, 0 or absent: at once |
| `tx.<frame>.fields`, `.field.<name>.offset`, `.type`, `.scale`, `.full`, `.sign_offset`, `.counter`, `.constant`, `.unit` | a data frame the board is sent: `<name>` is a field of the command message; raw = value * `full` (or value / `scale`), `sign_offset` is the byte of the direction, `counter` is `[first, last]` per frame sent |
| `tx.<frame>.send_when`, `.unless`, `.safe`, `.at_start`, `.cancels` | a bool command field that sends a frame without fields; command fields that hold the frame back; the bytes of its safe frame; false: the safe frame only after the frame was sent; frames whose safe frame this one stops |
| `heartbeat.reply`, `heartbeat.timeout` | the rx frame of the heartbeat and the seconds a right reply keeps the board alive |
| `heartbeat.request`, `heartbeat.period`, `heartbeat.value_max` | for a board that is asked: the tx frame, the seconds between requests, the largest number |
| `rx.<reply>.type`, `.length`, `.fields`, `.field.<name>.offset`, `.type` | the layout of the reply (a field `sum` when the board answers a request) |
| `tx.<request>.type`, `.length`, `.field.first` and `.field.second` `.offset`, `.type` | the layout of the request |
| `status.field`, `status.names` | the reply field with the status bits, and the name of bit 0, 1, ... |
| `ready.conditions`, `ready.<name>.field` and `.equals`, or `.status` and `.clear`, and `.reason` | the conditions of readiness, in order; the first that fails is the reason. A field rule without `.equals` (a hash the launch could not compute) is not checked |

Each value is set in a file, never in the code; a missing one stops the node and names it. Every value
can change while the node runs (`ros2 param set /fr_board <name> <value>`), as the next section says. A frame
goes out when every command field it reads is set; a frame with only some set refuses the whole
command (counted and named in the diagnostics), and a value that does not fit its field is refused,
never wrapped. A frame whose values are all duties, all set and all 0, goes out as the safe frame of
`configs/can`, the stop of the board.

## Live parameters

Each parameter has one kind, listed in `BoardParameterTable`. A new value is checked first; a NaN, a number
that is not above zero or out of its range, a wrong type, a word that is not allowed, a topic name that is not
valid or a name that is no parameter of the node is refused with the reason, and nothing changes.

| Kind | Parameters | What happens |
|---|---|---|
| Live | `diagnostics_rate`, `health_period`, `heartbeat.period`, `heartbeat.timeout`, `restart_delay`, `trace.direction`, `trace.throttle`, `event_log_size` | applies at once, the node keeps running |
| Restart | `board`, `node_id`, every topic and service name, every depth, `accept_commands`, `heartbeat.reply`, `heartbeat.request`, `heartbeat.value_max`, `status.*`, `ready.*`, `rx_frames`, `tx_frames`, every `rx.*` and `tx.*` rule | the node rebuilds its parts |

A restart waits `restart_delay` after the first change, so changes made together share one restart, and a value
equal to the current one starts nothing. The node then:

1. sends the safe frames of its class (the stop);
2. rebuilds its subscriptions, publishers, service, timers, decoder, encoder and heartbeat from the new values;
3. answers every command with the safe frames, and sends none of them on, until a zero command arrives
   (every duty 0 for an STM32 board, velocity 0 for an ODrive axis), so a parameter change never
   moves the board;
4. logs the restart on the node's logger and in the event ring; the dump shows `restarts` and
   `waiting_for_zero`.

The heartbeat verdict starts again as not ready. The rebuild reads the parameters again, and the names it read become
the table of settable names, so a frame dropped from `rx_frames` takes its rules with it. ROS declares a parameter
only with a value, so a change that needs names the start file left out goes into the parameter file, followed by a
start of the node: a new frame, a `heartbeat.request` for a board that sends its heartbeat unasked, a first
`status.field`. Set live, such a change stops the rebuild at the first missing name, which it logs. A value the rebuild cannot use (a field outside its frame, a
missing rule) is logged, the old parts keep running, and commands still wait for a zero command.

    ros2 param set /fr_board health_period 1.0        # at once
    ros2 param set /fr_board state_topic hw/fr/other  # stop, rebuild after restart_delay, then wait for a zero command
    ros2 param set /fr_board node_id 300              # refused: node_id: 300 is not in 0 to 255

### The command mux

`configs/can/mux.yaml` holds the topics and times of every mux, and `MuxParameterTable` the kind and check of each.

| Kind | Parameters | What happens |
|---|---|---|
| Live | `bench_hold` (0.1 to 10 s), `check_period`, `restart_delay` | applies at once, also to the Bench command that holds the board now |
| Restart | `board`, every topic, `command_depth` | the mux sends the stop, rebuilds its topics, and answers every command with the stop until a zero command arrives; an engaged brake stays engaged |

    ros2 param set /fr_command_mux bench_hold 1.0                # at once
    ros2 param set /fr_command_mux bench_hold 0.0                # refused: bench_hold: 0.000000 is not in 0.100000 to 10.000000
    ros2 param set /fr_command_mux controls_topic hw/fr/other    # stop, rebuild, then wait for a zero command

## Check that it works

```bash
ros2 node list | grep -E 'fr_board|fr_command_mux'      # the board node and its mux
ros2 topic echo hw/fr/health --once                      # ready true, or the reason
ros2 topic hz hw/fr/state                                # the board's state, once per cycle of its frames
ros2 topic echo hw/fr/command_source --once              # brake, bench, controls or none
ros2 topic echo hw/fr/command --once                     # what the mux passed on
ros2 topic echo diagnostics --field status               # `fr_board: fr` with heartbeat.*, rx.*, tx.*
ros2 param get /fr_command_mux bench_hold                # 0.5
```

## Debugging

A board is debugged with its bus and its own node running. Each part of the node logs under a child logger:
`<board>_board.rx`, `.tx`, `.heartbeat` and `.command`.

    ros2 service call /fr_board/dump std_srvs/srv/Trigger | sed 's/\\n/\n/g'     # the node's state as text
    ros2 param set /fr_board trace.direction both                                # log rx and tx frames
    ros2 param set /fr_board trace.throttle 0.2                                  # at most one line per 0.2 s and direction
    ros2 param set /fr_board trace.direction none                                # trace off
    ros2 run rover_can_boards stm32_board_node --ros-args -r __node:=fr_board \
      --params-file <file> --log-level fr_board.command:=debug                   # one part more talkative
    ros2 topic echo diagnostics --field status                                   # heartbeat.*, rx.*, tx.*

A trace line reads `fr rx motor_state type 4 length 8 data 01 02 ... | motor1.current 0.5 A, ...`: the frame's
name, its bytes, then each decoded (rx) or commanded (tx) field by name and unit. The dump lists the settings,
the heartbeat verdict with its delay and age, the counters (decoded, refused, commands sent and refused), the restarts and whether commands wait for a zero command, the last refusal of each side and the recent events (verdict changes, refusals;
a repeat shows `(x3)`), newest last.

| Symptom | Look at |
|---|---|
| node stops with `parameter ... is not set` | the parameter file of the node: `ros2 launch ... params:=<file>` |
| `ready` false, reason `no heartbeat reply yet` | `ros2 topic echo can/<board>/rx`: does the driver run (`rover can status`), is the board powered, are node id and reply type right |
| reason `wrong heartbeat reply` | `candump <interface>,<request id>:7FF,<reply id>:7FF`: compare the reply sum with the request's two numbers; a late reply of more than one request is wrong |
| reason `restarted`, `protocol version N`, `flashed with another configuration` | the status bits and the config hash of the reply, and the board's firmware |
| the supervisor shows a board unhealthy | `hw/<board>/health` carries the reason |
| `rx.refused` rises | `last refusals` in the dump names the frame; trace `rx` to see its bytes |
| `tx.commands_refused` rises | the dump's `tx` refusal names the command field; trace `tx` shows what was sent |
| commands are refused with `waiting for a zero command after a restart` | a restart parameter changed: send a zero command (the control package does after its own restart) |
| commands are refused with `the board is not ready: <reason>` | the reason is the one of `hw/<board>/health`, see the rows above |
| frames go out while the brake is engaged | `hw/<board>/command_source` says `brake`: these are the stop the mux sends |

The theory is in [docs/can](../../../../docs/can/README.md).

## Where things are

| What | Where |
|---|---|
| heartbeat numbers and verdict, no ROS | `include/rover_can_boards/heartbeat/`, `src/heartbeat/` |
| frame decoding and encoding, safe frames, no ROS | `include/rover_can_boards/codec/`, `src/codec/` |
| the fields of the two message pairs by name | `include/rover_can_boards/stm32/`, `include/rover_can_boards/odrive/` |
| node, parameters, diagnostics | `include/rover_can_boards/board/`, `src/board/` |
| the kind and check of each parameter, no node | `include/rover_can_boards/board/board_parameter_table.hpp`, `src/board/board_parameter_table_logic.cpp` |
| the command mux: the rule, the stop and the parameter table without ROS, and its node | `include/rover_can_boards/mux/`, `src/mux/` |
| trace, dump text, event ring, no ROS | `include/rover_can_boards/debug/`, `src/debug/` |
| the three programs | `src/stm32/stm32_board_node.cpp`, `src/stm32/stm32_servo_board_node.cpp`, `src/odrive/odrive_axis_node.cpp` |
| launch | `launch/boards.launch.py` |
| topics | `contract.yaml` |

## Tests

| Suite | Proves |
|---|---|
| `src/tests/unit/hardware/can/rover_can_boards/` | the numbers of a request, the sum and its width, the verdicts on recorded requests and replies, late by one, ready and status |
| `src/tests/unit/hardware/can/rover_can_boards/` (`test_frame_decoder.cpp`, `test_frame_encoder.cpp`, `test_fields.cpp`) | scale, invalid marker, low byte, float32, range; `full` rounding, the sign byte, the counter wrap, `send_when`, `unless`, a frame partly set, safe frames; every message field by name and an unknown name refused |
| `src/tests/unit/hardware/can/rover_can_boards/` (`test_board_events.cpp`, `test_board_dump.cpp`, `test_board_trace.cpp`) | the event ring (changes only, repeats, capacity), the dump text, the trace sides, throttle and line |
| `src/tests/unit/hardware/can/rover_can_boards/test_board_parameter_table.cpp` | every declared parameter has a kind, the live set, each check refuses NaN, negative, out of range, wrong type and unknown names |
| `src/tests/unit/hardware/can/rover_can_boards/` (`test_command_mux.cpp`, `test_stop_command.cpp`, `test_mux_parameter_table.cpp`) | the rank brake, Bench, controls; the hold; the wait for a zero command after a restart; which stop each board gets and when an axis gets none; the kind and check of each parameter |
| `src/tests/ros2/hardware/can/rover_can_boards/test_command_mux.py` | a running mux: Bench forwarded, controls dropped then back; the stop at the brake, for each command under it and at a start with the brake engaged; a live hold, refused values, a restart with the wait for a zero, the brake held through it |
| `src/tests/ros2/hardware/can/rover_can_boards/test_board_debug.py` | the dump service on a running node, the trace set live and logged under `rx` and `tx`, wrong settings refused |
| `src/tests/ros2/hardware/can/rover_can_boards/test_board_live_parameters.py` | a live value acts at once, a restart value sends the stop, rebuilds once for two changes and holds commands until a zero command, wrong values refused |
| `src/tests/ros2/hardware/can/rover_can_boards/` | a node against the cases of `support/board_cases/heartbeats.yaml`: requests on vcan0 through the driver, verdicts on replies, the launch and the contract; `test_board_cases.py`: the frames of each book to the state its views name, commands to bytes with `accept_commands` |
| `src/tests/ros2/bringup/rover_bringup/test_hardware_launch.py` | `hardware.launch.py`: one board starts its own bus only |
