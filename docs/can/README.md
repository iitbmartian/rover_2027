# CAN overview

- [rover_can_architecture.pdf](rover_can_architecture.pdf): the design document (4 pages): overview, threads and cores, topics and
  counters, setting up the Pi, results, why there are no receive workers, failures, open items.
- [rover_can_architecture.png](rover_can_architecture.png): the overview diagram.
- `rover_can_architecture.tex`: source of the document, build with `pdflatex` (twice).

| Page | Topic |
|---|---|
| [architecture](architecture.md) | data path, threads and priorities, startup |
| [driver](driver.md) | latest command wins, lost bus, stops and safe frames, diagnostics |
| [manager](manager.md) | health states, heartbeats, control, log |
| [supervisor](supervisor.md) | lifecycle of the drivers, `can/status`, collectors, snapshots, `rover can doctor` |
| [frames](frames.md) | id layout, frame classes, adding a message |
| [setup](setup.md) | `config.txt`, `setup_can.sh`, real-time limits |
| [debugging](debugging.md) | seeing and decoding frames, symptoms, the status keys |

Commands to run, the steps for "no data is coming" and the tests are in the
[package README](../../src/hardware/can_bus/rover_can/README.md).

Bit rate: both buses run at 500 kbit. `bitrate` in `configs/can/buses.yaml` holds it, 500000, for `can0` and
`can1`. The rate was read off the rover: `can0` carries `fr` and `br` at 500 kbit while the bus stays error
active. The Pi's MCP2515 is timed from its 16 MHz crystal, the wheel boards' from their 8 MHz one.

Boards: the frames of every board are listed in
`src/hardware/rover_actuators/docs/INTERFACE.md`, with what their firmware still has to change. The wheel boards
send their telemetry only every 500 ms today, too slow for the drive adapter, whose timeouts stay as they are.
The design document and diagram are a dated record: drawn before the gripper board was added and before the
board nodes were split into `rover_sensors` and `rover_actuators` (they show the old package names).

Packages: `src/hardware/can_bus/rover_can` (bus driver), `src/hardware/rover_sensors` (frames to readings),
`src/hardware/rover_actuators` (commands to frames, and the real rover's drive adapter; the Gazebo and Unity adapters are in `rover_gazebo` and `rover_unity`). The CAN system, the
drivers, managers and the supervisor, is started by `rover_can` `can.launch.py`, the board nodes by `actuators.launch.py` and
`sensors.launch.py`, or all of them by `rover_bringup` `mobility.launch.py domain:=real can:=true`.
The board nodes talk to the drivers over the topics `can/<board>/rx` and `tx` (history 1, latest command wins), not
inside one process.

## Files that must match the firmware

Bus id: [`node << id_shift | type`](frames.md#id-layout). A change to a frame, id, scale or period goes into the firmware and these files.

| What | File |
|---|---|
| buses, boards, node ids | `configs/can/buses.yaml`, `configs/can/nodes.yaml` |
| every frame both ways: type, length, fields, safe bytes, periods | `configs/can/classes/<class>.yaml` |
| driver and manager settings, board calibration | `configs/can/driver.yaml`, `manager.yaml`, `configs/boards/` |
| scales shared by targets | `src/description/rover_description/config/rover_motors.yaml` |

The wheel boards take these values as a generated header: `ros2 run rover_configs write_board_header <wheel>
<project>/Core/Inc`, which refuses while a value in `configs/` is still `to_be_confirmed`.

Values the wheel firmware keeps on its own side, which the header leaves out. A change to one of them is
made in the firmware, and `configs/` only records it:

| What | Where in the firmware |
|---|---|
| steering soft limit, 130 deg from `STEER_ZERO` | `STEER_SOFT_LIMIT_DEG`, `Core/Inc/mobility_peripherals.h` |
| steering filter noise, per board | `STEER_FILTER_*`, `Core/Inc/board_config.h` |
| MCP2515 bit timing registers | `MCP2515_OSC_HZ` and `CAN_CNF1..3`, `Core/Src/CANSPI.c` |

The firmware takes its crystal from `MCP2515_OSC_HZ` and writes its own `CAN_CNF1..3`, so the header's
`CRYSTAL_HZ` stays a record. `mcp2515_timing` in `buses.yaml` holds the same registers, so the two agree.
The header also carries `LIMIT_NORMALLY_CLOSED` and `SENSORS_STEER_ANGLE_INVALID` as a record: the firmware
reads a limit input as pressed when it is high, and uses its own `SENSOR_INVALID`.

## can.launch.py arguments

| Argument | Default | Meaning |
|---|---|---|
| `buses` | every bus with boards | one name or a comma list, e.g. `can1`; the driver of a bus is `can_bus_<bus>`, its manager `can_manager_<bus>` |
| `channel` | from `configs/can/buses.yaml` | the CAN interface (tests: `vcan0`): one name with one bus, or `bus=interface` pairs, e.g. `can0=vcan0,can1=vcan0` |
| `boards` | all | boards running from the start, e.g. `fr,fl`; the others stay stopped until `can_bus_<bus>/set_boards`; a bus with none of them is left out |
| `composed` | `true` | the drivers in one component container, `false`: a process for each |
| `respawn` | `true` | restart a process that died, a new container gets every driver again |
| `manager` | `true` | start `can_manager` for each bus |
| `supervisor` | `true` | start `can_supervisor`; the drivers then start with `autostart` false |
| `topics` | `rover_can/config/can_topics.yaml` | topic and service names of all these nodes |
| `can_params` | `rover_configs` `can/driver.yaml` | drivers; boards and frames follow from `configs/` |
| `manager_params` | `rover_configs` `can/manager.yaml` | `can_manager` |
| `supervisor_params` | `rover_can/config/can_supervisor.yaml` | `can_supervisor` |

The board nodes have their own launch files with their own arguments: `actuators.launch.py` takes `boards`, `respawn`,
`topics`, `wheel_params`, `arm_params` and `actuator_directions`, `sensors.launch.py` takes `boards`, `respawn`, `topics`,
`wheel_sensor_params`, `arm_sensor_params` and `sensor_directions`. These are the names `can_hardware.launch.py` had, with
the same defaults. `can_hardware.launch.py` itself is gone.

Each board of `configs/can/nodes.yaml` has its own two processes, `<board>_sensor` and `<board>_actuator` (18 for
the 9 boards), both of one executable per side (`board_sensor_node`, `board_actuator_node`) that does what the board's
class asks. `boards:=fr` starts fr's node of that side only; a name that is no board stops the launch. The settings
files keep one block per class (`wheel_sensor`, `odrive_actuator`, ...): the launch gives each node the block of its
class under its own name, and a block under the node's own name in a file of yours wins.
