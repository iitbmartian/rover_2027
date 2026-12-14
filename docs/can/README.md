# CAN overview

Theory and design of [rover_can](../../src/hardware/can_bus/rover_can/README.md). The package README says how to run,
call and debug it; these pages say how each part works and why it is built that way.

| Page | Answers |
|---|---|
| [architecture](architecture.md) | which parts exist, how a frame travels, threads, the one launch |
| [frames](frames.md) | how an id is built, what a frame class says, how to add a message |
| [driver](driver.md) | queue order, latest command wins, safe frames, heartbeats, board gate, reconnect, lifecycle, live parameters |
| [manager](manager.md) | how health is judged, heartbeats seen from the manager, control, log |
| [supervisor](supervisor.md) | bring-up, recovery, `can/status`, collectors, snapshots, the doctor |
| [setup](setup.md) | the Pi: overlay, interface values, real-time limits |
| [debugging](debugging.md) | how the diagnostics, statistics, dump, trace and snapshots fit together |

Architecture overview: [rover_can_architecture.pdf](rover_can_architecture.pdf) (7 pages, 14 December 2026), its
system overview figure as [rover_can_architecture.png](rover_can_architecture.png), and the sources in
[architecture](architecture/README.md) (build steps there). It draws every thread and worker of the driver, manager
and supervisor and the data flow between them; its Pi 5 measurements come from an earlier build at 250 kbit/s.

## The system in one picture

<p align="center"><img src="diagrams/supervisor.svg" alt="can.launch.py starts a driver and a manager per bus and one supervisor; the supervisor activates the drivers bus after bus, polls their state, brings back a driver that fell, forwards commands to the managers and publishes can/status."></p>

Packages: `src/hardware/can_bus/rover_can` (drivers, managers, supervisor), `src/hardware/rover_sensors` (frames to
readings), `src/hardware/rover_actuators` (commands to frames, and the drive adapter of the real rover). The Gazebo
and Unity adapters are in `rover_gazebo` and `rover_unity`.

Both buses run at 500 kbit/s (`bitrate` in `configs/can/buses.yaml`). The Pi's MCP2515 is timed from a 16 MHz
crystal, the wheel boards' from an 8 MHz one.

## Files that must match the firmware

The bus id is [`node << id_shift | type`](frames.md#id-layout). A change to a frame, id, scale or period goes into the
firmware and into these files.

| What | File |
|---|---|
| buses, boards, node ids | `configs/can/buses.yaml`, `configs/can/nodes.yaml` |
| every frame both ways: type, length, fields, safe bytes, periods | `configs/can/classes/<class>.yaml` |
| driver and manager settings, board calibration | `configs/can/driver.yaml`, `manager.yaml`, `configs/boards/` |
| scales shared by targets | `src/description/rover_description/config/rover_motors.yaml` |

The wheel boards take these values as a generated header: `ros2 run rover_configs write_board_header <wheel>
<project>/Core/Inc`. It refuses while a value in `configs/` is still `to_be_confirmed`. The frames of every board and
what their firmware still has to change are in `src/hardware/rover_actuators/docs/INTERFACE.md`.

The wheel firmware keeps some values on its own side, and `configs/` records them:

| What | Where in the firmware |
|---|---|
| steering soft limit, 130 deg from `STEER_ZERO` | `STEER_SOFT_LIMIT_DEG`, `Core/Inc/mobility_peripherals.h` |
| steering filter noise, per board | `STEER_FILTER_*`, `Core/Inc/board_config.h` |
| MCP2515 bit timing registers | `MCP2515_OSC_HZ` and `CAN_CNF1..3`, `Core/Src/CANSPI.c` |

The firmware takes its crystal from `MCP2515_OSC_HZ` and writes its own `CAN_CNF1..3`, so the header's `CRYSTAL_HZ` is
a record. `mcp2515_timing` in `buses.yaml` holds the same registers, so both agree. The header also carries
`LIMIT_NORMALLY_CLOSED` and `SENSORS_STEER_ANGLE_INVALID` as a record: the firmware reads a limit input as pressed when
it is high, and uses its own `SENSOR_INVALID`.

Each board of `configs/can/nodes.yaml` has two processes, `<board>_sensor` and `<board>_actuator`, one executable per
side (`board_sensor_node`, `board_actuator_node`) that does what the board's class asks. `boards:=fr` on the board
launch files starts the node of that board only. The settings files keep one block per class (`wheel_sensor`,
`odrive_actuator`, ...): the launch gives each node the block of its class under its own name, and a block under the
node's own name in a file of yours wins.
