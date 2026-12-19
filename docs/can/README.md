# CAN overview

Theory and design of [rover_can_bus](../../src/hardware/can_bus/rover_can_bus/README.md). The package README says how to run,
call and debug it; these pages say how each part works and why it is built that way.

| Page | Answers |
|---|---|
| [architecture](architecture.md) | which parts exist, how a frame travels, threads, the one launch |
| [frames](frames.md) | how an id is built, what a frame class says, how to add a message |
| [driver](driver.md) | queue order, latest command wins, safe frames, board gate, reconnect, lifecycle, live parameters |
| [manager](manager.md) | how health is judged from frames, control, log |
| [supervisor](supervisor.md) | bring-up, recovery, `can/status`, collectors, snapshots, the doctor |
| [setup](setup.md) | the Pi: overlay, interface values, real-time limits |
| [debugging](debugging.md) | how the diagnostics, statistics, dump, trace and snapshots fit together |

Architecture overview: [rover_can_architecture.pdf](rover_can_architecture.pdf) (7 pages), its
system overview figure as [rover_can_architecture.png](rover_can_architecture.png), and the sources in
[architecture](architecture/README.md) (build steps there). It draws every thread and worker of the driver, manager
and supervisor and the data flow between them.

Board node architecture: [rover_can_boards_architecture.pdf](rover_can_boards_architecture.pdf) (10 pages), its
overview figure as [rover_can_boards_architecture.png](rover_can_boards_architecture.png), and the sources in
[boards](boards/README.md) (build steps there). It explains one node per board: the frame rules, decoding and
encoding, the heartbeat and readiness, the brake and safe frames, live and restart parameters, and failures.

## The system in one picture

<p align="center"><img src="diagrams/supervisor.svg" alt="can.launch.py starts a driver and a manager per bus and one supervisor; the supervisor activates the drivers bus after bus, polls their state, brings back a driver that fell, forwards commands to the managers and publishes can/status."></p>

The library lives in `src/hardware/can_bus/rover_can_bus` (drivers, managers, supervisor). One board node per board, from
[rover_can_boards](../../src/hardware/can_bus/rover_can_boards/README.md), writes to `can/<board>/tx` and reads
`can/<board>/rx`: it sends the heartbeat requests, judges the replies and decodes and encodes the data frames with
the protocol's own scaling. The driver only passes frames.

Which buses, boards, classes and names exist is configuration, not library code. `configs/can/buses.yaml` lists the
buses (interface, `bitrate`, `id_shift`), `configs/can/boards.yaml` the boards with node id, bus and class and the frames of each class,
and `configs/can/names.yaml` the topic and service names. The topics of a board (`can/<board>/rx`, `tx` and
`hw/<board>/health`) are `defaults.topics` of `boards.yaml`. The pages
write `<bus>`, `<board>` and `<class>` for these values.

## Commands and frames in general

The nodes of an application send a command to a board by publishing a `CanFrame` on `can/<board>/tx`. The driver
checks the frame, queues it in safety order and passes it to the bus ([driver](driver.md#the-transmit-queue)). Frames
from a board come back on `can/<board>/rx`. The manager publishes the health of the bus and its boards on
`can/<bus>/health` for the supervisor, and each board node publishes whether its board is ready on
`hw/<board>/health`, which the nodes that command the board read. What a frame may carry, and which frame is safe, is what each message class
defines ([frames](frames.md#frame-classes)).

## Files that must match the firmware

The bus id is [`node << id_shift | type`](frames.md#id-layout). A change to a frame, id, scale or period goes into the
firmware and into these files.

| What | File |
|---|---|
| buses | `configs/can/buses.yaml` |
| boards, node ids, every frame both ways: type, length, fields, safe bytes, periods, board calibration | `configs/can/boards.yaml` |
| driver and manager settings | `configs/can/driver.yaml`, `manager.yaml` |

A board that takes these values as a generated header gets it from `ros2 run rover_configs write_board_header <board>
<project>/Core/Inc`. The command refuses while a value in `configs/` is still `to_be_confirmed`. Values that firmware
keeps on its own side are recorded in `configs/`. `mcp2515_timing` in `buses.yaml` holds the MCP2515 bit timing
registers, so the Pi and a board agree.

Each board of `configs/can/boards.yaml` has one board node, `<board>_board`, that does what the board's class asks.
`boards:=<board>` on a board launch file starts the node of that board only. The settings files keep one block
per class: the launch gives each node the block of its class under its own name, and a block under the node's own name
in a file of yours wins. Every parameter of a board node changes while it runs: timings and the trace at once, ids,
topics and frame rules by a restart that sends the board's stop and waits for a zero command
([board node live parameters](../../src/hardware/can_bus/rover_can_boards/README.md#live-parameters)).
