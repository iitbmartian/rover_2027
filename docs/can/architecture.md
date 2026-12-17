# CAN architecture

How the parts of [rover_can_bus](../../src/hardware/can_bus/rover_can_bus/README.md) fit together, how a frame travels, and why
each part is separate. Commands are in the package README.

## Parts

| Part | Count | Why it is its own part |
|---|---|---|
| driver `can_bus_<bus>` | one per bus | owns the socket and the two real-time threads; the only node that writes to the bus |
| manager `can_manager_<bus>` | one per bus | judges health from its own copy of the traffic, so a slow judgement cannot delay a frame |
| supervisor `can_supervisor` | one per system | owns the lifecycle of all drivers and the one summary |
| board nodes `<board>_board` | one per board | send the heartbeat request, judge the reply, decode and encode the data bytes of a board with the protocol's own scaling; live in `rover_can_boards` |
| tools `can_doctor`, `can_control` | on demand | read `can/status` once, or send one control request |

Each bus has its own MCP2515, interface, driver and manager. Which buses exist is `configs/can/buses.yaml`, and which
board sits on which bus is the `bus:` of that board in `configs/can/boards.yaml`. The driver is a lifecycle component and runs in one container `can_container` (or a process
each, `composed:=false`). The board nodes reach the drivers over the topics `can/<board>/rx` and `can/<board>/tx`.

## Data path

<p align="center"><img src="diagrams/data-path.svg" alt="Receive path: board, kernel, receive thread, topic can/board/rx, board node. Send path: board node, topic can/board/tx, check, transmit queue, send thread, kernel queue, wire."></p>

Receive, step by step:

1. A board sends a frame. The MCP2515 holds two received frames, and the kernel interrupt thread (`irq_priority`)
   moves them to the socket.
2. A socket filter lets through the ids of the nodes listed in `configs/can/boards.yaml` for this bus. Other ids stay
   with the kernel, so a foreign node cannot load the driver.
3. The receive thread reads up to `rx_batch` frames, each with the kernel's timestamp, and hands them to the
   publisher.
4. The driver publishes the frame on `can/<board>/rx` with a reliable history of `rx_depth`, nothing is thinned. A
   stopped board's frames are counted in `rx.ignored_stopped` and not published.
5. The board's node decodes the data bytes and reads its heartbeat reply; control nodes read the decoded state.

Send, step by step:

1. A board node publishes a `CanFrame` on `can/<board>/tx` with history `tx_depth` (1 by default, so the
   newest command wins before the driver even reads it).
2. The driver checks the frame: `node_id` is the board's, the type is in the board's class, the length matches. A
   refused frame is warned and counted per reason.
3. The frame enters the transmit queue: stops first, then events, then commands, one slot per board and type
   ([driver](driver.md#the-transmit-queue)).
4. The send thread takes frames in that order and writes them to the socket. A full kernel queue is retried every
   `retry_pause` for at most `retry_for`.
5. The kernel queue holds `txqueuelen` (4) frames, about 1 ms at 500 kbit/s, so a frame waiting there is never old.

## Why the manager listens on its own socket

`can_manager` opens a second raw socket on the same interface and never sends. Linux gives every socket a copy of each
frame, also of those the driver sends, so the manager sees both directions without subscribing to the topics. A
subscription would load the driver and tie the judgement to the topic's delivery. A separate process means a fault in
the judgement cannot stop a frame.

## Threads and priorities

| Thread | Does | Setting |
|---|---|---|
| kernel interrupt | moves frames out of the MCP2515, which holds only two | `irq_priority` 85, set by `setup_can.sh` |
| receive | reads, stamps, publishes | `rx_priority` 80, `rx_cpus` |
| send | takes frames in queue order, adds safe frames of silent commands | `tx_priority` 70, `tx_cpus` |
| ROS executor | `can/<board>/tx` callbacks, services, timers (diagnostics, statistics) | default |

The receive thread outranks the send thread because a lost received frame cannot be recovered, while a delayed send is
retried. On the Pi 5 `rx_cpus: [1]` and `tx_cpus: [2]` keep both away from CPU 0, which takes the kernel's CAN
interrupts. A CPU number below zero, beyond the machine's count or listed twice is refused at configure. If the system
refuses pinning or real-time priority the driver warns and runs unpinned or at normal priority; the diagnostics
`rx.cpus` and `tx.cpus` show where the threads are. A receive buffer of `rx_buffer` bytes needs `CAP_NET_ADMIN` or a
large enough `net.core.rmem_max`, otherwise it is smaller.

## The one launch

`can.launch.py` reads buses, boards and names from `configs/can` through `rover_configs`, then starts:

1. for each bus, a manager (a process each, `manager:=true`);
2. the drivers, in one component container or one process each; with the supervisor each gets `autostart` false;
3. the supervisor, given the list of buses, whether managers are expected, `irq_priority` and the config hashes of
   the boards.

Every node loads `names.yaml`, then its settings file, then its generated file of `share/rover_configs/ros`, so
values and names have one home each: the topics of a board are `boards.yaml`'s and reach the drivers,
the supervisor and the board nodes through their generated files. A container that dies is started again after `respawn_delay` under a new name
(`can_container_1`), because the dead container's services stay listed for a while and a load request sent to them is
never answered.

## Startup order

`can_bus` is a lifecycle node. With the supervisor, launch leaves it unconfigured, and
[the supervisor](supervisor.md#bring-up) configures and activates the buses one after another, each only when the bus
before is settled. Without it (`supervisor:=false`, or `ros2 run rover_can_bus can_bus`) the node configures and activates
itself (`autostart` true). A missing or down interface is no startup failure: the node is active, reports
disconnected and retries every `reconnect_period`. The lifecycle in detail: [driver](driver.md#lifecycle).

Related: [driver](driver.md), [manager](manager.md), [supervisor](supervisor.md), [frames](frames.md),
[setup](setup.md).
