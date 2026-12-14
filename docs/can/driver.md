# The CAN driver

What `can_bus` of [rover_can](../../src/hardware/can_bus/rover_can/README.md) does with the frames it is given.
Back to the [CAN overview](README.md).

## Latest command wins

Each board and frame type has one waiting command slot. A newer command of the same board and type takes the slot,
so a board is never sent a command that a newer one has outdated, and the bus carries the newest value after any
delay. The number of replaced commands is `replaced` in `diagnostics` (and `driver_replaced` in the bus status of
`can_manager`). Replacing is the rule at work and loses nothing that matters.

<p align="center"><img src="diagrams/latest-wins.svg" alt="A frame handed to the driver: a command takes its slot, an event is queued, a stop drops what waits for its board."></p>

| Frame | Handling |
|---|---|
| command (`kind: command`), such as `motors` | one slot per board and type, the newest waiting one is sent |
| stop (`kind: stop`) | goes first, drops what waits for its board, is retried until sent, never replaced |
| safe frame | see [safe frames](#stops-and-safe-frames) |
| heartbeat | a command of its own type, so it keeps its own slot. `can_bus` itself sends it to every board of a class that has one, see [heartbeats](manager.md#heartbeats) |
| one-off event (`kind: event`) | all sent in order, refused while the bus is lost; a burst above the `tx_depth` of the board's topic loses its oldest frames before the driver reads them |

The send thread takes stops first, then events, then the commands in turn.

### Lost bus and returning board

<p align="center"><img src="diagrams/recovery.svg" alt="Left: after a lost bus the safe frames go first, then the newest young commands. Right: a board heard again after silent_after has restarted."></p>

| Moment | What happens |
|---|---|
| the bus is lost and reopened | commands given meanwhile wait in their slots. After the reconnect the safe frames go first, then the newest command of each type younger than `command_timeout`; older ones are forgotten. A command of a type replaces the safe frame of that type |
| a board is heard again after `silent_after` without a frame | it has restarted: what waits for it is dropped, so only commands given after its return reach it |

A silence caused by the bus or by a stopped board is no restart. The nodes that command a board repeat the command at
their own rate, so the next one follows within one period.

### Where else the newest command is kept

| Where | What keeps the newest command only |
|---|---|
| `hw/drive/<w>/duty` and the actuator nodes | history 1 (`duty_depth`, `command_depth`, `tx_depth` in the actuator settings) |
| `can/<board>/tx` | `tx_depth` of `driver.yaml` (1), or the board's own in `nodes.yaml` (4 for the ODrives and the gripper, which are sent one-off events) |
| `fr_actuator` ... `bl_actuator` | each sends its wheel board no duty while `can_manager` reports it `unhealthy`, `lost` or `stopped`, counts what it holds back, and sends the current duty after the reply is right again. The heartbeats are `can_bus`'s and go on |
| kernel queue | `txqueuelen` 4 in `buses.yaml`, about 1 ms of frames at 500 kbit/s |
| board | the firmware items below |

### What a board does with commands

The software sends the newest command only. The board completes this, so that a command that waited in a buffer never
moves a motor. Each item reads the fields of `configs/can/classes/wheel.yaml` and has a bench check in
[INTERFACE.md](../../src/hardware/rover_actuators/docs/INTERFACE.md#what-the-board-firmware-does-with-commands).

| # | The board |
|---|---|
| F1 | drains the CAN receive FIFO and its software buffer on each receive and applies the last `motors` frame of that pass |
| F2 | drops a `motors` frame whose `sequence` is not ahead of the last applied one (1 to 255, wrapping to 1; 0 is the safe frame) |
| F3 | treats the command as stale after N cycles without a new sequence (N = `motors.timeout` / `settings.board_period`), applies the safe frame and sets `motors_timed_out` |
| F4 | holds PWM 0 from reset until the first fresh `motors` frame, and flushes both buffers once the controller is up |
| F5 | reports `restarted`, `last_sequence` and `overflows` in every `heartbeat_reply` |

## Stops and safe frames

<p align="center"><img src="diagrams/stop-safe-frames.svg" alt="Safe frames are sent at start, on a silent command, after a reopened bus, before the bus closes and when a board is stopped. A killed process or lost power sends nothing."></p>

A stop goes first and drops what still waits for the same board, so an earlier "enable" never follows it. It is
retried until sent. One-off events are refused while the bus is lost and are not replayed afterwards. After a
reconnect the safe frames are sent before the newest fresh commands.

A frame that meets a full kernel queue is sent again every `retry_pause` s for at most `retry_for` s, and a safe frame
that was not sent is tried again after `safe_retry_every` s. Warnings about frames that could not be sent come at most
every `report_every` s. `receive_wait`, `link_wait`, `send_tick_min`, `send_tick_max`, `heartbeat_tick` and `warn_period`
set how often the threads and timers look again. All of them are in `configs/can/driver.yaml` with their unit.

Safe frames are sent at start, when a command is silent for `command_timeout`, after the bus was reopened, and before
the bus closes on deactivate, shutdown, SIGINT and SIGTERM. A killed or crashed process, or a Pi that loses power,
sends nothing: **the boards need their own timeout** (F3 above).

### Stopping single boards

Commands: `rover can stop fr fl` and `rover can start fr fl` ([README](../../src/hardware/can_bus/rover_can/README.md#one-launch-file)),
or the service they call: `ros2 service call /can_bus_can0/set_boards rover_msgs/srv/CanBoards "{boards: [fr, fl], enable: false}"`.

| Stopping a board | Starting it again |
|---|---|
| its safe frames go out once (not one of an `at_start: false` message that was never used), stops already accepted still go out | its safe frames of `at_start` messages are sent, unless a live command for that message arrives first |
| then nothing is sent to it: commands, heartbeats, events, stops, safe frames | nothing sent to it while stopped is replayed |
| its frames are not published | frames are published again, `silent_after` counts from the start |

The other boards run on. An unknown name refuses the whole request. The choice holds across deactivate and activate,
not across a restart of the process. Boards left out of the parameter `start_boards` (empty: all) are stopped from
the start. **A stopped board gets no brake stop frame either**, and one that was holding a position goes on holding it. A
stopped wheel board looks silent to the drive stack, which then does not drive.

## Refusals

Frames of boards that are not listed are ignored. A frame on `can/<device>/tx` is refused, with a warning, when its
`node_id` is not that board's, its type is not in the board's class or its length differs.

## Diagnostics

The keys of `diagnostics`: state, rate per board, silent boards, `stopped` boards (comma separated) with
`refused_stopped` and `ignored_stopped`, counters of lost and refused frames and of replaced commands (`replaced`),
`kernel_dropped`, `adapter_lost` (what the interface lost before the socket since it came up), `rx.cpus`, `tx.cpus`,
and with `rx_timing` the receive thread timing (`rx.publish_us_*`, `rx.gap_us_*`, `rx.backlog_max`, `rx.batch_*`).

The level is ERROR when disconnected, bus off or when configure or activate failed (the message says why), WARN when
not configured, inactive, losing or refusing frames, seeing bus errors or when a board is silent.

Topic and service names are parameters in `configs/can/names.yaml` (`{device}` is the board name): rename them there,
in both blocks where two nodes share a name. `contract.yaml` lists the names as that file sets them.

## Live parameters

Every parameter can be set while the driver runs (`ros2 param set`). A new value is checked first: a number that is
not above zero, NaN, a wrong type, an out-of-range count or an unknown name is refused with the reason, and nothing
changes.

| Kind | Parameters | What happens |
|---|---|---|
| Live | `command_timeout`, `reconnect_period`, `silent_after`, `rx_timing`, `retry_pause`, `retry_for`, `safe_retry_every`, `report_every`, `receive_wait`, `link_wait`, `send_tick_min`, `send_tick_max`, `heartbeat_tick`, `warn_period`, `diagnostics_rate`, `restart_delay`, and `class.<class>.heartbeat.period` and `.value_max` | takes effect at once, the threads keep running |
| Restart | `channel`, `id_shift`, `bitrate` and the other interface settings, `rx_priority`, `tx_priority`, `rx_cpus`, `tx_cpus`, `rx_buffer`, `rx_batch`, `rx_depth`, `tx_depth`, `event_queue`, `diagnostics_depth`, the topic and service names, the boards and their classes, `start_boards` | the node restarts itself |

A restart waits `restart_delay` (0.5 s in `configs/can/driver.yaml`) after the first change, so several changes made
together give one restart. A value that equals the current one starts nothing. The node then goes through its own
lifecycle transitions: when active, deactivate, cleanup, configure and activate; when inactive, cleanup and
configure. The safe frames go out on the deactivate, as for any stop. A node that is not configured only reads the
values again. The choice made with `set_boards` stays across a restart.
