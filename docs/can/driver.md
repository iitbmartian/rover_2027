# The CAN driver

What `can_bus` of [rover_can](../../src/hardware/can_bus/rover_can/README.md) does with the frames it is given.
Back to the [CAN overview](README.md).

## Latest command wins

Each board and frame type has one waiting command slot. A newer command of the same board and type takes the slot,
so a board is never sent a command that a newer one has outdated, and the bus carries the newest value after any
delay. The number of replaced commands is `tx.replaced` in `diagnostics` (and `driver_replaced` in the bus status of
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

The keys of `diagnostics` come in groups. `link.*` is the bus: `link.connected`, `link.bus_off`, `link.reconnects`,
`link.kernel_dropped`, `link.adapter_lost` (what the interface lost before the socket since it came up) and
`link.error_frames`. `rx.*` is the receive thread: `rx.received`, `rx.ignored_stopped`, `rx.callback_errors`,
`rx.cpus`, and with `rx_timing` its timing (`rx.publish_us_*`, `rx.gap_us_*`, `rx.backlog_max`, `rx.batch_*`).
`tx.*` is the send side: `tx.sent`, `tx.send_failed`, `tx.refused` (frames the tx topic check refused),
`tx.replaced` (latest wins, not a loss), `tx.events_refused`, `tx.refused_stopped`, `tx.heartbeats_sent`, `tx.cpus`
and the send timing (`tx.latency_us_*`, `tx.queue_wait_us_p99`). `board.<name>.rate` is the frame rate of each board.
`stopped` (boards, comma separated) and `silent` stay as they were.

The level is ERROR when disconnected, bus off or when configure or activate failed (the message says why), WARN when
not configured, inactive, losing or refusing frames, seeing bus errors or when a board is silent.

Topic and service names are parameters in `configs/can/names.yaml` (`{device}` is the board name): rename them there,
in both blocks where two nodes share a name. `contract.yaml` lists the names as that file sets them.

## Statistics and debugging

The driver publishes its counts and timings and answers with its state as text. [Debugging](debugging.md#the-drivers-own-tools)
shows how to read them.

| What | Name (`configs/can/names.yaml`) | Content |
|---|---|---|
| topic | `bus_stats_topic`, `can/can0/bus_stats` | `rover_msgs/msg/CanBusStats` at `stats_rate`, while the driver runs: the bus counts, the timings of the receive and send threads and one `CanBoardStats` per board (received, sent, replaced, each refusal reason, safe frames, heartbeats) |
| service | `dump_service`, `can_bus_can0/dump` | `std_srvs/srv/Trigger`: `message` holds the settings, the state, the counts, the boards and the recent events, also while the driver is not active |

Timings are in microseconds and are the top of a power-of-two bucket, so a value is at most twice too high. The
send timing runs from the arrival of a `can/<board>/tx` message at the node to the frame written to the socket
(`tx_latency_us_*`), and from the queue taking a frame in to the send thread taking it out (`queue_wait_us_p99`).

The driver logs under one logger per part: `can_bus_can0.rx`, `.tx`, `.watchdog`, `.link` and `.heartbeat`. Each
level can be set on its own, so a trace of the frames does not raise the level of everything else.

The frame trace logs the frames of the boards in `trace.boards`, on the rx logger for frames from the board and the
tx logger for frames to it: `trace.direction` is `rx`, `tx` or `both`, and a board gets at most one line per direction
every `trace.throttle` s (0 logs every frame). An empty `trace.boards` traces nothing. The recent events (bus lost
and back, a board stopped, started or restarted, a safe frame fired, refusals) are kept in a ring of `event_log_size`
entries, and an event that repeats the newest one counts up in it.

## Live parameters

Every parameter can be set while the driver runs (`ros2 param set`). A new value is checked first: a number that is
not above zero, NaN, a wrong type, an out-of-range count or an unknown name is refused with the reason, and nothing
changes.

| Kind | Parameters | What happens |
|---|---|---|
| Live | `command_timeout`, `reconnect_period`, `silent_after`, `rx_timing`, `retry_pause`, `retry_for`, `safe_retry_every`, `report_every`, `receive_wait`, `link_wait`, `send_tick_min`, `send_tick_max`, `heartbeat_tick`, `warn_period`, `diagnostics_rate`, `restart_delay`, `stats_rate`, `trace.boards`, `trace.direction`, `trace.throttle`, and `class.<class>.heartbeat.period` and `.value_max` | takes effect at once, the threads keep running |
| Restart | `channel`, `id_shift`, `bitrate` and the other interface settings, `rx_priority`, `tx_priority`, `rx_cpus`, `tx_cpus`, `rx_buffer`, `rx_batch`, `rx_depth`, `tx_depth`, `event_queue`, `diagnostics_depth`, `stats_depth`, `event_log_size`, the topic and service names (`bus_stats_topic`, `dump_service` too), the boards and their classes, `start_boards` | the node restarts itself |

A restart waits `restart_delay` (0.5 s in `configs/can/driver.yaml`) after the first change, so several changes made
together give one restart. A value that equals the current one starts nothing. The node then goes through its own
lifecycle transitions: when active, deactivate, cleanup, configure and activate; when inactive, cleanup and
configure. The safe frames go out on the deactivate, as for any stop. A node that is not configured only reads the
values again. The choice made with `set_boards` stays across a restart.
