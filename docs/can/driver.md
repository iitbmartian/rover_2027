# The CAN driver

What `can_bus` of [rover_can](../../src/hardware/can_bus/rover_can/README.md) does with the frames it is given, and why.
Back to the [CAN overview](README.md).

## The transmit queue

The one rule behind the driver: a board must never receive a command that a newer command has outdated. The queue
(`queue/tx_queue.cpp`) enforces it, and the send thread takes frames in this order:

1. **stops** (`kind: stop`): first, in order. A stop drops everything that waits for its board and is retried until it
   is sent, never replaced.
2. **events** (`kind: event`): all of them, in order. They are one-off, such as "enable closed loop", so none may be
   lost or reordered. A bus that is lost refuses them and a burst above `event_queue` is refused and counted.
3. **commands** (`kind: command`): one waiting slot per id (board and type). The slots are served in turn, so a busy low
   id cannot starve the others.

The safe frames of silent commands enter the queue as commands that a real command of the same id takes back.

## Latest command wins

A newer command of the same board and type takes the slot, so the bus carries the newest value after any delay.
Replaced commands are counted in `tx.replaced` and per board as `replaced`: this is the rule at work and loses
nothing that matters.

<p align="center"><img src="diagrams/latest-wins.svg" alt="A frame handed to the driver: a command takes its slot, an event is queued, a stop drops what waits for its board."></p>

The newest command is kept at every step of the path, so a stall anywhere ends with the current value:

| Where | How |
|---|---|
| actuator nodes and `hw/drive/<w>/duty` | history 1 |
| `can/<board>/tx` | `tx_depth` of `driver.yaml` (1), or the board's own in `nodes.yaml` (4 for the ODrives and the gripper, which are sent one-off events) |
| wheel actuator node | sends no duty to its board while `can_manager` reports it `unhealthy`, `lost` or `stopped`, counts what it holds back, and sends the current duty once the reply is right again. Heartbeats go on |
| driver queue | one slot per board and type |
| kernel queue | `txqueuelen` 4: about 1 ms of frames at 500 kbit/s |
| board firmware | the rules below |

The software sends the newest command only. The board completes this so that a command that waited in a buffer never
moves a motor. The items are in
[INTERFACE.md](../../src/hardware/rover_actuators/docs/INTERFACE.md#what-the-board-firmware-does-with-commands):

| # | The board |
|---|---|
| F1 | drains its receive FIFO and applies the last `motors` frame of that pass |
| F2 | drops a `motors` frame whose `sequence` is not ahead of the last applied one (1 to 255, wrapping to 1; 0 is the safe frame) |
| F3 | treats the command as stale after N cycles without a new sequence, applies the safe frame and sets `motors_timed_out` |
| F4 | holds PWM 0 from reset until the first fresh `motors` frame |
| F5 | reports `restarted`, `last_sequence` and `overflows` in every `heartbeat_reply` |

## Stops and safe frames

<p align="center"><img src="diagrams/stop-safe-frames.svg" alt="Safe frames are sent at start, on a silent command, after a reopened bus, before the bus closes and when a board is stopped. A killed process or lost power sends nothing."></p>

A safe frame brings a board to a harmless state (zero PWM and the like). The command watchdog
(`queue/command_watchdog.cpp`) keeps, per id with a `safe` rule, when a command last arrived. Step by step:

1. A command of an id arrives and feeds the watchdog.
2. The send thread asks the watchdog what is due every tick (`command_timeout / 10`, between `send_tick_min` and
   `send_tick_max`).
3. An id silent for `command_timeout` gives its safe frame once, and again every `command_timeout` while it stays
   silent. A rule with `at_start: false` waits until its message was used once.
4. A frame that meets a full kernel queue is sent again every `retry_pause` for at most `retry_for`. A safe frame
   that was not sent is tried again after `safe_retry_every`.
5. A real command of that id replaces a waiting safe frame.

Safe frames also go out at start, after a reopened bus, when a board is stopped, and before the bus closes on
deactivate, shutdown, SIGINT and SIGTERM. A killed or crashed process, or a Pi that loses power, sends nothing: **the
boards need their own timeout** (F3). A `cancels` list of a message ends the safe frames of the listed messages on that board.

## Heartbeats

Boards of a class with `heartbeat_request` answer a pair of random numbers with their sum. The driver sends the
request, and the manager judges the reply ([manager](manager.md#heartbeats)).

1. A timer of `heartbeat_tick` asks `Heartbeats` what is due; each board has its own `period` and `value_max` (live
   parameters `class.<class>.heartbeat.*`).
2. Each due board gets two fresh numbers from 0 to `value_max`, packed at the offsets of the class.
3. The frame enters the queue as a command, so it keeps its own slot and counts in `tx.heartbeats_sent`.
4. A board whose class has `heartbeat_while` (the gripper) is skipped until a frame of that message was heard within its
   `timeout`. A stopped board is sent none.

## Board gate

`set_boards` (service, from `rover_msgs/CanBoards`) stops or starts single boards while the others run. Each board has
a gate, odd while closed, and a new value after each change, so a frame being retried can tell that the board changed.

| Stopping a board | Starting it again |
|---|---|
| its safe frames go out once (not those of an `at_start: false` message that was never used), stops already accepted still go out | its safe frames of `at_start` messages are sent, unless a live command for that message arrives first |
| then nothing is sent to it: commands, heartbeats, events, stops, safe frames | nothing sent while it was stopped is replayed |
| its frames are not published | frames are published again, `silent_after` counts from the start |

An unknown name refuses the whole request. The choice holds across deactivate and activate, not across a restart of the
process. Boards left out of `start_boards` (empty: all) are stopped from the start. **A stopped board gets no brake
stop frame**, and one that was holding a position goes on holding it. A stopped wheel board looks silent to the drive
stack, which then does not drive.

## Lost bus and returning board

<p align="center"><img src="diagrams/recovery.svg" alt="Left: after a lost bus the safe frames go first, then the newest young commands. Right: a board heard again after silent_after has restarted."></p>

1. The send thread finds the link lost, closes it and drops the waiting events (one-off, never replayed). Commands
   stay in their slots, and stops are kept.
2. Every `reconnect_period` it tries to open the bus. Failure reasons are warned once.
3. On success the safe frames of the boards that run go out first, the watchdog restarts, and the newest command of each
   id younger than `command_timeout` follows. Older commands are forgotten.
4. A board heard again after `silent_after` without a frame has restarted: what waits for it is dropped, so only
   commands given after its return reach it (`BoardRestarts`). A silence caused by the bus or by a stopped board is no
   restart.

The nodes that command a board repeat the command at their own rate, so the next one follows within one period.

## Refusals

Frames of boards that are not listed never pass the socket filter. A frame on `can/<board>/tx` is refused with a
warning when its `node_id` is not that board's, its type is not in the board's class, or its length differs. Each
reason has its own counter per board (`refused_wrong_node`, `refused_not_in_class`, `refused_wrong_length`), and the
board is counted separately when it is stopped (`refused_stopped`) or the event queue is full (`refused_queue_full`).

## Lifecycle

<p align="center"><img src="diagrams/driver-lifecycle.svg" alt="Left: unconfigured, configure, activate, active. Right: a live parameter applies at once, any other waits restart_delay and the node deactivates, cleans up, configures and activates."></p>

| Transition | What happens |
|---|---|
| configure | reads and checks every parameter (a wrong type such as `1` for `1.0` counts), builds the class map, the tx check, the heartbeats, the topics. A bad value is logged by name and the node stays unconfigured, with the reason in its diagnostics |
| activate | opens the bus, starts the two threads and the timers. A missing interface is no failure: the node is active and `link.connected` is false |
| deactivate | sends the safe frames, then ends the threads |
| cleanup, shutdown | releases the parts |

The services (`set_boards`, `dump`) and the diagnostics and statistics publishers exist in any state, so a node that
is not configured still reports and a choice made while inactive applies at the next activation. SIGINT and SIGTERM
send the safe frames before anything else ends.

## Live parameters

Every parameter can be set while the driver runs (`ros2 param set`). A new value is checked first: a number that is not
above zero, NaN, a wrong type, an out-of-range count or an unknown name is refused with the reason, and nothing changes.

| Kind | Parameters | What happens |
|---|---|---|
| Live | `command_timeout`, `reconnect_period`, `silent_after`, `rx_timing`, `retry_pause`, `retry_for`, `safe_retry_every`, `report_every`, `receive_wait`, `link_wait`, `send_tick_min`, `send_tick_max`, `heartbeat_tick`, `warn_period`, `diagnostics_rate`, `restart_delay`, `stats_rate`, `trace.boards`, `trace.direction`, `trace.throttle`, `class.<class>.heartbeat.period` and `.value_max` | applies at once, the threads keep running |
| Restart | `channel`, `id_shift`, `bitrate` and the other interface values, `rx_priority`, `tx_priority`, `irq_priority`, `rx_cpus`, `tx_cpus`, `rx_buffer`, `rx_batch`, `rx_depth`, `tx_depth`, `event_queue`, `diagnostics_depth`, `stats_depth`, `event_log_size`, topic and service names, boards and classes, `start_boards` | the node restarts itself |

A restart waits `restart_delay` after the first change, so several changes made together give one restart, and a value
equal to the current one starts nothing. The node then goes through its own transitions: when active, deactivate,
cleanup, configure, activate; when inactive, cleanup and configure; when unconfigured it only reads the values again.
The safe frames go out on the deactivate, as for any stop, and the `set_boards` choice stays.

## Reports

The driver reports on its own, so a person can see what it did without reading code. The keys, fields and tools are in
[debugging](debugging.md#the-drivers-own-reports). The level of its diagnostics comes from `BusVerdict`: ERROR when
disconnected, bus off, or configure or activate failed; WARN when not configured, inactive, losing frames (send
failures, refused events, kernel drops, callback errors, adapter losses grew since the last report), seeing bus errors,
refusing frames on the tx topics, or when a board is silent.
