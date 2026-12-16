# The CAN manager

`can_manager` of [rover_can_bus](../../src/hardware/can_bus/rover_can_bus/README.md): health and traffic of the boards of one
bus. Back to the [CAN overview](README.md). Settings are in `configs/can/manager.yaml`.

One manager runs per bus, in its own process, with its own raw socket ([why](architecture.md#why-the-manager-listens-on-its-own-socket)).
It judges and reports, and **never sends a frame**. Start, stop and restart go to the driver through its lifecycle and
`set_boards` services.

## How it listens

1. The listener (`listen/bus_listener.cpp`) opens the interface of the bus and reopens it every `reconnect_period`
   when it is lost.
2. Every `poll_period` it reads at most `batches_per_poll` batches of `read_batch` frames. The limit keeps a flooded
   bus from holding the node. Each frame gets the time it was seen, at most `oldest_frame` before now.
3. `BusMonitor` takes every frame, either direction. For each board it keeps tallies of frames and bytes rx and tx,
   per message type, wrong lengths, unknown types, and the heartbeat state. Frames of an unlisted node count as
   `unknown_ids` for the bus.
4. `BusLoad` estimates the bus load from the frame sizes with `stuff_factor` for bit stuffing.
5. `judge` runs at each poll; `rate_period` ends a rate window for rates, load and the counts in the log.

## Health states

<p align="center"><img src="diagrams/health-states.svg" alt="States of a board: unknown, healthy, unhealthy, lost, stopped, with the events that change them."></p>

| Health | Meaning |
|---|---|
| `unknown` | not judged yet: just started, or let through again after a stop |
| `healthy` | `good_before_healthy` right heartbeats (for a board without one: frames) in a row |
| `unhealthy` | frames arrive, but no right heartbeat for `heartbeat_timeout`. Only a missing or wrong heartbeat does this |
| `lost` | no frame at all for `silent_after`, or never heard for that long since judging began |
| `stopped` | stopped by command, or the driver is deactivated. Any state changes to it, and `start` gives `unknown` |

The rules (`health/health_rules.cpp`), in order for each board:

1. A stopped board is `stopped` and is not judged further.
2. Silence for `silent_after` makes it `lost`, with the reason `no frame for more than ...` or `never heard ...`.
3. A board with a heartbeat that has had no right reply for `heartbeat_timeout` is `unhealthy`. The reason says
   whether a reply is wrong, or that no request is being sent to the board.
4. Otherwise `good_before_healthy` good ones in a row make it `healthy`, also from `unhealthy` or `lost`.

`heartbeat_timeout` and `silent_after` are defaults for boards that set none of their own. A change of health starts the
streak again, so a board earns `healthy` after every fall. **The manager reports health; the nodes that command a
board act on it**, by sending nothing to the board while it is `unhealthy`, `lost` or `stopped`.

## Heartbeats

A board whose class has `heartbeat_request` answers the driver's request with a sum ([driver](driver.md#heartbeats)).
The manager sees both frames on its socket:

1. A request frame to the board is noted: its sum (the bytes added, cut to the reply's width, 1 or 2 bytes) and its
   time. The two newest are kept, because a reply may be late by one request.
2. A reply is right when its sum equals one of the two. Its delay is the time since that request
   (`heartbeat_delay`).
3. A wrong reply counts as `wrong_heartbeats` and does not feed the streak.
4. A board with a heartbeat but no request in its class counts any heartbeat of the right length.

A board whose class sets `heartbeat_while` is sent a request only while it streams, so its heartbeat and its frames agree.

## Control

`can/<bus>/control` takes `start`, `stop`, `restart` and `status`. Commands run one at a time and fail after
`control_timeout` without an answer.

| Command | Whole stack (no board named) | Boards |
|---|---|---|
| `stop` | lifecycle of `can_bus`: deactivate | `set_boards` with `enable` false |
| `start` | configure and activate as needed | `set_boards` with `enable` true |
| `restart` | stop, `restart_pause`, start | the same |

Why the manager keeps the choice: the driver forgets its board choices when it restarts. The controller remembers what
was chosen for each board and, when the driver's diagnostics key `stopped` says otherwise, applies it again every
`reapply_period`. A direct call of `set_boards` that contradicts an earlier command is therefore undone. A stop of the
whole stack is not applied again to a restarted driver, which also lets the supervisor tell a stop on purpose from a
fall ([supervisor](supervisor.md#bring-up)).

## What it publishes

| Output | Content |
|---|---|
| `can/<bus>/health` | `CanHealth`: bus state, load, frame counts, unknown ids, driver fields, and per board its health, reason and tallies. Latched, at `publish_rate` and at each change |
| `diagnostics` | one status for the bus (`<node>: bus`) and one per board: ERROR when lost or unhealthy, WARN when unknown. The `decoder` text joins what the board's nodes say, worst first |
| `can/<bus>/health/reset` | counters and gaps back to zero |
| `~/.ros/can_log/<bus>/can_manager.csv` | one row per health change and command, and per board the frames and bytes of each `rate_period`. At `log_max_bytes` the file is renamed to `can_manager.1.csv` and so on, `log_files` are kept |

The manager reads `diagnostics` too, to learn from the driver whether it is connected, which boards its gate holds
back and whether it is deactivated, and what the board nodes say.

## Live parameters

Every parameter can be set while the manager runs. A new value is checked first (not above zero, NaN, wrong type,
out of range or unknown is refused with the reason).

| Kind | Parameters | What happens |
|---|---|---|
| Live | `heartbeat_timeout`, `silent_after`, `good_before_healthy`, `publish_rate`, `rate_period`, `poll_period`, `driver_timeout`, `control_timeout`, `restart_pause`, `reapply_period`, `log_max_bytes`, `log_files`, `log_warn_period`, `warn_period`, `restart_delay` | applies at once |
| Restart | `channel`, `id_shift`, `bitrate`, `stuff_factor`, `rx_buffer`, the listen options, `log_dir`, depths, topic and service names, boards and classes | the node rebuilds its listener, monitor, controller, log, publishers and timers |

A rebuild waits `restart_delay` after the first change, so several changes share one rebuild. The manager is not a
lifecycle node and stays in its process. Every board starts again as `unknown`. When the new values do not build (two
boards with the same node id, for example), the log says why and the manager keeps the values it had.
