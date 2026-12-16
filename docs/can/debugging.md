# Debugging CAN

How the debugging tools of [rover_can_bus](../../src/hardware/can_bus/rover_can_bus/README.md) fit together and how to read
them. The commands are collected in the package README. Back to the [CAN overview](README.md).

`can-utils` provides `candump`, `cansend` and `canbusload`. Interfaces are those of
`configs/can/buses.yaml` (written `<interface>` below); names are those of `configs/can/names.yaml` and, for the topics of a board, of `defaults.topics` in `configs/can/boards.yaml`.

## Which tool answers which question

| Question | Tool |
|---|---|
| Is the whole system fine, and what first? | `rover can doctor`, then `can/status` |
| What is each bus and board doing? | `can/status` keys ([supervisor](supervisor.md#canstatus)) |
| How many frames, how fast, which refused? | `can/<bus>/bus_stats`, the driver's diagnostics |
| What did the driver do just now? | the `dump` service (events), the per-part loggers |
| What bytes pass for one board? | the frame trace, `candump`, `ros2 topic echo can/<board>/rx` |
| What happened before a fault? | a snapshot: `report.txt` and `frames.jsonl` |

The levels go from the cheap and always on (diagnostics, statistics) to the exact and costly (trace), so look in that
order.

## See CAN data

| Where | Command |
|---|---|
| real bus | `candump -td -ta <interface>` (add `-L` for a log line format), `canbusload <interface>@<bitrate>` |
| virtual bus | `sudo modprobe vcan`, `sudo ip link add dev vcan0 type vcan`, `sudo ip link set up vcan0`, then `candump vcan0` |
| fake boards | the fake boards of `rover_fakes` answer on `vcan0` ([rover_fakes](../../src/tests/support/rover_fakes/README.md)); start `can.launch.py buses:=<bus> channel:=vcan0 composed:=false` |

To test a board by hand, stop the stack first so nothing else sends. `cansend <interface> 029#0000000001` sends a
command frame to a board and the board may act on it; send on `vcan0` unless it is safe for the board to act. The heartbeat
request and reply of a board are types 2 and 6 ([ids](frames.md#id-layout)).

## Decode a frame

Use the loader and the class file of the board:

```python
from rover_configs import ConfigLoader

config = ConfigLoader().load()
config.can_id("<board>", "<frame>")               # the bus id
config.frame("<board>", "<frame>").decode(bytes.fromhex("0A00 F6FF 0000 0000"))
```

By hand: [the byte layout](frames.md#id-layout). `can/<device>/rx` carries the raw `CanFrame`, so
`ros2 topic echo /can/<board>/rx` shows the same bytes.

## Reading can/status

`can/status` is the one place that joins the managers' health, the drivers' lifecycle and the machine. `overall` gives
the reason in one line, and the keys below tell what to check. Without a supervisor, `rover can doctor` reads the
interface, the controller and the supply itself.

### Symptoms by key

| Key or message | Reads as | Next |
|---|---|---|
| `iface_state` `ERROR-PASSIVE` or `BUS-OFF`, `iface_bus_off` rising | the controller saw too many errors | the 120 ohm termination at both ends, `bitrate` of both sides |
| `iface_bitrate` or `iface_txqueuelen` differs from `configs/` | the interface was set up by hand or by an old script | run the `setup_can.sh` line the message names |
| `iface_rx_dropped` or `iface_qdisc_drops` rising | the kernel dropped frames: the Pi is too slow for this load | `canbusload`, `irq_priority`, `rx_cpus` |
| `ctrl_interrupt_rate` 0 while a board is `lost` | the MCP2515 raises no interrupt | `dmesg \| grep mcp251x`, the overlay in `config.txt` ([setup](setup.md)) |
| `ctrl_irq_priority` differs from `irq_priority` | the interrupt thread runs at normal priority and the chip's two buffers overflow | activate the driver, it sets it; the `rtprio` limit ([setup](setup.md)) |
| `power_under_voltage_now` true, or a board with `restarts` above 0 | a supply dip resets the boards | the supply and its cable first, the firmware second |
| `heartbeat_delay` or `heartbeat_latency_ms` high | the board's reply is late | `canbusload`, the board's loop period |
| `<frame>.rate` under its class's rate | frames are missing or the board loop is slow | `candump`, the period in `configs/can/boards.yaml` |
| `heartbeat_reply.config_hash` differs from the launch's | the board runs another configuration than the nodes | restart the node, or reflash |
| `sequence_lag` large | the board accepts fewer command frames than are sent | the bus load, `heartbeat_reply.overflows` |
| `overall` names a `snapshot` folder | something went wrong and the last frames are saved | `report.txt`, then `frames.jsonl` |

### Snapshots

`report.txt` is every status at that time with every key. `frames.jsonl` has one JSON line per frame: `t` (the
supervisor's steady clock, s), `board`, `dir` (`rx` from the board, `tx` to it), `type` and `data` as hex. Read it with
the class file of the board:

```python
import json
from rover_configs import ConfigLoader

config = ConfigLoader().load()
for line in open("frames.jsonl"):
    frame = json.loads(line)
    layout = {f.type: f for f in config.can_class(config.node(frame["board"]).class_name).frames}[frame["type"]]
    print(frame["t"], frame["board"], layout.name, layout.decode(bytes.fromhex(frame["data"])[: layout.length]))
```

## The driver's own reports

The driver reports in four ways, so its counters are separate from the judgement of the manager.

### Diagnostics

The status `can_bus_<bus>: <interface>` on `diagnostics`, at `diagnostics_rate`. Keys come in groups:

| Group | Keys |
|---|---|
| `link.*` | `connected`, `bus_off`, `reconnects`, `kernel_dropped`, `adapter_lost` (what the interface lost before the socket since it came up), `error_frames` |
| `rx.*` | `received`, `ignored_stopped`, `callback_errors`, `cpus`; with `rx_timing`: `publish_us_p50/p99/p999/max`, `gap_us_p99/max`, `backlog_max`, `batch_full`, `batches`, `batch_p50/p99` |
| `tx.*` | `sent`, `send_failed`, `refused`, `replaced`, `events_refused`, `refused_stopped`, `cpus`, `latency_us_p50/p99/max`, `queue_wait_us_p99` |
| `board.<name>.rate` | frames per second of each board |
| `stopped`, `silent` | boards stopped by command, boards silent for `silent_after` |

`tx.replaced` is the latest-wins rule at work, not a loss. The warnings of `BusVerdict` are "losing frames" (any of
send failures, refused events, kernel drops, callback errors or adapter losses grew since the last report), "bus
errors", "refusing frames on the tx topics" and "silent: <boards>".

### bus_stats

```bash
ros2 topic echo --once /can/<bus>/bus_stats
ros2 topic echo /can/<bus>/bus_stats --field tx_latency_us_p99
```

`CanBusStats` arrives at `stats_rate` while the driver runs: the bus (`connected`, `bus_off`, `error_level` 0 ok, 1 warn,
2 error, and the counts), then the timings in microseconds, then `boards` with one entry per board. Timings are the top
of a power-of-two bucket, so a value is at most twice too high. `tx_latency_us_*` runs from the arrival of a
`can/<board>/tx` message at the node to the frame written to the socket, `queue_wait_us_p99` from the queue taking a
frame in to the send thread taking it out.

| Field | Reads as | Next |
|---|---|---|
| `connected` false, `reconnects` rising | the bus is lost and reopened | `ip -details link show <interface>`, the wiring |
| `tx_latency_us_p99` much above `queue_wait_us_p99` | frames wait in the node before the queue, or the socket write is slow | `canbusload`, the Pi's load |
| `queue_wait_us_p99` large | the send thread is busy: many boards, retries on a full kernel queue | `txqueuelen`, `tx_priority`, `tx_cpus` |
| `rx_publish_us_p99` or `rx_gap_us_p99` large | the receive thread is slow to publish or to come back | `rx_priority`, `rx_cpus` |
| a board's `refused_wrong_node`, `refused_not_in_class`, `refused_wrong_length` rising | its tx topic gets frames that the class file does not allow | the sender of `can/<board>/tx`, `configs/can/boards.yaml` |
| `refused_stopped` rising | something sends to a stopped board | `rover can status`, `rover can start <board>` |
| `refused_queue_full` rising | one-off events are refused: the event queue is full or the bus was lost | `event_queue`, the bus state |
| `replaced` rising | newer commands took the place of waiting ones | [latest command wins](driver.md#latest-command-wins) |
| `safe_frames` rising | its command went silent for `command_timeout` | the node that commands it |
| no heartbeat on the bus | the board node does not run or has no parameters | `ros2 topic echo hw/<board>/health`, [heartbeats](driver.md#heartbeats) |
| `rx_frames` not rising | the board is silent | `candump -td -ta <interface>` |

### dump

```bash
ros2 service call /can_bus_<bus>/dump std_srvs/srv/Trigger | sed 's/\\n/\n/g'
```

`message` holds, in order: node and lifecycle state, the settings, the state of the bus and the counts (only while the
driver runs), every board with its counts, and the recent events with their age, newest last. An event that repeats
the one before it shows `(x3)`. The dump answers while the driver is inactive or not configured, and then says
`driver not running`. `event_log_size` sets how many events it keeps. Events record a bus lost and back, a board stopped,
started or restarted, a safe frame fired, refusals, and parameter restarts.

### Trace and loggers

The driver logs under one child logger per part: `can_bus_<bus>.rx` (received frames, the trace, a restarted board),
`.tx` (refusals, stopped and started boards), `.watchdog` (a safe frame fired, debug), `.link` (bus lost and reopened,
thread warnings). Each level can be set alone, so tracing frames does not
raise the level of everything else.

The trace logs the frames of the boards in `trace.boards` at the moment they pass, on the `rx` logger for frames from
the board and the `tx` logger for frames to it. `trace.direction` is `rx`, `tx` or `both`. A board gets at most one line
per direction every `trace.throttle` s (0 logs every frame), and an empty `trace.boards` traces nothing. All three are
live parameters. A line reads `b1 tx type 9 length 5 data 01 64 00 00 01`, with `type` as in
[the id layout](frames.md#id-layout). A board name that is not on the bus is refused with its name.

### Board nodes

Each board node `<board>_board` has the same tools for its own board, so one board is debugged with its bus and its node
running. Its diagnostics keys come in the groups `heartbeat.*`, `rx.*`, `tx.*` and `brake.*`. The service
`/<board>_board/dump` answers with the settings, the heartbeat verdict and timings, the counters, the last refusal of each
side and the recent events (`event_log_size` of them). The loggers are `<board>_board.rx`, `.tx`, `.heartbeat`, `.brake`
and `.command`. The parameters `trace.direction` (`rx`, `tx`, `both`, `none`) and `trace.throttle` (seconds) log the
frames of that board with their fields by name and unit, and are live, as are the rates and the heartbeat period and
timeout; the other parameters restart the node's parts, which sends the board's stop and holds commands until a zero
command arrives. See the
[rover_can_boards README](../../src/hardware/can_bus/rover_can_boards/README.md#debugging).

### A walk through, for a board that does not react

1. `rover can status <board>` says whether the manager sees the board.
2. `bus_stats`, entry `<board>`: `refused_*` rising means commands are refused, `replaced` and `safe_frames` rising mean they
   arrive too rarely or in a burst.
3. `trace.boards "[<board>]"` with `trace.direction tx` shows what reaches the bus.
4. The dump gives the same, with the events that led there.

## Symptoms

| Symptom | Likely cause | Check | Fix |
|---|---|---|---|
| no frames at all | interface down, wrong bit rate, no termination, boards unpowered | `ip -details link show <interface>`, `candump <interface>` | run `setup_can.sh`; fix wiring and power |
| the Pi sends, no board answers | board off, wrong node id or bus, crystal or bit rate of the board differs | `candump -td -ta <interface>`: only request ids seen | compare `configs/can/boards.yaml` with the firmware, set the same bit rate |
| a board restarts every second | the board resets on its own: power dip, or a watchdog fed too late | `heartbeat_reply.last_sequence` and `overflows`, supply voltage | fix the supply, check the firmware loop |
| wrong values | a frame layout differs between firmware and `configs/can/boards.yaml`, or `id_shift` differs | decode by hand; `config_hash` in `heartbeat_reply` against the launch's | change both sides together ([adding a message](frames.md#adding-or-changing-a-message)) |
| one bus works, the other does not | the second MCP2515 is not set up in `config.txt`, `setup_can.sh` did not bring up its interface, or the board sits on the other bus | `ip -details link show <interface>` of that bus, `bus:` of the board in `boards.yaml` | add its overlay ([setup](setup.md#configtxt)), set `bus:` |
| two boards collide | the same `node_id` on one bus | `candump` shows frames of one id from two sources | reflash one board, ids are unique per bus |
| bit rate mismatch | `bitrate` differs from the board's | error counters of `ip -s link show` rise, state goes to `BUS-OFF` | set both to the value of `buses.yaml` |
| silent bus | the driver is deactivated, or a board is stopped | `rover can status`, `ros2 lifecycle get /can_bus_<bus>` | `rover can start`, boards: `rover can restart <boards>` |
| a board gets no commands after it restarted | the node that commands it holds them until the heartbeat reply is right | `rover can status <board>`: `unhealthy` or `lost`; `refused` of that node in `diagnostics` | check the heartbeat steps, the commands follow by themselves |
