# Debugging CAN

Commands and checks for [rover_can](../../src/hardware/can_bus/rover_can/README.md). Back to the
[CAN overview](README.md).

`can-utils` provides `candump`, `cansend` and `canbusload`. Interfaces are `can0` (drive) and `can1` (payload), set in
`configs/can/buses.yaml`; the names below are those of `configs/can/names.yaml`.

The first steps for "no data is coming" are in the [package README](../../src/hardware/can_bus/rover_can/README.md#no-data-is-coming).
`rover can doctor` runs the usual checks for you and prints a fix for each ([supervisor](supervisor.md#rover-can-doctor)).
Heartbeat request and reply of a board are types 2 and 6 ([ids](frames.md#id-layout)).

Control and reset of the manager: `ros2 service call /can/can0/control rover_msgs/srv/CanControl ...` (`/can/can1/control`
on `can1`) and `ros2 service call /can/can0/health/reset std_srvs/srv/Trigger`. Use `rover can` rather than the
driver's own service ([manager](manager.md#control)).

To test a board by hand, stop the stack first, so nothing else sends: `cansend can0 029#0000000001` sends a motors
frame to `fr` (a board may move). Send on `vcan0` unless a person stands clear of the rover.

## See CAN data

| Where | Command |
|---|---|
| real bus | `candump -td -ta can0` (add `-L` for a log file line format), `canbusload can0@500000` |
| virtual bus | `sudo modprobe vcan`, `sudo ip link add dev vcan0 type vcan`, `sudo ip link set up vcan0`, then `candump vcan0` |
| fake boards | `FakeWheelBoard` of `rover_fakes` answers on `vcan0` ([rover_fakes](../../src/tests/support/rover_fakes/README.md)); start `can.launch.py buses:=can0 channel:=vcan0 composed:=false` |

A decoded live view is planned as `rover can monitor` (issue #63).

## Decode a frame

Use the loader and the class file of the board:

```python
from rover_configs import ConfigLoader

config = ConfigLoader().load()
config.can_id("fl", "sensors")                    # 0x044
config.frame("fl", "sensors").decode(bytes.fromhex("0A00 F6FF 0000 0000"))
```

By hand: [the byte layout](frames.md#id-layout). The topic `can/<device>/rx` carries the raw `CanFrame`, so `ros2 topic echo /can/fl/rx` shows the same bytes.

## Read can/status

`ros2 topic echo /can/status --once` shows every status of [can_supervisor](supervisor.md#canstatus) with its keys; `rover can status` shows the rows as text.
`overall` gives the reason in one line. If the supervisor is not running, `rover can doctor` reads the interface, the controller and the supply itself.

| Key or message | Reads as | Next |
|---|---|---|
| `iface_state` `ERROR-PASSIVE` or `BUS-OFF`, `iface_bus_off` rising | the controller saw too many errors: wiring, termination, bit rate | check the 120 ohm at both ends, `bitrate` of both sides |
| `iface_bitrate` or `iface_txqueuelen` differs from `configs/` | the interface was set up by hand or by an old script | run the `setup_can.sh` line the message names |
| `iface_rx_dropped` or `iface_qdisc_drops` rising | the kernel dropped frames: the Pi is too slow for this load | `canbusload`, `irq_priority`, `rx_cpus` |
| `ctrl_interrupt_rate` is 0 while a board is `lost` | the MCP2515 raises no interrupt: wiring, crystal or the interrupt pin | `dmesg | grep mcp251x`, the overlay in `config.txt` ([setup](setup.md)) |
| `ctrl_irq_priority` differs from `irq_priority` | the irq thread runs at normal priority, the chip's two buffers overflow | activate the driver, it sets it; the `rtprio` limit ([setup](setup.md)) |
| `power_under_voltage_now` true, or a board with `restarts` above 0 | a supply dip resets the boards | the supply and its cable first; the firmware second |
| `heartbeat_delay` or `heartbeat_latency_ms` high | the reply of the board is late: a loaded bus or a slow loop | `canbusload`, the board's loop period |
| `<frame>.rate` under its class's rate | frames are missing or the board loop is slow | `candump`, the board's period in `configs/can/classes/` |
| `heartbeat_reply.config_hash` differs from the launch's | the board runs another configuration than the nodes | restart the node, or reflash the board |
| `sequence_lag` large | the board accepts fewer motors frames than are sent | the bus load, the board's receive overflows (`heartbeat_reply.overflows`) |
| `overall` names a `snapshot` folder | something went wrong and the last frames are saved | open `report.txt`, then `frames.jsonl` |

A snapshot's `report.txt` is the status at the time, with every key. `frames.jsonl` has one JSON line per frame: `t`
(the supervisor's steady clock, s), `board`, `dir` (`rx` from the board, `tx` to it), `type` and `data` as hex. Read it
with the class file of the board, for example:

```python
import json
from rover_configs import ConfigLoader

config = ConfigLoader().load()
for line in open("frames.jsonl"):
    frame = json.loads(line)
    layout = {f.type: f for f in config.can_class(config.node(frame["board"]).class_name).frames}[frame["type"]]
    print(frame["t"], frame["board"], layout.name, layout.decode(bytes.fromhex(frame["data"])[: layout.length]))
```

## The driver's own tools

Each driver shows what it counts and what it did recently, on a topic and through a service of its own. The names
are those of `configs/can/names.yaml`; the examples are for the bus `can0`, the driver `can_bus_can0`.

### 1. Counts and timings: bus_stats

```bash
ros2 topic echo --once /can/can0/bus_stats
ros2 topic echo /can/can0/bus_stats --field tx_latency_us_p99
```

The message `CanBusStats` arrives at `stats_rate` while the driver runs. The first fields are the bus (`connected`,
`bus_off`, `error_level` of its diagnostics: 0 ok, 1 warn, 2 error, and the counts), then the timings in
microseconds, then `boards` with one entry per board.

| Field | Reads as | Next |
|---|---|---|
| `connected` false, `reconnects` rising | the bus is lost and reopened | `ip -details link show can0`, the wiring |
| `tx_latency_us_p99` much above `queue_wait_us_p99` | frames wait in the node before the queue, or the socket write is slow | `canbusload`, the load of the Pi |
| `queue_wait_us_p99` large | the send thread is busy: many boards, retries on a full kernel queue | `txqueuelen` in `buses.yaml`, `tx_priority`, `tx_cpus` |
| `rx_publish_us_p99` or `rx_gap_us_p99` large (with `rx_timing`) | the receive thread is slow to publish or to come back | `rx_priority`, `rx_cpus` |
| a board's `refused_wrong_node`, `refused_not_in_class` or `refused_wrong_length` rising | its tx topic gets frames that the class file does not allow | the sender of `can/<board>/tx`, `configs/can/classes/` |
| a board's `refused_stopped` rising | something sends to a stopped board | `rover can status`, `rover can start <board>` |
| a board's `refused_queue_full` rising | one-off events are refused: the event queue is full or the bus was lost | `event_queue`, the bus state |
| a board's `replaced` rising | newer commands took the place of waiting ones: the bus is slower than the command rate | [latest command wins](driver.md#latest-command-wins) |
| a board's `safe_frames` rising | its command went silent for `command_timeout` and the watchdog sent the safe frame | the node that commands it, `command_timeout` |
| a board's `heartbeats` not rising | no heartbeat reaches the board | [heartbeats](manager.md#heartbeats) |
| a board's `rx_frames` not rising | the board is silent | `candump -td -ta can0` |

### 2. The state as text: dump

```bash
ros2 service call /can_bus_can0/dump std_srvs/srv/Trigger | sed 's/\\n/\n/g'
```

The answer's `message` holds, in this order: the node and its lifecycle state, the settings, the state of the bus and
the counts (only while the driver runs), every board with its counts, and the recent events with their age, newest
last. An event that repeats the one before it shows `(x3)` instead of three lines. The dump answers when the driver is
inactive or not configured too; then it says `driver not running`, and a node that is not configured lists no boards.
`event_log_size` sets how many events it keeps.

### 3. Frames of chosen boards: trace

Name the boards, and their frames are logged at the moment they pass. All three settings are live:

```bash
ros2 param set /can_bus_can0 trace.boards "[fr]"          # one or more boards; frames of the others stay unlogged
ros2 param set /can_bus_can0 trace.direction rx           # rx, tx or both
ros2 param set /can_bus_can0 trace.throttle 0.1           # s between two lines of one board and direction, 0: every frame
ros2 param set /can_bus_can0 trace.boards "['']"          # switch it off (an empty name is no board)
```

A line reads `fr rx type 1 length 0 data` or `fr tx type 9 length 5 data 01 64 00 00 01` (`type` as in
[the id layout](frames.md#id-layout)). A board name that is not on the bus is refused with its name.

### 4. One logger per part

The driver logs under a child of its own logger: `can_bus_can0.rx` (received frames, the trace, a restarted board),
`can_bus_can0.tx` (refusals, stopped and started boards), `can_bus_can0.watchdog` (a safe frame fired, at debug),
`can_bus_can0.link` (the bus lost and reopened, the warnings of the threads) and `can_bus_can0.heartbeat` (each
heartbeat sent, at debug). Set the level of one of them when the driver starts, for example with the driver run alone:

```bash
ros2 run rover_can can_bus --ros-args -r __node:=can_bus_can0 --log-level can_bus_can0:=warn \
  --log-level can_bus_can0.watchdog:=debug --log-level can_bus_can0.heartbeat:=debug
```

The frame trace needs the `rx` and `tx` loggers at info or lower, which is their default.

### A walk through, for a board that does not move

1. `rover can status fr` says whether the manager sees the board.
2. `ros2 topic echo /can/can0/bus_stats` shows the `fr` entry: `refused_*` rising means the commands are refused, `replaced` and
   `safe_frames` rising mean they arrive too rarely or in a burst.
3. `ros2 param set /can_bus_can0 trace.boards "[fr]"` and `trace.direction tx` show what reaches the bus.
4. `ros2 service call /can_bus_can0/dump std_srvs/srv/Trigger` gives the same, with the events that led there.

## Symptoms

| Symptom | Likely cause | Check | Fix |
|---|---|---|---|
| no frames at all | interface down, wrong bit rate, no termination, boards unpowered | `ip -details link show can0`, `candump can0` | run `setup_can.sh`; fix wiring and power |
| the Pi sends, no board answers | board off, wrong node id or bus, crystal or bit rate of the board differs | `candump -td -ta can0`: only request ids seen | compare `configs/can/nodes.yaml` with the firmware; set the same bit rate |
| a board restarts every second | the board resets on its own: power dip, or a watchdog fed too late | the heartbeat reply's `last_sequence` and `overflows`, supply voltage | fix the supply; check the firmware loop |
| wrong values | a frame layout differs between firmware and `configs/can/classes/`, or `id_shift` differs | decode by hand as above; `config_hash` in `heartbeat_reply` against the launch file's hash | change both sides together, see [adding or changing a message](frames.md#adding-or-changing-a-message) |
| one bus works, the other does not | the second MCP2515 is not set up in `config.txt`, or `setup_can.sh` did not bring up `can1`, or the board sits on the other bus | `ip -details link show can1`, `bus:` of the board in `nodes.yaml` | add its overlay (see [setup](setup.md#configtxt)); set `bus:` |
| two boards collide | the same `node_id` on one bus: the link base firmware uses 9, the wrist's id, while `nodes.yaml` has 8 | `candump` shows frames of one id from two sources | reflash one board; ids are unique per bus |
| bit rate mismatch | `bitrate` differs from the board's | error counters of `ip -s link show` rise, state goes to `BUS-OFF` | set both to the value of `buses.yaml` |
| silent bus | the driver is deactivated, or a board is stopped | `rover can status`, `ros2 lifecycle get /can_bus_can0` | `rover can start`; boards: `rover can restart <boards>` |
| a board gets no duty after it restarted | its actuator node (`fr_actuator`) holds duty until the heartbeat reply is right again | `rover can status fr`: `unhealthy` or `lost`; `refused` of `fr_actuator: fr` in `diagnostics` | check the heartbeat steps above; the duty follows by itself |
