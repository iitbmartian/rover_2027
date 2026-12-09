# rover_can

CAN bus driver for a Raspberry Pi 5 with an MCP2515, over SocketCAN. Frames from each board are published as
they arrive, frames to send are checked and queued, and a command that stops gets its safe frame.
It does not decode data bytes: that is for whoever reads or writes the topics.
What those readers and writers share is here too, apart from the driver: the exported library
`rover_can_codec` and the headers in `include/rover_can/codec` (namespace `rover_can::codec`): byte layout codec,
field and board parameters, heartbeat sum, stream check, wheel names and the board nodes' diagnostics counts.
Beside it, `can_manager` reports the health and traffic of the boards, see [CAN manager](#can-manager).

## Setup

Once, on the Pi, in `/boot/firmware/config.txt`, then reboot:

```
dtparam=spi=on
dtoverlay=mcp2515-can0,oscillator=<crystal Hz>,interrupt=<GPIO>
```

Read both values off the board and its wiring, do not copy them from elsewhere: `oscillator` is the frequency
printed on the crystal next to the MCP2515 (a wrong one gives a wrong bit rate), `interrupt` the GPIO wired to
INT. `/boot/firmware/overlays/README` lists the options. Check with `dmesg | grep mcp251x`.

After every boot, and again after the interface was taken down:

```bash
sudo $(ros2 pkg prefix rover_can)/lib/rover_can/setup_can.sh --dry-run   # shows the commands
sudo $(ros2 pkg prefix rover_can)/lib/rover_can/setup_can.sh
```

It brings up every bus of `configs/can/buses.yaml` (`--bus can1`: one of them), reads each one's interface,
`bitrate`, `restart_ms` and `txqueuelen` there, and `irq_priority` from `configs/can/driver.yaml`
(`--buses FILE`, `--params FILE` and `--channel NAME` override). For a virtual bus: `setup_can.sh --channel vcan0`.

`rx_cpus` and `tx_cpus` pin the receive and send thread to CPUs (empty: not pinned, needs no root). A CPU number
below zero, not below the machine's CPU count, or listed twice is refused at configure, naming the parameter. If the
system refuses the pinning the driver warns and runs unpinned. Diagnostics `rx.cpus` and `tx.cpus` show where the
threads really are pinned (empty: not pinned). On the Pi 5 use `rx_cpus: [1]`, `tx_cpus: [2]` (CPU 0 takes the kernel's
CAN interrupts); the values are in `configs/can/` (driver.yaml, nodes.yaml, classes/), commented.

For `rx_priority` and `tx_priority` the user running the node needs a real-time priority limit (`rtprio` in
`/etc/security/limits.d/`), otherwise it warns and runs at normal priority. A socket buffer of `rx_buffer`
bytes needs `CAP_NET_ADMIN` or a `net.core.rmem_max` that large, otherwise it is smaller.

## Run

```bash
rover build rover_can
ros2 launch rover_can can.launch.py                     # in a component container
ros2 launch rover_can can.launch.py channel:=vcan0 composed:=false
rover test rover_can                                  # the Python tests only
rover test -- --packages-select rover_tests --ctest-args -R rover_can     # C++ and Python tests
```

| Argument | Default | Meaning |
|---|---|---|
| `topics` | `config/can_topics.yaml` | topic and service names |
| `bus` | the first of `configs/can/buses.yaml` | whose boards the driver serves |
| `params` | `configs/can/driver.yaml` | driver settings; boards and classes follow from `configs/` |
| `channel` | from the file | CAN interface |
| `composed` | `true` | in `can_container` with intra-process messages, `false`: the `can_bus` executable |
| `respawn` | `true` | restart a process that died |

The board nodes of `rover_sensors` and `rover_actuators` run in the same process through `rover_bringup`'s
`can_hardware.launch.py`, which is the launch file to use on the rover. A restarted container is named `can_container_<n>`, the node stays `can_bus`.

**Do not run it next to the electronics `can_controller` and `mobility_can` nodes**: it would send zero PWM between their commands.

`can_bus` is a lifecycle node. With `autostart` it configures and activates itself. A bad parameter, also one of
the wrong type (`1` where `1.0` is meant), is logged by name and the node stays unconfigured. A missing or down interface is not an error: the node is active, reports
disconnected and keeps trying.

Safe frames are sent at start, when a command is silent for `command_timeout`, after the bus was reopened, and
before the bus closes on deactivate, shutdown, SIGINT and SIGTERM. A killed or crashed process, or a Pi that
loses power, sends nothing: **the boards need their own timeout.**

## Stops and a lost bus

A stop goes first and drops what still waits for the same board, so an earlier "enable" never follows it. A stop is
retried until sent. One-off events are refused while the bus is lost and are not replayed afterwards. After a
reconnect the safe frames are sent before new commands.

## Stopping single boards

```bash
ros2 service call /can_bus/set_boards rover_msgs/srv/CanBoards "{boards: [fr, fl], enable: false}"
ros2 service call /can_bus/set_boards rover_msgs/srv/CanBoards "{boards: [], enable: true}"   # all
```

| Stopping a board | Starting it again |
|---|---|
| its safe frames go out once (not one of an `at_start: false` message that was never used), stops already accepted still go out | its safe frames of `at_start` messages are sent, unless a live command for that message arrives first and takes its place |
| then nothing is sent to it: commands, heartbeats, events, stops, safe frames | nothing sent to it while stopped is replayed |
| its frames are not published | frames are published again, `silent_after` counts from the start |

The other boards run on. An unknown name refuses the whole request. The choice holds across deactivate and activate,
not across a restart of the process. Boards left out of the parameter `start_boards` (empty: all) are stopped from
the start, so nothing is ever sent to them. **A stopped board gets no e-stop either**, and one that was holding a
position goes on holding it. A stopped wheel board looks silent to the drive stack, which then does not drive.

## Interfaces

Names are relative, types and the list of boards are in `contract.yaml`.

| Topic | Type | Meaning |
|---|---|---|
| `can/<device>/rx` | `rover_msgs/CanFrame` | frames of one board, stamped with the time the kernel got them. Reliable, depth `rx_depth` |
| `can/<device>/tx` | `rover_msgs/CanFrame` | frames to send to one board. Reliable, depth `tx_depth`, or `device.<name>.tx_depth` of that board |
| `can_bus/set_boards` (service) | `rover_msgs/CanBoards` | stops or starts boards, see above |
| `diagnostics` | `diagnostic_msgs/DiagnosticArray` | state, rate per board, silent boards, `stopped` boards (comma separated) with `refused_stopped` and `ignored_stopped`, counters of lost and refused frames, `rx.cpus`, `tx.cpus`, and with `rx_timing` the receive thread timing (`rx.publish_us_*`, `rx.gap_us_*`, `rx.backlog_max`, `rx.batch_*`) |

Frames of boards that are not listed are ignored. A frame on `can/<device>/tx` is refused, with a warning, when its
`node_id` is not that board's, its type is not in the board's class or its length differs. Every topic and service name of
the CAN nodes is a parameter, set once in `config/can_topics.yaml` (`{device}` is the board name): rename it there,
in both blocks where two nodes share it. `contract.yaml` lists the names as that file sets them. The driver's
lifecycle services follow its node name.

Diagnostics are ERROR when disconnected, bus off or when configure or activate failed (the message says why),
WARN when not configured, inactive, losing or refusing frames, seeing bus errors or when a board is silent. `adapter_lost` counts what the interface lost before the socket, since it was
brought up.

## CAN manager

`can_manager` runs in a process of its own with its own raw socket on the same interface, and **never sends**.
Linux gives every socket its own copy of each frame, also of those the driver sends, so it sees both directions
without subscribing to `can/<device>/rx|tx`, which would load the driver. Its settings are in
`configs/can/manager.yaml`. A manager runs per bus.

```bash
T=$(ros2 pkg prefix rover_can)/share/rover_can/config/can_topics.yaml
C=$(ros2 pkg prefix rover_configs)/share/rover_configs
ros2 run rover_can can_manager --ros-args --params-file $T --params-file $C/can/manager.yaml \
  --params-file $C/ros/can_manager.yaml
rover can status                 # all boards, or: rover can status fr elbow
rover can stop                   # the whole stack: can_bus is deactivated, safe frames go out
rover can restart fr fl          # only these boards, the others keep running
```

| Health | Meaning |
|---|---|
| `unknown` | not judged yet: just started, or just let through again |
| `healthy` | `good_before_healthy` right heartbeats (boards without one: frames) in a row |
| `unhealthy` | frames arrive, but no right heartbeat for `heartbeat_timeout`. Only a missing or wrong heartbeat does this |
| `lost` | no frame at all for `silent_after` |
| `stopped` | stopped by command: the board is held back, or `can_bus` is deactivated |

**Health is only reported, nothing acts on it.** A wheel board, the wrist, the base and the gripper answer a
heartbeat that the node commanding them sends (the reply must hold the sum of the bytes of the newest or the one before it,
cut to the reply's width), an ODrive sends its own. The gripper is sent one only while it streams. Message, length
and presence are set per class and may be changed per board. The direction of a frame is told by its type in the
file; a type listed both ways (the wheel's sensor check) is sent when the frame has the sent length.

| Command | Whole stack (no board named) | Boards |
|---|---|---|
| `stop` | lifecycle of `can_bus`: deactivate | `can_bus/set_boards` with `enable` false |
| `start` | configure and activate as needed | `can_bus/set_boards` with `enable` true |
| `restart` | stop, `restart_pause`, start | the same |

Commands run one at a time and fail after `control_timeout` without an answer. The choice made for a board is
kept while the manager runs and applied again when the driver's diagnostics key `stopped` says otherwise, as after
a restart of `can_bus`. So change boards through the manager: a direct call of `can_bus/set_boards` that
contradicts an earlier command is undone. A stop of the whole stack is not applied again to a restarted driver.

| Name (parameter) | Type | Meaning |
|---|---|---|
| `can/health` (`health_topic`) | `rover_msgs/CanHealth` | latched, at `publish_rate` and at every change |
| `diagnostics` (`diagnostics_topic`) | `diagnostic_msgs/DiagnosticArray` | one status for the bus and one for each board: ERROR when lost or unhealthy, WARN when unknown. Read for the driver and the board nodes; `decoder` in `can/health` joins what the nodes of a board say, worst first |
| `can/control` (`control_service`) | `rover_msgs/CanControl` | `start`, `stop`, `restart`, `status` |
| `can/health/reset` (`reset_service`) | `std_srvs/Trigger` | counters and gaps back to zero |

Each change of health is also a log line. `log_dir/can_manager.csv` holds health changes, commands and, every
`rate_period`, the frames and bytes of each board in that period. At `log_max_bytes` it is renamed to
`can_manager.1.csv` and so on, `log_files` are kept.

The bus load is an estimate from the frames seen.

## Adding or changing a message

The code knows no message, class or board: edit [configs/](../../../../configs/README.md), build
`rover_configs` and restart. A frame goes under `frames:` of its class in `configs/can/classes/`, a board into
`configs/can/nodes.yaml`; its `can/<name>/rx` and `can/<name>/tx` topics go into `contract.yaml`.

| Key | Meaning |
|---|---|
| `type` | message type, unique in the class and direction, below `1 << id_shift` |
| `kind` | `command`: only the newest waiting one is sent. `event`: all, in order. `stop`: goes first |
| `length` | data bytes, 0 to 8. Other lengths are refused |
| `safe` | optional, `command` or `stop` only: `length` bytes sent on silence and exit |
| `at_start` | default `true`. `false`: the safe frame is sent only after the message was used |
| `cancels` | optional list of messages of the same class: sending this one stops their safe frames on that board |

A frame of length 0 cannot be a safe frame. What the data bytes mean is in the code that reads
`can/<device>/rx` or writes `can/<device>/tx`, so change that too.

## Parameters

The driver's are in `configs/can/driver.yaml` with their meaning and units. They are read at start only.


## Debugging

`can-utils` provides `candump`, `cansend` and `canbusload`. Interfaces are `can0` (drive) and `can1` (payload), set in
`configs/can/buses.yaml`; the names below are those of `config/can_topics.yaml`.

### No data is coming

Take the steps in order and stop at the first that fails.

| # | Question | Check | If it fails |
|---|---|---|---|
| 1 | Is the interface up? | `ip -details link show can0`, `rover can status` | `sudo .../setup_can.sh` (see [Setup](#setup)), `dmesg \| grep mcp251x` |
| 2 | Bit rate right, bus not off? | the same output: `bitrate 500000`, state `ERROR-ACTIVE` | state `BUS-OFF`: the kernel restarts after `restart_ms`; look for a wrong bit rate, missing termination or a single node on the bus |
| 3 | Are frames on the wire? | `candump -td -ta can0` and the same for `can1`; `ip -s link show can0` for error counters | none: wiring, power of the boards, crystal and bit rate of the board |
| 4 | Is the driver running? | `ros2 lifecycle get /can_bus` (`/can_bus_can1` for `can1`), `ros2 topic echo /diagnostics` | `rover can start`, or `rover can restart --bus can1` |
| 5 | Does the manager see the boards? | `ros2 topic echo /can/health` (`/can/can1/health` for `can1`), `rover can status fr` | see the health table in [CAN manager](#can-manager) |
| 6 | Does a board answer its heartbeat? | `candump can0,022:7FF,026:7FF` for `fr`: request type 2, reply type 6 | no reply: the board is off, on another id or bus, or its firmware is stopped |
| 7 | Is the frame decoded? | read the id as below; `ros2 topic echo /can/fr/rx` | a frame of an unknown id is ignored: check `configs/can/nodes.yaml` |
| 8 | Do the ROS topics carry values? | `ros2 topic hz` and `ros2 topic echo` of the node's output | the board is stopped or unhealthy: `ros2 service call /can_bus/set_boards rover_msgs/srv/CanBoards "{boards: [], enable: true}"` |

Control and reset of the manager: `ros2 service call /can/control rover_msgs/srv/CanControl ...` (`/can/can1/control`
on `can1`; the request fields are in `rover_msgs`) and `ros2 service call /can/health/reset std_srvs/srv/Trigger`.
Use `rover can stop|start|restart [boards] [--bus can1]` rather than the driver's own service
(see [CAN manager](#can-manager)).

To test a board by hand, stop the stack first, so nothing else sends: `cansend can0 029#0000000001` sends a motors
frame to `fr` (see below for the bytes; a board may move). Send on `vcan0` unless a person stands clear of the rover.

### Reading an id

The bus id is `node_id << id_shift | type`, with `id_shift: 5` in `configs/can/buses.yaml`. The low five bits are the
type, the rest the board. Wheel boards, class `wheel` (`configs/can/classes/wheel.yaml`), shown for `fr` (node 1):

| Frame | Type | `fr` id | Direction | Meaning |
|---|---|---|---|---|
| `heartbeat` | 2 | `0x022` | to board | two numbers, to be summed |
| `sensors` | 4 | `0x024` | from board | currents, velocity, steering angle |
| `heartbeat_reply` | 6 | `0x026` | from board | the sum, state bits, protocol version, config hash |
| `motors` | 9 | `0x029` | to board | drive and steer duty, sequence |
| `limit` | 10 | `0x02A` | from board | left and right limit switches |

Node ids: `fr` 1, `fl` 2, `br` 3, `bl` 4 on `can0`; `shoulder` 6, `elbow` 7, `base` 8, `wrist` 9, `gripper` 10 on
`can1`. `fl` motors is `2 << 5 | 9 = 0x049`.

### See CAN data

| Where | Command |
|---|---|
| real bus | `candump -td -ta can0` (add `-L` for a log file line format), `canbusload can0@500000` |
| virtual bus | `sudo modprobe vcan`, `sudo ip link add dev vcan0 type vcan`, `sudo ip link set up vcan0`, then `candump vcan0` |
| fake boards | `FakeWheelBoard` of `rover_fakes` answers on `vcan0` ([rover_fakes](../../../tests/support/rover_fakes/README.md)); start `can.launch.py channel:=vcan0 composed:=false` |

There is no decoded live view. `rover can monitor` is planned (issue #63). To decode a frame, use the loader and the
class file of the board:

```python
from rover_configs import ConfigLoader

config = ConfigLoader().load()
config.can_id("fl", "sensors")                    # 0x044
config.frame("fl", "sensors").decode(bytes.fromhex("0A00 F6FF 0000 0000"))
```

By hand: little endian, `value = raw * scale`, each field at its `offset` with its `type`; `invalid` marks an unknown
value. The topic `can/<device>/rx` carries the raw `CanFrame`, so `ros2 topic echo /can/fl/rx` shows the same bytes.

### Symptoms

| Symptom | Likely cause | Check | Fix |
|---|---|---|---|
| no frames at all | interface down, wrong bit rate, no termination, boards unpowered | `ip -details link show can0`, `candump can0` | run `setup_can.sh`; fix wiring and power |
| the Pi sends, no board answers | board off, wrong node id or bus, crystal or bit rate of the board differs | `candump -td -ta can0`: only request ids seen | compare `configs/can/nodes.yaml` with the firmware; set the same bit rate |
| a board restarts every second | the board resets on its own: power dip, or a watchdog fed too late | the heartbeat reply's `last_sequence` and `overflows`, supply voltage | fix the supply; check the firmware loop |
| wrong values | a frame layout differs between firmware and `configs/can/classes/`, or `id_shift` differs | decode by hand as above; `config_hash` in `heartbeat_reply` against the launch file's hash | change both sides together, see [Adding or changing a message](#adding-or-changing-a-message) |
| one bus works, the other does not | the second MCP2515 is not set up in `config.txt`, or `setup_can.sh` did not bring up `can1`, or the board sits on the other bus | `ip -details link show can1`, `bus:` of the board in `nodes.yaml` | add its overlay (see [Setup](#setup)); set `bus:` |
| two boards collide | the same `node_id` on one bus: the link base firmware uses 9, the wrist's id, while `nodes.yaml` has 8 | `candump` shows frames of one id from two sources | reflash one board; ids are unique per bus |
| bit rate mismatch | `bitrate` differs from the board's | error counters of `ip -s link show` rise, state goes to `BUS-OFF` | set both to the value of `buses.yaml` |
| silent bus after an e-stop | the driver is deactivated, or a board is stopped | `rover can status`, `ros2 lifecycle get /can_bus` | `rover can start`; boards: `rover can restart <boards>` |
