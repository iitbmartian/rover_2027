# rover_can

CAN bus driver for a Raspberry Pi 5 with an MCP2515, over SocketCAN. Frames from each board are published as
they arrive, frames to send are checked and queued, and a command that stops gets its safe frame.
It does not decode data bytes: that is for whoever reads or writes the topics.
What those readers and writers share is here too, apart from the driver: the exported library
`rover_can_codec` and the headers in `include/rover_can/codec` (namespace `rover_can::codec`): byte layout codec,
field and board parameters, heartbeat sum, stream check, wheel names and the board nodes' diagnostics counts.
Beside it, `can_manager` reports the health and traffic of the boards, see [CAN manager](#can-manager).
**Nothing here has been run on the hardware.**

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

It reads `channel`, `bitrate`, `restart_ms`, `txqueuelen` and `irq_priority` from `config/can_bus.yaml`
(`--params FILE` and `--channel NAME` override). For a virtual bus: `setup_can.sh --channel vcan0`.

`rx_cpus` and `tx_cpus` pin the receive and send thread to CPUs (empty: not pinned, needs no root). A CPU number
below zero, not below the machine's CPU count, or listed twice is refused at configure, naming the parameter. If the
system refuses the pinning the driver warns and runs unpinned. Diagnostics `rx.cpus` and `tx.cpus` show where the
threads really are pinned (empty: not pinned). On the Pi 5 use `rx_cpus: [1]`, `tx_cpus: [2]` (CPU 0 takes the kernel's
CAN interrupts); the values are in `config/can_bus.yaml`, commented.

For `rx_priority` and `tx_priority` the user running the node needs a real-time priority limit (`rtprio` in
`/etc/security/limits.d/`), otherwise it warns and runs at normal priority. A socket buffer of `rx_buffer`
bytes needs `CAP_NET_ADMIN` or a `net.core.rmem_max` that large, otherwise it is smaller.

## Run

```bash
./rover build rover_can
ros2 launch rover_can can.launch.py                     # in a component container
ros2 launch rover_can can.launch.py channel:=vcan0 composed:=false
./rover test rover_can                                  # the Python tests only
./rover test -- --packages-select rover_tests --ctest-args -R rover_can     # C++ and Python tests
```

| Argument | Default | Meaning |
|---|---|---|
| `topics` | `config/can_topics.yaml` | topic and service names |
| `params` | `config/can_bus.yaml` | parameter file |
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
`config/can_manager.yaml`.

```bash
C=$(ros2 pkg prefix rover_can)/share/rover_can/config
ros2 run rover_can can_manager --ros-args --params-file $C/can_topics.yaml --params-file $C/can_manager.yaml
./rover can status                 # all boards, or: ./rover can status fr elbow
./rover can stop                   # the whole stack: can_bus is deactivated, safe frames go out
./rover can restart fr fl          # only these boards, the others keep running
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

The bus load is an estimate from the frames seen. Not tested on hardware: that the MCP2515 echoes sent frames to
the manager as expected (it should, when they were acknowledged), error frames and the bus state.

## Adding or changing a message

The code knows no message, class or board: edit `config/can_bus.yaml` and restart the node. Nothing is rebuilt
when the package was built with `./rover build` (the file is linked, not copied).

A new message goes under its class, and its name into that class's `tx`:

```yaml
class:
  wheel:
    tx: [drive_pwm, steer_pwm, heartbeat, set_limit]
    set_limit: {type: 9, kind: event, length: 4}
```

| Key | Meaning |
|---|---|
| `type` | message type, unique in the class, below `1 << id_shift` |
| `kind` | `command`: only the newest waiting one is sent. `event`: all, in order. `stop`: goes first |
| `length` | data bytes, 0 to 8. Other lengths are refused |
| `safe` | optional, `command` or `stop` only: `length` bytes sent on silence and exit |
| `at_start` | default `true`. `false`: the safe frame is sent only after the message was used |
| `cancels` | optional list of messages of the same class: sending this one stops their safe frames on that board, e.g. `cancels: [input_vel]` |

A message left out of `tx` is ignored without an error. A frame of length 0 cannot be a safe frame.
A new class goes into `classes` with its `tx`. A new board goes into `devices` with `device.<name>.node_id` and
`.class`, and its `can/<name>/rx` and `can/<name>/tx` topics into `contract.yaml`. A new board or message goes into
`config/can_manager.yaml` too, a test compares them. What the data bytes mean is only in the code that
reads `can/<device>/rx` or writes `can/<device>/tx`, so change that too. Received frames of a listed board are published
whatever their type and need no entry.

## Parameters

All are in `config/can_bus.yaml` with their meaning and units. They are read at start only.

## Not tested on hardware

- the MCP2515 itself: bit rate, bus-off and restart, how many frames it loses under load
- `setup_can.sh` on the Pi, in particular finding the interrupt thread (check with `ps -eo pid,cls,rtprio,comm | grep irq/`).
  Only that thread's priority is raised, not the driver's transmit work or the SPI controller's threads
- the priority values and the buffer sizes
- `id_shift` (5 or 6) against the boards' firmware
