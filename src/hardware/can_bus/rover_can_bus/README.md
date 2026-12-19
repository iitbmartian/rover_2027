# rover_can_bus

A generic CAN library for a Raspberry Pi 5 with one MCP2515 per bus, over SocketCAN. A driver per bus
publishes the frames of every board and sends the frames it is given, a manager per bus judges the health of the
boards, and one supervisor brings the drivers up and summarises the whole system on `can/status`. The nodes of an
application send commands to a board on `can/<board>/tx` and read its frames on `can/<board>/rx`; the driver checks
each command, queues it in safety order and passes it to the bus. The manager's health on `can/<bus>/health` goes to
the supervisor; the nodes that command a board read `hw/<board>/health` of its board node. The library `rover_can_bus_codec` (namespace `rover_can_bus::codec`) holds what readers
and writers of those topics share: byte layouts and field and board parameters. The heartbeat of each
board belongs to its node in [rover_can_boards](../rover_can_boards/README.md); its verdict is on
`hw/<board>/health`.

Design, reasons and step by step flows: [docs/can](../../../../docs/can/README.md).

## Usage

### Set up the Pi, once

1. Add `dtparam=spi=on` and one `dtoverlay=mcp2515-can0,oscillator=<crystal Hz>,interrupt=<GPIO>` line per bus to
   `/boot/firmware/config.txt`, then reboot ([values](../../../../docs/can/setup.md#configtxt)).
2. Give the user an `rtprio` limit in `/etc/security/limits.d/` ([limits](../../../../docs/can/setup.md#real-time-limits)).

### Bring the buses up, after every boot

```bash
sudo $(ros2 pkg prefix rover_can_bus)/lib/rover_can_bus/setup_can.sh --dry-run   # prints the commands, changes nothing
sudo $(ros2 pkg prefix rover_can_bus)/lib/rover_can_bus/setup_can.sh             # every bus of configs/can/buses.yaml
sudo $(ros2 pkg prefix rover_can_bus)/lib/rover_can_bus/setup_can.sh --bus <bus>  # one bus
sudo $(ros2 pkg prefix rover_can_bus)/lib/rover_can_bus/setup_can.sh --channel vcan0   # a virtual bus for tests
```

`setup_can.sh` sets bit rate, `restart_ms` and `txqueuelen` from `configs/can/buses.yaml` and raises the interrupt
thread to `irq_priority` of `configs/can/driver.yaml`. Options: `--buses FILE`, `--params FILE`.

### Start the CAN system

`can.launch.py` is the one launch file. It starts a driver and a manager per bus of `configs/can/buses.yaml` and
one supervisor.

```bash
rover build rover_can_bus
ros2 launch rover_can_bus can.launch.py                                   # every bus: drivers, managers, supervisor
ros2 launch rover_can_bus can.launch.py buses:=<bus>                       # one bus
ros2 launch rover_can_bus can.launch.py buses:=<bus> channel:=vcan0 composed:=false   # a test on a virtual bus
ros2 launch rover_can_bus can.launch.py supervisor:=false                 # drivers activate themselves
# then the launch files of the board nodes of your application
```

| Argument | Default | Meaning |
|---|---|---|
| `buses` | every bus with boards | one name or a comma list of buses |
| `channel` | `configs/can/buses.yaml` | the CAN interface: one name with one bus, or `bus=interface` pairs |
| `boards` | all | boards running from the start, as a comma list; the others stay stopped until `set_boards` starts them |
| `composed` | `true` | drivers in one component container (`can_container`), `false`: a process each |
| `respawn` | `true` | restart a process that died; a dead container returns after `respawn_delay` under a new name |
| `manager` | `true` | start `can_manager` per bus |
| `supervisor` | `true` | start `can_supervisor`; drivers then start with `autostart` false |
| `topics` | `configs/can/names.yaml` | topic and service names of every CAN node |
| `can_params` | `configs/can/driver.yaml` | settings of every driver |
| `manager_params` | `configs/can/manager.yaml` | settings of every manager |
| `supervisor_params` | `configs/can/supervisor.yaml` | settings of the supervisor |

The board nodes start from the launch files of their own packages. Stop every node that sends to `can/<board>/tx`
before the safe frames go out, or it sends commands between them.

### Control and inspect, `rover can`

```bash
rover can status                  # every bus and board as text, one line each; also: status <board> <board>, status --bus <bus>
rover can stop                    # the whole stack, safe frames go out; also: stop <board> <board>
rover can start                   # the whole stack or named boards; add --bus <bus> for one bus
rover can restart <board>           # stop, pause, start
rover can doctor                  # PASS, WARN or FAIL per check, with a fix for each warning
```

`rover can` runs the programs below, and `--dry-run` prints the command it would run.

```bash
ros2 run rover_can_bus can_doctor                                  # the checklist of rover can doctor
ros2 run rover_can_bus can_control stop <board> <board> --service can/<bus>/control   # one manager; actions: start stop restart status
ros2 lifecycle get /can_bus_<bus>                               # active, inactive or unconfigured
ros2 lifecycle set /can_bus_<bus> deactivate                    # safe frames go out; the supervisor leaves it down
ros2 service call /can_bus_<bus>/set_boards rover_msgs/srv/CanBoards "{boards: [<board>], enable: false}"   # stop one board
ros2 param set /can_bus_<bus> command_timeout 0.3               # a live value applies at once
ros2 service call /can/supervisor/snapshot std_srvs/srv/Trigger     # write a snapshot of the last frames now
ros2 service call /can/<bus>/health/reset std_srvs/srv/Trigger       # zero the manager's counters
```

Change boards through the manager (`rover can ...`). A direct `set_boards` call that contradicts an earlier manager
command is applied again the other way. A parameter that is not live restarts the node itself after
`restart_delay`; the [lists](../../../../docs/can/driver.md#live-parameters) say which is which.

Run one node alone, as the manager of one bus:

```bash
C=$(ros2 pkg prefix rover_configs)/share/rover_configs
ros2 run rover_can_bus can_manager --ros-args -r __node:=can_manager_<bus> --params-file $C/can/names.yaml \
  --params-file $C/can/manager.yaml --params-file $C/ros/can_manager_<bus>.yaml
```

The driver is `ros2 run rover_can_bus can_bus` with the same three files (`can/driver.yaml`, `ros/can_bus_<bus>.yaml`);
started alone it activates itself. The supervisor is `ros2 run rover_can_bus can_supervisor` with `can/supervisor.yaml`,
`ros/can_supervisor.yaml`, and `irq_priority` set.

To move a board to another bus, change its `bus:` in `configs/can/boards.yaml` and rebuild `rover_configs`. The
firmware needs the same bus, and the `node_id` has to be free on the new one.

## What all

Names of topics and services come from `configs/can/names.yaml`, but the topics of a board (`can/<board>/rx`, `can/<board>/tx` and `hw/<board>/health`), which come from `defaults.topics` of `configs/can/boards.yaml`; the tables show them with the placeholders `<bus>` and `<board>`. Types are in [contract.yaml](contract.yaml).

### Nodes and tools

| Node | Kind | Role |
|---|---|---|
| `can_bus_<bus>` | lifecycle component, in `can_container` or a process | driver of one bus: two threads, queue, safe frames |
| `can_manager_<bus>` | plain node, own process | health of the boards of one bus, `start`, `stop`, `restart`, `status` of that bus; never sends a frame |
| `can_supervisor` | plain node, own process, four executor threads | brings drivers up, keeps them up, `can/status`, forwarding of commands, snapshots |
| `can_doctor` | program | reads `can/status` once and prints the checklist |
| `can_control` | program | sends one `CanControl` request to a manager and prints the answer |
| `setup_can.sh` | script | brings the interfaces up |

### Topics

| Topic | Type | Publisher | Meaning |
|---|---|---|---|
| `can/<board>/rx` | `rover_msgs/CanFrame` | driver | frames of one board, stamped with kernel time; reliable, depth `rx_depth` |
| `can/<board>/tx` | `rover_msgs/CanFrame` | nodes of the application | frames to send; reliable, depth `tx_depth` (1: latest wins) |
| `can/<bus>/bus_stats` | `rover_msgs/CanBusStats` | driver | counts and timings of the bus and of each board, at `stats_rate`, while the driver runs |
| `diagnostics` | `diagnostic_msgs/DiagnosticArray` | driver, manager | driver status at `diagnostics_rate`; manager statuses of the bus and each board |
| `can/<bus>/health` | `rover_msgs/CanHealth` | manager | health per board, latched, at `publish_rate` and at each change |
| `can/status` | `diagnostic_msgs/DiagnosticArray` | supervisor | one status per bus and board, `system`, `overall`; latched, again at `status_rate` |

### Services

| Service | Type | Server | Meaning |
|---|---|---|---|
| `can_bus_<bus>/set_boards` | `rover_msgs/CanBoards` | driver | stop or start boards |
| `can_bus_<bus>/dump` | `std_srvs/Trigger` | driver | settings, state, counts and recent events as text in `message` |
| `can_bus_<bus>/get_state`, `change_state` | `lifecycle_msgs` | driver | lifecycle, used by manager and supervisor |
| `can/<bus>/control` | `rover_msgs/CanControl` | manager | `start`, `stop`, `restart`, `status` of the bus or named boards |
| `can/<bus>/health/reset` | `std_srvs/Trigger` | manager | counters and gaps to zero |
| `can/supervisor/control` | `rover_msgs/CanControl` | supervisor | the same for every bus, one `bus`, or boards; forwards to the managers |
| `can/supervisor/snapshot` | `std_srvs/Trigger` | supervisor | writes a snapshot of the last frames |

### Parameters

Every node declares its parameters without a default and names a missing one with the file it belongs in. The
manager and the supervisor stop at start; the driver stays unconfigured and reports it on `diagnostics`, as it
does for a value of the wrong type. Every parameter can be set while the node runs; `LiveParameters` checks the new value
and refuses a bad one with the reason.

| Group | Node | File | Holds |
|---|---|---|---|
| bus | driver, manager | `configs/can/buses.yaml` | `channel`, `bitrate`, `id_shift`, `restart_ms`, `txqueuelen` |
| boards and classes | driver, manager, supervisor | `configs/can/boards.yaml` (`classes`, `boards`) | `device.<board>.*`, `class.<class>.*` frames, safe bytes |
| driver timing | driver | `configs/can/driver.yaml` | `command_timeout`, `reconnect_period`, `silent_after`, retries, waits, `restart_delay` |
| driver threads and buffers | driver | `configs/can/driver.yaml` | `irq_priority`, `rx_priority`, `tx_priority`, `rx_cpus`, `tx_cpus`, `rx_buffer`, `rx_batch`, depths, `event_queue` |
| driver reports | driver | `configs/can/driver.yaml` | `diagnostics_rate`, `stats_rate`, `event_log_size`, `rx_timing`, `trace.*` |
| driver start | driver | `configs/can/driver.yaml` | `autostart`, `start_boards` |
| manager health | manager | `configs/can/manager.yaml` | `silent_after`, `good_before_healthy`, `publish_rate`, `rate_period` |
| manager bus and control | manager | `configs/can/manager.yaml` | listen options, `driver_timeout`, `control_timeout`, `restart_pause`, `reapply_period`, log settings |
| supervisor lifecycle | supervisor | `configs/can/supervisor.yaml` | `period`, timeouts, `recover`, `recover_after`, `max_retries` |
| supervisor collectors | supervisor | `configs/can/supervisor.yaml` | `*_check` switches, `flat_after`, `kernel_log`, rates, `temperature_warn` |
| supervisor recorder | supervisor | `configs/can/supervisor.yaml` | `recorder`, `snapshot_*`, `log_dir` |
| names | all | `configs/can/names.yaml` | topic and service names, but the `rx`, `tx` and `health` topics of a board |
| board topics | drivers, supervisor | `configs/can/boards.yaml` | `defaults.topics`: `rx`, `tx`, `health` |
| launch | `can.launch.py` | `configs/can/launch.yaml` | `respawn_delay`, `container` |
| rqt groups | aggregator | `configs/can/aggregator.yaml` | `CAN/Buses`, `CAN/Boards`, `CAN/System` |

Each key carries its meaning and unit in its file. `rover_configs` writes `share/rover_configs/ros/<node>.yaml`
from `configs/can/{buses,nodes,classes}` at build; each node loads `names.yaml`, its settings file, then that file, which also carries the board topics of `boards.yaml`.
A settings file with the block of a renamed node is refused, and the message names the new node. The
optional keys are `rx_cpus`, `tx_cpus`, `start_boards`, `trace.boards`, the `tx_depth` of a board, and the optional
keys of a frame or class (`safe`, `cancels`).

## Debugging

Concepts and the reasoning behind each tool: [docs/can/debugging.md](../../../../docs/can/debugging.md).

### Read the status

```bash
rover can status                                          # rows as text
ros2 topic echo /can/status --once --field status         # every status with its keys
ros2 topic echo /can/<bus>/health --once                   # CanHealth of one manager
ros2 topic hz /can/<board>/rx                              # frames per second of one board
ros2 node list | grep can_                                # can_bus_<bus>, can_manager_<bus>, can_supervisor
```

`overall` gives the reason in one line, such as `<bus>: driver inactive (left inactive); board <board> lost for 3 s`.
`ERROR`: a board is lost or unhealthy (frames arrive, its board node reports the heartbeat not ready), a driver does not answer, a manager is silent or the bus is off. `WARN`: a
driver is inactive or unconfigured, a board is unknown or slow, or a setting differs from `configs/`. `OK`: everything
runs; a board stopped by command counts as OK. Keys of each status: [supervisor](../../../../docs/can/supervisor.md#canstatus).

### Driver diagnostics keys

The `diagnostics` status of the driver is named `can_bus_<bus>: <interface>`.

| Keys | Meaning |
|---|---|
| `link.connected`, `link.bus_off`, `link.reconnects`, `link.kernel_dropped`, `link.adapter_lost`, `link.error_frames` | the bus |
| `rx.received`, `rx.ignored_stopped`, `rx.callback_errors`, `rx.cpus`, with `rx_timing` `rx.publish_us_*`, `rx.gap_us_*`, `rx.backlog_max`, `rx.batch_*` | receive thread |
| `tx.sent`, `tx.send_failed`, `tx.refused`, `tx.replaced`, `tx.events_refused`, `tx.refused_stopped`, `tx.cpus`, `tx.latency_us_*`, `tx.queue_wait_us_p99` | send side; `tx.replaced` counts latest wins and is no loss |
| `board.<name>.rate` | frames per second of each board |
| `stopped`, `silent` | boards stopped by command, boards silent for `silent_after` |

Level ERROR: disconnected, bus off, or configure or activate failed. WARN: not configured, inactive, losing or
refusing frames, bus errors, a silent board.

### Statistics, dump, loggers, trace

```bash
ros2 topic echo --once /can/<bus>/bus_stats                              # counts and timings, one entry per board
ros2 topic echo /can/<bus>/bus_stats --field tx_latency_us_p99
ros2 service call /can_bus_<bus>/dump std_srvs/srv/Trigger | sed 's/\\n/\n/g'   # settings, state, counts, recent events
ros2 param set /can_bus_<bus> trace.boards "[<board>]"                   # log frames of a board; "['']" switches it off
ros2 param set /can_bus_<bus> trace.direction tx                         # rx, tx or both
ros2 param set /can_bus_<bus> trace.throttle 0.1                         # s between lines per board and direction, 0: all
ros2 run rover_can_bus can_bus --ros-args -r __node:=can_bus_<bus> --log-level can_bus_<bus>.watchdog:=debug
```

Loggers: `can_bus_<bus>.rx` (received frames, trace, restarted boards), `.tx` (refusals, stopped and started
boards), `.watchdog` (safe frame fired, debug), `.link` (bus lost and reopened).
A trace line reads `b1 tx type 9 length 5 data 01 64 00 00 01`.

### Wire, doctor and logs

```bash
candump -td -ta <interface>                    # frames on the wire
canbusload <interface>@<bitrate>               # bus load
ip -details -statistics link show <interface>  # state, bit rate, error counters
rover can doctor                        # the checks above, with fixes
ls ~/.ros/can_log/snapshots             # frames.jsonl and report.txt of each snapshot
```

The manager logs every health change and command to `~/.ros/can_log/<bus>/can_manager.csv`.

### Common faults

| You see | It means | Do |
|---|---|---|
| `overall`: `driver inactive` | somebody deactivated the driver, or `rover can stop` did | `rover can start` |
| `overall`: `driver unconfigured`, stays | configure failed, the log names the parameter | fix the file in `configs/can/`; the supervisor retries `max_retries` times, then `rover can start` |
| `overall`: `manager silent` | no `CanHealth` for `manager_timeout` | start `can_manager`, `ros2 node list` |
| board `lost` | no frame for `silent_after` | `candump -td -ta <interface>`: power, wiring, bit rate |
| board `unhealthy` | frames arrive, its board node reports the heartbeat not ready | `ros2 topic echo hw/<board>/health` names the reason; then `candump <interface>,<request id>:7FF,<reply id>:7FF`, compare the reply sum |
| board `stopped` | stopped by command, or driver deactivated | `rover can start` |
| `refused` rising on a commanding node in `diagnostics` | commands are held back from a board that is not healthy | fix the board's health first |
| `tx.replaced` or `driver_replaced` rising | newer commands replaced waiting ones: the bus is slower than the command rate | `canbusload`, `txqueuelen`, `tx_priority` |
| `iface_*` warning in a bus status | the interface differs from `configs/can/buses.yaml` | run the `setup_can.sh` line the message names |
| `ctrl_irq_priority` differs from `irq_priority` | the interrupt thread runs at normal priority | `setup_can.sh`, the `rtprio` limit |
| `heartbeat_reply.config_hash` differs from the launch's | the board runs another configuration | restart the node, or reflash the board |

### No data is coming

Stop at the first step that fails.

1. `ip -details link show <interface>`: up, the `bitrate` of `configs/can/buses.yaml`, `ERROR-ACTIVE`. Otherwise run `setup_can.sh`.
2. `candump -td -ta <interface>` (for each bus): frames on the wire. None: wiring, board power, crystal, bit rate.
3. `ros2 lifecycle get /can_bus_<bus>`: active. Otherwise `rover can start`, or `rover can doctor`.
4. `rover can status`: a board `lost` or `unhealthy` ([states](../../../../docs/can/manager.md#health-states)).
5. `candump <interface>,<request id>:7FF,<reply id>:7FF`: heartbeat request and reply of a board. No reply: board off, other id or bus.
6. `ros2 topic echo /can/<board>/rx`: raw frames of one board. Silent: check `configs/can/boards.yaml`.
7. `ros2 service call /can_bus_<bus>/set_boards rover_msgs/srv/CanBoards "{boards: [], enable: true}"`: starts every stopped board.

More symptoms and the status keys: [debugging](../../../../docs/can/debugging.md#symptoms).

## Where things are

| What | Where |
|---|---|
| driver node and wiring | `src/can_bus/can_bus_node.cpp`, `bus_parameters.cpp`, `bus_settings.cpp` |
| driver parts | `topics/` (board topics, tx check, `set_boards`), `driver/` (bus link, receiver, sender, board gate, restarts, counts, events), `queue/` (tx queue, command watchdog), `threads/`, `report/` (verdict, diagnostics, `bus_stats`, dump, event log, frame trace), `live/` |
| manager | `src/can_manager/can_manager_node.cpp`, `manager_parameters.cpp`; `listen/`, `health/`, `control/`, `report/`, `live/` |
| supervisor | `src/can_supervisor/can_supervisor_node.cpp`, `can_supervisor_main.cpp`, `supervisor_parameters.cpp`; `links/`, `control/` (keeper, command plan), `status/` (rows, levels), `collectors/` (`machine/`, `boards/`, `recorder/`), `live/` |
| `rover can doctor` | `src/can_doctor/` (`can_doctor_main.cpp`, `checks/`) |
| `rover can start\|stop\|restart\|status` | `src/can_control/` |
| parameter files the tools read | `src/can_tools/` |
| live parameter checks | `src/parameters/` (`live_parameters.cpp`, `parameter_checks.cpp`, `parameter_reader.cpp`) |
| frame, bus, SocketCAN | `src/frame/` |
| what each board may be sent | `src/board_rules/` |
| byte codec | `src/codec/`, library `rover_can_bus_codec` |
| headers | `include/rover_can_bus/<folder>/`, the same folders as `src/` |
| launch and script | `launch/can.launch.py`, `scripts/setup_can.sh` |

## Tests

| Suite | Holds |
|---|---|
| `src/tests/unit/hardware/can_bus/rover_can_bus/` | C++ gtests of queue, driver, health, codec, supervisor rules, collectors on fake machines, doctor, command line; Python tests of the manager settings, supervisor files and launch |
| `src/tests/ros2/hardware/can_bus/rover_can_bus/` | `test_can_bus.py`, `test_can_manager.py`, `test_can_supervisor.py`, `test_launch.py`, `test_live_params.py`, `test_driver_restart.py`, `test_bus_debug.py`: real processes with fake boards on `vcan0` |

```bash
sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0     # the ros2 suite needs it
rover test rover_can_bus                                                  # all tests of this package
```
