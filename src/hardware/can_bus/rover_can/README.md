# rover_can

CAN bus driver for a Raspberry Pi 5 with an MCP2515 per bus, over SocketCAN. Frames from each board are published
as they arrive, frames to send are checked and queued, and a command that stops gets its safe frame. The driver
sends the heartbeat of every board whose class has one (`class.<class>.heartbeat.*`, a gripper only while it
streams), and decodes no other data bytes: that is for whoever reads or writes the topics. `can_manager` reports the health of the
boards, and `can_supervisor` brings the drivers up and shows which bus and board is healthy. The library `rover_can_codec` (headers in `include/rover_can/codec`, namespace `rover_can::codec`) holds what
readers and writers of the topics share: byte layout, field and board parameters, heartbeat sum and numbers, wheel names.

How it works lives in [docs/can](../../../../docs/can/README.md): [architecture](../../../../docs/can/architecture.md),
[driver](../../../../docs/can/driver.md) (latest command wins, stops, safe frames),
[manager](../../../../docs/can/manager.md) (health states), [supervisor](../../../../docs/can/supervisor.md) (lifecycle,
`can/status`, snapshots), [frames](../../../../docs/can/frames.md) (ids, classes).

## Set up the Pi, once

1. Add `dtparam=spi=on` and the `dtoverlay=mcp2515-can0,oscillator=<crystal Hz>,interrupt=<GPIO>` line of each bus
   to `/boot/firmware/config.txt`, then reboot ([values and checks](../../../../docs/can/setup.md)).
2. Check with `dmesg | grep mcp251x`, and give the user an `rtprio` limit in `/etc/security/limits.d/`.

## Bring the buses up, after every boot

```bash
sudo $(ros2 pkg prefix rover_can)/lib/rover_can/setup_can.sh --dry-run   # shows the commands
sudo $(ros2 pkg prefix rover_can)/lib/rover_can/setup_can.sh             # every bus of configs/can/buses.yaml
ip -details link show can0                                               # up, bitrate 500000, ERROR-ACTIVE
```

## One launch file

`can.launch.py` is the one launch file of the CAN system. It starts a driver and a manager for every
bus of `configs/can/buses.yaml`, and one `can_supervisor` that activates the drivers and shows their health. The
driver and the manager are named after their bus: `can_bus_can0` and `can_manager_can0` for `can0`.
It is only for the frames and the health of the buses. The sensor and actuator nodes of the boards are started by
`rover_actuators` `actuators.launch.py` and `rover_sensors` `sensors.launch.py`, or by `rover_bringup`
`mobility.launch.py domain:=real can:=true`; they talk to the drivers over the topics `can/<board>/rx` and `tx`
(history 1, latest command wins), not inside one process.

```bash
rover build rover_can
ros2 launch rover_can can.launch.py                          # every bus: drivers, managers, supervisor
ros2 launch rover_can can.launch.py buses:=can1              # one bus
ros2 launch rover_can can.launch.py buses:=can0 channel:=vcan0 composed:=false
ros2 launch rover_can can.launch.py supervisor:=false        # drivers activate themselves (autostart)
ros2 launch rover_actuators actuators.launch.py              # then the board nodes, each in its own launch file
ros2 launch rover_sensors sensors.launch.py
rover can status                                             # every bus and board in one answer; or: status fr elbow
rover can stop                                               # whole stack (or boards: stop fr fl); safe frames go out
rover can start                                              # whole stack, or boards; add --bus can1 for one bus
rover can doctor                                             # checklist with a fix for every warning
```

Stop the electronics `can_controller` and `mobility_can` nodes first: the safe frames would send zero PWM between
their commands.

| Argument | Default | Meaning |
|---|---|---|
| `buses` | every bus with boards | one name or a comma list, e.g. `can1`; the driver of a bus is `can_bus_<bus>`, its manager `can_manager_<bus>` |
| `channel` | from `configs/can/buses.yaml` | the CAN interface (tests: `vcan0`): one name with one bus, or `bus=interface` pairs, e.g. `can0=vcan0,can1=vcan0` |
| `boards` | all | boards running from the start, e.g. `fr,fl`; the others stay stopped until `can_bus_<bus>/set_boards`; a bus with none of them is left out |
| `composed` | `true` | the drivers in one component container `can_container`, `false`: a process for each |
| `respawn` | `true` | restart a process that died; a dead container comes back after `respawn_delay` of `configs/can/launch.yaml` under a new name (`can_container_1`) |
| `manager` | `true` | start `can_manager` for each bus; without it nothing judges a board |
| `supervisor` | `true` | start `can_supervisor`; without it the drivers keep `autostart` and nothing summarises |
| `topics` | `configs/can/names.yaml` | topic and service names of every CAN node |
| `can_params` | `configs/can/driver.yaml` | settings of every driver; boards and frames follow from `configs/` |
| `manager_params` | `configs/can/manager.yaml` | settings of every manager |
| `supervisor_params` | `configs/can/supervisor.yaml` | settings of the supervisor |

The files of the arguments left empty are those of `configs/can`, found through `rover_configs`; the bus names, the\nnode names and the values of the launch itself (`configs/can/launch.yaml`) come from there too. Each node loads\n`topics`, then its settings file, then its file of `share/rover_configs/ros`. A settings file with
the block of a node that no longer exists is refused with the name of the node that replaces it.
With the supervisor the launch gives each driver `autostart: false`; the supervisor configures and activates them one
bus after the other. `can_bus` is a lifecycle node: stand-alone (`ros2 run rover_can can_bus`, or
`supervisor:=false`) it still activates itself.

The old `rover_bringup` `can_hardware.launch.py` is gone: `can.launch.py` took its bus, channel, composed, respawn,
boards and manager arguments, and the board nodes' arguments (`wheel_params`, `arm_params`, the sensor files, the
directions) are those of `actuators.launch.py` and `sensors.launch.py`, with the same names and defaults.

## Settings

Read at start; each key carries its meaning and unit.

| What | Where |
|---|---|
| bus, bit rate, `txqueuelen`, `id_shift` | `configs/can/buses.yaml` |
| boards, node ids, own `tx_depth` | `configs/can/nodes.yaml` |
| timeouts, priorities, `rx_cpus`, `tx_cpus`, depths | `configs/can/driver.yaml` |
| frames of each board class | `configs/can/classes/<class>.yaml` |
| health timeouts, log | `configs/can/manager.yaml` |
| supervisor: timeouts, recovery, collectors, snapshots | `configs/can/supervisor.yaml` |
| topic and service names of every CAN node | `configs/can/names.yaml` |
| groups for `rqt_robot_monitor` | `configs/can/aggregator.yaml` |
| launch: respawn delay, container name | `configs/can/launch.yaml` |

The package holds none of these values: no bus, board, node, topic or service name and no timeout, rate, depth or
priority is in its code, launch file or a `config/` folder (there is none). Every node declares its parameters without
a value and stops at start when one is not set, with `parameter <name> is not set; it belongs in configs/can/<file>`.
The few that may stay unset mean empty: `rx_cpus`, `tx_cpus`, `start_boards`, the `tx_depth` of a board, and the
optional keys of a message or class (`safe`, `cancels`, the heartbeat). Each node only has its role name in its
constructor (`can_bus`, `can_manager`, `can_supervisor`); the launch gives it the real one from `configs/can/buses.yaml`.

The driver and the manager take a changed parameter while they run. `LiveParameters` (`parameters/`) checks each new
value and refuses a bad one with the reason. A live value applies at once; any other value restarts the node's own
parts after `restart_delay`, and several changes share one restart. The lists are in
[driver](../../../../docs/can/driver.md#live-parameters) and [manager](../../../../docs/can/manager.md#live-parameters).

To move a board to the other bus, change its `bus:` in `configs/can/nodes.yaml` (the firmware needs the same bus):

```yaml
nodes:
  base: {node_id: 8, bus: can0, class: base}   # was can1; the node_id must be free on the new bus
```

## Interfaces

Names are relative (`configs/can/names.yaml`); types are in `contract.yaml`.

| Topic or service | Type | Meaning |
|---|---|---|
| `can/<board>/rx` | `rover_msgs/CanFrame` | frames of one board, stamped with kernel time; depth `rx_depth` |
| `can/<board>/tx` | `rover_msgs/CanFrame` | frames to send; depth `tx_depth` (1: latest wins) |
| `can_bus_<bus>/set_boards` | `rover_msgs/CanBoards` | stops or starts boards |
| `diagnostics` | `diagnostic_msgs/DiagnosticArray` | rates, silent and stopped boards, lost, refused and replaced counts ([keys](../../../../docs/can/driver.md#diagnostics)) |
| `can/<bus>/health` | `rover_msgs/CanHealth` | health per board, from the bus's `can_manager` |
| `can/<bus>/control` | `rover_msgs/CanControl` | `start`, `stop`, `restart`, `status` of one bus, from its `can_manager` |
| `can/status` | `diagnostic_msgs/DiagnosticArray` | latched summary of every bus and board, from `can_supervisor` |
| `can/supervisor/control` | `rover_msgs/CanControl` | the same commands for every bus, one `bus` or boards: forwarded to the managers |
| `can/supervisor/snapshot` | `std_srvs/Trigger` | writes a snapshot of the last frames |

```python
frame = CanFrame(node_id=2, type=9, length=5, data=[...])   # motors of fl; the driver packs the id and checks it
node.create_publisher(CanFrame, "can/fl/tx", 1).publish(frame)
```

## What runs

| Node | Kind | Does |
|---|---|---|
| `can_bus_can0`, `can_bus_can1` | lifecycle, in `can_container` or a process | the driver of one bus |
| `can_manager_can0`, `can_manager_can1` | plain, own process | health of the boards of one bus, `rover can stop\|start\|restart` of that bus |
| `can_supervisor` | plain C++, own process, four executor threads | activates the drivers, keeps them up, summarises, forwards commands |

- With the supervisor `can_bus` starts unconfigured and the supervisor configures and activates it, a bus after the
  bus before it. A driver that falls back to `unconfigured` is brought up again after `recover_after` s (`recover: true`,
  at most `max_retries` tries). A driver that somebody deactivated, by `rover can stop` or by hand, is left alone.
- Stop and start still work through `can_manager` (`rover can stop|start|restart`), or through the supervisor's
  `can/supervisor/control` that forwards to the manager of each bus.
- With `respawn:=true` a dead process is restarted by launch, a dead container is started again after `respawn_delay`.

## Health tracking

`can_supervisor` publishes one latched summary on `can/status` (a `DiagnosticArray`): a status per bus, one per board,
`system` (the Pi's supply and temperature) and `overall`, the worst of them, with the reason in plain words.

```bash
ros2 topic echo /can/status --once                       # every status with its keys
ros2 topic echo /can/status --once --field status        # the same without the header
rover can status                                         # the rows as text, one line each
rover can doctor                                         # PASS, WARN or FAIL, with a fix each
```

How to read it: the last status, `overall`, says it in one line, for example
`can1: driver inactive (left inactive); board wrist lost for 3 s`, and `snapshot <folder>` when a snapshot of the last frames was
written. `ERROR` means a board is lost or unhealthy, a driver does not answer, a manager is silent or the bus is off.
`WARN` means a driver is inactive or unconfigured, a board is unknown or slow, or a setting differs from `configs/`.
`OK` means everything runs; a board stopped by command counts as OK. The keys of each status, the collectors and the
snapshots are in [supervisor](../../../../docs/can/supervisor.md).

## Debug on the hardware

The supervisor reads the machine without touching it, and every reading is `n/a (reason)` where the machine lacks it
(a laptop, `vcan0`). Each collector has a switch in `configs/can/supervisor.yaml`.

| Keys in a status | Means | If it looks wrong |
|---|---|---|
| bus: `iface_state`, `iface_bitrate`, `iface_restart_ms`, `iface_txqueuelen` | the kernel's view of the interface, compared with `configs/can/buses.yaml` | a warning names the `setup_can.sh` line that fixes it |
| bus: `iface_bus_error`, `iface_error_warning`, `iface_error_passive`, `iface_bus_off`, `iface_restarts` | error counts of the controller | rising: wiring, termination, bit rate |
| bus: `iface_rx_dropped`, `iface_qdisc_drops` | frames the kernel dropped | rising: the Pi is too slow for the bus load |
| bus: `ctrl_interrupts`, `ctrl_interrupt_rate` | interrupts of the MCP2515 | flat while boards are silent: wiring, crystal or interrupt pin |
| bus: `ctrl_irq_priority` | priority of the irq thread, against `irq_priority` of `configs/can/driver.yaml` | differs: activate the driver, it sets it |
| bus: `ctrl_kernel_log` | the last mcp251x and CAN lines of `dmesg` (`kernel_log: true`) | `n/a (needs permission)`: `sudo sysctl kernel.dmesg_restrict=0` |
| system: `power_*`, `soc_temperature` | `vcgencmd get_throttled`, SoC temperature | under-voltage with a board `restarted`: the supply |
| board: `rx_rate`, `last_age`, `in_state`, `heartbeat_delay` | rate, age of the newest frame, time in this state, heartbeat latency | a rate under 80 % of its class's period is a warning |
| board: `<frame>.<field>` | the last decoded value with its minimum and maximum since start | read a value without `candump` |
| board: `heartbeat_reply.*`, `restarts`, `sequence_lag` | the reply's fields, restarts lately, motors sequence lag | a `config_hash` that is not the launch's: restart the node or reflash |

```bash
ros2 service call /can/supervisor/snapshot std_srvs/srv/Trigger   # write a snapshot of the last frames now
ls ~/.ros/can_log/snapshots                                        # one folder per snapshot: frames.jsonl, report.txt
```

A snapshot is written when a board gets lost or unhealthy, a bus goes off, a driver is not active after its bring-up or the supply dips.
`report.txt` holds every status with its keys, `frames.jsonl` the last frames of each board, one JSON line each (`t`,
`board`, `dir`, `type`, `data` as hex). Symptoms and causes: [debugging](../../../../docs/can/debugging.md).

## Check the nodes and their status

```bash
ros2 node list | grep -E "can_"                        # can_bus_<bus>, can_manager_<bus>, can_supervisor, can_container
ros2 lifecycle get /can_bus_can0                       # active; /can_bus_can1 for can1
ros2 component list                                    # the drivers in can_container
rover can status                                       # health of every board: healthy, unhealthy, lost, stopped, unknown
rover can status fr wrist                             # only some boards (each goes to the manager of its bus)
rover can status --bus can1                            # every board of one bus
ros2 topic echo /can/can0/health --once                # CanHealth of one manager (/can/can1/health for can1)
ros2 topic echo /diagnostics --once | grep -B2 -A6 can # the manager's statuses, one for the bus and one per board
ros2 topic hz /can/fr/rx                               # frames per second of one board (sensors come at 50 Hz)
ros2 topic echo /can/fr/tx --once                      # the last frame sent to it
ros2 param get /can_bus_can0 channel                   # the interface the driver uses
ros2 service call /can/can0/health/reset std_srvs/srv/Trigger   # counters and gaps back to zero
```

What to look for:

| You see | It means | Next |
|---|---|---|
| `overall` says `driver inactive` | somebody deactivated the driver, or `rover can stop` did | `rover can start` |
| `overall` says `driver unconfigured`, and it stays so | configure failed, the log says why (a bad parameter is logged by name) | fix the file in `configs/can/`; the supervisor tries `max_retries` times, then `rover can start` |
| `overall` says `manager silent` | no `CanHealth` for `manager_timeout` | start `can_manager`, `ros2 node list` |
| a board is `lost` | no frame at all for `silent_after` (1 s) | `candump -td -ta can0`: power, wiring, bit rate |
| a board is `unhealthy` | frames arrive but the heartbeat reply is missing or wrong | `candump can0,022:7FF,026:7FF`; compare the reply sum, see [manager](../../../../docs/can/manager.md#heartbeats) |
| a board is `stopped` | stopped by command, or `can_bus` is deactivated | `rover can start` |
| `diagnostics` shows `refused` rising on a wheel's actuator node (`fr_actuator: fr`) | duty is held back from a board that is not healthy | fix the board's health first |
| `driver_replaced` rising in the bus status | newer commands replaced waiting ones: the bus is slower than the command rate | [latest command wins](../../../../docs/can/driver.md), `canbusload can0@500000` |

Logs of the managers, with every health change and command: `~/.ros/can_log/<bus>/can_manager.csv` for each bus,
such as `~/.ros/can_log/can0/can_manager.csv`.

## No data is coming

Stop at the first step that fails.

1. `ip -details link show can0`: up, `bitrate 500000`, `ERROR-ACTIVE`. Otherwise run `setup_can.sh`.
2. `candump -td -ta can0` (and `can1`): frames on the wire. None: wiring, board power, crystal, bit rate.
3. `ros2 lifecycle get /can_bus_can0` (`/can_bus_can1`): active. Otherwise `rover can start`. Or run `rover can doctor`.
4. `rover can status`: a board `lost` or `unhealthy` ([states](../../../../docs/can/manager.md#health-states)).
5. `candump can0,022:7FF,026:7FF`: heartbeat request and reply of `fr`. No reply: board off, other id or bus.
6. `ros2 topic echo /can/fr/rx`: raw frames of one board. Silent: check `configs/can/nodes.yaml`.
7. `ros2 service call /can_bus_can0/set_boards rover_msgs/srv/CanBoards "{boards: [], enable: true}"`: starts a stopped board.

More commands and symptoms: [debugging](../../../../docs/can/debugging.md).
## Where things are

| What | Where |
|---|---|
| driver node and what it is made of (C++) | `src/can_bus/can_bus_node.cpp` (wiring), `bus_parameters.cpp`, `bus_settings.cpp`; `topics/` (board topics, tx check, `set_boards`), `driver/` (bus link, receiver, sender, board gate, board restarts, stats, the counts of each board, events), `queue/` (tx queue, command watchdog), `heartbeat/`, `threads/` (cpu affinity, real-time priority, histogram), `report/` (verdict, diagnostics, `bus_stats` message, dump text, event log, frame trace), `live/` (which parameters are live) |
| manager node and what it is made of (C++) | `src/can_manager/can_manager_node.cpp` (wiring), `manager_parameters.cpp`; `listen/` (own socket, the driver's diagnostics), `health/` (bus monitor, tallies, heartbeat check, rules, load, status lines), `control/` (controller, driver links, control service), `report/` (health message, log), `live/` (which parameters are live) |
| changed parameters (C++) | `src/parameters/live_parameters.cpp` (checks, live apply, one restart), `parameter_checks.cpp`; the table of each node: `can_bus/live/`, `can_manager/live/` |
| frame, bus and SocketCAN, what each board may be sent | `src/frame/`, `src/board_rules/` |
| byte codec and heartbeat numbers (library `rover_can_codec`) | `src/codec/`, `include/rover_can/codec/` |
| headers | `include/rover_can/<folder>/`, the same folders as `src/` |
| the one launch file | `launch/can.launch.py` |
| supervisor node and its settings (C++) | `src/can_supervisor/can_supervisor_node.cpp` (wiring), `can_supervisor_main.cpp`, `supervisor_parameters.cpp`; `links/` (bus links, watches, frame topics, open call), `live/` (which parameters are live) |
| what the status shows (levels, reasons) | `src/can_supervisor/status/` |
| lifecycle steps, recovery, commands | `src/can_supervisor/control/` |
| readings of the machine, boards, snapshots | `src/can_supervisor/collectors/` (`machine/`, `boards/`, `recorder/`) |
| `rover can doctor` | `src/can_doctor/` (`can_doctor_main.cpp` is the program, `checks/` the checks) |
| `rover can start\|stop\|restart\|status` (the program `can_control`) | `src/can_control/` |
| the parameter files the tools read | `src/can_tools/` (`config_files.cpp`, `tool_parameters.cpp`) |
| reading a node's parameters | `src/parameters/parameter_reader.cpp` |
| clocks that the manager and the supervisor share | `include/rover_can/common/clock_time.hpp` |

## Tests

| Suite | Holds |
|---|---|
| `src/tests/unit/hardware/can_bus/rover_can/` | C++ gtests of queue, driver, health, codec, and of the supervisor and doctor (rules, collectors on fake machines, parameters, command line); Python tests of the manager settings, the supervisor's files and the launch file |
| `src/tests/ros2/hardware/can_bus/rover_can/` | `test_can_bus.py`, `test_can_manager.py`, `test_launch.py`: real processes with fake boards on `vcan0`; `test_can_supervisor.py`: the supervisor beside fake drivers and managers |

```bash
sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0     # the ros2 suite needs it
rover test rover_can                                                  # all tests of this package
```
