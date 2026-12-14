# The CAN supervisor

`can_supervisor` of [rover_can](../../src/hardware/can_bus/rover_can/README.md): one node per rover that brings the
drivers up, keeps them up and shows in one place which bus and which board is healthy. Back to the
[CAN overview](README.md).

<p align="center"><img src="diagrams/supervisor.svg" alt="can.launch.py starts a driver and a manager per bus and one supervisor; the supervisor activates the drivers bus after bus, polls their state, brings back a driver that fell, forwards commands to the managers and publishes can/status."></p>

The supervisor sends no frame and no command to a board. It uses three things: the lifecycle services of each driver
(`GetState`, `ChangeState`), the health of each manager (`CanHealth`) and the managers' control service. The managers
keep doing the real work and remember a deliberate stop.

## What it does

| Job | How |
|---|---|
| bring the drivers up | `can.launch.py` starts each `can_bus` with `autostart: false`. The supervisor configures and activates them in the order of `configs/can/buses.yaml`, a bus after the one before it, and waits until the bus's manager hears the driver (`confirm_timeout`) |
| keep them up | it asks every driver for its lifecycle state each `period` and brings back a driver that fell to `unconfigured`, after `recover_after` s, at most `max_retries` times |
| leave a stop alone | a driver that is `inactive` was deactivated by somebody (`rover can stop`, the manager, `ros2 lifecycle set`), so the supervisor never activates it. A restarted supervisor meets such a driver the same way |
| summarise | one latched `DiagnosticArray` on `can/status`, sent again every `1 / status_rate` s on a timer of its own, so a volatile subscriber gets it too. Nothing goes on `/diagnostics` |
| forward commands | `can/supervisor/control` sends `start`, `stop` or `restart` to the manager of each bus |
| read the machine | collectors for the interface, the MCP2515, the supply and the boards' frames |
| keep evidence | a snapshot of the last frames when something goes wrong |

A lifecycle request that gets no answer (one sent as a service appears can be lost) is dropped after 2 s for `GetState` and 10 s for `ChangeState`, and asked again: a lost request never leaves a driver unconfigured for good.

`recover: false` turns recovery off. `supervisor:=false` in `can.launch.py` leaves the supervisor out: the drivers then
keep `autostart` and nothing summarises. Without a manager (`manager:=false`) the boards are unknown and no bus waits
for a manager.

## can/status

One status per bus, per board, one for the machine and `overall`, last. The name is `can_supervisor: <what>`.

| Status | Level | Message |
|---|---|---|
| `bus can0` | ERROR: driver does not answer or is finalized, manager silent, bus off, not connected, driver sends no diagnostics. WARN: driver inactive or unconfigured, bus error warning or passive, a setting differs from `configs/`. OK: otherwise | the problems, or `ok` |
| `board fr` | ERROR: lost, unhealthy. WARN: unknown, or a rate, latency or `config_hash` problem. OK: healthy, stopped by command | `<state>: <reason>`, then the warnings |
| `system` | ERROR: under-voltage now. WARN: under-voltage since boot, throttled, hot SoC | the findings, or `ok` |
| `overall` | the worst level above | the reason in words, for example `can1: driver inactive (left inactive); board wrist lost for 3 s`. The bracket is the supervisor's note on the driver: `bringing up`, `left inactive` (found deactivated), `stopped by command`, `recovering, try 2 of 5` or `gave up after 5 tries` |

A manager that was not heard for `manager_timeout` makes its bus ERROR and its boards `unknown`. A driver that has not
answered for `state_timeout` is `no answer`. For the first seconds after the start both are `waiting`, not an error.
A board that restarted while the supply flagged an under-voltage gives the finding `board fr restarted 2 times with
under-voltage flagged: check the supply`.

Keys of the statuses, by collector:

| Status | Keys |
|---|---|
| bus | `driver`, `manager`, `keeper` (what the supervisor does with the driver), `bus_state`, `load`, `unknown_ids`, `error_frames`, `driver_node`, `manager_node` |
| bus, interface | `iface_state`, `iface_bitrate`, `iface_sample_point`, `iface_restart_ms`, `iface_txqueuelen`, `iface_berr_tx`, `iface_berr_rx`, `iface_bus_error`, `iface_arbitration_lost`, `iface_error_warning`, `iface_error_passive`, `iface_bus_off`, `iface_restarts`, `iface_rx_packets`, `iface_rx_errors`, `iface_rx_dropped`, `iface_tx_packets`, `iface_tx_errors`, `iface_tx_dropped`, `iface_qdisc_drops` |
| bus, controller | `ctrl_interrupts`, `ctrl_interrupt_rate`, `ctrl_irq_priority`, `ctrl_kernel_log` |
| system | `power_throttled`, `power_under_voltage_now`, `power_under_voltage_since_boot`, `power_frequency_capped_now`, `power_throttled_now`, `power_soft_temperature_limit_now` and the `_since_boot` ones, `soc_temperature` |
| board | `bus`, `node_id`, `rx_rate`, `last_age`, `in_state`, `heartbeat_delay`, `heartbeat_latency_ms`, `restarts`, `sequence_lag`, `<frame>.rate`, `<frame>.<field>` (last value, unit, min and max), `heartbeat_reply.last_sequence`, `.overflows`, `.protocol_version`, `.config_hash` |
| overall | `buses`, `boards`, `snapshot` |

Every collector shows `n/a (reason)` where its source is missing: no `ip` or no such interface (a laptop, `vcan0`), no
`/proc/interrupts` line of an mcp251x, no `vcgencmd` and no firmware file (not a Pi). That is no problem and no
warning. `rover can doctor` lists it as `not checked`.

## Collectors

| Collector | Reads | Warns when |
|---|---|---|
| interface | `ip -json -details -statistics link show <iface>`, `tc -json -statistics qdisc show dev <iface>` | the interface is down, or its bitrate, `txqueuelen` or `restart_ms` differs from `configs/can/buses.yaml` (the message names the `setup_can.sh` line), the controller is error warning, passive or bus off, the bus-off count rose |
| controller | `/proc/interrupts`, `ps -eo pid,cls,rtprio,comm`, and with `kernel_log: true` `dmesg --since` | the mcp251x interrupt count stays flat for `flat_after` s while a board is silent, or the irq thread priority differs from `irq_priority` of `configs/can/driver.yaml` |
| power | `vcgencmd get_throttled`, `vcgencmd measure_temp`, or the firmware file and the thermal zone | under-voltage, throttling, a capped frequency, or the SoC above `temperature_warn` |
| board | `can/<board>/rx` and `tx`, decoded with the layouts of `configs/can/classes` | a periodic frame arrives below `rate_fraction` (0.5) of its class's period, the heartbeat reply takes longer than `latency_warn`, or the reply's `config_hash` is not the one the launch gives the node |
| flight recorder | `can/<board>/rx` and `tx` | writes a snapshot on a trigger |

A switch in `configs/can/supervisor.yaml` turns each collector off. The collectors run every `collect_period` s in their
own callback group, a program may run `command_limit` s at most, and nothing they run writes to the machine.

## Control

`can/supervisor/control` (`rover_msgs/CanControl`: `action`, `boards`, `bus`) takes `start`, `stop`, `restart` and
`status`.

| Request | Goes to | Also |
|---|---|---|
| no boards, no bus | the manager of every bus | `stop` marks each driver as stopped on purpose, so it stays down; `start` and `restart` clear that and bring it up |
| `bus: can1` | the manager of that bus | the same, for that bus |
| `boards: [fr, wrist]` | the manager of each board's bus, with its boards | the drivers' lifecycle is untouched |
| `status` | nobody | the rows of `can/status` as text, one line each |

The answer is one message with a line per bus, and a success only when every manager succeeded. A wrong action, bus or
board is refused with the names that exist. `rover can status` with no board and no bus asks the supervisor first, and
the managers when it does not answer. `rover can stop|start|restart` still go to the managers directly; the supervisor
leaves a driver that was stopped that way alone.

## Snapshots

A new problem triggers a snapshot: a board lost or unhealthy, a bus off or not connected, a driver that is not active
after its bring-up, an under-voltage. A driver the supervisor is still bringing up in order counts as normal. A
problem that appears within `snapshot_holdoff` of the last snapshot waits for it. The service
`can/supervisor/snapshot` (`std_srvs/Trigger`) writes one on request.

A snapshot is a folder `<date>_<time>_<reason>` in `log_dir` (`~/.ros/can_log/snapshots`), the newest
`snapshot_files` kept:

| File | Holds |
|---|---|
| `report.txt` | the reason, then every status with every key: bus, interface, controller, supply, boards, config hashes |
| `frames.jsonl` | the last `snapshot_frames` frames of each board, rx and tx, within `snapshot_window` s: `t`, `board`, `dir`, `type`, `data` as hex |

`overall` names the newest snapshot for `snapshot_notice` s. Decode a frame with the layouts of
`configs/can/classes/<class>.yaml`, or read the board's last values in `report.txt`.

## Parameters

The supervisor is a C++ node. It takes no value from code: the buses, boards and frame layouts come from `configs/can`
through the file `share/rover_configs/ros/can_supervisor.yaml` that `rover_configs` writes at build time, the topic and
service names from `configs/can/names.yaml`, the settings from `configs/can/supervisor.yaml`, and the launch adds
`buses`, `manager_expected`, `irq_priority` (of `driver.yaml`) and `board_hash` (the `config_hash` of each wheel board).
A parameter that is not set stops the node and the message names it and its file.

Every parameter can be set while the node runs (`ros2 param set /can_supervisor <name> <value>`). A new value is checked
first: a number out of range, a wrong type or an unknown name is refused with the reason, and nothing changes.

| Kind | Parameters | What happens |
|---|---|---|
| Live | `period`, `status_rate`, `manager_timeout`, `state_timeout`, `confirm_timeout`, `command_timeout`, `recover`, `recover_after`, `max_retries`, `collect_period`, `command_limit`, `interface_check`, `controller_check`, `power_check`, `setup_command`, `flat_after`, `kernel_log`, `log_lines`, `log_window`, `temperature_warn`, `rate_window`, `rate_fraction`, `latency_warn`, `restart_window`, `snapshot_frames`, `snapshot_window`, `snapshot_files`, `snapshot_holdoff`, `snapshot_notice`, `doctor_wait`, `control_wait`, `control_answer`, `restart_delay` | takes effect at once. The timers start again at the new rate, and a change of a collector value makes the collectors anew |
| Restart | `buses`, `manager_expected`, `board_details`, `recorder`, `frame_depth`, `log_dir`, `irq_priority`, `ask_limit`, `change_limit`, `manager_wait`, the topic and service names, and the buses, boards and layouts | the node rebuilds its rules, links, subscriptions, services and timers |

A rebuild waits `restart_delay` (0.5 s in `configs/can/supervisor.yaml`) after the first change, so several changes made
together give one rebuild. The status of every bus then starts again as waiting, and the keepers count their tries from
zero. When the new values do not build, the log says why and the node keeps running with the values it had.

## Where the code is

| What | Where |
|---|---|
| the node and its parameters | `src/can_supervisor/can_supervisor_node.cpp`, `supervisor_parameters.cpp`, `can_supervisor_main.cpp` |
| the clients of each bus (GetState, ChangeState, CanControl) | `src/can_supervisor/links/` |
| which parameters are live | `src/can_supervisor/live/supervisor_parameter_table.cpp` |
| rows, levels and reasons | `src/can_supervisor/status/` |
| lifecycle steps, recovery, commands | `src/can_supervisor/control/` |
| collectors and the flight recorder | `src/can_supervisor/collectors/` |
| `rover can doctor` and `can_doctor` | `src/can_doctor/` |
| `can_control` | `src/can_control/` |

## Seeing it

```bash
ros2 topic echo /can/status --once
rover can status
rover can doctor
ros2 run diagnostic_aggregator aggregator_node --ros-args \
  --params-file $(ros2 pkg prefix rover_configs)/share/rover_configs/can/aggregator.yaml \
  -r __node:=analyzers -r /diagnostics:=/can/status
ros2 run rqt_robot_monitor rqt_robot_monitor
```

`aggregator.yaml` puts the statuses in three groups, `CAN/Buses`, `CAN/Boards` and `CAN/System`. The aggregator
and monitor commands are not run in the repository's tests.

<p align="center"><img src="diagrams/diagnostics.svg" alt="Collectors for the interface, controller, supply and boards feed can_supervisor, which publishes can/status for rover can doctor, ros2 topic echo, the aggregator and snapshots."></p>

## rover can doctor

`rover can doctor` (the program `can_doctor`) reads `can/status` once (`doctor_wait`, 4 s at most) and prints one
line per check, `PASS`, `WARN` or `FAIL`, with `-> <fix>` where one exists. It checks, for each bus, the interface (up, bitrate), the driver, the manager, the bus
state, unknown ids and the controller, then each board, then the supply. The exit status is 1 when a check failed.
Without a supervisor it runs the machine checks itself and adds a warning that the drivers, managers and boards were
not checked.

## Not built yet

Later options, none of them started: error frame counts by class in the manager (C++), kernel timestamps for the latency
of a frame (`SO_TIMESTAMPING`), jitter histograms per id, reads of the MCP2515 registers, and reply fields from a board's
firmware beyond those the class files define.

## Not verified without the hardware

- The layout of `ip -json` and `tc -json` on the Pi's iproute2: the collector looks keys up by name, and the unit
  tests use output written from the documentation.
- `dmesg --since`, `vcgencmd` output and the firmware file on the Pi image in use.
- Recovery of a real driver after a crash, and the intra-process comms that the old shared container had.
- The reading of the parameter files by `can_doctor` and `can_control` on the rover: they take them from
  `share/rover_configs` and need the build of `rover_configs` to have written `ros/can_supervisor.yaml`.
