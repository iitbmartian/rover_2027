# The CAN supervisor

`can_supervisor` of [rover_can_bus](../../src/hardware/can_bus/rover_can_bus/README.md): one node per system that brings the
drivers up, keeps them up and shows in one place which bus and which board is healthy. Back to the
[CAN overview](README.md).

It sends no frame and no command to a board. It uses three things: the lifecycle services of each driver (`GetState`,
`ChangeState`), the `CanHealth` of each manager, and the managers' control service. The managers keep doing the real
work and remember a deliberate stop. The node runs on four executor threads, with timers in separate callback groups
so a slow collector never delays the status.

| Job | How |
|---|---|
| bring the drivers up | configure and activate in the order of `configs/can/buses.yaml` |
| keep them up | poll the lifecycle state, bring back a driver that fell |
| leave a stop alone | a driver found `inactive` is never activated |
| summarise | one latched `DiagnosticArray` on `can/status` |
| forward commands | `can/supervisor/control` to the manager of each bus |
| read the machine | collectors for the interface, the MCP2515, the supply and the boards' frames |
| keep evidence | a snapshot of the last frames when something goes wrong |

## Bring-up

<p align="center"><img src="diagrams/bring-up.svg" alt="Every period: ask the driver its state; configure, activate, leave alone or wait; failures retry and then give up."></p>

Each bus has a keeper (`control/driver_keeper.cpp`) that decides the next step from the driver's lifecycle state. Step
by step, every `period`:

1. Ask each driver `GetState`. A request with no answer is dropped after `ask_limit` and asked again, a `ChangeState`
   after `change_limit`, so a request lost while services appear never leaves a driver unconfigured for good.
2. `unconfigured` at start: configure. `inactive` after the keeper's own configure: activate.
3. A bus starts only after the buses before it are settled: up, stopped or given up. Buses come up
   one after the other, in the order of `buses.yaml`.
4. An `active` driver counts as up when its manager hears it (`confirm_timeout` at most), then the next bus may start.
5. A failed step is tried again after `recover_after`. After `max_retries` failed steps in a row the keeper gives up
   and `overall` says `gave up after 5 tries`.

## Recovery and stops

1. A driver that was up and fell to `unconfigured` is brought back after `recover_after` (`recover: true`).
2. A driver found `inactive` is left alone: somebody deactivated it (`rover can stop`, the manager, `ros2 lifecycle
   set`), so the supervisor never activates it. A restarted supervisor meets such a driver the same way and notes
   `left inactive`.
3. A stop forwarded through `can/supervisor/control` marks the driver stopped on purpose until a `start` or `restart`.
4. The note on a driver shows in `overall`: `bringing up`, `left inactive`, `stopped by command`,
   `recovering, try 2 of 5`, `gave up after 5 tries`.

`recover: false` turns recovery off. With `manager_expected` false no bus waits for a manager and the boards are
`unknown`.

## can/status

One status per bus, per board, one for the machine and `overall`, last. The name is `can_supervisor: <what>`. The
topic is latched and sent again every `1 / status_rate` s from a timer of its own, so a volatile subscriber gets it
too. Nothing goes on `/diagnostics`.

| Status | Level | Message |
|---|---|---|
| `bus <bus>` | ERROR: driver does not answer or is finalized, manager silent, bus off, not connected, driver sends no diagnostics. WARN: driver inactive or unconfigured, bus error warning or passive, a setting differs from `configs/`. OK: otherwise | the problems, or `ok` |
| `board <board>` | ERROR: lost, unhealthy (frames arrive, the heartbeat of its board node is not ready or its reports stopped). WARN: unknown, or a rate, latency or `config_hash` problem. OK: healthy, stopped by command | `<state>: <reason>`, then the warnings |
| `system` | ERROR: under-voltage now. WARN: under-voltage since boot, throttled, hot SoC | the findings, or `ok` |
| `overall` | the worst level above | the reason in words, for example `<bus>: driver inactive (left inactive); board <board> lost for 3 s` |

The heartbeat comes from the board nodes of `rover_can_boards`. The supervisor subscribes to `hw/<board>/health`
(`defaults.topics.health` of `boards.yaml`, latched) and shows a board that the manager finds healthy as `unhealthy` with the
node's reason while the node reports it not ready. A report older than `beat_timeout` counts as not ready, so a
board node that died does not leave its last `ready` standing; a board that never reported keeps the manager's
state. `heartbeat_delay` and `heartbeat_latency_ms` come from the same report.

A manager not heard for `manager_timeout` makes its bus ERROR and its boards `unknown`. A driver without an answer for
`state_timeout` is `no answer`. For the first seconds both are `waiting`, which is no error. A board that restarted
while the supply flagged an under-voltage gives the finding `board <board> restarted 2 times with under-voltage flagged:
check the supply`.

Keys, by source:

| Status | Keys |
|---|---|
| bus | `driver`, `manager`, `keeper`, `bus_state`, `load`, `unknown_ids`, `error_frames`, `driver_node`, `manager_node` |
| bus, interface | `iface_state`, `iface_bitrate`, `iface_sample_point`, `iface_restart_ms`, `iface_txqueuelen`, `iface_berr_tx`, `iface_berr_rx`, `iface_bus_error`, `iface_arbitration_lost`, `iface_error_warning`, `iface_error_passive`, `iface_bus_off`, `iface_restarts`, `iface_rx_packets`, `iface_rx_errors`, `iface_rx_dropped`, `iface_tx_packets`, `iface_tx_errors`, `iface_tx_dropped`, `iface_qdisc_drops` |
| bus, controller | `ctrl_interrupts`, `ctrl_interrupt_rate`, `ctrl_irq_priority`, `ctrl_kernel_log` |
| system | `power_throttled`, `power_under_voltage_now`, `power_under_voltage_since_boot`, `power_frequency_capped_now`, `power_throttled_now`, `power_soft_temperature_limit_now` and the `_since_boot` ones, `soc_temperature` |
| board | `bus`, `node_id`, `rx_rate`, `last_age`, `in_state`, `heartbeat_delay`, `heartbeat_latency_ms`, `restarts`, `sequence_lag`, `<frame>.rate`, `<frame>.<field>` (last value, unit, min and max), `heartbeat_reply.last_sequence`, `.overflows`, `.protocol_version`, `.config_hash` |
| overall | `buses`, `boards`, `snapshot` |

Every collector shows `n/a (reason)` where its source is missing: no `ip` or no such interface (a laptop, `vcan0`), no
`/proc/interrupts` line of an mcp251x, no `vcgencmd` and no firmware file (not a Pi). The status row stays at its
level, and `rover can doctor` lists it as `not checked` with a WARN.

## Collectors

All read the machine and write nothing. Each runs every `collect_period` s in its own callback group, a program runs
`command_limit` s at most, and a switch in `configs/can/supervisor.yaml` turns each off.

| Collector | Reads | Warns when |
|---|---|---|
| interface | `ip -json -details -statistics link show <iface>`, `tc -json -statistics qdisc show dev <iface>` | the interface is down, its bitrate, `txqueuelen` or `restart_ms` differs from `buses.yaml` (the message names the `setup_can.sh` line), the controller is error warning, passive or bus off, the bus-off count rose |
| controller | `/proc/interrupts`, `ps -eo pid,cls,rtprio,comm`, with `kernel_log: true` `dmesg --since` | the mcp251x interrupt count stays flat for `flat_after` s while a board is silent, or the irq thread priority differs from `irq_priority` |
| power | `vcgencmd get_throttled`, `vcgencmd measure_temp`, or the firmware file and the thermal zone | under-voltage, throttling, a capped frequency, the SoC above `temperature_warn` |
| board | `can/<board>/rx` and `tx` (best effort, depth `frame_depth`), decoded with the layouts of `configs/can/boards.yaml` | a periodic frame arrives below `rate_fraction` of its period, the reply takes longer than `latency_warn`, or its `config_hash` is not the launch's |
| flight recorder | the same frames | writes a snapshot on a trigger |

The board collector subscribes best effort, which loses frames on a busy machine, so only a board at half its rate
or less is reported (`rate_fraction` 0.5). Judging lost boards is the manager's job.

## Control

`can/supervisor/control` (`rover_msgs/CanControl`: `action`, `boards`, `bus`) takes `start`, `stop`, `restart`, `status`.

| Request | Goes to | Also |
|---|---|---|
| no boards, no bus | the manager of every bus | `stop` marks each driver stopped on purpose; `start` and `restart` clear that and bring it up |
| `bus: <bus>` | the manager of that bus | the same, for that bus |
| `boards: [<board>, <board>]` | the manager of each board's bus, with its boards | the drivers' lifecycle stays |
| `status` | nobody | the rows of `can/status` as text, one line each |

A planner (`control/command_plan.cpp`) turns the request into one call per bus. The answer is one line per bus and a
success only when every manager succeeded. A wrong action, bus or board is refused with the names that exist. While a
command runs, the keeper of the addressed drivers holds, so recovery and a command never race. `rover can status`
with no board and no bus asks the supervisor first and the managers when it does not answer.

## Snapshots

A new problem triggers a snapshot: a board lost or unhealthy, a bus off or not connected, a driver not active after its
bring-up, an under-voltage. Each problem triggers once until it clears. A driver still being brought up in order counts
as normal. A problem within `snapshot_holdoff` of the last snapshot waits for it. `can/supervisor/snapshot` writes one on
request.

A snapshot is a folder `<date>_<time>_<reason>` in `log_dir` (`~/.ros/can_log/snapshots`), the newest `snapshot_files`
kept:

| File | Holds |
|---|---|
| `report.txt` | the reason, then every status with every key |
| `frames.jsonl` | the last `snapshot_frames` frames of each board, rx and tx, within `snapshot_window` s: `t`, `board`, `dir`, `type`, `data` as hex |

`overall` names the newest snapshot for `snapshot_notice` s.

## Parameters

The supervisor takes no value from code. Buses, boards and frame layouts come from `configs/can` through
`share/rover_configs/ros/can_supervisor.yaml` (with the `rx`, `tx` and `health` topics of the boards from `boards.yaml`), names from `names.yaml`, settings from `supervisor.yaml`, and the launch
adds `buses`, `manager_expected`, `irq_priority` and `board_hash` (the `config_hash` of each board). A missing
parameter stops the node, naming it and its file.

| Kind | Parameters | What happens |
|---|---|---|
| Live | `period`, `status_rate`, `manager_timeout`, `state_timeout`, `confirm_timeout`, `command_timeout`, `recover`, `recover_after`, `max_retries`, `collect_period`, `command_limit`, the collector switches and values (`interface_check`, `controller_check`, `power_check`, `setup_command`, `flat_after`, `kernel_log`, `log_lines`, `log_window`, `temperature_warn`), `rate_window`, `rate_fraction`, `latency_warn`, `beat_timeout`, `restart_window`, `snapshot_frames`, `snapshot_window`, `snapshot_files`, `snapshot_holdoff`, `snapshot_notice`, `doctor_wait`, `control_wait`, `control_answer`, `restart_delay` | applies at once; timers restart at the new rate, a collector value rebuilds the collectors |
| Restart | `buses`, `manager_expected`, `board_details`, `recorder`, `frame_depth`, `health_topic`, `log_dir`, `irq_priority`, `ask_limit`, `change_limit`, `manager_wait`, names, buses, boards and layouts | the node rebuilds rules, links, subscriptions, services and timers after `restart_delay` |

After a rebuild every bus starts as waiting and the keepers count their tries from zero. When the new values do not
build, the log says why and the node keeps the values it had.

## rover can doctor

`can_doctor` reads `can/status` once (`doctor_wait` at most) and prints one line per check, `PASS`, `WARN` or `FAIL`,
with `-> <fix>` where one exists. Per bus: interface, driver, manager, bus state, unknown ids, controller; then each
board (healthy and stopped pass, lost and unhealthy fail), then the supply. The exit status is 1 when a check failed.
Without a supervisor it runs the machine checks itself and warns that drivers, managers and boards were not checked.

<p align="center"><img src="diagrams/diagnostics.svg" alt="Collectors for the interface, controller, supply and boards feed can_supervisor, which publishes can/status for rover can doctor, ros2 topic echo, the aggregator and snapshots."></p>

The aggregator (`configs/can/aggregator.yaml`) puts the statuses in three groups for `rqt_robot_monitor`: `CAN/Buses`,
`CAN/Boards` and `CAN/System` (the system group holds `overall` too). Its commands are in the aggregator file and are
not run in the repository's tests.

## Not verified without the hardware

- The layout of `ip -json` and `tc -json` on the Pi's iproute2: the collector looks keys up by name, and the unit tests
  use output written from the documentation.
- `dmesg --since`, `vcgencmd` output and the firmware file on the Pi image in use.
- Recovery of a real driver after a crash.
- The tools' reading of the parameter files on the target: they take them from `share/rover_configs` and need the build
  of `rover_configs` to have written `ros/can_supervisor.yaml`.
