# The CAN manager

`can_manager` of [rover_can](../../src/hardware/can_bus/rover_can/README.md): health and traffic of the boards.
Back to the [CAN overview](README.md). Commands (`rover can status|stop|start`) are in the
[package README](../../src/hardware/can_bus/rover_can/README.md#one-launch-file); settings are in `configs/can/manager.yaml`.

It runs in a process of its own, one per bus, with its own raw socket ([data path](architecture.md#data-path)), and
**never sends**.

[`can_supervisor`](supervisor.md) sits above the managers: it reads their `CanHealth` and forwards `start`, `stop` and
`restart` to them, and the managers keep doing the real work. It judges nothing about a board itself, and it never
activates a driver that a manager stopped on command.

## Health states

<p align="center"><img src="diagrams/health-states.svg" alt="States of a board: unknown, healthy, unhealthy, lost, stopped, with the timeouts that change them."></p>

| Health | Meaning |
|---|---|
| `unknown` | not judged yet: just started, or just let through again |
| `healthy` | `good_before_healthy` (3) right heartbeats (boards without one: frames) in a row |
| `unhealthy` | frames arrive, but no right heartbeat for `heartbeat_timeout` (0.5 s). Only a missing or wrong heartbeat does this |
| `lost` | no frame at all for `silent_after` (1 s). Right heartbeats in a row make it `healthy` again |
| `stopped` | stopped by command: the board is held back, or `can_bus` is deactivated. Any state can change to it |

**The manager reports health; each wheel's actuator node (`fr_actuator`, ...) acts on it**, by sending no duty to its board while it
is `unhealthy`, `lost` or `stopped` until its heartbeat reply is right again.

## Heartbeats

A wheel board, the wrist, the base and the gripper answer a heartbeat that `can_bus` sends them, no matter which node
commands them. Each board is sent its own random pair, every `period` of the class (a timer of `heartbeat_tick` looks for what is
due). The reply must hold the sum of the bytes of the newest request or the one before it, cut to the reply's width.
An ODrive sends its own heartbeat. The gripper is sent one only while it streams: while a `feedback` frame was heard
within that frame's `timeout` (`heartbeat_while` in `configs/can/classes/gripper.yaml`), as the board answers only
then. A board that is stopped is sent none. Message, length, period and presence are set per class in
`configs/can/classes/` and reach `can_bus` as the parameters `class.<class>.heartbeat.*`.

## Control

| Command | Whole stack (no board named) | Boards |
|---|---|---|
| `stop` | lifecycle of `can_bus`: deactivate | `can_bus_<bus>/set_boards` with `enable` false |
| `start` | configure and activate as needed | `can_bus_<bus>/set_boards` with `enable` true |
| `restart` | stop, `restart_pause`, start | the same |

Commands run one at a time and fail after `control_timeout` without an answer. The choice made for a board is kept
while the manager runs and applied again when the driver's diagnostics key `stopped` says otherwise, as after a
restart of `can_bus`. So change boards through the manager: a direct call of `can_bus_<bus>/set_boards` that contradicts an
earlier command is undone. A stop of the whole stack is not applied again to a restarted driver.

## Topics and log

| Name (parameter) | Type | Meaning |
|---|---|---|
| `can/<bus>/health` (`health_topic`) | `rover_msgs/CanHealth` | latched, at `publish_rate` and at every change, such as `can/can0/health` |
| `diagnostics` (`diagnostics_topic`) | `diagnostic_msgs/DiagnosticArray` | one status for the bus and one per board: ERROR when lost or unhealthy, WARN when unknown. `decoder` in `can/<bus>/health` joins what the nodes of a board say, worst first |
| `can/<bus>/control` (`control_service`) | `rover_msgs/CanControl` | `start`, `stop`, `restart`, `status` |
| `can/<bus>/health/reset` (`reset_service`) | `std_srvs/Trigger` | counters and gaps back to zero |

Each change of health is a log line. `log_dir/<bus>/can_manager.csv` holds health changes, commands
and, every `rate_period`, the frames and bytes of each board in that period. At `log_max_bytes` it is renamed to
`can_manager.1.csv` and so on; `log_files` are kept. One manager runs per bus, each with its own file. Each
manager writes into a subfolder of `log_dir` named after its bus, such as `~/.ros/can_log/can0/can_manager.csv`
(rover_configs `LaunchFiles.manager`). The bus load is an estimate from the frames seen.

Run it alone, as the manager of `can0`:

```bash
C=$(ros2 pkg prefix rover_configs)/share/rover_configs
ros2 run rover_can can_manager --ros-args -r __node:=can_manager_can0 --params-file $C/can/names.yaml \
  --params-file $C/can/manager.yaml --params-file $C/ros/can_manager_can0.yaml
```

Run this way it takes the settings of its code. `manager.yaml` holds the settings in the block `can_manager`, which
every manager shares; `can.launch.py` gives that block to each manager under the manager's own name.

## Live parameters

Every parameter can be set while the manager runs (`ros2 param set`). A new value is checked first: a number that is
not above zero, NaN, a wrong type, an out-of-range count or an unknown name is refused with the reason, and nothing
changes.

| Kind | Parameters | What happens |
|---|---|---|
| Live | `heartbeat_timeout`, `silent_after` (for the boards that set no value of their own), `good_before_healthy`, `publish_rate`, `rate_period`, `poll_period`, `driver_timeout`, `control_timeout`, `restart_pause`, `reapply_period`, `log_max_bytes`, `log_files`, `log_warn_period`, `warn_period`, `restart_delay` | takes effect at once |
| Restart | `channel`, `id_shift`, `bitrate`, `stuff_factor`, `rx_buffer`, the listen options (`reconnect_period`, `read_batch`, `batches_per_poll`, `oldest_frame`), `log_dir`, the depths, the topic and service names, the boards and their classes | the node rebuilds its listener, monitor, controller, log, publishers and timers |

A rebuild waits `restart_delay` (0.5 s in `configs/can/manager.yaml`) after the first change, so several changes made
together give one rebuild. The manager is not a lifecycle node and stays in the process. The health of every board
starts again as unknown. When the new values do not build (for example two boards with the same node id), the log says
why and the manager keeps running with the values it had.
