# CAN architecture

How a frame travels through [rover_can](../../src/hardware/can_bus/rover_can/README.md), and what runs where.
Commands to run it are in the package README. The dated design document is in [README](README.md).

## Data path

<p align="center"><img src="diagrams/data-path.svg" alt="Receive path: board, kernel, receive thread, topic can/board/rx, sensor node. Send path: actuator node, topic can/board/tx, check, transmit queue, send thread, kernel queue, wire."></p>

`can_manager` opens its own raw socket on the same interface and never sends. Linux gives every socket a copy of each
frame, also of those the driver sends, so the manager sees both directions without subscribing to the topics,
which would load the driver. One driver `can_bus_<bus>` and one manager `can_manager_<bus>` run per bus (`can0` drive, `can1` payload). One `can_supervisor` runs for the rover.
The board nodes of `rover_sensors` and `rover_actuators` are other processes and reach the driver over the topics
`can/<board>/rx` and `tx`, with history 1 on the way to the bus, so the latest command still wins.

## Threads and priorities

| Thread | Does | Setting |
|---|---|---|
| kernel interrupt | the MCP2515 holds two received frames, so this thread must run promptly | `irq_priority` 85, set by `setup_can.sh` |
| receive | reads up to `rx_batch` frames, stamps them, publishes | `rx_priority` 80, `rx_cpus` |
| send | takes frames in queue order, adds safe frames of silent commands | `tx_priority` 70, `tx_cpus` |
| ROS executor | callbacks of `can/<board>/tx` and the services | default |

On the Pi 5 use `rx_cpus: [1]` and `tx_cpus: [2]`: CPU 0 takes the kernel's CAN interrupts. A CPU number below zero,
beyond the machine's CPU count or listed twice is refused at configure, naming the parameter. If the system refuses
the pinning the driver warns and runs unpinned; diagnostics `rx.cpus` and `tx.cpus` show where the threads are.
Real-time priority needs an `rtprio` limit for the user in `/etc/security/limits.d/`, otherwise the driver warns and
runs at normal priority. A socket buffer of `rx_buffer` bytes needs `CAP_NET_ADMIN` or a `net.core.rmem_max` that
large, otherwise it is smaller.

## Startup

`can_bus` is a lifecycle node. Configure reads and checks the parameters (a bad one, also one of the wrong type such
as `1` where `1.0` is meant, is logged by name and the node stays unconfigured). Activate opens the bus and starts
the threads. `can.launch.py` starts the driver with `autostart` false and [`can_supervisor`](supervisor.md) configures and
activates it, a bus after the one before it. Started alone, or with `supervisor:=false`, the node does both itself
(`autostart` true in `configs/can/driver.yaml`). A missing or down interface is no error: the node is active,
reports disconnected and retries every `reconnect_period`. Deactivate, shutdown, SIGINT and SIGTERM send the safe
frames before the bus closes ([safe frames](driver.md#stops-and-safe-frames)).

Related pages: [driver](driver.md), [manager](manager.md), [supervisor](supervisor.md), [frames](frames.md),
[setup](setup.md).
