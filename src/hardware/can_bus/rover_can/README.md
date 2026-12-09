# rover_can

CAN bus driver for a Raspberry Pi 5 with an MCP2515 per bus, over SocketCAN. Frames from each board are published
as they arrive, frames to send are checked and queued, and a command that stops gets its safe frame. The driver
does not decode data bytes: that is for whoever reads or writes the topics. `can_manager` reports the health of the
boards. The library `rover_can_codec` (headers in `include/rover_can/codec`, namespace `rover_can::codec`) holds what
readers and writers of the topics share: byte layout, field and board parameters, heartbeat sum, wheel names.

How it works lives in [docs/can](../../../../docs/can/README.md): [architecture](../../../../docs/can/architecture.md),
[driver](../../../../docs/can/driver.md) (latest command wins, stops, safe frames),
[manager](../../../../docs/can/manager.md) (health states), [frames](../../../../docs/can/frames.md) (ids, classes).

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

## Run

```bash
rover build rover_can
ros2 launch rover_can can.launch.py                          # the driver alone, for bus work and candump sessions
ros2 launch rover_can can.launch.py channel:=vcan0 composed:=false
ros2 launch rover_bringup can_hardware.launch.py             # the rover: drivers, managers, sensor and actuator nodes
rover can status                                             # health of every board; or: status fr elbow
rover can stop                                               # whole stack (or boards: stop fr fl); safe frames go out
rover can start                                              # whole stack, or boards; add --bus can1 for one bus
```

Stop the electronics `can_controller` and `mobility_can` nodes first: the safe frames would send zero PWM between
their commands.

`can.launch.py` arguments: `topics` (topic names, `config/can_topics.yaml`), `bus` (default: first of
`configs/can/buses.yaml`), `params` (`configs/can/driver.yaml`), `channel` (default: from the file), `composed`
(`true`: in `can_container`; `false`: the `can_bus` executable) and `respawn` (`true`).
`can_hardware.launch.py` takes `buses` (e.g. `can0`), `channel`, `composed`, `respawn`, `boards` (e.g. `fr,fl`, the
rest stay stopped) and `manager`, plus one params file per node group
([all arguments](../../../../docs/can/README.md#can_hardwarelaunchpy-arguments)).

`can_bus` is a lifecycle node that configures and activates itself (`autostart`).

## Settings

Read at start; each key carries its meaning and unit.

| What | Where |
|---|---|
| bus, bit rate, `txqueuelen`, `id_shift` | `configs/can/buses.yaml` |
| boards, node ids, own `tx_depth` | `configs/can/nodes.yaml` |
| timeouts, priorities, `rx_cpus`, `tx_cpus`, depths | `configs/can/driver.yaml` |
| frames of each board class | `configs/can/classes/<class>.yaml` |
| health timeouts, log | `configs/can/manager.yaml` |

To move a board to the other bus, change its `bus:` in `configs/can/nodes.yaml` (the firmware needs the same bus):

```yaml
nodes:
  base: {node_id: 8, bus: can0, class: base}   # was can1; the node_id must be free on the new bus
```

## Interfaces

Names are relative (`config/can_topics.yaml`); types are in `contract.yaml`.

| Topic or service | Type | Meaning |
|---|---|---|
| `can/<board>/rx` | `rover_msgs/CanFrame` | frames of one board, stamped with kernel time; depth `rx_depth` |
| `can/<board>/tx` | `rover_msgs/CanFrame` | frames to send; depth `tx_depth` (1: latest wins) |
| `can_bus/set_boards` | `rover_msgs/CanBoards` | stops or starts boards |
| `diagnostics` | `diagnostic_msgs/DiagnosticArray` | rates, silent and stopped boards, lost, refused and replaced counts ([keys](../../../../docs/can/driver.md#diagnostics)) |
| `can/health` | `rover_msgs/CanHealth` | health per board, from `can_manager` |
| `can/control` | `rover_msgs/CanControl` | `start`, `stop`, `restart`, `status` |

```python
frame = CanFrame(node_id=2, type=9, length=5, data=[...])   # motors of fl; the driver packs the id and checks it
node.create_publisher(CanFrame, "can/fl/tx", 1).publish(frame)
```

## What the launch files start

| Launch file | Starts |
|---|---|
| `can.launch.py` | the driver `can_bus` of one bus (`bus:=`), in `can_container` or as its own process. No manager, no board nodes |
| `can_hardware.launch.py` | one `can_manager` process per bus, and one `can_container` with the driver of every bus and every actuator and sensor node of the chosen boards; `composed:=false` gives each its own process |

- `can_bus` is the only lifecycle node. It configures and activates itself (`autostart`), so no lifecycle manager
  is needed. Stop and start go through `can_manager` (`rover can stop|start|restart`).
- `can_manager` and the board nodes (`wheel_actuator`, `wheel_sensor`, `wrist_actuator`, ...) are ordinary nodes.
- With `respawn:=true` a dead container is started again after 2 s under a new name (`can_container_1`), and a dead
  manager or process is restarted by launch.

## Check the nodes and their status

```bash
ros2 node list | grep -E "can_|_actuator|_sensor"      # can_bus, can_manager, can_container, one node per board group
ros2 lifecycle get /can_bus                            # active; /can_bus_can1 for the second bus
ros2 component list                                    # what runs in can_container (driver and board nodes)
rover can status                                       # health of every board: healthy, unhealthy, lost, stopped, unknown
rover can status fr wrist                             # only some boards (each goes to the manager of its bus)
rover can status --bus can1                            # every board of one bus
ros2 topic echo /can/health --once                     # the same as CanHealth messages (/can/can1/health for can1)
ros2 topic echo /diagnostics --once | grep -B2 -A6 can # one status for the bus and one per board
ros2 topic hz /can/fr/rx                               # frames per second of one board (sensors come at 50 Hz)
ros2 topic echo /can/fr/tx --once                      # the last frame sent to it
ros2 param get /can_bus channel                        # the interface the driver uses
ros2 service call /can/health/reset std_srvs/srv/Trigger   # counters and gaps back to zero
```

What to look for:

| You see | It means | Next |
|---|---|---|
| `ros2 lifecycle get /can_bus` says `inactive` or `unconfigured` | configure or activate failed, the diagnostics message says why (a bad parameter is logged by name) | read the log, fix the file in `configs/can/`, `rover can start` |
| a board is `lost` | no frame at all for `silent_after` (1 s) | `candump -td -ta can0`: power, wiring, bit rate |
| a board is `unhealthy` | frames arrive but the heartbeat reply is missing or wrong | `candump can0,022:7FF,026:7FF`; compare the reply sum, see [manager](../../../../docs/can/manager.md#heartbeats) |
| a board is `stopped` | stopped by command, or `can_bus` is deactivated | `rover can start` |
| `diagnostics` shows `refused` rising on `wheel_actuator` | duty is held back from a board that is not healthy | fix the board's health first |
| `driver_replaced` rising in the bus status | newer commands replaced waiting ones: the bus is slower than the command rate | [latest command wins](#latest-command-wins), `canbusload can0@500000` |

Logs of the manager, with every health change and command: `~/.ros/can_log/can_manager.csv`.

## No data is coming

Stop at the first step that fails.

1. `ip -details link show can0`: up, `bitrate 500000`, `ERROR-ACTIVE`. Otherwise run `setup_can.sh`.
2. `candump -td -ta can0` (and `can1`): frames on the wire. None: wiring, board power, crystal, bit rate.
3. `ros2 lifecycle get /can_bus` (`/can_bus_can1`): active. Otherwise `rover can start`.
4. `rover can status`: a board `lost` or `unhealthy` ([states](../../../../docs/can/manager.md#health-states)).
5. `candump can0,022:7FF,026:7FF`: heartbeat request and reply of `fr`. No reply: board off, other id or bus.
6. `ros2 topic echo /can/fr/rx`: raw frames of one board. Silent: check `configs/can/nodes.yaml`.
7. `ros2 service call /can_bus/set_boards rover_msgs/srv/CanBoards "{boards: [], enable: true}"`: starts a stopped board.

More commands and symptoms: [debugging](../../../../docs/can/debugging.md).
## Tests

| Suite | Holds |
|---|---|
| `src/tests/unit/hardware/can_bus/rover_can/` | C++ gtests of queue, driver, health, codec; Python checks of the manager settings |
| `src/tests/ros2/hardware/can_bus/rover_can/` | `test_can_bus.py`, `test_can_manager.py`, `test_launch.py`: real processes with fake boards on `vcan0` |

```bash
sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0     # the ros2 suite needs it
rover test rover_can                                                  # all tests of this package
```
