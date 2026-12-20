# configs

The one source of the rover's CAN and board configuration. ROS launch files and the STM32 firmware
build read these files; no other package keeps a copy of a value that lives here. The YAML stays in this
folder. The Python library that reads it is the ament package
[rover_configs](../src/config/rover_configs/README.md), which reads this folder in a checkout and installs it
to its share folder.

<p align="center"><img src="../src/config/rover_configs/diagrams/readers.svg" alt="Who reads configs: the YAML is loaded by ConfigLoader, then checked in lint, turned into can_bus and can_manager parameters, and written into the board header"></p>

`can/buses.yaml` and `can/boards.yaml` are loaded into one frozen `RoverConfig`. From there the lint rule checks it,
`CanParameters` builds the parameters of `can_bus` and `can_manager` for each bus, and the firmware build
writes a board's header.

By default the wheel boards are on `can0` and the arm boards on `can1`. To move a board, change its `bus:` in
`can/boards.yaml` and build; `node_id` stays unique on its bus (`rover check`).

## What lives here

| File | Holds | Read by |
|---|---|---|
| `can/buses.yaml` | `can0` and `can1`: interface, bit rate, `restart_ms`, `txqueuelen` (4: the kernel queue holds about 1 ms of frames), controller, crystal; `id_shift`; MCP2515 timing | `CanParameters`, `setup_can.sh` values, firmware build |
| `can/boards.yaml` | every board in three layers, `defaults`, `classes` and `boards`, a later layer winning key by key and an unknown key refused. A class holds its frames in and out (type, length, fields named by message field with scale, unit, `invalid`, `full`, `sign`, `range`, `counter`, `send_when`, `unless`; period, timeout, kind, safe bytes, `at_start`, `cancels`), its heartbeat, `ready` and `status` rules and settings; a board holds `node_id`, bus, class, chip, crystal, the firmware calibration (signs, zeros, current scale, limit wiring), and `node.tx_depth` (history of its tx topic, the same in its board node and the driver; default 4, so a heartbeat request is not overwritten by the next command). Board facts only: no control logic | `CanParameters`, board nodes, firmware build |
| `can/driver.yaml`, `can/manager.yaml` | settings of `can_bus` and `can_manager`: bus timeouts, retry and wait times, priorities, buffers, depths, health | launch files, `setup_can.sh` |
| `can/names.yaml` | every topic and service name of the CAN nodes but the `rx`, `tx` and `health` topics of a board (those are `defaults.topics` of `can/boards.yaml`), a block for each node or class | the CAN nodes, board node launches, `rover_fakes`, `rover can` |
| `can/supervisor.yaml`, `can/aggregator.yaml` | settings of `can_supervisor` and `can_doctor`; the groups of `rqt_robot_monitor` | `can.launch.py`, the CAN command line tools |
| `can/launch.yaml` | what `can.launch.py` itself needs: respawn delay, name of the container | `can.launch.py` through `LaunchFiles` |
| `arm/boards.yaml` | what the arm decides about its boards: the board motor and sign of each wrist and link base motor, the zero lock, the gear ratio, zero offset and limits of each ODrive axis, and the CANSimple numbers of the start sequence | `arm_boards` |
| `bench/boards.yaml` | the boards a person may run by hand, in the order of the buttons, and per class the message of the board and the boxes of the form: motor1, motor2, servo or input_velocity; no limit of duty or time | `rover bench` and the bench node |
| [`rover_configs`](../src/config/rover_configs/README.md) | the library: `ConfigLoader`, `CanParameters`, `ConsistencyCheck`, wheel board code | launch files, tools, tests |

## Who owns what

Board nodes (`rover_can_boards`) only decode and encode with the protocol's own scaling. `can/boards.yaml` holds
board facts only (bus, node id, class, frame layouts and their decode and encode rules, the firmware's own
calibration) and is the only place for each board's topic names (`defaults.topics`). `wheel_joints` of
`rover_joints` owns the wheels' signs, counts, duty limits and timeouts, in `joints/mobility/`
(a simulator's adapter has its own, in the simulator's package).
`arm_boards` of `rover_arm_control` owns the arm's, in `arm/boards.yaml`. The wheel firmware's invert bits and zeros
stay in `can/boards.yaml` (`calibration`): they are flashed onto the board through the generated header and
`config_hash`, and the board node never applies them.

## No value in rover_can_bus

The `rover_can_bus` package holds no bus, board, node, topic or service name and no number in its code, launch file or a
`config/` folder: every one is in `can/`. A node declares each parameter without a value and stops at start when one is
missing, with `parameter <name> is not set; it belongs in configs/can/<file>`. Leave a key out only where the file says
it may stay unset (`rx_cpus`, `tx_cpus`, `start_boards`, a board's `tx_depth`).

## Mobility

`mobility/` holds the tuned settings of the drive stack as ROS parameter files (layout in
[mobility/README.md](mobility/README.md)). They are not CAN data: `ConfigLoader` and `configs_check` ignore them, and
`ConfigFiles` finds a file by its path, from the installed share or from this checkout. The brake's settings
are `config/brake.yaml` of [rover_teleop](../src/controls/teleop/rover_teleop/README.md#the-brake).

## Joints

`joints/mobility/` holds the wheel hardware of the real rover that `wheel_joints` reads: the motor map, signs, counts and
timeouts in `wheels.yaml`, and the calibration the two calibration windows write ([joints/mobility/README.md](joints/mobility/README.md)).

## Stack

`stack/` holds the computers of the rover and the processes each runs, for `rover up`, `rover status` and `rover panel`
(`computers.yaml`, `processes.yaml`; read by `tools/stack`).

## Arm

`arm/` holds the tuned settings of the arm controls as ROS parameter files: the top values, ramps and wrist mix,
the arm modes, and the names ([arm/README.md](arm/README.md)). Like `mobility/`, they are not CAN data, and `ConfigFiles`
finds a file by its path.

## Cameras

`cameras/cameras.yaml` holds the ROS parameters of `rover_cameras`, one block per node. The addresses are
placeholders. Like `mobility/`, it is not CAN data, and `ConfigFiles` finds it by its path.

## Comms

`comms/` holds the settings of `rover_comms`: the node parameters (`comms.yaml`), what crosses the radio
(`link.yaml`), which computers exist (`site.yaml`, `site_bench.yaml`) and the templates of the installer
(`ros.env.in`, `60-ros.conf`). The addresses are placeholders: the real site file stays outside the repository.

## Where a node gets its values

The build writes one parameter file per node into `share/rover_configs/ros/<node>.yaml`; launch files give it
after the node's own behaviour settings (`LaunchFiles`). The `configs_check` rule fails when a package's files
define an id, a bus value, a frame, a field layout, a PWM range, a bus timeout or an interface name.

The wheel boards run class `wheel`; the wheel firmware has to speak these frames.

## Buses

Both buses are on the Raspberry Pi 5, each through its own MCP2515 on SPI, at 500 kbit/s.

| Bus | Role | Boards |
|---|---|---|
| `can0` | drive | `fr`, `fl`, `br`, `bl` |
| `can1` | payload | `wrist`, `shoulder`, `elbow`, `base`; bio and drill boards join here |

A node id is unique on its bus; the same id may appear on both buses. The bus id of a frame is
`node_id << id_shift | type`.

A value still to be read from the hardware is written `to_be_confirmed`. It loads as `None`, is listed in
`RoverConfig.unconfirmed`, and the firmware header writer refuses it. Known contradiction: the link base
firmware today uses node 9, the same as the wrist; here the base is node 8, and one board has to be
reflashed before both share `can1`.

## Use

```python
from rover_configs import CanParameters, ConfigLoader

config = ConfigLoader().load()            # the installed share, or configs/ in a source tree
config.can_id("fl", "sensors")            # 68
config.frame("wrist", "feedback").decode(data)
CanParameters(config).can_bus("can1")     # the parameters can_bus reads for that bus
```

`ConfigLoader` stops with the file and the key on a missing value, a key given twice, an unknown key, an unknown bus
or class, or a board without a class. `ConsistencyCheck` lists what loads but does not fit together.

## Add a board

A bio board on the payload bus, as an example:

1. Add the board under `boards:` in `can/boards.yaml` with a node id that is free on `can1`:
   `drill: {class: drill, node_id: 11, bus: can1, chip: to_be_confirmed, crystal_hz: to_be_confirmed}`.
2. Add the class `drill` under `classes:` with its `messages` pair, the `heartbeat` block (request frame,
   reply frame, period, timeout) and every frame under `frames:`, in the format described at the top of
   `can/boards.yaml`. A board of an existing class skips this step.
3. Run `python3 src/tests/tools/lint/configs_check.py`; it reports a repeated id, a frame over 8 bytes, a
   field outside its frame or type, a field that is no message field, two fields on one byte, a state
   field without a unit, and an unknown class.

The driver and manager of `can1` pick the board up from `CanParameters`, with its topics
`can/drill/rx` and `can/drill/tx`.

## Health

`health/` holds the settings of the health nodes of [rover_health](../src/hardware/rover_health/README.md) as ROS
parameter files. Like `arm/`, they are not CAN data. Every value has its unit and source in a comment.

| File | Holds | Read by |
|---|---|---|
| `health/power_box.yaml` | the `url` of the box and the reconnect and ping times, the packet layout (`field_names`, `field_kinds`, `field_scales`), the rails, `zero_volts` and `sensitivity` of the current sensor | `power_box_bridge`, `fake_power_box` |
| `health/nodes/power_box_bridge.yaml` | poll rate, loss and rate windows, QoS | `power_box_bridge` |
| `health/computers.yaml` | the computers and the CPU sensor pattern of each, the command timeout | `computer_monitor_<computer>` (key `/**`) |
| `health/nodes/computer_monitor.yaml` | rate, log period, QoS | `computer_monitor_<computer>` (key `/**`) |
| `health/limits.yaml` | warn, error and margin of every limit, and the timeouts of the verdicts (all placeholders until the bench test) | `computer_health` |
| `health/nodes/computer_health.yaml` | rate, QoS, the watched computers | the manager of that name |

The packet itself is described in [power_box_packet.md](../docs/hardware/power_box_packet.md). Changing the order or
scale of a field there means changing the sketch in `firmware/esp32/power_box/` as well.

## Tests

- `src/tests/unit/config/rover_configs/test_rover_configs.py`: loader, parameters (equal to today's rover_can_bus values
  where the content is the same), consistency.
- `test_board_layers.py`: the three layers merge and refuse unknown keys; `test_consistency.py`: the rules of the fields.
- `src/tests/tools/tests/test_configs_check.py`: the lint rule.
