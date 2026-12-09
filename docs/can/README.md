# CAN architecture

- [rover_can_architecture.pdf](rover_can_architecture.pdf): the design document (4 pages): overview, threads and cores, topics and
  counters, setting up the Pi, results, why there are no receive workers, failures, open items.
- [rover_can_architecture.png](rover_can_architecture.png): the overview diagram.
- `rover_can_architecture.tex`: source of the document, build with `pdflatex` (twice).

Bit rate: the Pi runs the bus at 250 kbit today and the target is 500 kbit. `bitrate` in
`configs/can/buses.yaml` holds the target, 500000, for `can0` and `can1`. Set it to 250000 for the Pi until the move.

Boards: the frames of every board are listed in
`src/hardware/rover_actuators/docs/INTERFACE.md`, with what their firmware still has to change. The wheel boards
send their telemetry only every 500 ms today, too slow for the drive adapter, whose timeouts stay as they are.
The design document and diagram are a dated record: drawn before the gripper board was added and before the
board nodes were split into `rover_sensors` and `rover_actuators` (they show the old package names).

Packages: `src/hardware/can_bus/rover_can` (bus driver), `src/hardware/rover_sensors` (frames to readings),
`src/hardware/rover_actuators` (commands to frames, and the drive adapters of every target). The CAN system is
started by `rover_bringup`'s `can_hardware.launch.py`. The measurements behind the numbers are not in the repository.

## Transmit

The driver keeps one waiting command per board and frame type: a newer command takes the place of an older one that is
not sent yet (latest wins, `tx_depth` 1 in `configs/can/driver.yaml`; a board in `nodes.yaml` may set a deeper
`tx_depth`). The count is `replaced` in the driver statistics.

The newest command is also the only one that reaches a board after a pause:

| Where | What keeps the newest command only |
|---|---|
| `hw/drive/duty` and the actuator nodes | history 1 (`duty_depth`, `command_depth`, `tx_depth` in the actuator settings), one frame per board for each duty |
| `can/<board>/tx` | history `tx_depth` of `driver.yaml` (1), or the board's own in `nodes.yaml` (4 for the ODrives and the gripper, which are sent one-off events) |
| driver | one slot per board and frame type, stops, safe frames and events keep their own handling |
| bus lost | safe frames first, then the newest command of each type if it is younger than `command_timeout`; older ones are forgotten |
| board back | a board heard again after `silent_after` of silence has restarted: what waited for it is dropped, only newer commands are sent |
| kernel queue | `txqueuelen` 4 in `buses.yaml`, about 1 ms of frames at 500 kbit/s |
| board | drains its receive buffer and applies the last command only, treats an old sequence as stale, holds PWM 0 until the first fresh command: [the firmware items F1 to F5](../../src/hardware/rover_actuators/docs/INTERFACE.md#what-the-board-firmware-does-with-commands) |

## Files that must match the firmware

Bus id: `node << id_shift | type`. A change to a frame, id, scale or period goes into the firmware and these files.

| What | File |
|---|---|
| buses, boards, node ids | `configs/can/buses.yaml`, `configs/can/nodes.yaml` |
| every frame both ways: type, length, fields, safe bytes, periods | `configs/can/classes/<class>.yaml` |
| driver and manager settings, board calibration | `configs/can/driver.yaml`, `manager.yaml`, `configs/boards/` |
| scales shared by targets | `src/description/rover_description/config/rover_motors.yaml` |

## can_hardware.launch.py arguments

| Argument | Default | Meaning |
|---|---|---|
| `buses` | every bus with boards | e.g. `can0`; one `can_bus` and `can_manager` per bus, those of `can1` named `can_bus_can1`, `can_manager_can1` |
| `channel` | from `configs/can/buses.yaml` | CAN interface for every bus started (tests: `vcan0`) |
| `composed` | `true` | one component container with intra-process messages, `false`: a process for each node |
| `respawn` | `true` | restart a process that died, a new container gets every component again |
| `boards` | empty: all | boards running from the start, e.g. `fr,fl`; the others stay stopped until `can_bus/set_boards` |
| `manager` | `true` | start `can_manager` of `rover_can` in a process of its own (left out when it is not built) |
| `topics` | `rover_can/config/can_topics.yaml` | topic and service names of all these nodes |
| `can_params` | `rover_configs` `can/driver.yaml` | drivers; boards and frames follow from `configs/` |
| `wheel_params` | `rover_actuators/config/wheels.yaml` | wheel boards, what is sent |
| `wheel_sensor_params` | `rover_sensors/config/wheels.yaml` | wheel boards, readings |
| `arm_params` | `rover_actuators/config/arm.yaml` | wrist, link base, gripper, ODrives, what is sent |
| `arm_sensor_params` | `rover_sensors/config/arm.yaml` | the arm, readings |
| `actuator_directions` | `rover_actuators/config/directions.yaml` | which way every motor and the servo turns, swapped motors |
| `sensor_directions` | `rover_sensors/config/directions.yaml` | which way every sensor counts, the limit switches |
| `manager_params` | `rover_configs` `can/manager.yaml` | `can_manager` |
