# rover_actuators

The CAN boards we command: frame bytes to values and back. `rover_can` owns the bus, this package reads
`can/<board>/rx` and writes `can/<board>/tx`. The wheel boards are split: this package only sends to
them, `rover_sensors` reads them (`wheel_sensor`). One component per kind of board, standalone executables of the same
code. **Nothing here has been run on the hardware.**

| Node | Boards | In | Out |
|---|---|---|---|
| `wheel_actuator` | the four wheel boards | `drive_command`, `can/health` | `can/{fr,fl,br,bl}/tx`, `diagnostics` |
| `wrist_actuator` | wrist | `wrist_commands` (-1 to 1) | `can/wrist/tx`, `diagnostics` |
| `base_actuator` | link base | `base_commands` (-1 to 1) | `can/base/tx`, `diagnostics` |
| `gripper_actuator` | gripper | `gripper_commands` (-1 to 1), `gripper_readings` (does it stream) | `can/gripper/tx`, `diagnostics` |
| `odrive_actuator` | shoulder and elbow ODrives | `arm_position_commands` (joint rad), `odrive_status` (is it ready) | `can/{shoulder,elbow}/tx`, `diagnostics` |

The gripper and the ODrives are read by `gripper_sensor` and `odrive_sensor` of `rover_sensors`: an ODrive gets
commands only while its newest `odrive_status` says ready and is younger than `heartbeat_timeout`, so without the
reading side the arm refuses them, and the gripper is sent start messages and no heartbeat.

Types and QoS are in `contract.yaml`.

The byte codec and the helpers shared with the reading side are `rover_can`'s `rover_can_codec` library.

## Run

```bash
./rover build rover_actuators
ros2 launch rover_actuators can_hardware.launch.py                    # driver and every node above
ros2 launch rover_actuators can_hardware.launch.py channel:=vcan0 composed:=false
```

The CAN interface has to be up first, see `rover_can`. Do not start `rover_can`'s own launch file as well,
and do not run it next to the electronics `can_controller` and `mobility_can` nodes.

| Argument | Default | Meaning |
|---|---|---|
| `channel` | from the driver's file | CAN interface |
| `composed` | `true` | one component container with intra-process messages, `false`: a process for each node |
| `respawn` | `true` | restart a process that died, a new container gets every component again |
| `boards` | empty: all | boards running from the start, e.g. `fr,fl`; the others stay stopped until `can_bus/set_boards` |
| `manager` | `true` | start `can_manager` of `rover_can` in a process of its own (left out when it is not built) |
| `topics` | `rover_can/config/can_topics.yaml` | topic and service names of all these nodes |
| `can_params` | `rover_can/config/can_bus.yaml` | driver |
| `wheel_params` | `config/wheels.yaml` | wheel boards, what is sent |
| `arm_params` | `config/arm.yaml` | wrist, base, gripper, ODrives |
| `wheel_sensor_params` | `rover_sensors/config/wheels.yaml` | wheel boards, readings |
| `arm_sensor_params` | `rover_sensors/config/arm.yaml` | the arm, readings (wrist, link base, gripper, ODrives) |
| `manager_params` | `rover_can/config/can_manager.yaml` | `can_manager` |

A restarted driver sends zero to the motors and waits for a new command.

## Wheel boards

`wheel_actuator` sends; what the boards say is read by `wheel_sensor` of `rover_sensors`.

- The steering sensors report their health only when asked: every `sensor_check_request.period` (0: never)
  each board gets a sensor check.
- `drive_command` becomes `drive_pwm` and `steer_pwm` for each board, in the order FR, FL, BR, BL. A command
  whose arrays are not four long, or with a pwm outside 0..255 (`pwm_max` is set once, in rover_actuators `config/real_drive.yaml`), sends nothing; the driver then stops
  the motors after its `command_timeout`.
- Each board is sent two random numbers every `heartbeat.period` and has to reply with their sum. The replies
  are judged by `can_manager` of `rover_can` only.
- Commands to a board that `can/health` calls unhealthy, lost or stopped are still sent, and counted in
  `refused`. Without a report younger than `health_timeout` (no manager, `manager:=false`) nothing is counted.
- `diagnostics` has one status `wheel_actuator: <w>` per board: WARN while commands are refused.
- Every board node (`wheel_actuator`, `wrist_actuator`, `base_actuator`, `gripper_actuator`, `odrive_actuator`) reports in `diagnostics`, one status `<node>: <board>` per board
  (rate `diagnostics_rate`, topic `diagnostics_topic`), with the same keys: `board`, `decoded` (frames of a type it
  reads that were used), `ignored` (those dropped as short or unreadable), `refused` (commands not sent because
  a value was not finite or out of range; for the odrive and wheel_actuator the node's count, shown on each board). Frames
  of a type it does not read are not counted.

## Wrist, link base and gripper

- A command of -1 to 1 becomes direction and PWM: `|command| * command.pwm_max`, and `positive_direction` as the
  direction byte of a positive command. A command outside -1..1 or not finite sends nothing and counts as `refused`.
- The wrist and the link base are each two nodes: `<board>_actuator` here sends the commands and the heartbeat,
  `<board>_sensor` of `rover_sensors` publishes the readings. Their replies to the heartbeat are judged by
  `can_manager` of `rover_can` alone. `diagnostics`: `<board>_actuator: <board>` with `refused` and `heartbeat`.
- Each board gets two random numbers every `heartbeat.period` and replies with their sum. For the gripper the
  reply is cut to the width of `heartbeat_reply.sum`, and its `diagnostics` show ERROR when silent or wrong.
- The gripper is sent its start message every `start.period` until it streams. When `gripper_commands` stop, its
  motor is stopped and the servo held (`hold`).
- Frames are listed in [`docs/INTERFACE.md`](docs/INTERFACE.md), with what the firmware still has to change.

## Changing a frame layout

Edit `config/wheels.yaml` or `config/arm.yaml` and restart. Each field has `offset` (first byte), `type`,
`scale` (value = raw * scale) and optionally `mask` (bits of the raw bytes), each message `type` and `length`. Node ids,
and types and lengths of **sent** frames, are also checked by the driver: change
`rover_can/config/can_bus.yaml` too. A bad value stops the node with the parameter's name.

## Parameters

All are in `config/wheels.yaml` and `config/arm.yaml` with their meaning. Read at start only.

## Test

```bash
./rover test -- --packages-select rover_tests --ctest-args -R rover_actuators
```

Tests that need a bus use `vcan0` and are skipped without it.

## Not tested on hardware

- every frame layout, scale and id: they were taken from reading the board firmware, and the tests use fake
  boards written from it (`firmware_boards.py`)
- the meaning of every `direction`, the servo range, and whether the boards stop on their own
- the ODrive start sequence, gear ratios, zero offsets and directions
- zero loss on the real adapter: on `vcan0` nothing can be lost inside the CAN chip

## Drive adapters (formerly rover_mobility_can and rover_drive_io)

The one place that turns the drive stack's efforts into motor commands, for every target. `adapter.py` is the base
(`AdapterNode`: effort in with a watchdog, joint mapping, feedback out), `motor.py` has `shape_duty` and the DC motor
model the simulated targets use. On the real rover `can_adapter` turns raw wheel counts into `mobility/wheel_feedback`, and
`mobility/effort_cmd` into `drive_command` for `rover_actuators`, which with `rover_can` owns the CAN bus. It never
opens it.
**Nothing here has been run on the rover.**

| Node | Does |
|---|---|
| `can_adapter` | steering filter, wheel speed, PWM and direction. Zero on silence and exit, passes the braking effort on e-stop |
| `elec_fake_wheels` | stands in for the wheel boards and the CAN side on a bench |
| `gazebo_adapter.py` | Gazebo: joint feedback in, motor model torques out (`config/gazebo_mobility.yaml`) |
| `unity_adapter.py` | Unity: joint states in, feedback out, efforts to Unity in effort mode (`config/unity.yaml`) |
| `mock_adapter` | motors without a simulator: a motor model driving an inertia (`config/mock.yaml`) |

Every `encoder_data` sample is used, at the time in its header. `backend:=dryrun` only logs the commands.

### Feedback timing

With `feedback_on_complete`, `wheel_feedback` is published once for every complete set: new motor and sensor data
from all four wheels, so its rate follows the boards (the slower of the two frames). When no set completes for
`feedback_max_wait`, the timer publishes what is fresh at `update_rate`. The timer always sends the commands.
A steering angle is dropped when either part it needs is older than `source_timeout`. A sample stamped more than
`max_stamp_offset` from the node clock is dropped and warned about.

### Run

```bash
ros2 launch rover_bringup mobility.launch.py domain:=real input:=joy
ros2 launch rover_bringup mobility.launch.py domain:=real fake_wheels:=true input:=keyboard   # bench
ros2 service call mobility/arm std_srvs/srv/SetBool "{data: true}"                           # starts disarmed
```

### Interfaces

The CAN side names of the real adapter and the fake wheels are in `rover_can/config/can_topics.yaml`.
Topics are in [`contract.yaml`](contract.yaml), parameters in `config/real_drive.yaml` (and one settings file for each other target, see above). The contract entries of an adapter are marked `by: adapter`, `gazebo`, `unity` or `mock`. The electronics side, the
checks before every rover test and the open hardware questions are in [`docs/INTERFACE.md`](docs/INTERFACE.md).
