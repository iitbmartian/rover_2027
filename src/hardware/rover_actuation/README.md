# rover_actuation

The CAN boards we command: frame bytes to values and back. `rover_can` owns the bus, this package reads
`can/<board>/rx` and writes `can/<board>/tx`. One component per kind of board, standalone executables of the same
code. **Nothing here has been run on the hardware.**

| Node | Boards | In | Out |
|---|---|---|---|
| `wheel` | the four wheel boards | `drive_command`, `can/{fr,fl,br,bl}/rx` | `encoder_data_{FR,FL,BR,BL}`, `sensor_check_{w}`, `ls_{w}`, `diagnostics` |
| `wrist` | wrist | `wrist_commands`, `can/wrist/rx` | `wrist_encoders` |
| `base` | linear base | `base_commands`, `can/base/rx` | `base_position` |
| `odrive` | shoulder and elbow ODrives | `arm_position_commands` (joint rad), `can/{shoulder,elbow}/rx` | |

Types and QoS are in `contract.yaml`.

## Run

```bash
./rover build rover_actuation
ros2 launch rover_actuation can_hardware.launch.py                    # driver and every node above
ros2 launch rover_actuation can_hardware.launch.py channel:=vcan0 composed:=false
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
| `can_params` | `rover_can/config/can_bus.yaml` | driver |
| `wheel_params` | `config/wheels.yaml` | wheel boards |
| `arm_params` | `config/arm.yaml` | wrist, base, ODrives |
| `manager_params` | `rover_can/config/can_manager.yaml` | `can_manager` |

A restarted driver sends zero to the motors and waits for a new command.

## Wheel boards

- Every motor, sensor and limit frame is published when it arrives, stamped (`encoder_data`) with the time
  the kernel got it. Nothing is repeated, so a silent board gives silent topics. `has_motor` and
  `has_sensor` say which fields of `rover_msgs/WheelEncoders` are filled.
- `sensor_check_<w>` is `[mag_ok, imu_ok]`, `ls_<w>` is `[limit switch, reserved]`, each 0 or 1.
- `drive_command` becomes `drive_pwm` and `steer_pwm` for each board, in the order FR, FL, BR, BL. A command
  whose arrays are not four long, or with a pwm outside 0..255 (`pwm_max` is set once, in rover_actuation `config/real_drive.yaml`), sends nothing; the driver then stops
  the motors after its `command_timeout`.
- Each board is sent two random numbers every `heartbeat.period` and has to reply with their sum.
  `diagnostics` has one status `wheel: <w>` per board: ERROR when silent or replying wrongly (commands sent to it are counted in `refused`), WARN when sending short
  frames or when commands are refused.
- Every decoder node (wheel, wrist, base, odrive) reports in `diagnostics`, one status `<node>: <board>` per board
  (rate `diagnostics_rate`, topic `diagnostics_topic`), with the same keys: `board`, `decoded` (frames of a type it
  reads that were used), `ignored` (those dropped as short or unreadable), `refused` (commands not sent because
  a value was not finite or out of range; for the odrive and wheel the node's count, shown on each board). Frames
  of a type it does not read are not counted.

## Changing a frame layout

Edit `config/wheels.yaml` or `config/arm.yaml` and restart. Each field has `offset` (first byte), `type` and
`scale` (value = raw * scale), each message `type` and, for wheels and for sent frames, `length`. Node ids,
and types and lengths of **sent** frames, are also checked by the driver: change
`rover_can/config/can_bus.yaml` too. A bad value stops the node with the parameter's name.

## Parameters

All are in `config/wheels.yaml` and `config/arm.yaml` with their meaning. Read at start only.

## Test

```bash
./rover test -- --packages-select rover_tests --ctest-args -R rover_actuation
```

Tests that need a bus use `vcan0` and are skipped without it.

## Not tested on hardware

- every frame layout, scale and id against the board firmware, full PWM (255 or 127) and the meaning of
  `direction`
- whether the boards stop on their own when frames stop, and whether the wheel firmware answers the heartbeat
- the ODrive start sequence, gear ratios, zero offsets and directions
- zero loss on the real adapter: on `vcan0` nothing can be lost inside the CAN chip

## Drive adapters (formerly rover_mobility_can and rover_drive_io)

The one place that turns the drive stack's efforts into motor commands, for every target. `adapter.py` is the base
(`AdapterNode`: effort in with a watchdog, joint mapping, feedback out), `motor.py` has `shape_duty` and the DC motor
model the simulated targets use. On the real rover `can_adapter` turns raw wheel counts into `mobility/wheel_feedback`, and
`mobility/effort_cmd` into `drive_command` for `rover_actuation`, which with `rover_can` owns the CAN bus. It never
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

Topics are in [`contract.yaml`](contract.yaml), parameters in `config/real_drive.yaml` (and one settings file for each other target, see above). The contract entries of an adapter are marked `by: adapter`, `gazebo`, `unity` or `mock`. The electronics side, the
checks before every rover test and the open hardware questions are in [`docs/INTERFACE.md`](docs/INTERFACE.md).
