# rover_actuators

Everything the rover orders: command topics turned into the frames of the CAN boards, and the drive adapters.
This package writes `can/<board>/tx` and reads nothing from a bus: what the boards say is read by
`rover_sensors`, whether they live by `can_manager` of `rover_can`, which owns the bus. One component per kind
of board, standalone executables of the same code. **Nothing here has been run on the hardware.**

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

The byte codec and the helpers shared with `rover_sensors` are `rover_can`'s `rover_can_codec` library.

## Run

```bash
rover build rover_actuators
ros2 launch rover_bringup can_hardware.launch.py        # the driver, every board node and can_manager
```

The launch file of the whole CAN system and its arguments are in
[`rover_bringup`](../../../bringup/rover_bringup/README.md). The CAN interface has to be up first, see `rover_can`.
Do not start `rover_can`'s own launch file as well, and do not run it next to the electronics `can_controller`
and `mobility_can` nodes. Settings of what is sent are in `config/wheels.yaml` and `config/arm.yaml`.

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
- Every actuator node (`wheel_actuator`, `wrist_actuator`, `base_actuator`, `gripper_actuator`, `odrive_actuator`) reports in `diagnostics`, one status
  `<node>: <board>` per board (rate `diagnostics_rate`, topic `diagnostics_topic`) with `board`, `refused`
  (commands not sent because a value was not finite or out of range; for the ODrives and `wheel_actuator` the
  node's count, shown on each board) and what else the node counts.

## Wrist, link base and gripper

- A command of -1 to 1 becomes direction and PWM: `|command| * command.pwm_max`, and the direction byte says the
  sign (see Directions and swaps). A command outside -1..1 or not finite sends nothing and counts as `refused`.
- The wrist, the link base and the gripper are each two nodes: `<board>_actuator` here sends the commands and the
  heartbeat, `<board>_sensor` of `rover_sensors` publishes the readings. `diagnostics`: `<board>_actuator: <board>`
  with `refused` and `heartbeat` (`sending`, `paused` or `off`).
- Each board gets two random numbers every `heartbeat.period` and replies with their sum. Only `can_manager` of
  `rover_can` judges the replies.
- The gripper is sent its start message every `start.period` until it streams (judged from `gripper_readings`;
  until then its heartbeat is paused, so a dead `gripper_sensor` also leaves `can_manager` reporting the gripper). When `gripper_commands` stop, its
  motor is stopped and the servo held (`hold`).
- A status counts from its `header.stamp`, so one that waited while `odrive_actuator` stalled is not fresh.
  `active_axes` and `devices` stand in the `arm.yaml` of both packages and must agree: `odrive_actuator` warns
  once about an active axis it has had no status for after 5 s, and about a status of an axis it does not know.
- Frames are listed in [`docs/INTERFACE.md`](docs/INTERFACE.md), with what the firmware still has to change.

## Safety of the arm nodes

`wrist_actuator`, `base_actuator`, `gripper_actuator` and `odrive_actuator` check every command before a frame is
made. All settings are in `config/arm.yaml`, in each node's section, and a check is off at 0.

| Setting | Default | Does |
|---|---|---|
| `obey_estop` | `true` | while `mobility/estop` is engaged every command is answered with a stop: motor power zero for the wrist, base and gripper motor (the gripper servo stays where it was), velocity zero on both ODrive axes (the motors stay powered, so the arm holds). `false`: the e-stop is not heard |
| `estop_timeout` | `1.5` s | that many seconds without any `mobility/estop` message count as an e-stop (it is published at 2 Hz). So the arm only moves with the `estop` node running and released, also when the CAN system is started alone: `ros2 run rover_drive_control estop`, then the release request of [rover_drive_control](../../../controls/mobility/rover_drive_control/README.md#e-stop). The same setting is in `mobility.yaml` and `real_drive.yaml` for the wheels |
| `require_zero_after_stop` | `true` | after the start of the node, an e-stop or (ODrives) a lost board, a command that is not zero is refused (`refused`) until a zero command comes or two commands come more than `pause_as_zero` (0.5 s) apart. The first command after the start, an e-stop or a lost board is never let through by time alone, so a stream that was already held down when the node (re)started stays refused. A held stick does not start the arm by itself after a restart or a release. A zero (both motors 0, or both ODrive velocities 0 in velocity control, or the gripper motor 0) is always obeyed. A position command is never zero: only a pause starts it. `false`: sent at once |
| `max_command_age` | `0.5` s | a non zero command whose stamp is older is refused and counted in `refused` (a queue that built up in a stall). No stamp (0) is accepted, a zero command is always obeyed. `0`: off |
| `command_depth` | `1` | only the newest command is kept: a node that was frozen takes one command, not ten old ones. A command sent right behind another can replace it before the node has read it |
| `max_velocity` (`odrive_actuator`) | `[0, 0]` | per axis [shoulder, elbow], rad/s at the joint: a velocity (or the feed forward of a position command) above it either way is refused, the whole command, and counted in `refused`. `0`: no limit |
| `min_position`, `max_position` (`odrive_actuator`) | `[0, 0]` | per axis, rad: a position outside is refused. No limit for an axis unless `max_position` is above `min_position`. The numbers are for the arm's builder to fill in |

The wheels are not touched by these settings.

The log lines of a noisy line are limited: `odrive_actuator` says "no longer ready" at most once a second per axis.

## Directions and swaps

Every two way choice about what is sent is a `true` or `false` in `config/directions.yaml`; what is read has its
own file, `rover_sensors/config/directions.yaml`, and the two sides are set independently. Change the file and
restart. The files as they are give the same bytes as before they existed.

| Node | Setting | `true` |
|---|---|---|
| `drive_actuator` | `joints.<joint>.invert` | that motor turns the other way |
| `wrist_actuator` | `vel_l.invert`, `vel_r.invert` | that command's motor turns the other way |
| `base_actuator` | `velocity.invert`, `velocity_2.invert` | the same |
| `wrist_actuator`, `base_actuator` | `swap_motors` | each command goes to the other motor's bytes; its `invert` goes with it |
| `gripper_actuator` | `motor.invert` (is `true`: the firmware calls byte 0 forward) | a positive command sends direction byte 0 |
| `gripper_actuator` | `servo.invert` | -1 sends `command.servo.max_value`, 1 `min_value` |
| `odrive_actuator` | `shoulder.invert`, `elbow.invert` | that axis turns the other way |

The old settings (`joints.<joint>.cmd_sign`, `command.<motor>.positive_direction`, `directions` of the ODrives,
a servo `min_value` above `max_value`) stop the node with a message. Which wheel is which board stays
`command_order` and `node_id`.

**Warning, steering.** The motor's `invert` (`rover_actuators`) and the three `steer_*` readings
(`rover_sensors`) are set separately, and a wrong pair cannot be told from a rewired board. The steering loop
then drives the wheel away from its target to its mechanical end. **Nothing in software stops it**: a pressed
steering limit switch only sets `LIMIT_SWITCH` in `mobility/wheel_feedback` and writes a log line, no node
reacts to it. After any change: wheels off the ground, e-stop in reach, turn one wheel by hand and check that its
angle counts up to the left, then give one small steering command and check that the wheel stops at the target.

## Changing a frame layout

Edit `config/wheels.yaml` or `config/arm.yaml` and restart. Each field has `offset` (first byte), `type`,
`scale` (value = raw * scale) and optionally `mask` (bits of the raw bytes), each message `type` and `length`. Node ids,
and types and lengths of **sent** frames, are also checked by the driver: change
`rover_can/config/can_bus.yaml` too. A bad value stops the node with the parameter's name.

## Parameters

All are in `config/wheels.yaml` and `config/arm.yaml` with their meaning. Read at start only.

## Test

```bash
rover test -- --packages-select rover_tests --ctest-args -R rover_actuators
```

Tests that need a bus use `vcan0` and are skipped without it.

## Not tested on hardware

- every frame layout, scale and id: they were taken from reading the board firmware, and the tests use fake
  boards written from it (`firmware_boards.py`)
- the meaning of every `direction`, the servo range, and whether the boards stop on their own
- the ODrive start sequence, gear ratios, zero offsets and directions
- zero loss on the real adapter: on `vcan0` nothing can be lost inside the CAN chip

## Drive adapters (formerly rover_mobility_can and rover_drive_io)

The one place that turns the drive stack's efforts into motor commands, for every target. `adapter.py` has the
command half (`EffortInput`: effort in with a watchdog, rescaled to a duty) and the base of the simulated targets
(`AdapterNode`, both halves in one, built on `rover_sensors.feedback.FeedbackNode`: joint mapping, feedback out),
`motor.py` has `shape_duty` and the DC motor model they use. On the real rover the adapter is two nodes:
`drive_actuator` here turns `mobility/effort_cmd` into `drive_command` for the CAN side, and `drive_sensor` of
`rover_sensors` turns raw wheel counts into `mobility/wheel_feedback`. Neither opens the bus. The feedback's effort
fields are what `drive_actuator` says it sent, on `mobility/applied_effort`.
`mobility.launch.py domain:=real` runs both nodes in one process, `drive_adapter` here (half the CPU and memory of
two; a crash ends both, and the driver's safe frames stop the wheels). `ros2 run` of `drive_actuator` or
`drive_sensor` still starts one alone. Both use rclpy's events executor.
**Nothing here has been run on the rover.**

| Node | Does |
|---|---|
| `drive_actuator` | PWM and direction from the effort, sent as the effort arrives. Zero on silence and exit, passes the braking effort on e-stop, says the applied effort |
| `elec_fake_wheels` | stands in for the wheel boards and the CAN side on a bench |
| `gazebo_adapter.py` | Gazebo: joint feedback in, motor model torques out (`config/gazebo_mobility.yaml`) |
| `unity_adapter.py` | Unity: joint states in, feedback out, efforts to Unity in effort mode (`config/unity.yaml`) |
| `mock_adapter` | motors without a simulator: a motor model driving an inertia (`config/mock.yaml`) |

When `drive_actuator` sends (`config/real_drive.yaml`):

| Event | `drive_command` goes out |
|---|---|
| a new effort | at once; two sends are at least `min_send_interval` (8 ms) apart, so a flood of efforts gives at most 125 commands a second, each with the newest effort |
| an e-stop engages | at once, whatever the spacing |
| no new effort for `repeat_after` (20 ms) | the last effort again, then at `update_rate` (100 Hz); zeros once `effort_timeout` passed |
| `send_on_arrival: false` | only at `update_rate`, as before: an effort waits up to 10 ms |

Up to 100 Hz of efforts there are never more than 100 commands a second, as before: at the controller's 100 Hz
every effort gives one. An effort that comes within 8 ms of a repeat waits for the end of that spacing.

`backend: dryrun` on `drive_actuator` only logs the commands. A motor wired the other way round:
`joints.<joint>.invert` in `config/directions.yaml`; the readings are set separately, in `rover_sensors`. The
feedback side (timing, steering filter, zero) is in the `rover_sensors` README.

### Run

```bash
ros2 launch rover_bringup mobility.launch.py domain:=real input:=joy
ros2 launch rover_bringup mobility.launch.py domain:=real fake_wheels:=true input:=keyboard   # bench
ros2 service call mobility/arm std_srvs/srv/SetBool "{data: true}"                           # starts disarmed
ros2 topic pub --once /mobility/estop_request std_msgs/msg/Bool "{data: false}"   # starts stopped
```

### Interfaces

The CAN side names of the real adapter and the fake wheels are in `rover_can/config/can_topics.yaml`.
Topics are in [`contract.yaml`](contract.yaml), parameters in `config/real_drive.yaml` and `config/directions.yaml` (the reading half: the same file names in `rover_sensors`) (and one settings file for each other target, see above). The contract entries of an adapter are marked `by: adapter`, `gazebo`, `unity` or `mock`. The electronics side, the
checks before every rover test and the open hardware questions are in [`docs/INTERFACE.md`](docs/INTERFACE.md).
