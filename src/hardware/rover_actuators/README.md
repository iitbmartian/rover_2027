# rover_actuators

Everything the rover moves: wheels, steering, the arm joints (wrist, shoulder, elbow, link base) and the gripper.
Each actuator kind takes its command topic and writes the CAN frames of its board to `can/<board>/tx`. The
package reads nothing from a bus: what the boards say is read by [`rover_sensors`](../rover_sensors/README.md),
its sibling, and `can_manager` of `rover_can`, which owns the bus, judges the heartbeat replies.

Every kind shares one core: the stop guard (e-stop, a zero command first, stale commands), the board's heartbeat
and diagnostics, and the frame layouts read from `rover_configs`. A new kind (bio, drill) adds a folder and reuses
the core ([Add an actuator kind](#add-an-actuator-kind)).

![A command goes through the guard and the range check into a frame on can/board/tx; a stopped guard sends a stop frame, a bad value is refused and counted, and the heartbeat goes out beside it. rover_can writes the bus, can0 for the wheels and can1 for the arm boards.](diagrams/actuator_path.svg)

## Actuator kinds

| Kind | Node | Input topic | Output | Board | Bus |
|---|---|---|---|---|---|
| wheel | `wheel_actuator` | `hw/drive/duty`, `can/health` | `can/{fr,fl,br,bl}/tx`, `diagnostics` | four wheel boards (drive and steering) | `can0` |
| wheel | `drive_actuator` (Python) | `mobility/effort_cmd`, `safety/estop`, `can/health` | `hw/drive/duty`, `mobility/applied_effort` | none, the drive adapter | none |
| arm | `wrist_actuator` | `wrist_commands` (-1 to 1) | `can/wrist/tx`, `diagnostics` | wrist | `can1` |
| arm | `base_actuator` | `base_commands` (-1 to 1) | `can/base/tx`, `diagnostics` | link base | `can1` |
| gripper | `gripper_actuator` | `gripper_commands` (-1 to 1), `gripper_readings` | `can/gripper/tx`, `diagnostics` | gripper | `can1` |
| odrive | `odrive_actuator` | `arm_position_commands` (joint rad), `odrive_status` | `can/{shoulder,elbow}/tx`, `diagnostics` | shoulder and elbow ODrives | `can1` |

Types and QoS are in [`contract.yaml`](contract.yaml). Which bus carries a board is `configs/can/nodes.yaml`.

The gripper and the ODrives need their reading side: an ODrive gets commands only while its newest `odrive_status`
says ready and is younger than `heartbeat_timeout`, and the gripper is sent start messages until
`gripper_readings` says it streams. The byte codec and the helpers shared with `rover_sensors` are `rover_can`'s
`rover_can_codec` library.

## Where things are

| To change | Look in |
|---|---|
| how a wheel duty becomes a motors frame, the wheel heartbeat | `wheel/` (C++: `wheel_actuator_node.cpp`, `motor_frame_codec.hpp`) |
| how an effort becomes duty, the pacing of sends, the wheel board health stop | `rover_actuators/wheel/` (Python, `drive_actuator`) |
| the wrist or link base frame (two motors) | `arm/` |
| the gripper frame, the servo hold, the start message | `gripper/` |
| the ODrive start sequence, readiness, position and velocity frames | `odrive/` |
| e-stop, zero first, stale command checks | `shared/command_guard.hpp` and `shared/node_guard.hpp` |
| a board's heartbeat, diagnostics and tx topic | `shared/board_sender.hpp` |
| frame parameters (type, length, fields, invert) | `shared/frame_params.hpp`, `shared/motor_command.hpp` |
| frame layouts and node ids | `configs/can/classes/` and `configs/can/nodes.yaml` |
| settings of a node | `config/wheels.yaml`, `config/arm.yaml`, `config/directions.yaml`, `config/real_drive.yaml` |

```text
include/rover_actuators/<kind>/   headers of the logic, no ROS except *_params.hpp and shared/*_guard, board_sender
src/<kind>/                       <name>_node.cpp (thin ROS node), <name>_logic.cpp (logic)
rover_actuators/wheel/            Python: drive_actuator_node.py, send_pacer.py, board_stop.py
  kinds: wheel/  arm/ (wrist, link base)  gripper/  odrive/  shared/ (the core of every kind)
```

A node source in `src/<kind>/` becomes the component and the executable `<name>_node` of the same name. Logic
files end in `_logic.cpp`. File names stay unique in the package, since the class and target names come from them.

## Run

```bash
rover build rover_actuators
ros2 launch rover_bringup can_hardware.launch.py        # the driver, every board node and can_manager
```

The launch file of the whole CAN system and its arguments are in
[`rover_bringup`](../../bringup/rover_bringup/README.md). The CAN interface has to be up first, see `rover_can`.
Do not start `rover_can`'s own launch file as well, and do not run it next to the electronics `can_controller`
and `mobility_can` nodes. Behaviour settings are in `config/wheels.yaml` and `config/arm.yaml`, frames in
`configs/can/classes/`. A restarted driver sends zero to the motors and waits for a new command.

Every actuator node reports in `diagnostics`, one status `<node>: <board>` per board (rate `diagnostics_rate`,
topic `diagnostics_topic`) with `board`, `refused` (commands not sent because a value was not finite or out of
range) and what else the node counts.

## Wheels

`wheel_actuator` sends; what the boards say is read by `wheel_sensor` of `rover_sensors`.

- `hw/drive/duty` (`JointState`, `effort` is duty -1 to 1) becomes one 5 byte `motors` frame per board: drive
  duty, steering duty and a sequence number 1 to 255 (0 is the safe frame). A command with a missing joint or a
  value that is not finite or out of range sends nothing; the driver then sends its safe frame.
- Each board is sent two random numbers every `heartbeat.period`. Its 8 byte reply is judged by `can_manager`
  (the sum) and read by `wheel_sensor` (state, protocol version, config hash).
- Commands to a board that `can/health` calls unhealthy, lost or stopped are still sent and counted in
  `refused`. Without a report younger than `health_timeout` nothing is counted.
- `diagnostics` has one status `wheel_actuator: <w>` per board: WARN while commands are refused, or after
  `command_timeout` without a command.

### Drive adapter

On the real rover the adapter is two nodes: `drive_actuator` here turns `mobility/effort_cmd` into
`hw/drive/duty`, and `drive_sensor` of `rover_sensors` turns the boards' wheel states into
`mobility/wheel_feedback`. Neither opens the bus. What the real and simulated adapters share (`EffortIntake`,
`AdapterNode`, `FeedbackNode`, `DutyShaper`, the motor model) is in
[rover_drive_adapter](../../controls/mobility/rover_drive_adapter/README.md). `mobility.launch.py domain:=real` runs both
nodes in one process, `drive_adapter` of `rover_bringup` (a crash ends both, and the driver's safe frames stop the
wheels). `ros2 run` of `drive_actuator` starts one alone, given `can_topics.yaml` of `rover_can` and
`config/real_drive.yaml` with `--params-file`. It uses rclpy's events executor.

`drive_actuator` sends zero on silence, on exit and while a wheel board is not healthy, passes the braking effort
on e-stop, and publishes the applied effort on `mobility/applied_effort`, which is what the feedback carries.
When it sends (`config/real_drive.yaml`):

| Event | `hw/drive/duty` goes out |
|---|---|
| a new effort | at once; two sends are at least `min_send_interval` (8 ms) apart, so a flood of efforts gives at most 125 commands a second, each with the newest effort |
| an e-stop engages | at once, whatever the spacing |
| no new effort for `repeat_after` (20 ms) | the last effort again, then at `update_rate` (100 Hz); zeros once `effort_timeout` passed |
| `send_on_arrival: false` | only at `update_rate`: an effort waits up to 10 ms |

`backend: dryrun` only logs the commands. On the command line name the node,
`-p drive_actuator:backend:=dryrun`: a plain `-p backend:=dryrun` loses to the `drive_actuator` block of the
settings file. The bench stand-in for the wheel boards is `fake_wheels` of `rover_fakes`; the other targets'
adapters use the same names: [rover_gazebo](../../simulation/rover_gazebo/README.md),
[rover_unity](../../simulation/rover_unity/README.md) and
[rover_fakes](../../tests/support/rover_fakes/README.md).

```bash
ros2 launch rover_bringup mobility.launch.py domain:=real input:=joy
ros2 launch rover_fakes bench.launch.py        # beside mobility.launch.py, no boards
ros2 service call mobility/arm std_srvs/srv/SetBool "{data: true}"                           # starts disarmed
ros2 topic pub --once /safety/estop_request std_msgs/msg/Bool "{data: false}"   # starts stopped
```

## Arm joints and gripper

- The wrist and the link base (`arm/`): a command of -1 to 1 becomes direction and PWM, `|command| *
  command.pwm_max`, and the direction byte says the sign. A command outside -1..1 or not finite sends nothing and
  counts as `refused`.
- The gripper (`gripper/`): one motor and one servo. It is sent its start message every `start.period` until it
  streams (judged from `gripper_readings`; until then its heartbeat is paused). When `gripper_commands` stop, its
  motor is stopped and the servo held (`hold`).
- The shoulder and elbow ODrives (`odrive/`): the start sequence (closed loop, then position control) is sent
  until a status confirms it; positions go through gear ratio, offset and direction, with the velocity feed
  forward. A status counts from its `header.stamp`. `active_axes` and `devices` stand in the `arm.yaml` of both
  packages and must agree: `odrive_actuator` warns once about an active axis it has had no status for after 5 s,
  and about a status of an axis it does not know.
- Each board gets two random numbers every `heartbeat.period` and replies with their sum; only `can_manager`
  judges the replies. Each node of the wrist, base and gripper shows `heartbeat` (`sending`, `paused` or `off`).
- Frames are listed in [`docs/INTERFACE.md`](docs/INTERFACE.md).

## Stop guard of the arm

`wrist_actuator`, `base_actuator`, `gripper_actuator` and `odrive_actuator` check every command before a frame is
made (`CommandGuard`, `NodeGuard`). All settings are in `config/arm.yaml`, in each node's section, and a check is
off at 0.

| Setting | Default | Does |
|---|---|---|
| `obey_estop` | `true` | while `safety/estop` is engaged every command is answered with a stop: motor power zero for the wrist, base and gripper motor (the gripper servo stays where it was), velocity zero on both ODrive axes (the motors stay powered, so the arm holds). `false`: the e-stop is not heard |
| `estop_timeout` | `1.5` s | that many seconds without any `safety/estop` message count as an e-stop (it is published at 2 Hz). So the arm only moves with the `estop` node running and released: `ros2 run rover_safety estop`, then the release request of [rover_safety](../../controls/safety/rover_safety/README.md). The same setting is in `steering.yaml` and `loops.yaml` of rover_drive_control and in `real_drive.yaml` for the wheels |
| `require_zero_after_stop` | `true` | after the start of the node, an e-stop or (ODrives) a lost board, a command that is not zero is refused (`refused`) until a zero command comes or two commands come more than `pause_as_zero` (0.5 s) apart. A held stick does not start the arm by itself after a restart or a release. A zero command is always obeyed. A position command is never zero: only a pause starts it. `false`: sent at once |
| `max_command_age` | `0.5` s | a non zero command whose stamp is older is refused and counted in `refused`. No stamp (0) is accepted, a zero command is always obeyed. `0`: off |
| `command_depth` | `1` | only the newest command is kept: a node that was frozen takes one command, not ten old ones |
| `max_velocity` (`odrive_actuator`) | `[0, 0]` | per axis [shoulder, elbow], rad/s at the joint: a velocity (or the feed forward of a position command) above it either way is refused, the whole command. `0`: no limit |
| `min_position`, `max_position` (`odrive_actuator`) | `[0, 0]` | per axis, rad: a position outside is refused. No limit for an axis unless `max_position` is above `min_position` |

The wheels are not touched by these settings: `drive_actuator` follows `safety/estop` and `can/health` itself.

## Directions and swaps

Every two way choice about what is sent is a `true` or `false` in `config/directions.yaml`; what is read has its
own file, `rover_sensors/config/directions.yaml`, and the two sides are set independently. Change the file and
restart.

| Node | Setting | `true` |
|---|---|---|
| `wrist_actuator` | `vel_l.invert`, `vel_r.invert` | that command's motor turns the other way |
| `base_actuator` | `velocity.invert`, `velocity_2.invert` | the same |
| `wrist_actuator`, `base_actuator` | `swap_motors` | each command goes to the other motor's bytes; its `invert` goes with it |
| `gripper_actuator` | `motor.invert` (is `true`: the firmware calls byte 0 forward) | a positive command sends direction byte 0 |
| `gripper_actuator` | `servo.invert` | -1 sends `command.servo.max_value`, 1 `min_value` |
| `odrive_actuator` | `shoulder.invert`, `elbow.invert` | that axis turns the other way |

The old settings (`joints.<joint>.cmd_sign`, `command.<motor>.positive_direction`, `directions` of the ODrives,
a servo `min_value` above `max_value`) stop the node with a message. Which wheel is which board is its
`node_id`, and the wheel motor directions are set in the board's firmware (`configs/boards/`).

**Warning, steering.** A wheel board stops the motor at a limit switch and blocks that direction only. A motor
or sensor wired the wrong way drives the wheel into that switch. After any change: wheels off the ground, e-stop
in reach, turn one wheel by hand and check that its angle counts up to the left, then give one small steering
command and check that the wheel stops at the target.

## Changing a frame layout

Edit the class file in `configs/can/classes/`, build `rover_configs` and restart: the launch file gives each
node its layouts. A bad value stops the node with the parameter's name. Settings are read at start only.

## Add an actuator kind

For a new kind, for example a drill, in the order of [code:characterize](../../../.claude/skills/code/skills/characterize/SKILL.md)
and [test:write](../../../.claude/skills/test/skills/write/SKILL.md):

1. Add the board to `configs/can/nodes.yaml` (`bus: can1`) and its frame layout to `configs/can/classes/<kind>.yaml`.
2. Write the failing tests: logic in `src/tests/unit/hardware/rover_actuators/test_<kind>.cpp`, the node in
   `src/tests/ros2/hardware/rover_actuators/test_<kind>_node.py`.
3. Add `include/rover_actuators/<kind>/<kind>_logic.hpp` and `src/<kind>/<kind>_logic.cpp`: a plain class that
   turns a command into `OutFrame`s, built on `put_motor` or `FrameSpec` of `shared/motor_command.hpp`, refusing
   what is not finite or out of range.
4. Add `src/<kind>/<kind>_actuator_node.cpp`: a thin node with `BoardSender` (tx topic, heartbeat, diagnostics) and
   `NodeGuard` (stop, zero first, age). The CMake globs build `<kind>_actuator_node` with no list to edit.
5. Add the node's section to `config/arm.yaml` (and `directions.yaml`), the topics to `contract.yaml`, a row to the
   table above and the frames to `docs/INTERFACE.md`; add the node to `rover_bringup`'s `can_hardware.launch.py`.
6. The reading side goes to `rover_sensors` the same way.

## Test

```bash
rover test unit rover_actuators     # logic: guard, frames, ODrive sequence, pacing
rover test ros2 rover_actuators     # nodes with fake boards, launch, safety
rover test rover_actuators          # both
```

Tests that need a bus use `vcan0` and are skipped without it.

## Interfaces

The CAN side names of the real adapter and the fake wheels are in `rover_can/config/can_topics.yaml`. Topics are
in [`contract.yaml`](contract.yaml) (the adapter's are marked `by: adapter`), parameters in `config/`. The
electronics side, the checks before every rover test and the open hardware questions are in
[`docs/INTERFACE.md`](docs/INTERFACE.md).
