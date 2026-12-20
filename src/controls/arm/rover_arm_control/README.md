# rover_arm_control

The arm controls. `rover_teleop` sends only the operator's intent on `arm/jog` (one value per arm axis, -1 to 1) and
asks for a mode on `arm/set_mode`; this package owns the modes, the top values, the ramps, the mixing, the arm
motor map and signs, the zero lock, and the ODrive start sequence and turns. The board nodes only encode and decode.

<p align="center"><img src="diagrams/arm_flow.svg" alt="rover_teleop feeds arm_mode and arm_joint_control; in joint mode with no brake arm_joint_control publishes to arm_boards, otherwise it holds still"></p>

Ownership: the board nodes of [rover_can_boards](../../../hardware/can/rover_can_boards/README.md) only decode and
encode with the protocol's own scaling. `arm_boards` owns the arm's logic: the arm motor to board motor map and its
signs, the zero lock, the command age check, the ODrive start sequence and the turns from gear ratio and offset.
`configs/can/boards.yaml` holds board facts only; the arm's values are in `configs/arm/boards.yaml`.

## Usage

    ros2 launch rover_arm_control arm_nodes.launch.py                           # the four nodes
    ros2 launch rover_arm_control arm_nodes.launch.py nodes:=arm_boards         # some of them
    ros2 launch rover_teleop teleop.launch.py input:=joy                        # the brake and the joystick it follows
    ros2 topic echo arm/state                                                   # mode, brake, boards ready, why others wait
    ros2 topic echo arm/motor_command                                           # what arm_boards receives

The wrist and link base need `hw/wrist/*` and `hw/base/*` from their board nodes, the shoulder and elbow need
`hw/shoulder/*` and `hw/elbow/*` (`ros2 launch rover_bringup hardware.launch.py boards:=wrist,base,shoulder,elbow`).

## What all

| Node | Does |
|---|---|
| `arm_mode` | serves `arm/set_mode`, publishes `arm/mode` and `arm/modes` (both latched). Does not follow the brake: the mode moves nothing |
| `arm_joint_control` | in joint mode: ramps each axis of `arm/jog`, mixes the wrist and the link base, publishes the six arm motors on `arm/motor_command`. The one publisher of it |
| `arm_boards` | turns `arm/motor_command` into `hw/<board>/command` (`hw/<board>/controls_command` after `configs/arm/names.yaml`): `Stm32BoardCommand` for the wrist and the link base, `OdriveBoardCommand` for the shoulder and the elbow. Reads `hw/<board>/health` and `hw/shoulder/state`, `hw/elbow/state`; publishes `arm/state` (`ArmStatus`) |
| `arm_ik` | in ik mode: warns at most every 5 s that IK is not mapped yet while the operator jogs. Publishes nothing |

Start them with `ros2 launch rover_arm_control arm_nodes.launch.py` (`nodes:=` picks some). The topic names are in
`configs/arm/names.yaml`; a `names:=` file renames them.

## Where things are

| Folder or file | Holds |
|---|---|
| `mode/` | `arm_mode` node and `ArmModeSwitch`, which accepts or refuses a mode |
| `joint/` | `arm_joint_control` node; `JointCommand` (ramps), `JogIntent` (one `ArmJog`), `NeutralGate` (the wait for the stick at rest after a stop), `CommandOutputs` (the messages, the idle zeros and the unlock zero) |
| `boards/` | `arm_boards` node; `BoardOutputs` (arm motor to board motor and sign), `CommandLock` (brake, wait for a zero, command age), `OdriveAxis` (start sequence, readiness, turns from gear ratio and offset, limits) |
| `ik/` | `arm_ik` node |
| `settings.py` | each node's files below `configs/` and the names behind its placeholders (`PackageFiles`) |
| `config/names.yaml` | placeholder to exact name, per node |
| `launch/arm_nodes.launch.py` | the four nodes, with the `NodeSettings` arguments of `rover_node_kit` |

The axes and the mixing are in [rover_arm_kinematics](../rover_arm_kinematics/README.md).

## Values

| File below `configs/` | Holds |
|---|---|
| `arm/modes.yaml` | `modes` in operator order and `start_mode` |
| `arm/limits.yaml` | `arm_speed_scale`, `arm_ramp`, `arm_stop_ramp`, `top_<axis>` per axis, `pitch_same_way` |
| `arm/nodes/joint.yaml` | `update_rate`, `jog_timeout`, `idle_zeros` |
| `arm/boards.yaml` | `arm_boards`: `motors` (board, board motor and sign of each arm motor), `lock`, `axes` (board, gear ratio, zero offset, invert and speed limit of each ODrive axis), `odrive` (CANSimple numbers), `timing` |

A top value times `arm_speed_scale` is what a full deflection sends.

Every value of `arm_boards` changes while it runs (`ros2 param set /arm_boards <name> <value>`). A change is checked
whole first; a NaN, an infinite or negative number, a value out of range, two
arm motors on one board motor or an unknown name is refused with its reason and changes nothing.

| Kind | Parameters | What happens |
|---|---|---|
| Live | `lock.*`, `axes.<axis>.max_velocity`, `timing.*`, `restart_delay` | applies at once; the locks keep their brake and their wait for a zero |
| Restart | `motors.*` (board, board motor, sign), `axes.<axis>.board`, `gear_ratio`, `zero_offset_turns`, `invert`, `odrive.*` | the node rebuilds its parts |

A restart runs once, `restart_delay` (0.5 s) after the first change; changes inside that window share it, and a value
equal to the current one starts nothing. The node then sends every board its stop on the topics in use (zero duties,
zero axis velocity), rebuilds the outputs, axes, locks, publishers and subscriptions from the new values, and sends
a stop for every `arm/motor_command` until one arrives with every value zero, so a change never moves the arm. A
rebuild that fails is logged, the old parts keep running, the stops go on and the wait for a zero stays. An engaged
brake stays engaged. The ODrive start sequence runs again after the rebuild.

## Safety

The safe state is every velocity at zero.

| When | `arm_joint_control` |
|---|---|
| the mode is not `joint`, or not known yet | holds still: on leaving joint it stops the ramps and sends one zero, then ignores `arm/jog` |
| the brake is engaged (the last `safety/brake` heard; none heard counts as released) | the same, until it is released |
| no `arm/jog` for `jog_timeout`, or its `brake` field is true (the operator let go) | ramps down with `arm_stop_ramp` |
| the arm is idle | `idle_zeros` zeros, then nothing, so the boards' own timeouts take over |
| at the start, back in joint, or released | ignores every `arm/jog` with an axis deflected. The first one with none sends one zero, which unlocks the boards in `arm_boards`; the jogs after it move the arm. A stick held through a stop moves nothing until it is let go |
| the process exits | one zero, when anything was sent |

| When | `arm_boards` |
|---|---|
| the brake engages | sends every board a stop, and a stop for every later command, until a zero follows the release |
| the start, a brake or a board that stops being ready (`hw/<board>/health`, or the axis) | refuses that board's commands until a zero command comes |
| a command stamped older than `lock.max_command_age` | refused; a zero is always obeyed |
| a board that is not ready | gets no command; `arm/state` names it in `waiting` |
| an ODrive axis that has not reported closed loop | gets the start sequence (closed loop, velocity mode) every `timing.start_retry_period`; its velocity commands are refused until it is ready |
| an ODrive axis that is ready | gets its control mode ahead of a velocity when the mode changed, was lost, or `timing.mode_resend_period` has passed |
| a velocity above `axes.<axis>.max_velocity`, a value that is not a number | refused for that axis only |
| a gripper motor value while the operator has not moved the gripper servo since `arm_joint_control` started | the board gets a stop and no servo position, the reason is logged and `arm/state` lists it in `waiting`; the start value 0.5 is never sent alone |

## Debugging

| Symptom | Look at |
|---|---|
| the arm does not move | `arm/mode` is `joint`, the brake is released (`safety/brake`), and a jog with every axis at rest arrived once after the start, a brake or a lost board (the zero lock) |
| `arm/state` lists a board in `waiting` | the reason names it: `hw/<board>/health` not ready (`ros2 topic echo hw/<board>/health`), or an ODrive axis state other than closed loop |
| commands are refused | `lock.max_command_age`: the stamp of `arm/motor_command` is older than that |
| a motor turns the wrong way or the wrong motor moves | `motors.<arm motor>.sign` and `.motor` in `configs/arm/boards.yaml` |
| a shoulder or elbow moves the wrong way | `axes.<axis>.invert` and `zero_offset_turns` of the same file |
| a board node refuses the command | `ros2 service call /<board>_board/dump std_srvs/srv/Trigger`, [rover_can_boards](../../../hardware/can/rover_can_boards/README.md#debugging) |

Not confirmed on the rover: the arm motor map and its signs (`motors:` in `configs/arm/boards.yaml`) and the ODrive
zero offsets and limits. The link base answers with node id 8 in `configs/can/boards.yaml`, while its firmware uses
node id 9 (the wrist's): one of them has to change before both share the bus.

## Tests

```bash
rover test unit rover_arm_control
rover test ros2 rover_arm_control
```
