# rover_arm_control

The arm controls. `rover_teleop` sends only the operator's intent on `arm/jog` (one value per arm axis, -1 to 1) and
asks for a mode on `arm/set_mode`; this package owns the modes, the top values, the ramps, the mixing, the IK, and the
motor map, signs and zero lock of the STM32 boards. The shoulder and the elbow are joints to it: `arm_joints` of
[rover_joints](../../../hardware/joints/rover_joints/README.md#the-arm) turns their commands into ODrive commands and gives their angles.

<p align="center"><img src="diagrams/arm_flow.svg" alt="rover_teleop feeds arm_mode and arm_joint_control; in joint mode arm_joint_control sends the stick to arm_joints and arm_boards, in ik mode it passes on the targets of arm_ik"></p>

Ownership: the board nodes of [rover_can_boards](../../../hardware/can/rover_can_boards/README.md) only decode and
encode with the protocol's own scaling. `arm_boards` owns the arm motor to board motor map and its signs, the zero lock
and the command age check, in `configs/arm/boards.yaml`. `arm_joints` owns the gears, signs, limits and gains of the
shoulder and the elbow, in `configs/joints/arm/`. `configs/can/boards.yaml` holds board facts only.

## Usage

    ros2 launch rover_arm_control arm_nodes.launch.py                           # the four nodes
    ros2 launch rover_arm_control arm_nodes.launch.py nodes:=arm_boards         # some of them
    ros2 launch rover_teleop teleop.launch.py input:=joy                        # the brake and the joystick it follows
    ros2 topic echo arm/state                                                   # mode, brake, boards ready, why others wait
    ros2 topic echo arm/motor_command                                           # what arm_boards receives

The boards and `arm_joints` come from `ros2 launch rover_bringup hardware.launch.py boards:=wrist,base,gripper,shoulder,elbow`.
Without hardware, `ros2 launch rover_fakes arm.launch.py` runs the same nodes on a fake arm.

### Move the arm

The shoulder and the elbow need their zero once after each start of an ODrive or of `arm_joints`
([how](../../../hardware/joints/rover_joints/README.md#the-arm)). The stick and a run by speed work without it.

```bash
# one joint alone, in joint mode: by speed, or to an angle in rad
ros2 action send_goal /arm/run_joint rover_msgs/action/ArmJointRun "{joint: elbow, speed: 0.1, seconds: 3.0}" --feedback
ros2 action send_goal /arm/run_joint rover_msgs/action/ArmJointRun "{joint: elbow, angle: [-1.2], seconds: 8.0}" --feedback

# the tool to a position in m, in ik mode: y and z in the frame base_link of the arm
ros2 service call /arm/set_mode rover_msgs/srv/SetArmMode "{mode: ik}"
ros2 action send_goal /arm/move rover_msgs/action/ArmMove "{y: -0.45, z: 0.2, check_only: true}"   # can it get there?
ros2 action send_goal /arm/move rover_msgs/action/ArmMove "{y: -0.45, z: 0.2, straight: true}" --feedback
```

Ctrl+C cancels a goal: the joints slow down on their path. The brake, a stick that is moved, another mode, lost angles
and a joint fault also end it, and the answer says why.

## What all

| Node | Does |
|---|---|
| `arm_mode` | serves `arm/set_mode`, publishes `arm/mode` and `arm/modes` (both latched). Does not follow the brake: the mode moves nothing |
| `arm_joint_control` | in joint mode: ramps each axis of `arm/jog`, mixes the wrist and the link base, and publishes the duty motors on `arm/motor_command` and the speeds of the shoulder and the elbow on `arm/joint_cmd`. It serves `arm/run_joint`. In ik mode it passes `arm/joint_targets` on to `arm/joint_cmd`. The one publisher of both |
| `arm_boards` | turns `arm/motor_command` into `hw/<board>/command` (`hw/<board>/controls_command` after `configs/arm/names.yaml`): `Stm32BoardCommand` for the wrist and the link base, `Stm32ServoBoardCommand` for the gripper. Reads `hw/<board>/health`; publishes `arm/state` (`ArmStatus`) |
| `arm_ik` | serves `arm/move`: plans the whole move on the URDF with placo, checks it, then publishes positions and speeds on `arm/joint_targets`. While the operator jogs in ik mode it warns that the stick moves nothing. Needs [placo](../rover_arm_kinematics/README.md#inverse-kinematics) |

Start them with `ros2 launch rover_arm_control arm_nodes.launch.py` (`nodes:=` picks some). The topic names are in
`configs/arm/names.yaml`; a `names:=` file renames them.

## Where things are

| Folder or file | Holds |
|---|---|
| `mode/` | `arm_mode` node and `ArmModeSwitch`, which accepts or refuses a mode |
| `joint/` | `arm_joint_control` node; `JointCommand` (ramps), `JogIntent` (one `ArmJog`), `NeutralGate` (the wait for the stick at rest after a stop), `CommandOutputs` (the messages, the idle zeros and the unlock zero), `JointRun` (what a goal of `arm/run_joint` may do) |
| `motion/` | shared by both actions: `MotionRun` (unlock, wait for closed loop, follow the path, settle), `JointView` (the angles and the health of the joints, and their age), `GoalSlot` (one goal at a time) |
| `boards/` | `arm_boards` node; `BoardOutputs` (arm motor to board motor and sign), `CommandLock` (brake, wait for a zero, command age) |
| `ik/` | `arm_ik` node; `ToolPlanner` (plans in a thread of its own), `IkParameterTable` |
| `settings.py` | each node's files below `configs/` and the names behind its placeholders (`PackageFiles`) |
| `config/names.yaml` | placeholder to exact name, per node |
| `launch/arm_nodes.launch.py` | the four nodes, with the `NodeSettings` arguments of `rover_node_kit` |

The axes and the mixing are in [rover_arm_kinematics](../rover_arm_kinematics/README.md).

## Values

| File below `configs/` | Holds |
|---|---|
| `arm/modes.yaml` | `modes` in operator order and `start_mode` |
| `arm/limits.yaml` | `arm_speed_scale`, `arm_ramp`, `arm_stop_ramp`, `top_<axis>` per axis, `pitch_same_way` |
| `arm/nodes/joint.yaml` | `update_rate`, `jog_timeout`, `idle_zeros`, `state_timeout`, `run.*` and `motion.*` of `arm/run_joint` |
| `arm/nodes/ik.yaml` | `arm_ik`: speeds, accelerations, the fixed wrist pitch, the solver and the waits of a move |
| `arm/boards.yaml` | `arm_boards`: `motors` (board, board motor and sign of each arm motor), `servos`, `lock`, `timing` |

A top value times `arm_speed_scale` is what a full deflection sends.

Every value of `arm_ik` but `update_rate` changes while it runs and counts from the next move.

Every value of `arm_boards` changes while it runs (`ros2 param set /arm_boards <name> <value>`). A change is checked
whole first; a NaN, an infinite or negative number, a value out of range, two
arm motors on one board motor or an unknown name is refused with its reason and changes nothing.

| Kind | Parameters | What happens |
|---|---|---|
| Live | `lock.*`, `timing.*`, `restart_delay` | applies at once; the locks keep their brake and their wait for a zero |
| Restart | `motors.*` (board, board motor, sign), `servos.*` | the node rebuilds its parts |

A restart runs once, `restart_delay` (0.5 s) after the first change; changes inside that window share it, and a value
equal to the current one starts nothing. The node then sends every board its stop on the topics in use (zero duties),
rebuilds the outputs, locks, publishers and subscriptions from the new values, and sends
a stop for every `arm/motor_command` until one arrives with every value zero, so a change never moves the arm. A
rebuild that fails is logged, the old parts keep running, the stops go on and the wait for a zero stays. An engaged
brake stays engaged.

## Safety

The safe state is every velocity at zero.

| When | `arm_joint_control` |
|---|---|
| the mode is not `joint`, or not known yet | holds still: on leaving joint it stops the ramps and sends one zero, then ignores `arm/jog` |
| the brake is engaged (the last `safety/brake` heard; none heard counts as released) | the same, until it is released; a run or a move ends |
| the mode is `ik` | passes on `arm/joint_targets`, and sends one zero when the mode ends |
| no `arm/jog` for `jog_timeout`, or its `brake` field is true (the operator let go) | ramps down with `arm_stop_ramp` |
| the arm is idle | `idle_zeros` zeros, then nothing, so the boards' own timeouts take over |
| at the start, back in joint, or released | ignores every `arm/jog` with an axis deflected. The first one with none sends one zero, which unlocks the boards in `arm_boards`; the jogs after it move the arm. A stick held through a stop moves nothing until it is let go |
| the process exits | one zero, when anything was sent |

| When | `arm_boards` |
|---|---|
| the brake engages | sends every board a stop, and a stop for every later command, until a zero follows the release |
| the start, a brake or a board that stops being ready (`hw/<board>/health`) | refuses that board's commands until a zero command comes |
| a command stamped older than `lock.max_command_age` | refused; a zero is always obeyed |
| a board that is not ready | gets no command; `arm/state` names it in `waiting` |
| a value that is not a number | refused for that motor only |
| a gripper motor value while the operator has not moved the gripper servo since `arm_joint_control` started | the board gets a stop and no servo position, the reason is logged and `arm/state` lists it in `waiting`; the start value 0.5 is never sent alone |

## Debugging

| Symptom | Look at |
|---|---|
| the arm does not move | `arm/mode` is `joint`, the brake is released (`safety/brake`), and a jog with every axis at rest arrived once after the start, a brake or a lost board (the zero lock) |
| `arm/state` lists a board in `waiting` | the reason names it: `hw/<board>/health` not ready (`ros2 topic echo hw/<board>/health`) |
| commands are refused | `lock.max_command_age`: the stamp of `arm/motor_command` is older than that |
| a motor turns the wrong way or the wrong motor moves | `motors.<arm motor>.sign` and `.motor` in `configs/arm/boards.yaml` |
| the shoulder or the elbow does not move, or moves the wrong way | `arm/joint_health` and [its table](../../../hardware/joints/rover_joints/README.md#the-arm) |
| `arm/move` is refused: `out of reach`, `joint limits` | the place, or the limits in `configs/joints/arm/arm.yaml` |
| `arm/move` is not served | `arm_ik` stopped: its log names what is missing, such as placo |
| a board node refuses the command | `ros2 service call /<board>_board/dump std_srvs/srv/Trigger`, [rover_can_boards](../../../hardware/can/rover_can_boards/README.md#debugging) |

Not confirmed on the rover: the arm motor map and its signs (`motors:` in `configs/arm/boards.yaml`). The link base answers with node id 8 in `configs/can/boards.yaml`, while its firmware uses
node id 9 (the wrist's): one of them has to change before both share the bus.

## Tests

```bash
rover test unit rover_arm_control
rover test ros2 rover_arm_control
```
