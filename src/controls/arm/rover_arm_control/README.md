# rover_arm_control

The arm controls. `rover_teleop` sends only the operator's intent on `arm/jog` (one value per arm axis, -1 to 1) and
asks for a mode on `arm/set_mode`; this package owns the modes, the top values, the ramps, the mixing and the four
command topics of `rover_actuators`.

<p align="center"><img src="diagrams/arm_flow.svg" alt="rover_teleop feeds arm_mode and arm_joint_control; in joint mode with no brake arm_joint_control publishes to rover_actuators, otherwise it holds still"></p>

| Node | Does |
|---|---|
| `arm_mode` | serves `arm/set_mode`, publishes `arm/mode` and `arm/modes` (both latched). Does not follow the brake: the mode moves nothing |
| `arm_joint_control` | in joint mode: ramps each axis of `arm/jog`, mixes the wrist and the link base, publishes `wrist_commands`, `base_commands`, `gripper_commands` and `arm_position_commands`. The one publisher of those four |
| `arm_ik` | in ik mode: warns at most every 5 s that IK is not mapped yet while the operator jogs. Publishes nothing |

Start them with `ros2 launch rover_arm_control arm_nodes.launch.py` (`nodes:=` picks some). The topic names are in
`configs/arm/names.yaml`; a `names:=` file renames them.

## Where things are

| Folder or file | Holds |
|---|---|
| `mode/` | `arm_mode` node and `ArmModeSwitch`, which accepts or refuses a mode |
| `joint/` | `arm_joint_control` node; `JointCommand` (ramps, the held gripper servo), `JogIntent` (one `ArmJog`), `NeutralGate` (the wait for the stick at rest after a stop), `CommandOutputs` (the four messages, the idle zeros and the unlock zero) |
| `ik/` | `arm_ik` node |
| `settings.py` | each node's files below `configs/` and the names behind its placeholders (`PackageFiles`) |
| `config/names.yaml` | placeholder to exact name, per node |
| `launch/arm_nodes.launch.py` | the three nodes, with the `NodeSettings` arguments of `rover_node_kit` |

The axes and the mixing are in [rover_arm_kinematics](../rover_arm_kinematics/README.md).

## Values

| File below `configs/` | Holds |
|---|---|
| `arm/modes.yaml` | `modes` in operator order and `start_mode` |
| `arm/limits.yaml` | `arm_speed_scale`, `arm_ramp`, `arm_stop_ramp`, `top_<axis>` per axis, `pitch_same_way`, `invert_<motor>` |
| `arm/nodes/joint.yaml` | `update_rate`, `jog_timeout`, `idle_zeros` |

A top value times `arm_speed_scale` is what a full deflection sends. `gripper_servo` on `arm/jog` is a rate: the
position starts at 0, moves by deflection times its top per second, stays in -1 to 1 and is held when let go.

## Safety

The safe state is every velocity at zero with the gripper servo held where it was.

| When | `arm_joint_control` |
|---|---|
| the mode is not `joint`, or not known yet | holds still: on leaving joint it stops the ramps and sends one zero, then ignores `arm/jog` |
| the brake is engaged (the last `safety/brake` heard; none heard counts as released) | the same, until it is released |
| no `arm/jog` for `jog_timeout`, or its `brake` field is true (the operator let go) | ramps down with `arm_stop_ramp` |
| the arm is idle | `idle_zeros` zeros, then nothing, so the boards' own timeouts take over |
| at the start, back in joint, or released | ignores every `arm/jog` with an axis deflected. The first one with none sends one zero on all four topics, the servo held, which unlocks the boards of `rover_actuators` (their `pause_as_zero` is off); the jogs after it move the arm. A stick held through a stop moves nothing until it is let go |
| the process exits | one zero, when anything was sent |

## Tests

```bash
rover test unit rover_arm_control
rover test ros2 rover_arm_control
```
