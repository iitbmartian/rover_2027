# configs/arm

The settings a person tunes for the arm controls, as ROS parameter files. [rover_configs](../../src/config/rover_configs/README.md)
installs them and finds them through `ConfigFiles`; the nodes of
[rover_arm_control](../../src/controls/arm/rover_arm_control/README.md) load them, and
`arm_nodes.launch.py` applies `names.yaml`.

## Layout

| File | Holds | Read by | Tuned by |
|---|---|---|---|
| `limits.yaml` | the top value of each arm axis, `arm_speed_scale`, the ramps and the wrist mix (`pitch_same_way`) | `arm_joint_control` | control engineers, after the bench check of each joint |
| `boards.yaml` | the board motor and sign of each wrist, link base and gripper motor, the zero lock and command age | `arm_boards` | control engineers, after the bench check of each joint |
| `modes.yaml` | the arm modes (`joint`, `ik`) in the operator's order, and the mode at start | `arm_mode` | control engineers |
| `nodes/joint.yaml` | update rate, jog timeout, idle zeros; speed, acceleration and longest time of `arm/run_joint` | `arm_joint_control` | control engineers |
| `nodes/ik.yaml` | speeds and accelerations of the tool and the joints, the fixed wrist pitch, the solver, the waits of a move | `arm_ik` | control engineers |
| `names.yaml` | the exact topic and service names of the arm controls | `arm_nodes.launch.py` | each machine |

## From the operator to the boards

The teleop sends only intent: `arm/jog` (`rover_msgs/ArmJog`, one value from -1 to 1 per axis) and a request on
`arm/set_mode`. In joint mode `arm_joint_control` multiplies each axis by `top_<axis>` and `arm_speed_scale`, ramps
it, mixes the wrist and link base axes into motors, and publishes them on `arm/motor_command`. The speeds of the shoulder
and the elbow go to `arm_joints` on `arm/joint_cmd`, whose values are in [joints/arm](../joints/arm/README.md).
`arm_boards` signs and maps them with `boards.yaml` and sends each board its command on `hw/<board>/controls_command`, an input of the board node's command mux. In ik mode the stick moves
nothing, and `arm/move` moves the tool.

## Not confirmed yet

The arm motor map and its signs (`motors:` of `boards.yaml`), the directions of each joint and the wrist mix
(`pitch_same_way`) come from a bench check of the arm, which is still to be done. The link base is node 8 in `configs/can/boards.yaml` and node 9 in its firmware.
