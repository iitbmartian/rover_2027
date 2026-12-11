# configs/arm

The settings a person tunes for the arm controls, as ROS parameter files. [rover_configs](../../src/config/rover_configs/README.md)
installs them and finds them through `ConfigFiles`; the nodes of
[rover_arm_control](../../src/controls/arm/rover_arm_control/README.md) load them, and
`arm_nodes.launch.py` applies `names.yaml`.

## Layout

| File | Holds | Read by | Tuned by |
|---|---|---|---|
| `limits.yaml` | the top value of each arm axis, `arm_speed_scale`, the ramps, the wrist mix (`pitch_same_way`) and a motor invert for each wrist and link base motor | `arm_joint_control` | control engineers, after the bench check of each joint |
| `modes.yaml` | the arm modes (`joint`, `ik`) in the operator's order, and the mode at start | `arm_mode` | control engineers |
| `nodes/joint.yaml` | `arm_joint_control`: update rate, jog timeout, idle zeros | `arm_joint_control` | control engineers |
| `names.yaml` | the exact topic and service names of the arm controls | `arm_nodes.launch.py` | each machine |

`arm_joint_control` takes `estop_timeout` from [mobility/estop_timeout.yaml](../mobility/estop_timeout.yaml), its one
owner.

## From the operator to the boards

The teleop sends only intent: `arm/jog` (`rover_msgs/ArmJog`, one value from -1 to 1 per axis) and a request on
`arm/set_mode`. In joint mode `arm_joint_control` multiplies each axis by `top_<axis>` and `arm_speed_scale`, ramps
it, mixes the wrist and link base axes into motors, and publishes `wrist_commands`, `base_commands`,
`gripper_commands` and `arm_position_commands` for `rover_actuators`. In ik mode the arm holds still; the IK mapping comes later.

## Not confirmed yet

The directions of each joint and the wrist mix (`pitch_same_way`, the inverts) come from a bench check of the arm,
which is still to be done.
