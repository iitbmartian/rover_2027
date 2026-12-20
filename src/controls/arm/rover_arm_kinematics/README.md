# rover_arm_kinematics

Arm maths, with no ROS. `rover_arm_control` runs it in its `arm_joint_control` and `arm_ik` nodes.

| To change | Look in |
|---|---|
| the arm axes, their order (that of `rover_msgs/ArmJog`) and their top value parameters | `joints/arm_axes.py` (`ArmAxis`, `AXES`) |
| how wrist roll and pitch become the two wrist motors | `mixing/wrist_mix.py` (`WristMix`) |
| how the axes become the eight motor values, and the per motor inverts | `mixing/motor_split.py` (`MotorSplit`, `MotorInverts`) |

The wrist is differential: by default roll turns both wrist motors the same way and pitch turns them opposite ways,
each motor kept in -1 to 1. `pitch_same_way` in `configs/arm/limits.yaml` swaps the two. The link base axis drives
both base motors the same way. `MotorInverts` can flip one motor; `arm_joint_control` passes none, and the sign of each
motor is `motors.<arm motor>.sign` in `configs/arm/boards.yaml`, applied by `arm_boards`.

## Inverse kinematics

| To change | Look in |
|---|---|
| the model: the URDF of `mrt_arm_description` in placo, the tool in y and z, the joints that stay fixed | `model/arm_model.py` (`ArmModel`, `SolverRules`) |
| the plan of a move: the goal, the limits, the side of the elbow, straight or by the joints | `path/arm_planner.py` (`ArmPlanner`, `PlanRules`, `ToolMove`) |
| the timing of a path: at rest at both ends, within the speeds and accelerations | `path/trajectory.py` (`Trajectory`, `PathLimits`) |

The tool is the frame `tool_link`. It moves in the plane of the arm: y and z of the frame `base_link` of the arm, in m. The shoulder and the
elbow move and the wrist keeps `wrist_pitch` of `configs/arm/nodes/ik.yaml`. Two angles reach most places: the
planner keeps the elbow on the side it is on, and refuses a path that passes the stretched arm.

placo is a Python package without a rosdep key or an apt package, so it is installed with pip, for the system Python
that ROS uses:

```bash
pip install --user --break-system-packages placo==0.9.25
```

It brings its own numpy, newer than the one of Ubuntu. `arm_ik` is the one node that needs it.

## Run

```python
from rover_arm_kinematics.mixing.motor_split import MotorInverts, MotorSplit
from rover_arm_kinematics.mixing.wrist_mix import WristMix

split = MotorSplit(WristMix(), MotorInverts(False, False, False, False))
motors = split.motors({"base": 0.3, "wrist_roll": 0.2})    # wrist_l, wrist_r, base_1, base_2, ...
```

```bash
rover test unit rover_arm_kinematics
```
