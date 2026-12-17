# rover_arm_kinematics

Arm maths, with no ROS. `rover_arm_control` runs it in its `arm_joint_control` node.

| To change | Look in |
|---|---|
| the arm axes, their order (that of `rover_msgs/ArmJog`) and their top value parameters | `joints/arm_axes.py` (`ArmAxis`, `AXES`) |
| how wrist roll and pitch become the two wrist motors | `mixing/wrist_mix.py` (`WristMix`) |
| how the axes become the eight motor values, and the per motor inverts | `mixing/motor_split.py` (`MotorSplit`, `MotorInverts`) |

The wrist is differential: by default roll turns both wrist motors the same way and pitch turns them opposite ways,
each motor kept in -1 to 1. `pitch_same_way` in `configs/arm/limits.yaml` swaps the two. The link base axis drives
both base motors the same way. `MotorInverts` can flip one motor; `arm_joint_control` passes none, and the sign of each
motor is `motors.<arm motor>.sign` in `configs/arm/boards.yaml`, applied by `arm_boards`.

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
