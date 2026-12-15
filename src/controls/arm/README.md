# arm

Arm controls: the operator's arm intent on `arm/jog` becomes the board commands of `rover_actuators`.

| Package | Holds |
|---|---|
| [rover_arm_kinematics](rover_arm_kinematics/README.md) | the arm axes and the mixing of axes into motors (differential wrist, link base, inverts), no ROS |
| [rover_arm_control](rover_arm_control/README.md) | the nodes: `arm_mode` (the arm mode), `arm_joint_control` (joint mode, the one publisher of the arm commands) and `arm_ik` (warns until IK is mapped) |

The gripper and arm boards are driven over CAN by `rover_actuators`.
