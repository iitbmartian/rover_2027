# arm

Arm controls: the operator's stick (`arm/jog`), a run of one joint (`arm/run_joint`) or a move of the tool (`arm/move`)
becomes commands for the arm. The shoulder and the elbow go to `arm_joints` of
[rover_joints](../../hardware/joints/rover_joints/README.md#the-arm) on `arm/joint_cmd`. `arm_boards` sends the other
motors to their boards on `hw/<board>/controls_command`.

| Package | Holds |
|---|---|
| [rover_arm_kinematics](rover_arm_kinematics/README.md) | the arm axes, the mixing of axes into motors, and the IK: the URDF in placo, and paths within speed and acceleration limits. No ROS |
| [rover_arm_control](rover_arm_control/README.md) | the nodes: `arm_mode` (the arm mode), `arm_joint_control` (joint mode, the one publisher of `arm/motor_command`), `arm_boards` (the commands of the STM32 boards and the zero lock) and `arm_ik` (moves the tool, `arm/move`) |

The arm boards are driven over CAN by their board nodes in `rover_can_boards`.
