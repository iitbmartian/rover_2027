# arm

Arm controls: the operator's arm intent on `arm/jog` becomes the board commands of each arm board: `arm_boards` publishes them on `hw/<board>/controls_command`, an input of each board node's command mux.

| Package | Holds |
|---|---|
| [rover_arm_kinematics](rover_arm_kinematics/README.md) | the arm axes and the mixing of axes into motors (differential wrist, link base, inverts), no ROS |
| [rover_arm_control](rover_arm_control/README.md) | the nodes: `arm_mode` (the arm mode), `arm_joint_control` (joint mode, the one publisher of `arm/motor_command`), `arm_boards` (the board commands, the zero lock and the ODrive axes) and `arm_ik` (warns until IK is mapped) |

The arm boards are driven over CAN by their board nodes in `rover_can_boards`.
