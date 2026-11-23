# Migration from the old repositories

Fresh snapshot, no history. Each package is ported in its own PR, with its tests. This table is
updated as packages land.

| Old repo | Old package | New location | Status |
|---|---|---|---|
| ROS2_Autonomous_2026_27 | rover_gazebo | src/simulation/rover_gazebo, rover_description | planned |
| ROS2_Autonomous_2026_27 | rover_slam, rover_ekf, rover_nav2 | src/autonomy/ | planned |
| ROS2_Autonomous_2026_27 | rover_bringup | src/bringup/rover_bringup | planned |
| ROS2_Autonomous_2026_27 | rover_drivers (vendored) | deps/*.repos | planned |
| rover_elec_ros2_2027 | can_controller | src/electronics/can_controller | planned |
| rover_elec_ros2_2027 | joy_node | src/electronics/joy_teleop | planned |
| rover_elec_ros2_2027 | arm_control, arm_urdf_files | src/electronics/arm_control, src/simulation/rover_description | planned |
| rover_elec_ros2_2027 | gripper node | src/electronics/gripper | planned |
| rover_elec_ros2_2027 | rover_mobility | src/electronics/mobility | waiting for updated code |
| rover_elec_ros2_2027 | can_interfaces, general_interfaces | src/interfaces/rover_msgs | planned |
| luckfox_ros_package | luckfox_multicam | src/comms/luckfox_multicam | planned |
| bioboxCodeV1 | ESP32 firmware | not ported, firmware is out of scope | n/a |
