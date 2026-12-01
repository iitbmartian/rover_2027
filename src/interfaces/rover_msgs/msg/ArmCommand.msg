# Shoulder (1) and elbow (2) command, published on arm_position_commands.

std_msgs/Header header
bool pos_vel   # true: position control, false: velocity control
float64 pos1   # rad at the joint, used in position control
float64 pos2
float64 vel1   # rad/s at the joint
float64 vel2
