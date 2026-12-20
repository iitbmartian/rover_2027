# The operator's arm intent, one value per arm axis: axes, not motors. Published by rover_teleop on
# arm/jog while the operator moves the arm, then a few zeros and nothing. arm_joint_control of
# rover_arm_control turns it into the board commands in joint mode, with the top values, ramps and
# mixing of configs/arm/limits.yaml.

std_msgs/Header header
float32 base           # link base, -1 to 1 of its top speed; both base motors
float32 shoulder       # linear actuator, -1 to 1
float32 elbow          # -1 to 1
float32 wrist_pitch    # -1 to 1, mixed into the two wrist motors
float32 wrist_roll     # -1 to 1, mixed into the two wrist motors
bool brake             # true: the operator let go or the input is lost, ramp down with the stop ramp
float32 gripper        # -1 to 1, the gripper's motor
float32 gripper_servo  # -1 to 1, how fast the gripper's servo moves; 0: it holds
