# Deprecated: nothing publishes or reads it. It stays because messages are append only. Use the
# `hw/drive/duty` JointState (duty of each wheel in -1 to 1), which `wheel_actuator` in rover_actuators
# turns into the `motors` frame of class wheel (the wheel class of configs/can/boards.yaml).
# Raw commands of the four wheel boards, each array with four entries in the order FR, FL, BR, BL.

std_msgs/Header header
bool[] drive_direction     # true: positive duty
int32[] drive_pwm          # 0 to full PWM
bool[] explicit_direction  # steering motors
int32[] explicit_pwm
