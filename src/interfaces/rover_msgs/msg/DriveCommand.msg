# Raw commands of the four wheel boards, published on drive_command by the real drive adapter (drive_actuator) and sent on
# the CAN bus by rover_actuators. Each array has four entries in the order FR, FL, BR, BL.

std_msgs/Header header
bool[] drive_direction     # true: positive duty
int32[] drive_pwm          # 0 to full PWM
bool[] explicit_direction  # steering motors
int32[] explicit_pwm
