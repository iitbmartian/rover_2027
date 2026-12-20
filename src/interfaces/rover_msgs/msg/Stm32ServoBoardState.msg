# One STM32 Black Pill board with one motor and a servo (class stm32_servo: the gripper) as it reports
# itself, on hw/<board>/state. Published by rover_can_boards at each sensor frame, with the newest value of
# every field. The board does not report the position of the servo. A value not sent is NaN, or -1 for an
# integer.

std_msgs/Header header          # stamp: when the kernel received the newest CAN frame
string board                    # gripper
Stm32MotorState motor1          # the motor channel of the board
