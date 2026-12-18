# What one STM32 board is to do, on hw/<board>/command. rover_can_boards encodes it into the board's frames
# at once; a frame with only some of its values set refuses the command.

std_msgs/Header header          # stamp: when the command was made
Stm32MotorCommand motor1        # duty of motor driver 1; NaN: none
Stm32MotorCommand motor2        # duty of motor driver 2; NaN: none
bool request_check              # ask for the check reply, answered in Stm32BoardState.sensors
int32 end_zero -1               # steering end stop: AS5600 count with the wheel straight, 65535: the board's own; -1: none
int8 end_invert -1              # 1: that count goes down for a positive command; -1: none
int8 end_limit -1               # 0: the board has no end stop, 1: it has; -1: none
