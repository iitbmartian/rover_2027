# What one STM32 Black Pill board with two motors (class stm32) is to do, on hw/<board>/command.
# rover_can_boards encodes it into the board's frames at once. A frame with only some of its values set
# refuses the command, unless those are all 0: then the stop of the frame (its safe bytes) goes out.

std_msgs/Header header          # stamp: when the command was made
Stm32MotorCommand motor1        # duty of motor driver 1; NaN: none
Stm32MotorCommand motor2        # duty of motor driver 2; NaN: none
