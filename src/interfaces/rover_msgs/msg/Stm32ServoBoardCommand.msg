# What one STM32 Black Pill board with one motor and a servo (class stm32_servo) is to do, on
# hw/<board>/command. rover_can_boards encodes it into the board's frames at once. The stop of the board
# (its safe bytes) sets duty 0 and leaves the servo where it is.

std_msgs/Header header          # stamp: when the command was made
Stm32MotorCommand motor1        # duty of the motor driver; NaN: none
float64 servo -1.0              # position of the servo, 0 to 1 of its range; below 0 (the default): none, it holds
