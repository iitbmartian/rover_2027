# One STM32 Black Pill board as it reports itself. Published by rover_can_boards on hw/<board>/state once
# per data frame received, with the newest value of every field, after the frame's own scale
# (configs/can/boards.yaml names each unit). A value the board has not sent is NaN, or -1 for an integer.

std_msgs/Header header          # stamp: when the kernel received the frame that caused it
string board                    # fr, wrist, ...
string frame                    # the rx frames in it, as named in boards.yaml, joined by commas
Stm32MotorState motor1          # TIM5 CH3, quadrature 1 (TIM3), current sense 1 (PB0)
Stm32MotorState motor2          # TIM5 CH4, quadrature 2 (TIM2), current sense 2 (PB1)
Stm32BoardSensors sensors       # magnetic encoder, IMU and I2C bus of the PCB
