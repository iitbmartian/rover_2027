# One STM32 Black Pill board with two motors (class stm32 of configs/can/boards.yaml: the wheels, the
# wrist and the link base) as it reports itself, on hw/<board>/state. Published by rover_can_boards once
# per cycle, with both motor sensor frames together and the newest value of every field, in the units
# configs/can/boards.yaml names. A value not sent is NaN, or -1 for an integer.

std_msgs/Header header          # stamp: when the kernel received the newest CAN frame
string board                    # fr, fl, br, bl, wrist or base
Stm32MotorState motor1          # first motor channel; configs/can/boards.yaml names its joint
Stm32MotorState motor2          # second motor channel
