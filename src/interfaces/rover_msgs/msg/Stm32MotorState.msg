# One motor of an STM32 board as the board reports it, inside Stm32BoardState and Stm32ServoBoardState.
# All of it comes from one CAN frame, so one stamp serves it. The sensor values are counts as the board
# sends them, except the current, which is in amps by the profile of its sensor
# (configs/can/current_sensors.yaml). A float not sent is NaN; an integer is -1.

builtin_interfaces/Time stamp   # when the values of this motor last arrived; zero: never
float64 current                 # A; NaN: not sent, or no sensor set for this motor
int8 limit1                     # end stop of direction 0 (DIR low): 1 pressed, 0 released; -1: not reported
int8 limit2                     # end stop of direction 1: 1 pressed, 0 released; -1: not reported
float64 board_time              # ms on the board's clock at the sample, 0 to board_time_range - 1; NaN: not sent
float64 board_time_range        # the board time wraps at this value, 64; NaN: not sent
Stm32Encoder encoder            # quadrature encoder of the motor
Stm32MagneticEncoder magnetic_encoder   # magnetic encoder on the joint of the motor
Stm32Imu imu                    # IMU on the joint of the motor
