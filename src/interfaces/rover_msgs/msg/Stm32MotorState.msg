# One motor of an STM32 board as the board reports it, inside Stm32BoardState.
# A float the board does not send is NaN; an integer is -1.

builtin_interfaces/Time stamp   # when angle, velocity, current or a sensor value was last set; zero: never
float64 angle                   # as reported (wheel: the fused steering angle; wrist, base: a count); NaN: not sent
float64 angle_range             # the angle wraps at this value (65536 or 5000 counts); NaN: it does not wrap
float64 velocity                # as reported (wheel: from quadrature 2, at the wheel); NaN: not sent
float64 current                 # as reported (A, or raw ADC counts); NaN: not sent
int8 limit1                     # end stop of direction 0 (DIR low): 1 pressed, 0 released, -1 not reported
int8 limit2                     # end stop of direction 1: 1 pressed, 0 released, -1 not reported

# The generic motor sensor frame (motor1_sensors, motor2_sensors): counts as the board sends them.
float64 board_time              # ms on the board's clock at the sample, modulo board_time_range; NaN: not sent
float64 board_time_range        # 64; NaN: not sent
float64 encoder                 # quadrature count, 0 to encoder_range - 1; NaN: not sent
float64 encoder_range           # 65536; NaN: not sent
float64 magnet                  # magnetic angle in counts from the board's zero, 0 to magnet_range - 1; NaN: not sent
float64 magnet_range            # counts per turn, 4096; NaN: not sent
float64 rate                    # rate sensor on this motor's joint (wheel: BNO055 gyro), rad/s; NaN: not sent
