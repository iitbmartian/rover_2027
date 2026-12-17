# One motor of an STM32 board as the board reports it, inside Stm32BoardState.
# A float the board does not send is NaN; an integer is -1.

builtin_interfaces/Time stamp   # when angle, velocity or current was last set; zero: never
float64 angle                   # as reported (wheel: the fused steering angle; wrist, base: a count); NaN: not sent
float64 angle_range             # the angle wraps at this value (65536 or 5000 counts); NaN: it does not wrap
float64 velocity                # as reported (wheel: from quadrature 2, at the wheel); NaN: not sent
float64 current                 # as reported (A, or raw ADC counts); NaN: not sent
int8 limit1                     # end stop of direction 0 (DIR low): 1 pressed, 0 released, -1 not reported
int8 limit2                     # end stop of direction 1: 1 pressed, 0 released, -1 not reported
