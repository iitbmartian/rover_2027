# One ODrive axis as its CANSimple frames report it, on hw/<board>/state. Published by rover_can_boards.
# A float not heard is NaN; an integer is -1.

std_msgs/Header header          # stamp: when the kernel received the frame that caused it
string board                    # shoulder, elbow, ...
string frame                    # the rx frames in it, joined by commas: heartbeat, encoder_estimates
builtin_interfaces/Time status_stamp     # of the newest heartbeat; zero: never
int64 axis_error                # error bits of the axis; -1: not heard
int32 axis_state                # 1 idle, 8 closed loop, ...; -1: not heard
int32 procedure_result          # result of the last procedure; -1: not heard
builtin_interfaces/Time estimates_stamp  # of the newest encoder estimates; zero: never
float64 position_estimate       # turns of the motor; NaN: not sent
float64 velocity_estimate       # turn/s; NaN: not sent
