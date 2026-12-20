# One ODrive axis as it reports itself, on hw/<board>/state. Published by rover_can_boards at each heartbeat and
# at each encoder estimate. An integer not heard is -1, a float not heard is NaN. The values are the ODrive's own:
# turns of the encoder it runs on, with no gear ratio, sign or zero.

std_msgs/Header header                   # stamp: when the kernel received the newest frame
string board                             # shoulder, elbow, ...
int64 axis_error                         # error bits of the axis; -1: not heard
int32 axis_state                         # 1 idle, 8 closed loop, ...; -1: not heard
int32 procedure_result                   # result of the last procedure; -1: not heard
float64 position_estimate                # turn; NaN: not heard, or not known to the ODrive
float64 velocity_estimate                # turn/s; NaN: not heard
builtin_interfaces/Time estimate_stamp   # when the kernel received the newest estimates; 0: never
