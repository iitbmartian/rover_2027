# One ODrive axis as its heartbeat reports it, on hw/<board>/state. Published by rover_can_boards at each
# heartbeat, so the stamp is also the age of the axis state. An integer not heard is -1.

std_msgs/Header header                   # stamp: when the kernel received the newest heartbeat
string board                             # shoulder, elbow, ...
int64 axis_error                         # error bits of the axis; -1: not heard
int32 axis_state                         # 1 idle, 8 closed loop, ...; -1: not heard
int32 procedure_result                   # result of the last procedure; -1: not heard
