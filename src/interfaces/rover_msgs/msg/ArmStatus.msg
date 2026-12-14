# What the arm controls do and why, published by arm_boards on arm/state (as DriveStatus is for mobility/state).

std_msgs/Header header          # stamp: when this status was made
string mode                     # arm mode in use: joint, ik, ...
bool brake                      # true: the brake is engaged
string[] ready_boards           # boards that take commands now
string[] waiting                # "<board>: <reason>", e.g. "shoulder: axis state 1"
