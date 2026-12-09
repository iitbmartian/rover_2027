# The steering limit switches of one wheel after a change, from the board's limit frame. For
# rover_sensors' wheel_sensor to publish; the same state also stands in WheelBoardState.flags.

std_msgs/Header header  # when the kernel got the frame
string wheel            # fr, fl, br or bl
bool left               # left switch pressed
bool right              # right switch pressed
