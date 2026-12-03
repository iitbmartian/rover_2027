# Raw gripper readings, published by rover_actuation on gripper_readings. The board sends only the low
# byte of each value, so they wrap at 256.

std_msgs/Header header  # when the kernel got the frame
uint8 quad_1            # counts of encoder 1, low byte
uint8 quad_2
uint8 current_1         # raw current, low byte
uint8 current_2
uint8 status            # the fifth byte, the board sends 0
