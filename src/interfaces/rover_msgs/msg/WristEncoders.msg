# Raw wrist readings, published by rover_actuation on wrist_encoders.

std_msgs/Header header
uint8 quad_1     # counts
uint8 quad_2
uint8 acs_1      # raw current
uint8 acs_2
bool[] up_check  # four flags, highest bit first: the sensor is working
