# One sensor frame of one wheel board, with the board's newest limit and reply state. Published by
# rover_sensors' wheel_sensor, once per frame, and read by drive_sensor.
# Drive is positive forward, steering positive to the left. A value that is not known is NaN.

uint8 READY=1           # the board has finished starting and matches this software's configuration
uint8 LIMIT_LEFT=2      # left steering limit switch pressed
uint8 LIMIT_RIGHT=4     # right steering limit switch pressed
uint8 STEER_CUT=8       # the board is holding back the steering command
uint8 FILTER_FAULT=16   # the board's steering angle filter reports a fault

std_msgs/Header header    # when the kernel got the sensor frame
string wheel              # fr, fl, br or bl
float64 drive_velocity    # rad/s of the wheel
float64 steer_angle       # rad, 0 with the wheel straight
float32 drive_current     # A
float32 steer_current     # A
uint8 flags
