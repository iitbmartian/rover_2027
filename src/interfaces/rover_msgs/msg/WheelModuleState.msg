# One wheel corner: its steering joint and its drive joint.
# Steering is positive to the left (counter clockwise from above), drive positive forward.
# A value that is not known is NaN.

uint16 STEER_VALID=1        # steer_* is fresh and usable
uint16 DRIVE_VALID=2        # drive_* is fresh and usable
uint16 STEER_NEW=4          # a new steering measurement arrived since the previous message
uint16 DRIVE_NEW=8          # bit clear means the value is a prediction or a repeat
uint16 HEALTH_REPORTED=16   # the source reports sensor health, so MAG_OK and IMU_OK mean something
uint16 MAG_OK=32            # steering absolute encoder healthy
uint16 IMU_OK=64            # steering rate sensor healthy
uint16 LIMIT_SWITCH=128     # steering limit switch active
uint16 LIMIT_LEFT=256       # left steering limit switch pressed
uint16 LIMIT_RIGHT=512      # right steering limit switch pressed
uint16 STEER_CUT=1024       # the wheel board is holding back the steering command

string wheel                          # fl, fr, bl or br
builtin_interfaces/Time sample_time   # when this wheel's newest data was taken, node clock
uint32 seq                            # +1 for every new source sample of this wheel

float64 steer_position                # rad, wrapped to [-pi, pi)
float64 steer_velocity                # rad/s
float64 drive_position                # rad, accumulated wheel angle
float64 drive_velocity                # rad/s

float32 steer_position_variance       # rad^2
float32 drive_velocity_variance       # (rad/s)^2

float32 steer_effort                  # effort sent to the actuator, -1 to 1
float32 drive_effort
float32 steer_current                 # A
float32 drive_current                 # A

uint16 flags
