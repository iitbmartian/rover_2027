# What the drive is doing and why. For wheel_controller to publish on mobility/state, read by the
# teleop and the operator window.

uint8 INIT=0              # not judged yet
uint8 RUNNING=1           # the wheel loops follow the setpoints
uint8 DISARMED=2          # no effort until armed
uint8 ESTOP=3             # e-stop engaged, effort cut
uint8 BRAKING=4           # e-stop engaged, wheels held still by the motors
uint8 BRAKING_STALE=5     # setpoints stopped arriving, wheels held still
uint8 FEEDBACK_STALE=6    # a wheel joint has no fresh feedback, effort cut
uint8 SETPOINTS_STALE=7   # no fresh setpoints, effort cut

std_msgs/Header header
uint8 state
bool armed
bool estop                # the e-stop as the publisher sees it
string steer_mode         # steering mode in use, empty: not known
string reason             # why the drive is not running, empty while running
