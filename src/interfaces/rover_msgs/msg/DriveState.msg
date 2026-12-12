# Deprecated: replaced by DriveStatus (brake naming). Kept for a deprecation period, and nothing in
# this repo publishes it any more.
# What the drive is doing and why. For wheel_controller to publish on mobility/state, read by the
# teleop and the operator window.

uint8 INIT=0              # not judged yet
uint8 RUNNING=1           # the wheel loops follow the setpoints; wheels with old feedback are named in reason
uint8 ESTOP=2             # e-stop engaged, effort cut
uint8 BRAKING=3           # e-stop engaged, wheels held still by the motors
uint8 BRAKING_STALE=4     # setpoints stopped arriving, wheels held still
uint8 FEEDBACK_STALE=5    # no wheel joint has fresh feedback, effort cut
uint8 SETPOINTS_STALE=6   # no fresh setpoints, effort cut

std_msgs/Header header
uint8 state
bool estop                # the e-stop as the publisher sees it
string steer_mode         # steering mode in use, empty: not known
string reason             # why the drive is not running, empty while running; while running or braking, the wheels with old feedback, as "fl: no feedback for 0.4 s"
