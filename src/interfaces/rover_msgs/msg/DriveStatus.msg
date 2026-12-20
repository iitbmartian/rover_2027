# What the drive is doing and why. For wheel_controller to publish on mobility/state, read by the
# teleop and the operator window.

uint8 INIT=0              # not judged yet
uint8 RUNNING=1           # the wheel loops follow the setpoints; a drive joint with no speed is named in reason
uint8 BRAKE_CUT=2         # brake engaged, effort cut
uint8 BRAKING=3           # brake engaged, wheels held still by the motors
uint8 BRAKING_STALE=4     # setpoints stopped arriving, wheels held still
uint8 FEEDBACK_STALE=5    # no mobility/joint_states for feedback_timeout (reason no_joint_states), or they came back and the command has not been at rest yet; effort cut
uint8 SETPOINTS_STALE=6   # no fresh setpoints, effort cut

std_msgs/Header header
uint8 state
bool brake                # the brake as the publisher sees it
string steer_mode         # steering mode in use, empty: not known
string reason             # why the drive is not running, empty while running; while running or braking, the drive joints with no speed, as "fl_drive: no speed, feed forward only"
