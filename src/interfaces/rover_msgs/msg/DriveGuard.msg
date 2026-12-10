# The dynamic mode's safety alarm, for the operator and the planner. wheel_controller
# publishes it on mobility/guard while control_mode is dynamic. The guard's state per joint
# (current, heat, duty window) is in mobility/diagnostics and mobility/health.
uint8 NONE=0              # no alarm
uint8 ALARM=1             # alarm only, the operator or planner acts
uint8 RETRACE=2           # parked hold overheating: retracing the path just driven
uint8 HOLD=3              # retrace ended, holding until a drive command arrives
std_msgs/Header header
uint8 alarm
string reason             # why the alarm is up, empty without one
string[] cannot_progress  # joints the guard reports as limited or overloaded: the planner's cue
string[] hot_holds        # parked drives holding above their rating with the heat budget nearly spent
