# State of one ODrive axis, from its heartbeat. Published by rover_sensors on odrive_status for every
# heartbeat it can read, and once when a ready axis has been silent too long. rover_actuators sends an
# axis commands only while this says it is ready.

std_msgs/Header header   # when the kernel got the heartbeat; for a silent axis: when that was noticed
string axis              # board name, e.g. shoulder or elbow
uint32 axis_error        # raw ODrive axis error bits, 0: none
uint32 axis_state        # raw ODrive axis state
uint32 procedure_result  # raw result of the last procedure, 0: success
bool ready               # closed loop, no error, success, and heard recently
bool heartbeat_lost      # sent because the heartbeat stopped: the numbers are the last ones heard
