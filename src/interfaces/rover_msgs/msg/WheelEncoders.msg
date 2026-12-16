# Deprecated: nothing publishes or reads it. It stays because messages are append only. Use
# `WheelBoardState` (hw/drive/wheel_state), which `rover_sensors` fills in physical units from the `sensors`
# frame of class wheel (the wheel class of configs/can/boards.yaml).
# Raw readings of one wheel board, once per CAN frame. A frame carries only part of the readings: the flags
# say which are filled.

std_msgs/Header header  # when the kernel got the frame
bool has_motor          # steer_quad, drive_quad and the currents are filled
bool has_sensor         # steer_mag and steer_rate are filled
int32 steer_quad        # counts
int32 drive_quad        # counts, free running
int32 steer_current     # raw
int32 drive_current     # raw
int32 steer_mag         # counts, absolute angle, 12 bit
int32 steer_rate        # raw, steering rate sensor
