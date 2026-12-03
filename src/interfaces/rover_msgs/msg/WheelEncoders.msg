# Raw readings of one wheel board, published by rover_actuators on encoder_data_<wheel> once per CAN frame,
# so no sample is lost. A frame carries only part of the readings: the flags say which are filled.

std_msgs/Header header  # when the kernel got the frame
bool has_motor          # steer_quad, drive_quad and the currents are filled
bool has_sensor         # steer_mag and steer_rate are filled
int32 steer_quad        # counts
int32 drive_quad        # counts, free running
int32 steer_current     # raw
int32 drive_current     # raw
int32 steer_mag         # counts, absolute angle, 12 bit
int32 steer_rate        # raw, steering rate sensor
