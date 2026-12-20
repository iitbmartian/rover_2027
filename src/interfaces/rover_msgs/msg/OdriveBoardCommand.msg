# What one ODrive axis is told, on hw/<board>/command, in CANSimple numbers and units. Frames go out in
# this order, each when its values are set: set_axis_state, set_controller_mode, set_input_vel. An
# integer left at -1 and a float left at NaN are none. A sender sets every field.

std_msgs/Header header          # stamp: when the command was made
int32 requested_state -1        # Set_Axis_State; -1: none
int32 control_mode -1           # Set_Controller_Mode control mode, sent with input_mode; -1: none
int32 input_mode -1             # Set_Controller_Mode input mode; -1: none
float64 input_velocity          # turn/s; NaN: none
