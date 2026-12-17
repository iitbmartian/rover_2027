# What one ODrive axis is told, in CANSimple numbers and units, on hw/<board>/command. Frames go in this
# order, each when its values are set: estop, set_axis_state, set_controller_mode, set_input_pos,
# set_input_vel (not while a position is given). An integer left at -1 and a float left at NaN are none.

std_msgs/Header header          # stamp: when the command was made
bool estop                      # true: send the estop frame
int32 requested_state           # Set_Axis_State, -1: none
int32 control_mode              # Set_Controller_Mode control mode, sent with input_mode; -1: none
int32 input_mode                # Set_Controller_Mode input mode; -1: none
float64 input_position          # turns of the motor; NaN: none
float64 velocity_feedforward    # turn/s, sent with input_position; NaN: none
float64 input_velocity          # turn/s; NaN: none
