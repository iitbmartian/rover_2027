# What one ODrive axis is told, on hw/<board>/command, in CANSimple numbers and units. Each frame goes out when its
# values are set, in the order of class odrive in configs/can/boards.yaml. An integer left at -1, a velocity or
# position of NaN, a gain or limit below 0 and a false flag are none. A sender sets every field.

std_msgs/Header header             # stamp: when the command was made
int32 requested_state -1           # Set_Axis_State; -1: none
int32 control_mode -1              # Set_Controller_Mode control mode, sent with input_mode; -1: none
int32 input_mode -1                # Set_Controller_Mode input mode; -1: none
float64 input_velocity             # turn/s; NaN: none
float64 input_position             # turn, used only while input_velocity is NaN; NaN: none
float64 velocity_feedforward       # turn/s, sent with input_position
float64 pos_gain -1.0              # (turn/s)/turn; below 0: none
float64 vel_gain -1.0              # Nm/(turn/s), sent with vel_integrator_gain; below 0: none
float64 vel_integrator_gain -1.0   # Nm/turn; below 0: none
float64 velocity_limit -1.0        # turn/s, sent with current_limit; below 0: none
float64 current_limit -1.0         # A; below 0: none
bool clear_errors                  # true: Clear_Errors
