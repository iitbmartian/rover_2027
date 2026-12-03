# Command of the link base, published on base_commands. rover_actuation turns each motor's value into
# the board's direction and PWM.

std_msgs/Header header
float32 velocity    # motor 1, -1 to 1 of full PWM
float32 position    # not sent to the board
float32 velocity_2  # motor 2, -1 to 1
