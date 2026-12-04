# Speeds of the two wrist motors, published on wrist_commands. rover_actuators turns each into the
# board's direction and PWM.

std_msgs/Header header
float32 vel_l  # -1 to 1 of full PWM
float32 vel_r  # -1 to 1
